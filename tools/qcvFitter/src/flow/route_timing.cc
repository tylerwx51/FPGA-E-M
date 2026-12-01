#include "flow/route_timing.h"

#include "device/device.h"
#include "sta/sta.h"
#include "util/text.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace qcv::flow {

StaRouteHook::StaRouteHook(Device &dev, const Netlist &nl, const PackedNetlist &pk, const PlaceFile &pl,
                           const Sdc &sdc, const RouteFile &skeleton, const route::Problem &p,
                           const route::Mapping &m, const RouteTimingOptions &o)
    : dev_(dev), nl_(nl), pk_(pk), pl_(pl), sdc_(sdc), skel_(skeleton), p_(p), m_(m), o_(o) {
  model_ = std::make_unique<sta::DelayModel>(dev_.cv());
  if (!o_.timing.empty())
    model_->cells.set(o_.timing);
  if (o_.delay_cache.empty())
    o_.delay_cache = sta::DelayModel::default_cache_path(dev_.model());
  if (!o_.delay_cache.empty())
    model_->load_cache(o_.delay_cache);
  const CV &cv = dev_.cv();
  net_id_.assign(p_.nets.size(), -1);
  sink_pins_.assign(p_.nets.size(), {});
  for (size_t i = 0; i < p_.nets.size(); i++) {
    net_id_[i] = nl_.find_net(p_.nets[i].name);
    if (i < skel_.nets.size())
      for (const PortNode &pin : skel_.nets[i].pins)
        if (cv.pnode_to_rnode(pin.pnode())) // dedicated pins are not sinks (frontend.cc)
          sink_pins_[i].push_back(pin);
  }
  rf_.header = skel_.header;
  rf_.header.kind = "route";
  rf_.constraints = skel_.constraints;
  rf_.nets.resize(p_.nets.size());
}

StaRouteHook::~StaRouteHook() {
  if (model_ && model_->stats.sims > 0 && !o_.delay_cache.empty())
    model_->save_cache(o_.delay_cache);
}

bool StaRouteHook::update(int iter, const std::vector<route::NetResult> &nets, const std::vector<uint32_t> &changed,
                          std::vector<std::vector<float>> &crit) {
  Timer t;
  sta::StaOptions so;
  so.threads = o_.threads;
  so.npaths = 0;
  so.nhold_paths = 0;
  so.timing = o_.timing;
  const char *mode;
  if (iter == 0) {
    // Placement estimates for every connection.
    sta_ = std::make_unique<sta::Sta>(nl_, pk_, pl_, nullptr, sdc_, dev_, so);
    sta_->build(*model_);
    sta_->analyse();
    mode = "estimate";
  } else {
    for (uint32_t i : changed)
      rf_.nets[i] = route::to_routed_net(dev_.cv(), skel_, p_, m_, i, nets[i]);
    // A full analysis at the first routed call and at every 8th call after
    // it: the incremental update drifts over hundreds of iterations (on
    // 8703173 it reported -6.3 ns where a full analysis of the same routing
    // gave -12.4), so it is re-anchored, and the drift is reported.
    bool refresh = routed_ && (o_.full_every <= 1 || (calls % o_.full_every) == 0);
    if (!routed_ || refresh) {
      int64_t inc_wns = routed_ ? sta_->worst_slack() : 0;
      if (refresh && (o_.full_every > 1 || getenv("QCV_HOOK_CHECK"))) {
        std::vector<int32_t> ids;
        for (uint32_t i : changed)
          if (net_id_[i] >= 0)
            ids.push_back(net_id_[i]);
        sta_->update_nets(*model_, rf_, ids);
        inc_wns = sta_->worst_slack();
      }
      sta_.reset();
      sta_ = std::make_unique<sta::Sta>(nl_, pk_, pl_, &rf_, sdc_, dev_, so);
      sta_->build(*model_);
      sta_->analyse();
      if (refresh && o_.verbose && (o_.full_every > 1 || getenv("QCV_HOOK_CHECK")))
        printf("route: timing refresh: incremental WNS %.3f ns, full analysis %.3f ns\n", double(inc_wns) / 1000,
               double(sta_->worst_slack()) / 1000);
      routed_ = true;
      mode = "full";
    } else {
      std::vector<int32_t> ids;
      for (uint32_t i : changed)
        if (net_id_[i] >= 0)
          ids.push_back(net_id_[i]);
      sta_->update_nets(*model_, rf_, ids);
      mode = "incremental";
      if (getenv("QCV_HOOK_CHECK")) {
        // Debug: the same routing analysed from scratch.
        sta::Sta full(nl_, pk_, pl_, &rf_, sdc_, dev_, so);
        full.build(*model_);
        full.analyse();
        printf("route: hook check: incremental WNS %.3f, full WNS %.3f\n", double(sta_->worst_slack()) / 1000,
               double(full.worst_slack()) / 1000);
        // The full analysis reconfigured the device's muxes from rf_ (the same routing).
      }
    }
  }
  wns = INT64_MAX;
  tns = 0;
  failing = 0;
  for (const auto &s : sta_->summaries())
    if (s.endpoints) {
      wns = std::min(wns, s.wns);
      tns += s.tns;
      failing += s.failing;
    }
  if (wns == INT64_MAX)
    wns = 0;
  // Relative to the WNS by default; --crit-abs: absolute (every failing
  // connection at 1). The absolute scale halved TNS in the end game on
  // 8703173 but slowed convergence (more connections near the cap, where
  // congestion hardly counts); docs/timing.md 2.
  const double w = o_.crit_abs ? 0.0 : double(std::min<int64_t>(0, wns));
  const double span = std::max(1.0, double(sta_->crit_ref()) - w);
  auto to_crit = [&](int64_t s) -> float {
    if (s == INT64_MAX)
      return 0.f;
    double c = 1.0 - (double(s) - w) / span;
    c = std::clamp(c, 0.0, 1.0);
    return float(std::pow(c, double(o_.crit_exp)));
  };
  crit.assign(p_.nets.size(), {});
  for (size_t i = 0; i < p_.nets.size(); i++) {
    const route::NetSpec &ns = p_.nets[i];
    auto &cr = crit[i];
    cr.assign(ns.sinks.size(), 0.f);
    if (net_id_[i] < 0 || ns.locked || ns.clock)
      continue;
    std::vector<int64_t> sl = sta_->pin_slacks(net_id_[i], sink_pins_[i]);
    int64_t worst = INT64_MAX;
    for (int64_t s : sl)
      worst = std::min(worst, s);
    size_t k = 0;
    for (size_t j = 0; j < ns.sinks.size(); j++) {
      bool pin = i < m_.sink_is_pin.size() && j < m_.sink_is_pin[i].size() && m_.sink_is_pin[i][j];
      if (pin && k < sl.size())
        cr[j] = to_crit(sl[k++]);
      else
        cr[j] = to_crit(worst);
    }
  }
  double secs = t.secs();
  secs_total += secs;
  calls++;
  if (o_.verbose) {
    printf("route: timing after iteration %d (%s, %zu nets): WNS %.3f ns, TNS %.1f ns, %lld failing endpoints; %.2f s\n",
           iter, mode, iter == 0 ? p_.nets.size() : changed.size(), double(wns) / 1000, double(tns) / 1000,
           (long long)failing, secs);
    fflush(stdout);
  }
  return true;
}

} // namespace qcv::flow
