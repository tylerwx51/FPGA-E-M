// K5: arrival/required propagation, checks, summaries, worst paths, output
// (see sta.h).
#include "asm/devextra.h"
#include "sta/sta.h"
#include "util/text.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <queue>

namespace qcv::sta {

namespace {
bool is_alm_site(const Site &s) { return s.bt == CV::LAB || s.bt == CV::MLAB; }
double secs_since(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}
std::string ns(int64_t ps) {
  char b[32];
  snprintf(b, sizeof b, "%.3f", double(ps) / 1000.0);
  return b;
}
} // namespace

// ------------------------------------------------------------------ propagation

// Arrival at one node from its launch value and its in-edges; true if changed.
static inline bool relax_node(const Sta &s, uint32_t v, size_t K, std::vector<int32_t> &arr, std::vector<int32_t> &amin) {
  int32_t a[64], m[64];
  for (size_t k = 0; k < K; k++) {
    a[k] = T_NONE;
    m[k] = T_NONE;
  }
  if (s.launch_clk_[v] >= 0 && !s.no_start_[v]) {
    size_t k = size_t(s.launch_clk_[v]);
    a[k] = s.launch_t_[v];
    m[k] = s.launch_tmin_[v];
  }
  for (uint32_t i = s.in_beg_[v]; i < s.in_beg_[v + 1]; i++) {
    const TEdge &e = s.edges_[s.in_idx_[i]];
    if (s.skip_placeholder_ && e.kind == EdgeKind::PLACEHOLDER)
      continue;
    const int32_t *fa = &arr[size_t(e.from) * K], *fm = &amin[size_t(e.from) * K];
    for (size_t k = 0; k < K; k++) {
      if (fa[k] != T_NONE && fa[k] + e.dmax > a[k])
        a[k] = fa[k] + e.dmax;
      if (fm[k] != T_NONE && (m[k] == T_NONE || fm[k] + e.dmin < m[k]))
        m[k] = fm[k] + e.dmin;
    }
  }
  bool changed = false;
  int32_t *va = &arr[size_t(v) * K], *vm = &amin[size_t(v) * K];
  for (size_t k = 0; k < K; k++) {
    if (va[k] != a[k] || vm[k] != m[k])
      changed = true;
    va[k] = a[k];
    vm[k] = m[k];
  }
  return changed;
}

void Sta::forward(const std::vector<uint32_t> *seeds) {
  if (K_ > 64)
    fail("sta: more than 64 clock domains");
  if (!seeds) {
    arr_.assign(size_t(n_nodes_) * K_, T_NONE);
    amin_.assign(size_t(n_nodes_) * K_, T_NONE);
    for (uint32_t v : topo_)
      relax_node(*this, v, K_, arr_, amin_);
    return;
  }
  // Incremental: nodes in topological-level order, starting at the seeds.
  using Item = std::pair<uint32_t, uint32_t>; // level, node
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> pq;
  std::vector<uint8_t> queued(n_nodes_, 0);
  for (uint32_t v : *seeds)
    if (!queued[v]) {
      queued[v] = 1;
      pq.push({level_[v], v});
    }
  while (!pq.empty()) {
    uint32_t v = pq.top().second;
    pq.pop();
    queued[v] = 0;
    if (!relax_node(*this, v, K_, arr_, amin_))
      continue;
    for (uint32_t i = out_beg_[v]; i < out_beg_[v + 1]; i++) {
      uint32_t w = edges_[out_idx_[i]].to;
      if (!queued[w]) {
        queued[w] = 1;
        pq.push({level_[w], w});
      }
    }
  }
}

// Setup requirement at a check for launch clock k (T_INF if none).
static inline int32_t check_req(const Sta &s, const Check &c, size_t k, const std::vector<int64_t> &rel,
                                const std::vector<int32_t> &unc) {
  size_t K = s.K_;
  if (s.cut_[k][size_t(c.clock)] || s.no_end_[c.node])
    return T_INF;
  return int32_t(rel[k * K + size_t(c.clock)] + c.clk_arr_max - c.tsu - unc[size_t(c.clock)] - c.ext);
}

void Sta::backward(const std::vector<uint32_t> *seeds) {
  size_t K = K_;
  std::vector<int64_t> rel(K * K);
  std::vector<int32_t> unc(K);
  for (size_t a = 0; a < K; a++) {
    unc[a] = clocks_.empty() ? 0 : (clocks_[a].pll ? ct_.unc_pll : ct_.unc_pin);
    for (size_t b = 0; b < K; b++)
      rel[a * K + b] = clocks_.empty() ? 0 : setup_rel(int(a), int(b));
  }
  // checks per node
  std::vector<uint32_t> cbeg(n_nodes_ + 1, 0), cidx(checks_.size());
  for (const auto &c : checks_)
    cbeg[c.node + 1]++;
  for (uint32_t i = 0; i < n_nodes_; i++)
    cbeg[i + 1] += cbeg[i];
  {
    std::vector<uint32_t> f(cbeg.begin(), cbeg.end() - 1);
    for (uint32_t i = 0; i < checks_.size(); i++)
      cidx[f[checks_[i].node]++] = i;
  }
  auto relax = [&](uint32_t v) {
    int32_t r[64];
    for (size_t k = 0; k < K; k++)
      r[k] = T_INF;
    for (uint32_t i = cbeg[v]; i < cbeg[v + 1]; i++)
      for (size_t k = 0; k < K; k++)
        r[k] = std::min(r[k], check_req(*this, checks_[cidx[i]], k, rel, unc));
    for (uint32_t i = out_beg_[v]; i < out_beg_[v + 1]; i++) {
      const TEdge &e = edges_[out_idx_[i]];
      const int32_t *tr = &req_[size_t(e.to) * K];
      for (size_t k = 0; k < K; k++)
        if (tr[k] != T_INF)
          r[k] = std::min(r[k], tr[k] - e.dmax);
    }
    bool changed = false;
    int32_t *vr = &req_[size_t(v) * K];
    for (size_t k = 0; k < K; k++) {
      if (vr[k] != r[k])
        changed = true;
      vr[k] = r[k];
    }
    return changed;
  };
  if (!seeds) {
    req_.assign(size_t(n_nodes_) * K, T_INF);
    for (auto it = topo_.rbegin(); it != topo_.rend(); ++it)
      relax(*it);
    return;
  }
  using Item = std::pair<uint32_t, uint32_t>;
  std::priority_queue<Item> pq; // highest level first
  std::vector<uint8_t> queued(n_nodes_, 0);
  for (uint32_t v : *seeds)
    if (!queued[v]) {
      queued[v] = 1;
      pq.push({level_[v], v});
    }
  while (!pq.empty()) {
    uint32_t v = pq.top().second;
    pq.pop();
    queued[v] = 0;
    if (!relax(v))
      continue;
    for (uint32_t i = in_beg_[v]; i < in_beg_[v + 1]; i++) {
      uint32_t w = edges_[in_idx_[i]].from;
      if (!queued[w]) {
        queued[w] = 1;
        pq.push({level_[w], w});
      }
    }
  }
}

// ------------------------------------------------------------------ checks

void Sta::checks_and_summaries() {
  size_t K = K_;
  size_t nc = clocks_.size();
  sums_.assign(nc, ClockSummary{});
  for (size_t c = 0; c < nc; c++)
    sums_[c].clock = int(c);
  std::vector<int64_t> rels(K * K), relh(K * K);
  std::vector<int32_t> unc(K);
  for (size_t a = 0; a < nc; a++) {
    unc[a] = clocks_[a].pll ? ct_.unc_pll : ct_.unc_pin;
    for (size_t b = 0; b < nc; b++) {
      rels[a * K + b] = setup_rel(int(a), int(b));
      relh[a * K + b] = hold_rel(int(a), int(b));
    }
  }
  struct Cand {
    int64_t slack;
    uint32_t check;
    int launch;
  };
  std::vector<Cand> setup_c, hold_c;
  crit_ref_ = 1;
  for (uint32_t ci = 0; ci < checks_.size(); ci++) {
    const Check &c = checks_[ci];
    if (no_end_[c.node])
      continue;
    size_t cc = size_t(c.clock);
    int64_t ws = INT64_MAX, wh = INT64_MAX;
    int wl = -1, whl = -1;
    for (size_t k = 0; k < nc; k++) {
      if (cut_[k][cc])
        continue;
      int32_t a = arr_[size_t(c.node) * K + k];
      if (a == T_NONE)
        continue;
      int64_t req = rels[k * K + cc] + c.clk_arr_max - c.tsu - unc[cc] - c.ext;
      crit_ref_ = std::max<int64_t>(crit_ref_, rels[k * K + cc]);
      int64_t s = req - a;
      if (s < ws) {
        ws = s;
        wl = int(k);
      }
      int32_t m = amin_[size_t(c.node) * K + k];
      int64_t hreq = relh[k * K + cc] + c.clk_arr_min + c.th + unc[cc] - c.ext;
      int64_t h = int64_t(m) - hreq;
      if (h < wh) {
        wh = h;
        whl = int(k);
      }
    }
    if (wl < 0)
      continue;
    ClockSummary &S = sums_[cc];
    S.endpoints++;
    S.wns = std::min(S.wns, ws);
    if (ws < 0) {
      S.tns += ws;
      S.failing++;
    }
    S.whs = std::min(S.whs, wh);
    if (wh < 0) {
      S.ths += wh;
      S.hold_failing++;
    }
    setup_c.push_back({ws, ci, wl});
    hold_c.push_back({wh, ci, whl});
  }
  auto pick = [&](std::vector<Cand> &v, int n, bool hold, std::vector<Path> &out) {
    std::sort(v.begin(), v.end(), [](const Cand &a, const Cand &b) {
      return a.slack != b.slack ? a.slack < b.slack : a.check < b.check;
    });
    out.clear();
    std::vector<uint32_t> seen;
    for (const auto &c : v) {
      if (int(out.size()) >= n)
        break;
      uint32_t node = checks_[c.check].node;
      if (std::find(seen.begin(), seen.end(), node) != seen.end())
        continue;
      seen.push_back(node);
      Path p = trace(node, c.launch, hold, checks_[c.check]);
      p.slack = c.slack;
      out.push_back(std::move(p));
    }
  };
  pick(setup_c, opt_.npaths, false, paths_);
  pick(hold_c, opt_.nhold_paths, true, hold_paths_);
}

Path Sta::trace(uint32_t end, int k, bool hold, const Check &c) const {
  Path p;
  p.hold = hold;
  p.launch = k;
  p.capture = c.clock;
  size_t K = K_;
  const std::vector<int32_t> &A = hold ? amin_ : arr_;
  std::vector<PathPoint> rev;
  uint32_t v = end;
  EdgeKind via = EdgeKind::NET;
  for (int guard = 0; guard < 100000; guard++) {
    int32_t a = A[size_t(v) * K + size_t(k)];
    rev.push_back(PathPoint{v, a, 0, via, false});
    if (launch_clk_[v] == k && !no_start_[v] && (hold ? launch_tmin_[v] : launch_t_[v]) == a)
      break;
    bool found = false;
    for (uint32_t i = in_beg_[v]; i < in_beg_[v + 1]; i++) {
      const TEdge &e = edges_[in_idx_[i]];
      int32_t fa = A[size_t(e.from) * K + size_t(k)];
      if (fa == T_NONE)
        continue;
      if (fa + (hold ? e.dmin : e.dmax) == a) {
        v = e.from;
        via = e.kind;
        rev.back().via = e.kind;
        found = true;
        break;
      }
    }
    if (!found)
      break;
  }
  std::reverse(rev.begin(), rev.end());
  // The launch clock point (register clock pin) in front.
  uint32_t start = rev.front().node;
  if (start < nl_.pins.size()) {
    uint32_t cell = nl_.pins[start].cell;
    int32_t ca = hold ? ff_clk_min_[cell] : ff_clk_max_[cell];
    if (ca != T_NONE) {
      int32_t clkpin = -1;
      const Cell &cc = nl_.cells[cell];
      for (uint32_t q = cc.pin_begin; q < cc.pin_end; q++)
        if (nl_.pins[q].net >= NET_FIRST_REAL && net_clock_[size_t(nl_.pins[q].net)] >= 0 && nl_.pins[q].dir != PinDir::OUT)
          clkpin = int32_t(q);
      if (clkpin >= 0) {
        rev.insert(rev.begin(), PathPoint{uint32_t(clkpin), ca, ca, EdgeKind::NET, true});
        p.clk_launch = ca;
      }
    }
  }
  for (size_t i = 0; i < rev.size(); i++)
    rev[i].incr = i ? rev[i].arrival - rev[i - 1].arrival : rev[i].arrival;
  p.pts = std::move(rev);
  p.clk_capture = hold ? c.clk_arr_min : c.clk_arr_max;
  p.tsu = hold ? c.th : c.tsu;
  p.unc = clocks_[size_t(c.clock)].pll ? ct_.unc_pll : ct_.unc_pin;
  int64_t rel = hold ? hold_rel(k, c.clock) : setup_rel(k, c.clock);
  p.capture_edge = int32_t(rel);
  p.required = hold ? rel + c.clk_arr_min + c.th + p.unc - c.ext : rel + c.clk_arr_max - c.tsu - p.unc - c.ext;
  return p;
}

// Worst setup and hold slack per capture clock over paths that neither start
// nor end at a placeholder block: what the modelled logic alone gives.
void Sta::lab_only_summaries() {
  std::vector<int32_t> keep_a = arr_, keep_m = amin_;
  std::vector<uint8_t> keep_ns = no_start_;
  for (uint32_t p : placeholder_start_)
    no_start_[p] = 1;
  skip_placeholder_ = true;
  forward(nullptr);
  skip_placeholder_ = false;
  size_t K = K_;
  for (const Check &c : checks_) {
    if (c.placeholder || no_end_[c.node])
      continue;
    size_t cc = size_t(c.clock);
    int32_t unc = clocks_[cc].pll ? ct_.unc_pll : ct_.unc_pin;
    for (size_t k = 0; k < clocks_.size(); k++) {
      int32_t a = arr_[size_t(c.node) * K + k];
      if (cut_[k][cc] || a == T_NONE)
        continue;
      int64_t s = setup_rel(int(k), int(cc)) + c.clk_arr_max - c.tsu - unc - c.ext - a;
      int64_t h = int64_t(amin_[size_t(c.node) * K + k]) - (hold_rel(int(k), int(cc)) + c.clk_arr_min + c.th + unc - c.ext);
      sums_[cc].wns_lab = std::min(sums_[cc].wns_lab, s);
      sums_[cc].whs_lab = std::min(sums_[cc].whs_lab, h);
    }
  }
  arr_.swap(keep_a);
  amin_.swap(keep_m);
  no_start_.swap(keep_ns);
}

void Sta::analyse() {
  auto t0 = std::chrono::steady_clock::now();
  forward(nullptr);
  backward(nullptr);
  checks_and_summaries();
  lab_only_summaries();
  t_analyse += secs_since(t0);
}

int64_t Sta::node_slack(uint32_t v) const {
  int64_t s = INT64_MAX;
  for (size_t k = 0; k < K_; k++) {
    int32_t a = arr_[size_t(v) * K_ + k], r = req_[size_t(v) * K_ + k];
    if (a != T_NONE && r != T_INF)
      s = std::min<int64_t>(s, int64_t(r) - a);
  }
  return s;
}

int64_t Sta::worst_slack() const {
  int64_t w = INT64_MAX;
  for (const auto &s : sums_)
    if (s.endpoints)
      w = std::min(w, s.wns);
  return w;
}

int64_t Sta::net_slack(int32_t net) const {
  int64_t s = INT64_MAX;
  for (const auto &e : edges_)
    if (e.net == net)
      s = std::min(s, node_slack(e.to));
  return s;
}

int32_t Sta::clock_arrival(uint32_t cell) const { return ff_clk_max_[cell]; }

// ------------------------------------------------------------------ incremental

void Sta::update_nets(DelayModel &model, const RouteFile &route, const std::vector<int32_t> &nets) {
  auto t0 = std::chrono::steady_clock::now();
  // Rip up the old trees and set the new ones in the device's muxes. A mux
  // that changes its selection changes the load seen by its old and new
  // source nodes, so the nets owning those nodes need new delays too.
  CV &cv = dev_.cv();
  std::vector<uint8_t> want(nl_.nets.size(), 0);
  std::vector<int32_t> affected;
  auto touch = [&](int32_t n) {
    if (n >= 0 && !want[size_t(n)]) {
      want[size_t(n)] = 1;
      affected.push_back(n);
    }
  };
  auto owner = [&](rnode_t r) -> int32_t {
    auto it = node_owner_.find(r);
    return it == node_owner_.end() ? -1 : it->second;
  };
  std::vector<uint8_t> in_list(nl_.nets.size(), 0);
  for (int32_t n : nets)
    in_list[size_t(n)] = 1;
  for (int32_t n : nets) {
    touch(n);
    if (size_t(n) < net_nodes_.size())
      for (rnode_t r : net_nodes_[size_t(n)]) {
        touch(owner(DelayModel::mux_source(cv, r)));
        DelayModel::mux_reset(cv, r);
        touch(owner(DelayModel::mux_source(cv, r)));
        if (owner(r) == n)
          node_owner_.erase(r);
      }
  }
  for (const auto &rnet : route.nets) {
    int32_t n = nl_.find_net(rnet.name);
    if (n < 0 || !in_list[size_t(n)])
      continue;
    for (size_t i = 0; i < rnet.nodes.size(); i++) {
      if (rnet.parent[i] < 0)
        continue;
      rnode_t r = rnet.nodes[i].rnode();
      touch(owner(DelayModel::mux_source(cv, r)));
      try_link(cv, rnet.nodes[size_t(rnet.parent[i])].rnode(), r);
    }
  }
  for (int32_t n : nets) {
    net_pins_[size_t(n)].clear();
    net_routed_[size_t(n)] = 0;
  }
  route_delays(model, route, &affected);
  bool clock_changed = false;
  for (int32_t n : affected)
    if (net_clock_[size_t(n)] >= 0)
      clock_changed = true;
  if (clock_changed) {
    // Clock tree changes move every register's clock: redo the clock part
    // and everything downstream.
    clock_arrivals(model);
    apply_exceptions();
    analyse();
    return;
  }
  std::vector<uint32_t> fwd, bwd;
  for (auto &e : edges_) {
    if (e.net < 0 || !want[size_t(e.net)] || e.to >= nl_.pins.size())
      continue;
    int32_t dmax, dmin;
    int phys;
    sink_delay(model, e.net, e.to, dmax, dmin, phys);
    if (dmax != e.dmax || dmin != e.dmin) {
      e.dmax = dmax;
      e.dmin = dmin;
      fwd.push_back(e.to);
      bwd.push_back(e.from);
    }
    // A LUT input that moved to another physical input (or lost its route)
    // changes its cell arc.
    if (phys != pin_phys_[e.to]) {
      pin_phys_[e.to] = int8_t(phys);
      const Cell &c = nl_.cells[nl_.pins[e.to].cell];
      if (c.kind >= CellKind::ALUT2 && c.kind <= CellKind::ALUT6)
        for (uint32_t i = out_beg_[e.to]; i < out_beg_[e.to + 1]; i++) {
          TEdge &ce = edges_[out_idx_[i]];
          if (ce.kind != EdgeKind::CELL)
            continue;
          int dmax2, dmin2;
          lut_arc(e.to, dmax2, dmin2);
          ce.dmax = int32_t(dmax2 * ct_.cell_scale);
          ce.dmin = int32_t(dmin2 * ct_.cell_scale);
          fwd.push_back(ce.to);
          bwd.push_back(e.to);
        }
    }
  }
  forward(&fwd);
  backward(&bwd);
  checks_and_summaries();
  t_analyse += secs_since(t0);
}

// ------------------------------------------------------------------ names

std::string Sta::node_name(uint32_t v) const {
  if (v < nl_.pins.size()) {
    const Pin &p = nl_.pins[v];
    std::string s = nl_.cells[p.cell].name + "|" + nl_.port_names[p.port];
    if (p.bit || nl_.port_names[p.port] == "PLLCOUT")
      s += "[" + std::to_string(p.bit) + "]";
    return s;
  }
  for (size_t pi = 0; pi < nl_.ports.size(); pi++) {
    int32_t b = int32_t(v) - port_node_base_[pi];
    if (b >= 0 && b < int32_t(nl_.ports[pi].nets.size()))
      return nl_.ports[pi].nets.size() == 1 ? nl_.ports[pi].name : nl_.ports[pi].name + "[" + std::to_string(b) + "]";
  }
  return "?";
}

std::string Sta::node_location(uint32_t v) const {
  if (v < nl_.pins.size()) {
    int32_t s = cell_site_[nl_.pins[v].cell];
    return s >= 0 ? site_name(sites_[size_t(s)]) : "-";
  }
  return "port";
}

// ------------------------------------------------------------------ output

StaFile Sta::result(int npaths) const {
  StaFile f;
  f.header.kind = "sta";
  f.header.netlist = fmt_hex64(nl_.hash);
  f.header.device = dev_.model();
  for (const auto &c : clocks_)
    f.clocks.push_back(StaClock{c.name, c.period});
  for (const auto &s : sums_) {
    if (!s.endpoints)
      continue;
    f.summaries.push_back(StaSummary{clocks_[size_t(s.clock)].name, s.wns, s.tns, s.endpoints, s.failing});
    f.header.meta.push_back({"hold", clocks_[size_t(s.clock)].name + " " + std::to_string(s.whs) + " " +
                                         std::to_string(s.ths) + " " + std::to_string(s.endpoints) + " " +
                                         std::to_string(s.hold_failing)});
  }
  for (const auto &s : sums_)
    if (s.endpoints && s.wns_lab != INT64_MAX)
      f.header.meta.push_back({"modelled", clocks_[size_t(s.clock)].name + " " + std::to_string(s.wns_lab) + " " +
                                               std::to_string(s.whs_lab)});
  f.header.meta.push_back({"corner", "slow 1100mV 100C, speed grade from " + dev_.model()});
  // Per net: worst slack over its sinks.
  std::vector<int64_t> ns(nl_.nets.size(), INT64_MAX);
  std::vector<uint8_t> has(nl_.nets.size(), 0);
  for (const auto &e : edges_) {
    if (e.net < 0)
      continue;
    has[size_t(e.net)] = 1;
    ns[size_t(e.net)] = std::min(ns[size_t(e.net)], node_slack(e.to));
  }
  auto crit = [&](int64_t s) -> float {
    if (s == INT64_MAX)
      return 0;
    double c = 1.0 - double(s) / double(crit_ref_);
    return float(std::max(0.0, std::min(1.0, c)));
  };
  for (size_t n = NET_FIRST_REAL; n < nl_.nets.size(); n++) {
    if (!has[n])
      continue;
    int64_t s = ns[n];
    f.nets.push_back(StaNet{nl_.nets[n].name, s == INT64_MAX ? SLACK_INF : s, crit(s)});
  }
  if (opt_.conns)
    for (const auto &e : edges_) {
      if (e.net < 0 || e.to >= nl_.pins.size())
        continue;
      const Pin &p = nl_.pins[e.to];
      int64_t s = node_slack(e.to);
      f.conns.push_back(StaConn{nl_.nets[size_t(e.net)].name, nl_.cells[p.cell].name, nl_.port_names[p.port], p.bit,
                                s == INT64_MAX ? SLACK_INF : s, crit(s)});
    }
  int id = 0;
  for (const auto &p : paths_) {
    if (id >= npaths)
      break;
    StaPath sp;
    sp.id = ++id;
    sp.slack_ps = p.slack;
    sp.required_ps = p.required;
    sp.launch = clocks_[size_t(p.launch)].name;
    sp.capture = clocks_[size_t(p.capture)].name;
    for (size_t i = 0; i < p.pts.size(); i++) {
      const PathPoint &q = p.pts[i];
      StaPoint pt;
      if (q.node < nl_.pins.size()) {
        const Pin &pin = nl_.pins[q.node];
        pt.cell = nl_.cells[pin.cell].name;
        pt.port = nl_.port_names[pin.port];
        pt.bit = pin.bit;
      } else {
        pt.cell = "$port";
        pt.port = node_name(q.node);
      }
      pt.arrival_ps = q.arrival;
      pt.incr_ps = q.incr;
      // net leaving this point = net of the next point's in-edge
      if (i + 1 < p.pts.size() && q.node < nl_.pins.size() && nl_.pins[q.node].dir == PinDir::OUT)
        pt.net = nl_.nets[size_t(nl_.pins[q.node].net)].name;
      sp.points.push_back(pt);
    }
    f.paths.push_back(std::move(sp));
  }
  return f;
}

std::string Sta::estimate_check(DelayModel &model) const {
  double n = 0, sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0, sabs = 0;
  for (const auto &e : edges_) {
    if (e.kind != EdgeKind::NET || e.net < 0 || e.to >= nl_.pins.size() || !net_routed_[size_t(e.net)])
      continue;
    const Net &net = nl_.nets[size_t(e.net)];
    if (net.dkind != DriverKind::CELL || net_clock_[size_t(e.net)] >= 0)
      continue;
    int32_t a = cell_site_[nl_.pins[size_t(net.driver)].cell], b = cell_site_[nl_.pins[e.to].cell];
    if (a < 0 || b < 0)
      continue;
    const Site &sa = sites_[size_t(a)], &sb = sites_[size_t(b)];
    if (!is_alm_site(sa) || !is_alm_site(sb))
      continue;
    double x = model.estimate(sa.x, sa.y, sb.x, sb.y) * ct_.route_scale, y = e.dmax;
    n++;
    sx += x;
    sy += y;
    sxx += x * x;
    syy += y * y;
    sxy += x * y;
    sabs += std::abs(x - y);
  }
  if (n < 2)
    return "estimate check: no routed connections\n";
  double cov = sxy / n - sx / n * sy / n, vx = sxx / n - sx * sx / n / n, vy = syy / n - sy * sy / n / n;
  char b[256];
  snprintf(b, sizeof b,
           "estimate check: %.0f connections, mean routed %.0f ps, mean estimate %.0f ps, mean |err| %.0f ps, "
           "correlation %.3f, fit routed = %.0f + %.3f * estimate\n",
           n, sy / n, sx / n, sabs / n, cov / std::sqrt(vx * vy), sy / n - cov / vx * sx / n, cov / vx);
  return b;
}

std::string Sta::diag_dump(DelayModel &model) const {
  std::string o;
  char b[1024];
  std::vector<uint32_t> fanout(nl_.nets.size(), 0);
  for (const auto &e : edges_)
    if (e.kind == EdgeKind::NET && e.net >= 0)
      fanout[size_t(e.net)]++;
  for (const auto &e : edges_) {
    if (e.kind != EdgeKind::NET || e.net < 0 || e.to >= nl_.pins.size())
      continue;
    if (route_ && (size_t(e.net) >= net_routed_.size() || !net_routed_[size_t(e.net)]))
      continue;
    const Net &net = nl_.nets[size_t(e.net)];
    if (net.dkind != DriverKind::CELL || net_clock_[size_t(e.net)] >= 0)
      continue;
    int32_t a = cell_site_[nl_.pins[size_t(net.driver)].cell], c = cell_site_[nl_.pins[e.to].cell];
    if (a < 0 || c < 0)
      continue;
    const Site &sa = sites_[size_t(a)], &sb = sites_[size_t(c)];
    int64_t s = node_slack(e.to);
    int est = int(model.estimate(sa.x, sa.y, sb.x, sb.y) * ct_.route_scale);
    snprintf(b, sizeof b, "C %s %u %d %d %d %d %d %d %s %lld\n", net.name.c_str(), fanout[size_t(e.net)], sa.x, sa.y,
             sb.x, sb.y, e.dmax, est, (is_alm_site(sa) && is_alm_site(sb)) ? "aa" : "blk",
             (long long)(s == INT64_MAX ? 999999999 : s));
    o += b;
  }
  size_t K = K_, nc = clocks_.size();
  std::vector<int32_t> unc(K);
  for (size_t k = 0; k < nc; k++)
    unc[k] = clocks_[k].pll ? ct_.unc_pll : ct_.unc_pin;
  // Every failing endpoint, and at least the 2000 worst.
  struct E {
    int64_t s;
    uint32_t ci;
    int k;
  };
  std::vector<E> es;
  for (uint32_t ci = 0; ci < checks_.size(); ci++) {
    const Check &c = checks_[ci];
    if (no_end_[c.node] || c.hold_only)
      continue;
    size_t cc = size_t(c.clock);
    int64_t ws = INT64_MAX;
    int wl = -1;
    for (size_t k = 0; k < nc; k++) {
      if (cut_[k][cc])
        continue;
      int32_t a = arr_[size_t(c.node) * K + k];
      if (a == T_NONE)
        continue;
      int64_t s = setup_rel(int(k), int(cc)) + c.clk_arr_max - c.tsu - unc[cc] - c.ext - a;
      if (s < ws)
        ws = s, wl = int(k);
    }
    if (wl >= 0)
      es.push_back({ws, ci, wl});
  }
  std::sort(es.begin(), es.end(), [](const E &a, const E &b) { return a.s != b.s ? a.s < b.s : a.ci < b.ci; });
  for (size_t ei = 0; ei < es.size(); ei++) {
    if (ei >= 2000 && es[ei].s >= 0)
      break;
    const Check &c = checks_[es[ei].ci];
    int64_t ws = es[ei].s;
    int wl = es[ei].k;
    Path p = trace(c.node, wl, false, c);
    int64_t ic = 0, cell = 0, carry = 0, blk = 0, maxic = 0;
    int luts = 0, carries = 0;
    std::string maxnet = "-";
    uint32_t maxfo = 0;
    for (size_t i = 1; i < p.pts.size(); i++) {
      const PathPoint &q = p.pts[i];
      if (q.clock)
        continue;
      if (i == 1 && p.pts[0].clock)
        continue; // tCO, counted as cell below
      switch (q.via) {
      case EdgeKind::NET:
      case EdgeKind::INTERNAL:
        ic += q.incr;
        if (q.incr > maxic) {
          maxic = q.incr;
          if (q.node < nl_.pins.size() && nl_.pins[q.node].net >= NET_FIRST_REAL) {
            maxnet = nl_.nets[size_t(nl_.pins[q.node].net)].name;
            maxfo = fanout[size_t(nl_.pins[q.node].net)];
          }
        }
        break;
      case EdgeKind::CELL:
        cell += q.incr;
        luts++;
        break;
      case EdgeKind::CARRY:
        carry += q.incr;
        carries++;
        break;
      case EdgeKind::PLACEHOLDER:
        blk += q.incr;
        break;
      }
    }
    int64_t tco = p.pts.size() > 1 && p.pts[0].clock ? p.pts[1].incr : 0;
    std::string from = p.pts.empty() ? "?" : node_name(p.pts[p.pts[0].clock && p.pts.size() > 1 ? 1 : 0].node);
    snprintf(b, sizeof b, "P %lld %lld %lld %lld %lld %lld %lld %d %d %lld %u %d %s %s %s\n", (long long)ws,
             (long long)ic, (long long)cell, (long long)carry, (long long)blk, (long long)tco,
             (long long)(p.clk_capture - p.clk_launch), luts, carries, (long long)maxic, maxfo, c.placeholder ? 1 : 0,
             maxnet.c_str(), from.c_str(), node_name(c.node).c_str());
    o += b;
  }
  return o;
}

std::string Sta::summary_text() const {
  std::string o;
  char b[512];
  o += "clock                                    period    setup WNS    TNS     endpoints failing   hold WHS  failing  | modelled logic only: WNS      WHS\n";
  for (const auto &s : sums_) {
    const ClockDef &c = clocks_[size_t(s.clock)];
    if (!s.endpoints) {
      snprintf(b, sizeof b, "%-40s %8s    (no constrained endpoints)\n", c.name.c_str(), ns(c.period).c_str());
      o += b;
      continue;
    }
    snprintf(b, sizeof b, "%-40s %8s  %9s %9s  %9lld %7lld  %9s %7lld  |  %22s %8s\n", c.name.c_str(), ns(c.period).c_str(),
             ns(s.wns).c_str(), ns(s.tns).c_str(), (long long)s.endpoints, (long long)s.failing, ns(s.whs).c_str(),
             (long long)s.hold_failing, s.wns_lab == INT64_MAX ? "-" : ns(s.wns_lab).c_str(),
             s.whs_lab == INT64_MAX ? "-" : ns(s.whs_lab).c_str());
    o += b;
  }
  return o;
}

std::string Sta::report_text(int npaths) const {
  std::string o;
  char b[1024];
  o += "qcvfitter sta: slow 1100mV 100C model (Mistral routing delays; cell delays: docs/sta.md)\n\n";
  o += "Clocks\n";
  for (const auto &c : clocks_) {
    snprintf(b, sizeof b, "  %-44s period %8s  rise %7s  fall %7s  %s\n", c.name.c_str(), ns(c.period).c_str(),
             ns(c.rise).c_str(), ns(c.fall).c_str(), c.origin.c_str());
    o += b;
  }
  o += "\nSummary (ns)\n" + summary_text();
  if (!notes.empty()) {
    o += "\nNotes\n";
    for (const auto &n : notes)
      o += "  " + n + "\n";
  }
  auto dump = [&](const std::vector<Path> &ps, int n, const char *what) {
    int id = 0;
    for (const auto &p : ps) {
      if (id >= n)
        break;
      id++;
      int64_t arrival = p.pts.empty() ? 0 : p.pts.back().arrival;
      snprintf(b, sizeof b,
               "\n%s path %d: slack %s ns\n  from      %s\n  to        %s\n  launch    %s\n  capture   %s\n"
               "  arrival   %s   required %s   (edge relationship %s, capture clock %s, %s %s, uncertainty %s)\n",
               what, id, ns(p.slack).c_str(), p.pts.empty() ? "?" : node_name(p.pts.front().node).c_str(),
               p.pts.empty() ? "?" : node_name(p.pts.back().node).c_str(), clocks_[size_t(p.launch)].name.c_str(),
               clocks_[size_t(p.capture)].name.c_str(), ns(arrival).c_str(), ns(p.required).c_str(),
               ns(p.capture_edge).c_str(), ns(p.clk_capture).c_str(), p.hold ? "hold" : "setup", ns(p.tsu).c_str(),
               ns(p.unc).c_str());
      o += b;
      o += "      total     incr  type   location             element\n";
      for (size_t i = 0; i < p.pts.size(); i++) {
        const PathPoint &q = p.pts[i];
        const char *type = q.clock ? "clock" : i == 0 ? "start" : q.via == EdgeKind::CELL ? "CELL" : q.via == EdgeKind::CARRY ? "CARRY" : q.via == EdgeKind::PLACEHOLDER ? "BLOCK" : "IC";
        if (i == 1 && p.pts[0].clock)
          type = "tCO";
        snprintf(b, sizeof b, "  %9s %8s  %-5s  %-20s %s\n", ns(q.arrival).c_str(), ns(q.incr).c_str(), type,
                 node_location(q.node).c_str(), node_name(q.node).c_str());
        o += b;
      }
    }
  };
  dump(paths_, npaths, "Setup");
  dump(hold_paths_, opt_.nhold_paths, "Hold");
  return o;
}

} // namespace qcv::sta
