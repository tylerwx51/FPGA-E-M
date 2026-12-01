// qcvfitter sta <netlist.json> <in.pack> <in.place> [<in.route>] --sdc f -o <out.sta>
//   [--report f] [--paths N] [--conn] [--bits f] [--timing k=v,...] [--threads N]
//   [--delay-cache f | --no-delay-cache] [--check-incremental N]
// Static timing analysis (work package K5, docs/sta.md).
#include "cmd/commands.h"
#include "sta/sta.h"
#include "util/text.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <random>

namespace qcv {

static const char *k_usage =
    "qcvfitter sta <netlist.json> <in.pack> <in.place> [<in.route>] --sdc f -o <out.sta>\n"
    "      [--report f] [--paths N] [--conn] [--bits f] [--timing k=v,...] [--threads N]\n"
    "      [--delay-cache f | --no-delay-cache] [--check-incremental N] [--estimate-check] [--diag f] [--quiet]";

static double now_s() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

int cmd_sta(int argc, char **argv) {
  std::vector<std::string> pos;
  std::string sdc_path, out, report, cache;
  bool use_cache = true, quiet = false;
  int check_inc = 0;
  bool est_check = false;
  std::string diag;
  sta::StaOptions opt;
  for (int i = 0; i < argc; i++) {
    std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc)
        fail("sta: " + a + " needs a value\n" + k_usage);
      return argv[++i];
    };
    if (a == "--sdc")
      sdc_path = next();
    else if (a == "-o")
      out = next();
    else if (a == "--report")
      report = next();
    else if (a == "--paths")
      opt.npaths = atoi(next().c_str());
    else if (a == "--conn")
      opt.conns = true;
    else if (a == "--bits")
      opt.bits = next();
    else if (a == "--timing")
      opt.timing = next();
    else if (a == "--threads")
      opt.threads = atoi(next().c_str());
    else if (a == "--delay-cache")
      cache = next();
    else if (a == "--no-delay-cache")
      use_cache = false;
    else if (a == "--check-incremental")
      check_inc = atoi(next().c_str());
    else if (a == "--estimate-check")
      est_check = true;
    else if (a == "--diag")
      diag = next();
    else if (a == "--quiet")
      quiet = true;
    else if (!a.empty() && a[0] == '-')
      fail("sta: unknown option " + a + "\n" + k_usage);
    else
      pos.push_back(a);
  }
  if (pos.size() < 3 || pos.size() > 4 || out.empty())
    fail(std::string("usage: ") + k_usage);
  double t0 = now_s();
  Netlist nl = read_yosys_json(pos[0]);
  PackedNetlist pack = read_pack(pos[1]);
  PlaceFile place = read_place(pos[2]);
  RouteFile route;
  bool routed = pos.size() == 4;
  if (routed)
    route = read_route(pos[3]);
  for (const Header *h : {&pack.header, &place.header, routed ? &route.header : nullptr}) {
    if (!h)
      continue;
    std::string err = check_netlist_hash(*h, nl.hash);
    if (!err.empty())
      fail("sta: " + err);
  }
  Sdc sdc;
  if (!sdc_path.empty())
    sdc = read_sdc(sdc_path);
  if (opt.bits.empty())
    for (const auto &m : pack.header.meta)
      if (m.first == "bits") {
        std::string dir = pos[1].find('/') == std::string::npos ? "" : pos[1].substr(0, pos[1].rfind('/') + 1);
        opt.bits = m.second[0] == '/' ? m.second : dir + m.second;
      }
  double t_read = now_s() - t0;

  t0 = now_s();
  Device dev(pack.header.device.empty() ? DEFAULT_MODEL : pack.header.device);
  double t_dev = now_s() - t0;
  sta::DelayModel model(dev.cv());
  if (use_cache && cache.empty())
    cache = sta::DelayModel::default_cache_path(dev.model());
  size_t cached = use_cache && !cache.empty() ? model.load_cache(cache) : 0;

  sta::Sta sta(nl, pack, place, routed ? &route : nullptr, sdc, dev, opt);
  sta.build(model);
  sta.analyse();
  if (use_cache && !cache.empty() && model.stats.sims > 0)
    model.save_cache(cache);

  StaFile sf = sta.result(opt.npaths);
  write_file(out, write_sta(sf));
  if (!report.empty())
    write_file(report, sta.report_text(opt.npaths));

  if (!quiet) {
    printf("%s", sta.summary_text().c_str());
    const auto &c = sta.counts;
    printf("graph    %zu nodes, %zu edges, %zu checks; connections: %zu routed, %zu internal, %zu estimated\n", c.nodes,
           c.edges, c.checks, c.routed_conns, c.internal_conns, c.est_conns);
    printf("delays   %llu simulated, %llu memo hits, %zu from cache, %llu unmatched, %llu unsupported\n",
           (unsigned long long)model.stats.sims.load(), (unsigned long long)model.stats.hits.load(), cached,
           (unsigned long long)model.stats.unmatched.load(), (unsigned long long)model.stats.unsupported.load());
    for (const auto &n : sta.notes)
      printf("note     %s\n", n.c_str());
    printf("time     read %.2f s, device %.2f s, routing delays %.2f s, graph %.2f s, analysis %.2f s; peak %.0f MiB\n",
           t_read, t_dev, sta.t_route, sta.t_graph, sta.t_analyse, peak_rss_mib());
  }

  if (!diag.empty())
    write_file(diag, sta.diag_dump(model));
  if (est_check && routed)
    printf("%s", sta.estimate_check(model).c_str());
  if (check_inc > 0 && routed) {
    // Self-check of the incremental update: unroute N random nets (they
    // fall back to placement estimates), update incrementally, and compare
    // with a full analysis of the same modified routing.
    std::mt19937 rng(1);
    RouteFile mod = route;
    std::vector<int32_t> changed;
    for (int k = 0; k < check_inc && !mod.nets.empty(); k++) {
      size_t i = rng() % mod.nets.size();
      int32_t n = nl.find_net(mod.nets[i].name);
      if (n < 0)
        continue;
      changed.push_back(n);
      mod.nets[i].nodes.clear();
      mod.nets[i].parent.clear();
      mod.nets[i].pins.clear();
    }
    double t1 = now_s();
    sta.update_nets(model, mod, changed);
    double t_inc = now_s() - t1;
    sta::Sta full(nl, pack, place, &mod, sdc, dev, opt);
    full.build(model);
    full.analyse();
    bool same = true;
    for (size_t i = 0; i < sta.summaries().size() && i < full.summaries().size(); i++)
      if (sta.summaries()[i].wns != full.summaries()[i].wns || sta.summaries()[i].tns != full.summaries()[i].tns ||
          sta.summaries()[i].whs != full.summaries()[i].whs)
        same = false;
    size_t diff = 0;
    for (uint32_t v = 0; v < sta.n_nodes_; v++)
      if (sta.node_slack(v) != full.node_slack(v))
        diff++;
    printf("incremental: %zu nets unrouted, update %.3f s, %zu node slacks differ from a full analysis -> %s\n",
           changed.size(), t_inc, diff, same && diff == 0 ? "PASS" : "FAIL");
    if (!(same && diff == 0))
      return 1;
  }
  return 0;
}

} // namespace qcv
