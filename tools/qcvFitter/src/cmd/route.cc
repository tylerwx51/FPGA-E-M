// qcvfitter route -- work package K4: negotiated-congestion router.
//
//   qcvfitter route <netlist.json> <in.pack> <in.place> [--fixed in.route] [--sta f] -o <out.route> [options]
//   qcvfitter route --from-route <in.route> [--reroute] [--permute-alm] -o <out.route> [options]
//   qcvfitter route check <in.route> <out.route> [--permute-alm]
//   qcvfitter route endpoints <in.route> -o <out.route> [--lock-frac F] [--seed S] [--region x0 y0 x1 y1] [--keep-clocks]
//
// Options: --threads N  --max-iters N  --timing  --sta f  --lock-clocks  --check
//          --pres F --pres-mult F --hist F --astar F --margin N  --quiet
// See docs/router.md.
#include "cmd/commands.h"
#include "constraints/constraints.h"
#include "device/device.h"
#include "flow/route_timing.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "formats/route.h"
#include "netlist/netlist.h"
#include "route/check.h"
#include "route/frontend.h"
#include "route/graph.h"
#include "route/router.h"
#include "sta/route_delay.h"
#include "util/text.h"

#include <cstdio>
#include <array>
#include <cstring>
#include <map>
#include <random>
#include <thread>
#include <unordered_set>

namespace qcv {

namespace {

const char *kUsage =
    "usage: qcvfitter route <netlist.json> <in.pack> <in.place> [--fixed in.route] [--sta f] -o <out.route> [options]\n"
    "       qcvfitter route --from-route <in.route> [--reroute] [--permute-alm] -o <out.route> [options]\n"
    "       qcvfitter route check <in.route> <out.route> [--permute-alm]\n"
    "       qcvfitter route endpoints <in.route> -o <out.route> [--lock-frac F] [--seed S] [--region x0 y0 x1 y1] [--keep-clocks]\n"
    "options: --threads N --max-iters N --timing --sta f --lock-clocks --check --quiet --cong-out f\n"
    "         --sdc f (with --timing: criticalities from the timing analysis between iterations)\n"
    "         --crit-exp F --timing-every N --crit-reroute F --slack-reroute F --delay-norm F\n"
    "         --polish N --polish-crit F --polish-victim F --polish-pen F --polish-budget PS (with --timing: once legal, N rounds of rerouting critical\n"
    "           connections on free nodes by delay; build default 4)\n"
    "         --pres F --pres-mult F --hist F --astar F --margin N\n";

int usage() {
  fputs(kUsage, stderr);
  return 1;
}

void print_check(const route::CheckReport &c) {
  printf("%s\n", c.summary().c_str());
  for (const auto &e : c.errors)
    printf("  %s\n", e.c_str());
}

// route check <in> <out>
int cmd_check(int argc, char **argv) {
  std::vector<std::string> pos;
  route::CheckOptions co;
  for (int i = 0; i < argc; i++) {
    if (!strcmp(argv[i], "--permute-alm"))
      co.permute_alm = true;
    else if (argv[i][0] != '-')
      pos.push_back(argv[i]);
    else
      return usage();
  }
  if (pos.size() != 2)
    return usage();
  Timer t;
  RouteFile in = read_route(pos[0]), out = read_route(pos[1]);
  Device dev;
  auto rep = route::check_route(dev.cv(), in, out, co);
  print_check(rep);
  printf("check time %.2f s\n", t.secs());
  return rep.ok ? 0 : 1;
}

// route endpoints <in> -o <out>: test inputs from a full routing (e.g.
// rbf2route of a Quartus bitstream). Each net keeps its root nodes and pins;
// leaves that are not behind one of its pins become `bpin ... out` lines. --lock-frac
// keeps a random fraction of the nets whole and locked. --region keeps the
// nets whose every node lies in the rectangle as routable nets confined to
// region "R" and locks all others.
int cmd_endpoints(int argc, char **argv) {
  std::string in, out;
  double lock_frac = 0;
  unsigned seed = 1;
  bool region = false, keep_clocks = false;
  Rect rect{0, 0, 0, 0};
  for (int i = 0; i < argc; i++) {
    std::string a = argv[i];
    if (a == "-o" && i + 1 < argc)
      out = argv[++i];
    else if (a == "--lock-frac" && i + 1 < argc)
      lock_frac = atof(argv[++i]);
    else if (a == "--keep-clocks")
      keep_clocks = true;
    else if (a == "--seed" && i + 1 < argc)
      seed = unsigned(atoi(argv[++i]));
    else if (a == "--region" && i + 4 < argc) {
      region = true;
      rect.x0 = atoi(argv[++i]);
      rect.y0 = atoi(argv[++i]);
      rect.x1 = atoi(argv[++i]);
      rect.y1 = atoi(argv[++i]);
    } else if (a[0] != '-' && in.empty())
      in = a;
    else
      return usage();
  }
  if (in.empty() || out.empty())
    return usage();
  RouteFile r = read_route(in);
  Device dev;
  RouteFile o;
  o.header = r.header;
  o.header.meta.push_back({"reference_nodes", std::to_string(r.node_count())});
  o.constraints = r.constraints;
  if (region) {
    Region &g = o.constraints.add_region("R");
    g.rects.push_back(rect);
  }
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> U(0, 1);
  size_t nlock = 0, nfree = 0, nb = 0;
  for (const RoutedNet &n : r.nets) {
    bool lock = n.locked;
    if (region) {
      bool inside = !n.nodes.empty();
      for (const Node &x : n.nodes)
        inside &= rect.contains(x.x, x.y);
      lock |= !inside;
    } else if (lock_frac > 0)
      lock |= U(rng) < lock_frac;
    if (lock) {
      RoutedNet c = n;
      c.locked = true;
      o.nets.push_back(std::move(c));
      nlock++;
      continue;
    }
    bool clock = false;
    for (const Node &x : n.nodes)
      clock |= route::is_clock_type(x.type);
    if (clock && keep_clocks) {
      o.nets.push_back(n); // whole tree, unlocked: --lock-clocks locks it, --reroute discards it
      nfree++;
      continue;
    }
    RoutedNet c;
    c.name = n.name;
    c.region = region ? "R" : n.region;
    std::vector<bool> has_child(n.nodes.size(), false);
    for (size_t k = 0; k < n.nodes.size(); k++)
      if (n.parent[k] >= 0)
        has_child[size_t(n.parent[k])] = true;
    for (size_t k = 0; k < n.nodes.size(); k++)
      if (n.parent[k] < 0)
        c.add(n.nodes[k], -1);
    c.pins = n.pins;
    std::unordered_set<rnode_t> pin_nodes;
    for (const PortNode &p : n.pins)
      pin_nodes.insert(dev.cv().pnode_to_rnode(p.pnode()));
    for (size_t k = 0; k < n.nodes.size(); k++)
      if (!has_child[k] && n.parent[k] >= 0 && !pin_nodes.count(n.nodes[k].rnode())) {
        o.constraints.bpins.push_back({n.name, n.nodes[k], true, false});
        nb++;
      }
    o.nets.push_back(std::move(c));
    nfree++;
  }
  write_file(out, write_route(o));
  printf("%zu nets to route, %zu locked, %zu node sinks as bpin out\n", nfree, nlock, nb);
  return 0;
}

} // namespace

int cmd_route(int argc, char **argv) {
  if (argc >= 1 && !strcmp(argv[0], "check"))
    return cmd_check(argc - 1, argv + 1);
  if (argc >= 1 && !strcmp(argv[0], "endpoints"))
    return cmd_endpoints(argc - 1, argv + 1);

  std::vector<std::string> pos;
  std::string from_route, out, sta, fixed, cong_out, sdc_path;
  flow::RouteTimingOptions rto;
  route::Options ro;
  route::FrontOptions fo;
  bool check = false;
  ro.threads = int(std::min(16u, std::max(1u, std::thread::hardware_concurrency())));
  for (int i = 0; i < argc; i++) {
    std::string a = argv[i];
    auto val = [&]() -> const char * {
      if (i + 1 >= argc)
        throw Error("route: " + a + " needs a value");
      return argv[++i];
    };
    if (a == "-o")
      out = val();
    else if (a == "--from-route")
      from_route = val();
    else if (a == "--fixed")
      fixed = val();
    else if (a == "--cong-out")
      cong_out = val();
    else if (a == "--sta")
      sta = val();
    else if (a == "--sdc")
      sdc_path = val();
    else if (a == "--timing-full-every")
      rto.full_every = atoi(val());
    else if (a == "--crit-exp")
      rto.crit_exp = float(atof(val()));
    else if (a == "--timing-every")
      ro.timing_every = atoi(val());
    else if (a == "--timing-dense")
      ro.timing_dense = atoi(val());
    else if (a == "--crit-abs")
      rto.crit_abs = true;
    else if (a == "--force-tail")
      ro.force_tail = true;
    else if (a == "--pres-crit")
      ro.pres_crit = float(atof(val()));
    else if (a == "--pres-crit-cap")
      ro.pres_crit_cap0 = float(atof(val()));
    else if (a == "--pres-crit-growth")
      ro.pres_crit_growth = float(atof(val()));
    else if (a == "--hot-crit")
      ro.hot_crit = float(atof(val()));
    else if (a == "--hot-frac")
      ro.hot_frac = float(atof(val()));
    else if (a == "--hot-stall")
      ro.hot_stall = float(atof(val()));
    else if (a == "--timing-until")
      ro.timing_until = atoi(val());
    else if (a == "--crit-reroute")
      ro.crit_reroute = float(atof(val()));
    else if (a == "--slack-reroute")
      ro.slack_reroute = float(atof(val()));
    else if (a == "--delay-norm")
      ro.delay_norm = 1.f / float(atof(val()));
    else if (a == "--crit-max")
      ro.crit_max = float(atof(val()));
    else if (a == "--crit-max-tail")
      ro.crit_max_tail = float(atof(val()));
    else if (a == "--polish")
      ro.polish_rounds = atoi(val());
    else if (a == "--polish-crit")
      ro.polish_crit = float(atof(val()));
    else if (a == "--polish-victim")
      ro.polish_victim = float(atof(val()));
    else if (a == "--polish-pen")
      ro.polish_pen = float(atof(val()));
    else if (a == "--polish-budget")
      ro.polish_budget = float(atof(val()));
    else if (a == "--reroute")
      fo.reroute = true;
    else if (a == "--permute-alm")
      fo.permute_alm = true;
    else if (a == "--lock-clocks")
      fo.lock_clocks = true;
    else if (a == "--timing")
      ro.timing = true;
    else if (a == "--check")
      check = true;
    else if (a == "--quiet")
      ro.verbose = false;
    else if (a == "--threads")
      ro.threads = atoi(val());
    else if (a == "--max-iters")
      ro.max_iters = atoi(val());
    else if (a == "--pres")
      ro.pres_fac0 = float(atof(val()));
    else if (a == "--pres-mult")
      ro.pres_mult = float(atof(val()));
    else if (a == "--hist")
      ro.hist_fac = float(atof(val()));
    else if (a == "--astar")
      ro.astar_fac = float(atof(val()));
    else if (a == "--pres-max")
      ro.pres_max = float(atof(val()));
    else if (a == "--hot")
      ro.hot_radius = atoi(val());
    else if (a == "--hot-after")
      ro.hot_after = atoi(val());
    else if (a == "--margin-max")
      ro.bb_margin_max = atoi(val());
    else if (a == "--margin")
      ro.bb_margin = atoi(val());
    else if (a[0] != '-')
      pos.push_back(a);
    else
      return usage();
  }
  if (out.empty() || (from_route.empty() && pos.size() != 3) || (!from_route.empty() && !pos.empty()))
    return usage();
  Timer total;
  if (!sta.empty())
    fo.crit = route::read_sta_crit(sta);

  Device dev;
  route::Mapping map;
  route::Problem prob;
  RouteFile in;
  Netlist nl;
  PackedNetlist pk;
  PlaceFile pl;
  if (!from_route.empty()) {
    in = read_route(from_route);
    prob = route::from_route_file(dev.cv(), in, fo, map);
  } else {
    nl = read_yosys_json(pos[0]);
    pk = read_pack(pos[1]);
    pl = read_place(pos[2]);
    std::string e = check_netlist_hash(pk.header, nl.hash);
    if (e.empty())
      e = check_netlist_hash(pl.header, nl.hash);
    if (!e.empty())
      throw Error("route: " + e);
    RouteFile fx;
    if (!fixed.empty())
      fx = read_route(fixed);
    prob = route::from_netlist(dev, nl, pk, pl, fixed.empty() ? nullptr : &fx, fo, map, in);
  }
  for (const auto &w : map.warnings)
    fprintf(stderr, "route: warning: %s\n", w.c_str());
  if (ro.verbose)
    printf("route: input %zu nets, %zu clock nets (%zu locked by --lock-clocks), %zu node sinks, %zu permutable sinks\n",
           prob.nets.size(), map.clock_nets, map.clock_locked, map.node_sinks, map.permutable_sinks);

  route::Context ctx(dev.cv(), dev.model(), ro.threads, ro.verbose);
  // Timing-driven with the timing analysis in the loop (netlist mode with --sdc).
  Sdc sdc;
  std::unique_ptr<flow::StaRouteHook> hook;
  if (ro.timing) {
    ctx.enable_timing(std::make_unique<sta::TypeTableDelay>(sta::CellTiming().route_scale), dev.model(), ro.threads);
    if (!sdc_path.empty()) {
      if (!from_route.empty())
        throw Error("route: --sdc needs the netlist front end");
      sdc = read_sdc(sdc_path);
      rto.threads = ro.threads;
      rto.verbose = ro.verbose;
      hook = std::make_unique<flow::StaRouteHook>(dev, nl, pk, pl, sdc, in, prob, map, rto);
      ro.hook = hook.get();
    }
  }
  route::Result res = route::route(ctx, prob, ro);
  if (hook)
    printf("route: timing analysis in the loop: %d calls, %.2f s; last WNS %.3f ns, %lld failing endpoints\n",
           hook->calls, hook->secs_total, double(hook->wns) / 1000, (long long)hook->failing);
  RouteFile rf = route::to_route_file(dev.cv(), in, prob, map, res);
  write_file(out, write_route(rf));
  printf("route: %s after %zu iterations, %zu connections, %zu routing nodes used, %zu overused; route %.2f s, total "
         "%.2f s, peak %.0f MiB\n",
         res.ok ? "converged" : "FAILED", res.iters.size(), res.connections, res.nodes_used, res.overused, res.secs,
         total.secs(), peak_rss_mib());
  for (const auto &kv : in.header.meta)
    if (kv.first == "reference_nodes" && res.ok) {
      double ref = atof(kv.second.c_str());
      printf("route: %zu routing nodes against %.0f in the reference routing (%+.2f%%)\n", res.nodes_used, ref,
             100.0 * (double(res.nodes_used) - ref) / ref);
    }
  for (const auto &p : res.problems)
    printf("  %s\n", p.c_str());
  if (!cong_out.empty()) {
    // Congestion map for the placer's --cong input (docs/m1.md): one 'node'
    // line per node overused in any iteration, value = history + final
    // overuse; per tile, '#' summary lines split LAB input wires (TD) from
    // the rest.
    std::map<std::pair<int, int>, std::array<double, 4>> tiles; // over TD, over other, hist TD, hist other
    std::string t = std::string("# qcvfitter route congestion map: ") + (res.ok ? "converged" : "FAILED") + " after " +
                    std::to_string(res.iters.size()) + " iterations, " + std::to_string(res.overused) +
                    " overused nodes\n# node NAME VALUE (history + final overuse)\n";
    for (const auto &c : res.cong) {
      char b[96];
      snprintf(b, sizeof b, "node %s %.3g\n", rnode_name(c.node).c_str(), double(c.hist + c.over));
      t += b;
      bool td = CV::rn2t(c.node) == CV::TD;
      auto &a = tiles[{int(CV::rn2x(c.node)), int(CV::rn2y(c.node))}];
      a[td ? 0 : 1] += c.over;
      a[td ? 2 : 3] += c.hist;
    }
    t += "# tile X Y over_td over_other hist_td hist_other\n";
    for (const auto &kv : tiles) {
      char b[128];
      snprintf(b, sizeof b, "# tile %d %d %.0f %.0f %.3g %.3g\n", kv.first.first, kv.first.second, kv.second[0],
               kv.second[1], kv.second[2], kv.second[3]);
      t += b;
    }
    write_file(cong_out, t);
  }
  int rc = res.ok ? 0 : 1;
  if (check) {
    Timer tc;
    route::CheckOptions co;
    co.permute_alm = fo.permute_alm || from_route.empty(); // netlist mode: pins of an ALM may be exchanged (flow/physmap.h)
    // Locked-by-flag clock nets count as locked in the reference.
    RouteFile ref = in;
    for (size_t i = 0; i < ref.nets.size() && i < prob.nets.size(); i++)
      ref.nets[i].locked = prob.nets[i].locked;
    auto rep = route::check_route(dev.cv(), ref, read_route(out), co);
    print_check(rep);
    printf("check time %.2f s\n", tc.secs());
    if (!rep.ok)
      rc = 1;
  }
  return rc;
}

} // namespace qcv
