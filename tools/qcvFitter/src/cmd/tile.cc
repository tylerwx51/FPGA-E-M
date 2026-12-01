// qcvfitter tile -- design D (docs/tiles.md):
//
//   tile floorplan <netlist.json> -o <f.floorplan> [--svg f.svg] [--fill F] [--only M] [--max-tiles N]
//                  [--min-instances N] [--module-local on|off] [--qsf f]
//   tile fit <netlist.json> --floorplan f --class K -o <dir> [--key K] [--seed N] [--threads N]
//            [--lab-inputs N] [--max-iters N] [--period ps] [--budget F] [--module-local on|off]
//   tile compare <dec.json> <dec.pack> <dec.place> <dec.route> --a x0,y0,x1,y1 --b x0,y0,x1,y1
//   tile check <x0> <y0> <x1> <y1> <dx> <dy> [--timing]     the G2 region check of one box and shift
//
// `fit` is what `build --tiles` runs per class in a subprocess; `compare`
// decodes two stamped instances out of a bitstream's unfit files and shows
// that their logic and routing are the same up to translation.
#include "cmd/commands.h"

#include "alm/alm.h"
#include "constraints/constraints.h"
#include "netlist/netlist.h"
#include "prepack/modpack.h"
#include "route/router.h"
#include "tile/flow.h"
#include "tile/floorplan.h"
#include "tile/region_check.h"
#include "tile/tile.h"
#include "util/text.h"

#include <algorithm>
#include <cstring>
#include <map>
#include <set>
#include <unordered_map>

namespace qcv {

namespace {

const char *kUsage =
    "usage: qcvfitter tile floorplan <netlist.json> -o <f.floorplan> [--svg f.svg] [--fill F] [--only M] [--max-tiles N]\n"
    "                                [--min-instances N] [--min-rows N] [--lab-inputs N]\n"
    "                                [--module-local on|off] [--qsf f]\n"
    "       qcvfitter tile fit <netlist.json> --floorplan f --class K -o <dir> [--key K] [--seed N] [--threads N]\n"
    "                          [--lab-inputs N] [--max-iters N] [--period ps] [--budget F] [--module-local on|off]\n"
    "       qcvfitter tile compare <dec.json> <dec.pack> <dec.place> <dec.route> --a x0,y0,x1,y1 --b x0,y0,x1,y1\n"
    "                              [--tile <tile cache entry>]   (routing: the tile's own nodes, decoded at A and B)\n"
    "       qcvfitter tile check <x0> <y0> <x1> <y1> <dx> <dy> [--timing]\n"
    "       qcvfitter tile route <netlist.json> <build prefix> [--threads N]   (build --tiles' routing step)\n";

Rect parse_rect(const std::string &s) {
  auto v = split(s, ',');
  if (v.size() != 4)
    throw Error("rectangle x0,y0,x1,y1 expected: " + s);
  return Rect{std::stoi(std::string(v[0])), std::stoi(std::string(v[1])), std::stoi(std::string(v[2])),
              std::stoi(std::string(v[3]))};
}

int cmd_floorplan(int argc, char **argv) {
  std::string json, out, svg, qsfp;
  tile::FloorOptions fo;
  bool module_local = true;
  for (int i = 0; i < argc; i++) {
    std::string a = argv[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= argc)
        throw Error("tile floorplan: " + a + " needs a value");
      return argv[++i];
    };
    if (a == "-o")
      out = val();
    else if (a == "--svg")
      svg = val();
    else if (a == "--fill")
      fo.fill = std::stod(val());
    else if (a == "--only")
      fo.only.push_back(val());
    else if (a == "--max-tiles")
      fo.max_tiles = std::stoi(val());
    else if (a == "--min-instances")
      fo.min_instances = std::stoi(val());
    else if (a == "--min-rows")
      fo.min_rows = std::stoi(val());
    else if (a == "--lab-inputs")
      alm::set_default_ext_inputs(std::stoi(val()));
    else if (a == "--module-local")
      module_local = val() == "on";
    else if (a == "--qsf")
      qsfp = val();
    else if (a[0] != '-' && json.empty())
      json = a;
    else {
      fputs(kUsage, stderr);
      return 1;
    }
  }
  if (json.empty() || out.empty()) {
    fputs(kUsage, stderr);
    return 1;
  }
  Timer t;
  alm::set_local_drives_only(true); // build's LAB rules, so the module sizes are build's
  Netlist nl = read_yosys_json(json);
  Qsf qsf;
  if (!qsfp.empty())
    qsf = read_qsf(qsfp);
  tile::DesignPack dp = tile::pack_design(nl, qsfp.empty() ? nullptr : &qsf, true, module_local);
  Device dev;
  tile::RegionCheck rc(dev.cv());
  std::vector<std::pair<int32_t, const PackedNetlist *>> mp;
  for (auto &m : dp.modules)
    mp.push_back({m.first, &m.second});
  tile::Floorplan fp = tile::make_floorplan(dev, rc, nl, mp, fo);
  write_file(out, tile::write_floorplan(fp));
  if (!svg.empty())
    write_file(svg, tile::floorplan_svg(dev, fp));
  printf("%s", fp.text().c_str());
  printf("floorplan %.2f s (region check index %.2f s), total %.2f s, peak %.0f MiB\n", fp.secs, rc.build_secs, t.secs(),
         peak_rss_mib());
  return 0;
}

int cmd_fit(int argc, char **argv) {
  std::string json, fpf, out, key = "-";
  int cls = -1;
  tile::TileFitOptions o;
  bool module_local = true;
  for (int i = 0; i < argc; i++) {
    std::string a = argv[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= argc)
        throw Error("tile fit: " + a + " needs a value");
      return argv[++i];
    };
    if (a == "-o")
      out = val();
    else if (a == "--floorplan")
      fpf = val();
    else if (a == "--class")
      cls = std::stoi(val());
    else if (a == "--key")
      key = val();
    else if (a == "--seed")
      o.seed = std::stoi(val());
    else if (a == "--threads")
      o.threads = std::stoi(val());
    else if (a == "--lab-inputs")
      o.lab_inputs = std::stoi(val());
    else if (a == "--max-iters")
      o.max_iters = std::stoi(val());
    else if (a == "--period")
      o.period_ps = std::stod(val());
    else if (a == "--budget")
      o.budget = std::stod(val());
    else if (a == "--module-local")
      module_local = val() == "on";
    else if (a[0] != '-' && json.empty())
      json = a;
    else {
      fputs(kUsage, stderr);
      return 1;
    }
  }
  if (json.empty() || fpf.empty() || out.empty() || cls < 0) {
    fputs(kUsage, stderr);
    return 1;
  }
  Timer t;
  Netlist nl = read_yosys_json(json);
  tile::Floorplan fp = tile::read_floorplan(fpf);
  tile::bind_floorplan(fp, nl);
  if (cls >= int(fp.classes.size()))
    throw Error("tile fit: no class " + std::to_string(cls));
  const tile::FpClass &c = fp.classes[size_t(cls)];
  const tile::FpModule &M = fp.modules[size_t(c.module)];
  int32_t mi = nl.find_module(M.need.name);
  if (mi < 0 || nl.modules[size_t(mi)].hash != M.need.hash)
    throw Error("tile fit: module " + M.need.name + " is not in the netlist with the floorplan's hash");
  const Netlist &def = *nl.modules[size_t(mi)].def;
  PrepackOptions po;
  po.local = module_local;
  PrepackStats st;
  if (o.lab_inputs <= 0)
    o.lab_inputs = 36; // build's default
  alm::set_default_ext_inputs(o.lab_inputs);
  alm::set_local_drives_only(true);
  PackedNetlist mp = prepack(def, po, st);
  mp.header.netlist = fmt_hex64(def.hash);
  std::vector<int> dys;
  for (int m : c.members)
    dys.push_back(fp.insts[size_t(m)].dy);
  std::vector<Rect> others;
  for (const tile::FpInst &fi : fp.insts)
    if (fi.cls >= 0)
      others.push_back(fi.rect);
  Device dev;
  route::Context ctx(dev.cv(), dev.model(), o.threads, false);
  printf("tile fit: class %d of %s: %zu ALMs in x %d..%d, y %d..%d (%zu members), read %.2f s\n", cls,
         M.need.name.c_str(), mp.alms.size(), c.rep.x0, c.rep.x1, c.rep.y0, c.rep.y1, c.members.size(), t.secs());
  fflush(stdout);
  tile::TileResult r = tile::fit_tile(dev, ctx, def, mp, c.rep, dys, others, o);
  r.module = M.need.name;
  r.key = key;
  r.cls = cls;
  tile::write_tile(out, r);
  for (const auto &kv : r.info)
    printf("  %s %s\n", kv.first.c_str(), kv.second.c_str());
  printf("tile fit: %s, %.2f s, peak %.0f MiB\n", r.ok ? "OK" : ("FAILED: " + r.error).c_str(), t.secs(),
         peak_rss_mib());
  return r.ok ? 0 : 2;
}

// Same up to translation: routing nodes owned in A (with their parent edges
// and pins) against B, and the decoded logic of every object placed in A.
int cmd_compare(int argc, char **argv) {
  std::vector<std::string> pos;
  Rect A{0, 0, 0, 0}, B{0, 0, 0, 0};
  bool ha = false, hb = false;
  std::string tile_dir;
  for (int i = 0; i < argc; i++) {
    std::string a = argv[i];
    if (a == "--tile" && i + 1 < argc)
      tile_dir = argv[++i];
    else if (a == "--a" && i + 1 < argc) {
      A = parse_rect(argv[++i]);
      ha = true;
    } else if (a == "--b" && i + 1 < argc) {
      B = parse_rect(argv[++i]);
      hb = true;
    } else
      pos.push_back(a);
  }
  if (pos.size() != 4 || !ha || !hb || A.x1 - A.x0 != B.x1 - B.x0 || A.y1 - A.y0 != B.y1 - B.y0) {
    fputs(kUsage, stderr);
    return 1;
  }
  int dx = B.x0 - A.x0, dy = B.y0 - A.y0;
  Netlist nl = read_yosys_json(pos[0]);
  PackedNetlist pk = read_pack(pos[1]);
  PlaceFile pl = read_place(pos[2]);
  RouteFile rt = read_route(pos[3]);
  // Routing: (node, parent) for nodes owned in the box, translated to A's frame.
  // Only nets with a pin in the box (wires of other nets may pass through
  // free nodes of a tile), and no clock-network nodes (the global clock
  // routing is the glue's, docs/tiles.md 4).
  auto edges = [&](const Rect &R, int ox, int oy) {
    std::set<std::string> s;
    for (const RoutedNet &n : rt.nets) {
      bool mine = false;
      for (const PortNode &p : n.pins)
        mine |= R.contains(p.x, p.y);
      if (!mine)
        continue;
      for (size_t k = 0; k < n.nodes.size(); k++) {
        const Node &x = n.nodes[k];
        if (!R.contains(x.x, x.y) || route::is_clock_type(x.type))
          continue;
        Node a = x;
        a.x -= ox;
        a.y -= oy;
        std::string e = node_name(a) + " <- ";
        if (n.parent[k] >= 0 && R.contains(n.nodes[size_t(n.parent[k])].x, n.nodes[size_t(n.parent[k])].y)) {
          Node p = n.nodes[size_t(n.parent[k])];
          p.x -= ox;
          p.y -= oy;
          e += node_name(p);
        } else
          e += n.parent[k] >= 0 ? "outside" : "root"; // the glue's side of a boundary pin
        s.insert(e);
      }
      for (const PortNode &p : n.pins)
        if (R.contains(p.x, p.y)) {
          PortNode q = p;
          q.x -= ox;
          q.y -= oy;
          s.insert("pin " + portnode_name(q));
        }
    }
    return s;
  };
  std::set<std::string> ea, eb;
  if (!tile_dir.empty()) {
    // The stamped routing, known from the tile itself: for each node of the
    // tile's nets (clock nets are the glue's), the parent the bitstream
    // selects, decoded, at A and at B; and each tile pin's presence.
    tile::TileResult tr = tile::read_tile(tile_dir);
    std::unordered_map<rnode_t, rnode_t> par;
    std::set<pnode_t> pins;
    for (const RoutedNet &n : rt.nets) {
      for (size_t k = 0; k < n.nodes.size(); k++)
        par[n.nodes[k].rnode()] = n.parent[k] >= 0 ? n.nodes[size_t(n.parent[k])].rnode() : 0;
      for (const PortNode &p : n.pins)
        pins.insert(p.pnode());
    }
    std::set<std::string> bp;
    for (const BoundaryPin &b : tr.route.constraints.bpins)
      bp.insert(node_name(b.node));
    auto side = [&](const Rect &R, std::set<std::string> &out) {
      for (const RoutedNet &n : tr.route.nets) {
        for (size_t k = 0; k < n.nodes.size(); k++) {
          Node x = n.nodes[k];
          std::string rel = node_name(x);
          x.x += R.x0;
          x.y += R.y0;
          auto it = par.find(x.rnode());
          std::string e = n.name + " " + rel + " <- ";
          if (it == par.end())
            e += "(not used)";
          else if (bp.count(rel) && (n.parent[k] < 0))
            e += "boundary"; // an input pin: its parent is the glue's
          else if (!it->second)
            e += "root";
          else {
            Node p = Node::from(it->second, R.x0, R.y0);
            e += node_name(p);
          }
          out.insert(e);
        }
        for (const PortNode &p : n.pins) {
          PortNode q = p;
          q.x += R.x0;
          q.y += R.y0;
          out.insert(n.name + " pin " + portnode_name(p) + (pins.count(q.pnode()) ? "" : " (missing)"));
        }
      }
    };
    side(A, ea);
    side(B, eb);
  } else {
    ea = edges(A, 0, 0);
    eb = edges(B, dx, dy);
  }
  std::vector<std::string> only_a, only_b;
  std::set_difference(ea.begin(), ea.end(), eb.begin(), eb.end(), std::back_inserter(only_a));
  std::set_difference(eb.begin(), eb.end(), ea.begin(), ea.end(), std::back_inserter(only_b));
  printf("routing: %zu node/edge/pin entries in A, %zu in B; only in A %zu, only in B %zu\n", ea.size(), eb.size(),
         only_a.size(), only_b.size());
  for (size_t i = 0; i < only_a.size() && i < 10; i++)
    printf("  only in A: %s\n", only_a[i].c_str());
  for (size_t i = 0; i < only_b.size() && i < 10; i++)
    printf("  only in B: %s\n", only_b[i].c_str());
  // Logic: the decoded contents of each placed object, by site.
  std::map<std::string, const PackedAlm *> alm;
  std::map<std::string, const PackedBlock *> blk;
  for (const PackedAlm &a : pk.alms)
    alm[a.name] = &a;
  for (const PackedBlock &b : pk.blocks)
    blk[b.name] = &b;
  auto cell_sig = [&](const std::string &cn) {
    int32_t c = nl.find_cell(cn);
    if (c < 0)
      return std::string("?");
    const Cell &C = nl.cells[size_t(c)];
    std::string s = nl.type_name(C);
    for (uint32_t k = C.param_begin; k < C.param_end; k++)
      s += " " + nl.param_names[nl.params[k].key] + "=" + nl.params[k].value;
    return s;
  };
  auto logic = [&](const Rect &R, int ox, int oy) {
    std::map<std::string, std::string> m;
    for (const Placement &p : pl.objs) {
      if (!p.placed || !R.contains(p.site.x, p.site.y))
        continue;
      Site s = p.site;
      s.x -= ox;
      s.y -= oy;
      std::string d;
      if (auto it = alm.find(p.obj); it != alm.end()) {
        const PackedAlm &a = *it->second;
        for (int k = 0; k < SLOT_COUNT; k++)
          d += a.cell[size_t(k)].empty() ? "-" : ("[" + cell_sig(a.cell[size_t(k)]) + "]");
        d += " m=" + a.mask[0] + "," + a.mask[1];
        for (const auto &kv : a.ext)
          if (kv.first.rfind("x.h.", 0) != 0) // asm hints of free muxes are not logic
            d += " " + kv.first + "=" + kv.second;
      } else if (auto ib = blk.find(p.obj); ib != blk.end()) {
        const PackedBlock &b = *ib->second;
        d = b.type;
        for (const auto &r : b.roles)
          d += " " + r.first + "=" + (r.first.rfind("x.", 0) == 0 ? r.second : "[" + cell_sig(r.second) + "]");
      }
      m[site_name(s)] = d;
    }
    return m;
  };
  auto la = logic(A, 0, 0), lb = logic(B, dx, dy);
  size_t same = 0, diff = 0;
  for (const auto &kv : la) {
    auto it = lb.find(kv.first);
    if (it != lb.end() && it->second == kv.second)
      same++;
    else {
      if (diff < 10)
        printf("  logic differs at %s:\n    A %s\n    B %s\n", kv.first.c_str(), kv.second.c_str(),
               it == lb.end() ? "(nothing)" : it->second.c_str());
      diff++;
    }
  }
  for (const auto &kv : lb)
    if (!la.count(kv.first)) {
      if (diff < 10)
        printf("  logic only in B at %s\n", kv.first.c_str());
      diff++;
    }
  printf("logic: %zu objects in A, %zu in B; %zu identical up to translation, %zu differ\n", la.size(), lb.size(), same,
         diff);
  bool ok = only_a.empty() && only_b.empty() && diff == 0 && !ea.empty();
  printf("compare: %s\n", ok ? "IDENTICAL up to translation" : "DIFFERENT");
  return ok ? 0 : 1;
}

int cmd_check(int argc, char **argv) {
  if (argc < 6) {
    fputs(kUsage, stderr);
    return 1;
  }
  Rect r{atoi(argv[0]), atoi(argv[1]), atoi(argv[2]), atoi(argv[3])};
  int dx = atoi(argv[4]), dy = atoi(argv[5]);
  bool timing = argc > 6 && !strcmp(argv[6], "--timing");
  Device dev;
  tile::RegionCheck rc(dev.cv());
  tile::RegionCmp c = rc.compare(r, dx, dy, timing);
  printf("region %d %d %d %d shift (%d,%d): %s; clock taps %s%s; %d nodes compared\n", r.x0, r.y0, r.x1, r.y1, dx, dy,
         c.ok ? "routing translates" : ("NO: " + c.why).c_str(), c.clk_ok ? "same structure" : ("differ: " + c.clk_why).c_str(),
         c.clk_exact ? ", same sources" : "", c.nodes);
  if (timing) {
    printf("delay data differs in %d of %d nodes\n", c.tim_diff, c.tim_nodes);
    for (const auto &kv : c.tim_causes)
      printf("  %s %d\n", kv.first.c_str(), kv.second);
  }
  return c.stampable() ? 0 : 1;
}

} // namespace

int cmd_tile(int argc, char **argv) {
  if (argc < 1) {
    fputs(kUsage, stderr);
    return 1;
  }
  std::string s = argv[0];
  if (s == "floorplan")
    return cmd_floorplan(argc - 1, argv + 1);
  if (s == "fit")
    return cmd_fit(argc - 1, argv + 1);
  if (s == "compare")
    return cmd_compare(argc - 1, argv + 1);
  if (s == "check")
    return cmd_check(argc - 1, argv + 1);
  if (s == "node" && argc >= 2) { // tile node <rnode>: fanin and fanout with positions (debugging)
    Device dev;
    route::Graph g(dev.cv());
    rnode_t r;
    if (!parse_rnode(argv[1], r) || g.id(r) == route::NO_ID)
      throw Error("no node " + std::string(argv[1]));
    uint32_t i = g.id(r);
    printf("%s\n  fanin:", rnode_name(r).c_str());
    for (const uint32_t *p = g.fi_begin(i); p != g.fi_end(i); p++)
      printf(" %s", rnode_name(g.rnode(*p)).c_str());
    printf("\n  fanout:");
    for (const uint32_t *p = g.fo_begin(i); p != g.fo_end(i); p++)
      printf(" %s", rnode_name(g.rnode(*p)).c_str());
    printf("\n");
    return 0;
  }
  if (s == "route" && argc >= 3) { // build --tiles' routing step alone: tile route <netlist.json> <prefix> [--threads N]
    tile::BuildOptions o;
    for (int i = 3; i + 1 < argc; i++)
      if (!strcmp(argv[i], "--threads"))
        o.threads = atoi(argv[i + 1]);
    return tile::route(argv[1], argv[2], o);
  }
  fputs(kUsage, stderr);
  return 1;
}

} // namespace qcv
