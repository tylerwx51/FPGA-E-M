// qcvfitter modules <netlist.json> [--top T] [--groups PATTERN] [--check-flat F] [--rows N]
//
// D1 (docs/modules.md): the kept modules of a hierarchical netlist and the
// nets that cross their instances' boundaries.
//   --groups PATTERN  group cells by the instance path matching PATTERN ('*'
//                     matches any text), e.g. 'u_core.g_eng[*].u_eng'; works
//                     on a flat netlist too, where the path comes from the
//                     name heuristic (docs/formats.md 1). Default: the root
//                     kept instances.
//   --check-flat F    F is the same hierarchical JSON flattened by Yosys
//                     (read_json; flatten; write_json): every cell must have
//                     the same type, parameters and, on every pin, the same
//                     driver (cell/port/bit, top port bit or constant) as in
//                     the netlist qcvFitter expanded itself.
#include "cmd/commands.h"
#include "netlist/netlist.h"
#include "util/text.h"

#include <algorithm>
#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace qcv {

namespace {

bool glob(std::string_view p, std::string_view s) {
  size_t pi = 0, si = 0, star = std::string_view::npos, mark = 0;
  while (si < s.size()) {
    if (pi < p.size() && p[pi] == '*') {
      star = pi++;
      mark = si;
    } else if (pi < p.size() && p[pi] == s[si]) {
      pi++;
      si++;
    } else if (star != std::string_view::npos) {
      pi = star + 1;
      si = ++mark;
    } else {
      return false;
    }
  }
  while (pi < p.size() && p[pi] == '*')
    pi++;
  return pi == p.size();
}

enum DClass { D_FF, D_COMB, D_MEM, D_BLOCK, D_PORT, D_NONE, D_N };
const char *dclass_name[D_N] = {"register", "LUT/adder", "MLAB", "block or pad", "top port", "none"};

DClass dclass(const Netlist &nl, int32_t n) {
  const Net &N = nl.nets[n];
  if (N.dkind == DriverKind::PORT)
    return D_PORT;
  if (N.dkind != DriverKind::CELL)
    return D_NONE;
  switch (nl.cells[nl.pins[N.driver].cell].kind) {
  case CellKind::FF: return D_FF;
  case CellKind::ALUT2: case CellKind::ALUT3: case CellKind::ALUT4: case CellKind::ALUT5: case CellKind::ALUT6:
  case CellKind::ALUT_ARITH: case CellKind::NOT: return D_COMB;
  case CellKind::MLAB: return D_MEM;
  default: return D_BLOCK;
  }
}

std::string driver_sig(const Netlist &nl, int32_t n) {
  if (n < 0)
    return "-";
  if (n < NET_FIRST_REAL)
    return nl.nets[n].name;
  const Net &N = nl.nets[n];
  if (N.dkind == DriverKind::PORT) {
    const TopPort &tp = nl.ports[N.driver];
    size_t b = std::find(tp.nets.begin(), tp.nets.end(), n) - tp.nets.begin();
    return "port:" + tp.name + "[" + std::to_string(b) + "]";
  }
  if (N.dkind == DriverKind::CELL) {
    const Pin &p = nl.pins[N.driver];
    return "cell:" + nl.cells[p.cell].name + "." + nl.port_names[p.port] + "[" + std::to_string(p.bit) + "]";
  }
  return "undriven";
}

std::string yosys_flat_name(std::string s) {
  // flatten names a private cell "$flatten\inst.$name"; public ones are "inst.name"
  if (s.rfind("$flatten", 0) == 0)
    s.erase(0, 8);
  s.erase(std::remove(s.begin(), s.end(), '\\'), s.end());
  return s;
}

int check_flat(const Netlist &nl, const std::string &path) {
  Netlist f = read_yosys_json(path);
  std::map<std::string, uint32_t> fc;
  for (uint32_t i = 0; i < f.cells.size(); i++)
    fc[yosys_flat_name(f.cells[i].name)] = i;
  size_t bad = 0, pins = 0;
  auto report = [&](const std::string &s) {
    if (bad++ < 20)
      printf("  mismatch: %s\n", s.c_str());
  };
  if (f.cells.size() != nl.cells.size())
    report("cell count " + std::to_string(nl.cells.size()) + " vs Yosys " + std::to_string(f.cells.size()));
  auto fsig = [&](int32_t n) {
    std::string s = driver_sig(f, n);
    if (s.rfind("cell:", 0) == 0)
      s = "cell:" + yosys_flat_name(s.substr(5));
    return s;
  };
  for (uint32_t c = 0; c < nl.cells.size(); c++) {
    const Cell &C = nl.cells[c];
    auto it = fc.find(C.name);
    if (it == fc.end()) {
      report("cell " + C.name + " not in the Yosys flattening");
      continue;
    }
    const Cell &F = f.cells[it->second];
    if (nl.type_name(C) != f.type_name(F)) {
      report("cell " + C.name + " type " + nl.type_name(C) + " vs " + f.type_name(F));
      continue;
    }
    std::map<std::string, std::string> pa, pb;
    for (uint32_t k = C.param_begin; k < C.param_end; k++)
      pa[nl.param_names[nl.params[k].key]] = nl.params[k].value;
    for (uint32_t k = F.param_begin; k < F.param_end; k++)
      pb[f.param_names[f.params[k].key]] = f.params[k].value;
    if (pa != pb)
      report("cell " + C.name + " parameters differ");
    std::map<std::pair<std::string, int>, std::string> qa, qb;
    for (uint32_t k = C.pin_begin; k < C.pin_end; k++)
      qa[{nl.port_names[nl.pins[k].port], nl.pins[k].bit}] = driver_sig(nl, nl.pins[k].net);
    for (uint32_t k = F.pin_begin; k < F.pin_end; k++)
      qb[{f.port_names[f.pins[k].port], f.pins[k].bit}] = fsig(f.pins[k].net);
    pins += qa.size();
    if (qa != qb) {
      for (auto &e : qa)
        if (qb[e.first] != e.second) {
          report("cell " + C.name + " pin " + e.first.first + "[" + std::to_string(e.first.second) + "] driver " +
                 e.second + " vs Yosys " + qb[e.first]);
          break;
        }
    }
  }
  printf("check-flat %s: %zu cells, %zu pins compared with Yosys's flattening: %zu mismatches -> %s\n", path.c_str(),
         nl.cells.size(), pins, bad, bad ? "FAIL" : "PASS");
  return bad ? 3 : 0;
}

} // namespace

int cmd_modules(int argc, char **argv) {
  std::string in, top, pattern, flat;
  size_t rows = 40;
  for (int i = 0; i < argc; i++) {
    std::string a = argv[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= argc)
        throw Error("modules: " + a + " needs a value");
      return argv[++i];
    };
    if (a == "--top")
      top = val();
    else if (a == "--groups")
      pattern = val();
    else if (a == "--check-flat")
      flat = val();
    else if (a == "--rows")
      rows = size_t(atoi(val().c_str()));
    else if (a[0] != '-' && in.empty())
      in = a;
    else {
      fprintf(stderr, "usage: qcvfitter modules <netlist.json> [--top T] [--groups PATTERN] [--check-flat F] [--rows N]\n");
      return 1;
    }
  }
  if (in.empty()) {
    fprintf(stderr, "usage: qcvfitter modules <netlist.json> [--top T] [--groups PATTERN] [--check-flat F] [--rows N]\n");
    return 1;
  }
  ReadOptions ro;
  ro.top = top;
  Timer t;
  Netlist nl = read_yosys_json(in, ro);
  printf("netlist   %s (top %s), %zu cells, hash %s, read in %.2f s\n", in.c_str(), nl.top.c_str(), nl.cells.size(),
         fmt_hex64(nl.hash).c_str(), t.secs());
  for (const ModuleDef &m : nl.modules) {
    size_t bits = 0;
    for (const TopPort &tp : m.def->ports)
      bits += tp.nets.size();
    printf("module    %s hash %s: %zu cells, %zu port bits, %zu instances\n", m.name.c_str(), fmt_hex64(m.hash).c_str(),
           m.def->cells.size(), bits, m.instances.size());
  }
  if (nl.modules.empty())
    printf("module    none (a flat netlist)\n");

  // Groups.
  std::vector<std::string> gname;
  std::vector<int32_t> gcell(nl.cells.size(), -1);
  if (!pattern.empty()) {
    std::vector<int32_t> ginst(nl.instances.size(), -2); // -2 unknown
    std::map<std::string, int32_t> gidx;
    for (size_t i = 0; i < nl.instances.size(); i++) {
      int32_t g = -1;
      for (int32_t k = int32_t(i); k > 0; k = nl.instances[k].parent)
        if (glob(pattern, nl.instances[k].path)) {
          auto r = gidx.emplace(nl.instances[k].path, int32_t(gname.size()));
          if (r.second)
            gname.push_back(nl.instances[k].path);
          g = r.first->second;
          break;
        }
      ginst[i] = g;
    }
    for (size_t c = 0; c < nl.cells.size(); c++)
      gcell[c] = ginst[nl.cells[c].inst];
  } else {
    std::vector<int32_t> gof(nl.modinsts.size(), -1);
    for (size_t i = 0; i < nl.modinsts.size(); i++)
      if (nl.modinsts[i].parent < 0) {
        gof[i] = int32_t(gname.size());
        gname.push_back(nl.modinsts[i].path);
      }
    for (size_t c = 0; c < nl.cells.size(); c++)
      if (nl.cells[c].minst >= 0)
        gcell[c] = gof[nl.root_modinst(nl.cells[c].minst)];
  }
  printf("groups    %zu (%s)\n", gname.size(), pattern.empty() ? "root kept instances" : pattern.c_str());
  if (!gname.empty()) {
    struct G {
      size_t cells = 0, in = 0, out = 0, in_sinks_out = 0, out_sinks_out = 0, in_bcast = 0, in_from_group = 0;
      size_t in_by[D_N] = {};
      size_t in_fanout_max = 0;
    };
    std::vector<G> gs(gname.size());
    for (size_t c = 0; c < nl.cells.size(); c++)
      if (gcell[c] >= 0)
        gs[gcell[c]].cells++;
    size_t shared[D_N] = {}, cross = 0, cross_multi = 0, cross_multi_sinks = 0, bcast_total = 0, deg_max = 0,
           deg_sum = 0;
    std::vector<int32_t> seen;
    for (size_t n = NET_FIRST_REAL; n < nl.nets.size(); n++) {
      const Net &N = nl.nets[n];
      int32_t dg = N.dkind == DriverKind::CELL ? gcell[nl.pins[N.driver].cell] : -1;
      seen.clear();
      size_t outside = 0;
      for (uint32_t k = N.sink_begin; k < N.sink_end; k++) {
        int32_t g = gcell[nl.pins[nl.sinks[k]].cell];
        if (g != dg)
          outside++;
        if (g >= 0 && g != dg && std::find(seen.begin(), seen.end(), g) == seen.end())
          seen.push_back(g);
      }
      bool to_port = false; // driven inside a group and leaving the design: counts as an output
      if (dg >= 0 && outside == 0)
        for (const TopPort &tp : nl.ports)
          if (tp.dir != PinDir::IN)
            for (int32_t b : tp.nets)
              to_port |= b == int32_t(n);
      if (dg >= 0 && (outside > 0 || to_port)) {
        gs[dg].out++;
        gs[dg].out_sinks_out += outside;
      }
      if (seen.empty())
        continue;
      DClass dc = dclass(nl, int32_t(n));
      for (int32_t g : seen) {
        G &x = gs[g];
        x.in++;
        x.in_by[dc]++;
        x.in_sinks_out += N.sink_end - N.sink_begin;
        x.in_fanout_max = std::max<size_t>(x.in_fanout_max, N.sink_end - N.sink_begin);
        if (seen.size() > 1)
          x.in_bcast++;
        if (dg >= 0)
          x.in_from_group++;
      }
      if (dg >= 0)
        cross++;
      if (dg >= 0 && seen.size() > 1) {
        cross_multi++;
        cross_multi_sinks += seen.size();
      }
      if (seen.size() > 1) {
        bcast_total++;
        shared[dc]++;
        deg_sum += seen.size();
        deg_max = std::max(deg_max, seen.size());
      }
    }
    printf("\nper group: cells; nets in (driven by register / LUT,adder / MLAB / block / top port), in from another "
           "group, in shared with other groups, max fanout of an input net; nets out (sinks outside)\n");
    for (size_t g = 0; g < gs.size() && g < rows; g++) {
      const G &x = gs[g];
      printf("  %-28s %6zu cells  in %5zu (%zu/%zu/%zu/%zu/%zu) from-group %4zu shared %4zu maxfo %5zu  out %5zu (%zu)\n",
             gname[g].c_str(), x.cells, x.in, x.in_by[D_FF], x.in_by[D_COMB], x.in_by[D_MEM], x.in_by[D_BLOCK],
             x.in_by[D_PORT], x.in_from_group, x.in_bcast, x.in_fanout_max, x.out, x.out_sinks_out);
    }
    if (gs.size() > rows)
      printf("  ... %zu more\n", gs.size() - rows);
    auto stat = [&](const char *what, size_t G::*f) {
      size_t mn = SIZE_MAX, mx = 0, s = 0;
      for (const G &x : gs) {
        mn = std::min(mn, x.*f);
        mx = std::max(mx, x.*f);
        s += x.*f;
      }
      printf("  %-34s min %6zu  mean %9.1f  max %6zu\n", what, mn, double(s) / gs.size(), mx);
    };
    printf("\nover the %zu groups\n", gs.size());
    stat("cells", &G::cells);
    stat("nets in", &G::in);
    stat("nets in from another group", &G::in_from_group);
    stat("nets in shared with other groups", &G::in_bcast);
    stat("max fanout of an input net", &G::in_fanout_max);
    stat("nets out", &G::out);
    stat("sinks of nets out (outside)", &G::out_sinks_out);
    printf("\nnets into two or more groups: %zu (mean %.1f groups, max %zu); by driver:", bcast_total,
           bcast_total ? double(deg_sum) / bcast_total : 0.0, deg_max);
    for (int d = 0; d < D_N; d++)
      if (shared[d])
        printf(" %s %zu", dclass_name[d], shared[d]);
    printf("\nnets driven in one group with sinks in another: %zu; with sinks in two or more others: %zu (mean %.1f groups)\n",
           cross, cross_multi, cross_multi ? double(cross_multi_sinks) / cross_multi : 0.0);
  }
  int rc = 0;
  if (!flat.empty())
    rc = check_flat(nl, flat);
  return rc;
}

} // namespace qcv
