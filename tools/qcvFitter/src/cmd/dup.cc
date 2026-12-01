// qcvfitter dup -- physical synthesis: duplicate the drivers of critical
// high-fanout nets (work package Q1, docs/timing.md 3.4).
//
//   qcvfitter dup <netlist.json> <in.pack> <in.place> --sdc f -o <out.json>
//                 [--min-fanout N] [--max-copies K] [--tiles-per-copy T] [--slack PS] [--threads N] [--report f]
//
// The timing analysis of the placement (every connection at its placement
// estimate) picks nets whose driver is a LUT or a register, with at least N
// sinks and a worst slack below PS. Each such net's sinks are split into k
// spatial clusters (k-means over their placed tiles, deterministic start);
// the cluster nearest the driver keeps it, every other cluster gets a copy
// of the driver cell: the same type, parameters, attributes and input
// connections (register: D, clock, enable, clears, load, power-up value), so
// each copy computes exactly the original's function. The output netlist is
// the input JSON text with the copies added to the top module's cells and
// netnames and the moved sinks' connection bits renumbered; nothing else
// changes. `build --dup` runs it after the first placement and places again.
#include "cmd/commands.h"
#include "constraints/constraints.h"
#include "device/device.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "netlist/netlist.h"
#include "sta/sta.h"
#include "util/json.h"
#include "util/text.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <unordered_map>
#include <unordered_set>

namespace qcv {

namespace {

const char *kUsage = "usage: qcvfitter dup <netlist.json> <in.pack> <in.place> --sdc f -o <out.json>\n"
                     "       [--min-fanout N] [--max-copies K] [--tiles-per-copy T] [--slack PS] [--threads N] [--report f]\n";

struct Range {
  size_t b = 0, e = 0;
};

// Offsets in the JSON text of what the splice needs.
struct JsonMap {
  size_t cells_end = 0;     // offset of the top module's cells object closing brace
  size_t netnames_end = 0;  // ... and of its netnames object
  int64_t max_bit = 1;
  // cell name -> its value; port -> elements of its connection array
  std::unordered_map<std::string, Range> cell;
  std::unordered_map<std::string, std::map<std::string, std::vector<Range>>> conn;
};

JsonMap scan(const std::string &text, const std::unordered_set<std::string> &want, const std::string &path) {
  JsonMap jm;
  JsonCursor c(text.data(), text.size(), path);
  c.begin_object();
  std::string_view k;
  while (c.next_key(k)) {
    if (k != "modules") {
      c.skip();
      continue;
    }
    c.begin_object();
    std::string_view mname;
    while (c.next_key(mname)) {
      // Pass over the module once to see whether it is the top; then walk it.
      size_t mstart = c.offset();
      bool top = false;
      c.begin_object();
      std::string_view mk;
      while (c.next_key(mk)) {
        if (mk == "attributes") {
          c.begin_object();
          std::string_view ak;
          while (c.next_key(ak)) {
            if (ak == "top")
              top = true;
            c.skip();
          }
        } else
          c.skip();
      }
      if (!top)
        continue;
      c.seek(mstart);
      c.begin_object();
      while (c.next_key(mk)) {
        if (mk == "cells") {
          c.begin_object();
          std::string_view cn;
          while (c.next_key(cn)) {
            std::string name(cn);
            bool keep = want.count(name) != 0;
            c.peek();
            size_t vb = c.offset();
            c.begin_object();
            std::string_view ck;
            while (c.next_key(ck)) {
              if (ck != "connections") {
                c.skip();
                continue;
              }
              c.begin_object();
              std::string_view pn;
              while (c.next_key(pn)) {
                std::string port(pn);
                c.begin_array();
                std::vector<Range> el;
                while (c.next_elem()) {
                  char t = c.peek();
                  size_t eb = c.offset();
                  if (t == 'n') {
                    jm.max_bit = std::max(jm.max_bit, c.integer());
                  } else
                    c.skip();
                  if (keep)
                    el.push_back({eb, c.offset()});
                }
                if (keep)
                  jm.conn[name][port] = std::move(el);
              }
            }
            if (keep)
              jm.cell[name] = {vb, c.offset()};
          }
          jm.cells_end = c.offset() - 1;
        } else if (mk == "netnames") {
          c.begin_object();
          std::string_view nn;
          while (c.next_key(nn))
            c.skip();
          jm.netnames_end = c.offset() - 1;
        } else
          c.skip();
      }
      return jm;
    }
  }
  throw Error("dup: no top module in " + path);
}

std::string jesc(const std::string &s) {
  std::string o;
  for (char ch : s) {
    if (ch == '"' || ch == '\\')
      o += '\\';
    o += ch;
  }
  return o;
}

} // namespace

int cmd_dup(int argc, char **argv) {
  std::vector<std::string> pos;
  std::string sdc_path, out, report;
  int min_fanout = 64, max_copies = 4, threads = 4;
  double tiles_per_copy = 24;
  int64_t slack_thr = 0;
  for (int i = 0; i < argc; i++) {
    std::string a = argv[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= argc)
        throw Error("dup: " + a + " needs a value");
      return argv[++i];
    };
    if (a == "--sdc")
      sdc_path = val();
    else if (a == "-o")
      out = val();
    else if (a == "--report")
      report = val();
    else if (a == "--min-fanout")
      min_fanout = atoi(val().c_str());
    else if (a == "--max-copies")
      max_copies = atoi(val().c_str());
    else if (a == "--tiles-per-copy")
      tiles_per_copy = atof(val().c_str());
    else if (a == "--slack")
      slack_thr = atoll(val().c_str());
    else if (a == "--threads")
      threads = atoi(val().c_str());
    else if (a[0] != '-')
      pos.push_back(a);
    else {
      fputs(kUsage, stderr);
      return 1;
    }
  }
  if (pos.size() != 3 || out.empty() || sdc_path.empty()) {
    fputs(kUsage, stderr);
    return 1;
  }
  Timer t;
  std::string text = read_file(pos[0]);
  Netlist nl = read_yosys_json(pos[0]);
  PackedNetlist pk = read_pack(pos[1]);
  PlaceFile pl = read_place(pos[2]);
  Sdc sdc = read_sdc(sdc_path);
  Device dev(pk.header.device.empty() ? DEFAULT_MODEL : pk.header.device);
  sta::DelayModel model(dev.cv());
  sta::StaOptions so;
  so.threads = threads;
  so.npaths = 0;
  so.nhold_paths = 0;
  sta::Sta st(nl, pk, pl, nullptr, sdc, dev, so);
  st.build(model);
  st.analyse();

  struct Dup {
    int32_t net;
    uint32_t drv_pin;
    int k;
    std::vector<std::vector<uint32_t>> clusters; // sink pins per copy (cluster 0 keeps the driver)
    int64_t slack;
  };
  std::vector<Dup> dups;
  auto site_of = [&](uint32_t cell, int &x, int &y) {
    int32_t s = st.cell_site_[cell];
    if (s < 0)
      return false;
    x = st.sites_[size_t(s)].x;
    y = st.sites_[size_t(s)].y;
    return true;
  };
  for (size_t n = NET_FIRST_REAL; n < nl.nets.size(); n++) {
    const Net &N = nl.nets[n];
    if (N.dkind != DriverKind::CELL || int(N.sink_end - N.sink_begin) < min_fanout)
      continue;
    if (size_t(n) < st.net_clock_.size() && st.net_clock_[n] >= 0)
      continue;
    uint32_t dp = uint32_t(N.driver);
    const Cell &dc = nl.cells[nl.pins[dp].cell];
    if (!(dc.kind == CellKind::FF || (dc.kind >= CellKind::ALUT2 && dc.kind <= CellKind::ALUT6)))
      continue;
    int64_t sl = st.node_slack(dp);
    if (sl == INT64_MAX || sl >= slack_thr)
      continue;
    // Sinks with positions.
    std::vector<uint32_t> sp;
    std::vector<std::pair<double, double>> xy;
    int x0 = 1 << 20, y0 = 1 << 20, x1 = -1, y1 = -1;
    for (uint32_t s = N.sink_begin; s < N.sink_end; s++) {
      uint32_t p = nl.sinks[s];
      int x, y;
      if (!site_of(nl.pins[p].cell, x, y))
        continue;
      sp.push_back(p);
      xy.push_back({double(x), double(y)});
      x0 = std::min(x0, x), y0 = std::min(y0, y), x1 = std::max(x1, x), y1 = std::max(y1, y);
    }
    if (sp.size() < size_t(min_fanout))
      continue;
    int span = std::max(x1 - x0, y1 - y0);
    int k = std::clamp(int(std::ceil(span / tiles_per_copy)), 1, max_copies);
    if (k < 2)
      continue;
    // k-means, start: farthest points from the sink lowest in (x, y).
    std::vector<std::pair<double, double>> cen;
    size_t first = 0;
    for (size_t i = 1; i < xy.size(); i++)
      if (xy[i] < xy[first])
        first = i;
    cen.push_back(xy[first]);
    while (int(cen.size()) < k) {
      size_t best = 0;
      double bd = -1;
      for (size_t i = 0; i < xy.size(); i++) {
        double d = 1e30;
        for (auto &c : cen)
          d = std::min(d, std::hypot(xy[i].first - c.first, xy[i].second - c.second));
        if (d > bd)
          bd = d, best = i;
      }
      cen.push_back(xy[best]);
    }
    std::vector<int> asg(xy.size(), 0);
    for (int it = 0; it < 20; it++) {
      for (size_t i = 0; i < xy.size(); i++) {
        double bd = 1e30;
        for (int c = 0; c < k; c++) {
          double d = std::hypot(xy[i].first - cen[size_t(c)].first, xy[i].second - cen[size_t(c)].second);
          if (d < bd)
            bd = d, asg[i] = c;
        }
      }
      std::vector<double> sx(size_t(k), 0), sy(size_t(k), 0), cnt(size_t(k), 0);
      for (size_t i = 0; i < xy.size(); i++)
        sx[size_t(asg[i])] += xy[i].first, sy[size_t(asg[i])] += xy[i].second, cnt[size_t(asg[i])]++;
      for (int c = 0; c < k; c++)
        if (cnt[size_t(c)] > 0)
          cen[size_t(c)] = {sx[size_t(c)] / cnt[size_t(c)], sy[size_t(c)] / cnt[size_t(c)]};
    }
    // The original driver keeps the cluster nearest to it.
    int dx = 0, dy = 0;
    site_of(nl.pins[dp].cell, dx, dy);
    int keep = 0;
    double bd = 1e30;
    for (int c = 0; c < k; c++) {
      double d = std::hypot(cen[size_t(c)].first - dx, cen[size_t(c)].second - dy);
      if (d < bd)
        bd = d, keep = c;
    }
    Dup d{int32_t(n), dp, k, std::vector<std::vector<uint32_t>>(size_t(k)), sl};
    for (size_t i = 0; i < sp.size(); i++) {
      int c = asg[i] == keep ? 0 : (asg[i] < keep ? asg[i] + 1 : asg[i]);
      d.clusters[size_t(c)].push_back(sp[i]);
    }
    int nonempty = 0;
    for (auto &cl : d.clusters)
      nonempty += !cl.empty();
    if (nonempty >= 2)
      dups.push_back(std::move(d));
  }
  // Splice.
  std::unordered_set<std::string> want;
  for (const Dup &d : dups) {
    want.insert(nl.cells[nl.pins[d.drv_pin].cell].name);
    for (size_t c = 1; c < d.clusters.size(); c++)
      for (uint32_t p : d.clusters[c])
        want.insert(nl.cells[nl.pins[p].cell].name);
  }
  JsonMap jm = scan(text, want, pos[0]);
  struct Edit {
    size_t b, e;
    std::string s;
  };
  std::vector<Edit> edits;
  std::string new_cells, new_names, rep;
  int64_t next_bit = jm.max_bit + 1;
  size_t copies = 0, moved = 0;
  for (const Dup &d : dups) {
    const Pin &dpin = nl.pins[d.drv_pin];
    const std::string &dname = nl.cells[dpin.cell].name;
    const std::string &dport = nl.port_names[dpin.port];
    auto ci = jm.cell.find(dname);
    auto cc = jm.conn.find(dname);
    if (ci == jm.cell.end() || cc == jm.conn.end() || !cc->second.count(dport) ||
        cc->second.at(dport).size() <= dpin.bit)
      throw Error("dup: driver " + dname + " not found in the JSON");
    const Range &cr = ci->second;
    const Range &ob = cc->second.at(dport)[dpin.bit];
    char b[512];
    snprintf(b, sizeof b, "net %s fanout %u slack %lld ps: %d copies, sinks per copy", nl.nets[size_t(d.net)].name.c_str(),
             nl.nets[size_t(d.net)].sink_end - nl.nets[size_t(d.net)].sink_begin, (long long)d.slack, d.k);
    rep += b;
    for (auto &cl : d.clusters)
      rep += " " + std::to_string(cl.size());
    rep += "\n";
    for (size_t c = 1; c < d.clusters.size(); c++) {
      if (d.clusters[c].empty())
        continue;
      int64_t bit = next_bit++;
      std::string cname = dname + "$dup" + std::to_string(c);
      std::string body = text.substr(cr.b, ob.b - cr.b) + std::to_string(bit) + text.substr(ob.e, cr.e - ob.e);
      new_cells += ",\n        \"" + jesc(cname) + "\": " + body;
      new_names += ",\n        \"" + jesc(nl.nets[size_t(d.net)].name + "$dup" + std::to_string(c)) +
                   "\": {\n          \"hide_name\": 0,\n          \"bits\": [ " + std::to_string(bit) +
                   " ],\n          \"attributes\": {\n          }\n        }";
      copies++;
      for (uint32_t p : d.clusters[c]) {
        const Pin &sp = nl.pins[p];
        const std::string &sname = nl.cells[sp.cell].name;
        auto sc = jm.conn.find(sname);
        const std::string &port = nl.port_names[sp.port];
        if (sc == jm.conn.end() || !sc->second.count(port) || sc->second.at(port).size() <= sp.bit)
          throw Error("dup: sink " + sname + "." + port + " not found in the JSON");
        const Range &r = sc->second.at(port)[sp.bit];
        edits.push_back({r.b, r.e, std::to_string(bit)});
        moved++;
      }
    }
  }
  // A sink pin may be listed once only; edits must not overlap.
  std::sort(edits.begin(), edits.end(), [](const Edit &a, const Edit &b) { return a.b < b.b; });
  for (size_t i = 1; i < edits.size(); i++)
    if (edits[i].b < edits[i - 1].e)
      throw Error("dup: overlapping edits (a sink on two duplicated nets)");
  edits.push_back({jm.cells_end, jm.cells_end, new_cells + "\n      "});
  edits.push_back({jm.netnames_end, jm.netnames_end, new_names + "\n      "});
  std::sort(edits.begin(), edits.end(), [](const Edit &a, const Edit &b) { return a.b < b.b; });
  std::string o;
  o.reserve(text.size() + new_cells.size() + new_names.size() + 1024);
  size_t at = 0;
  for (const Edit &e : edits) {
    o.append(text, at, e.b - at);
    o += e.s;
    at = e.e;
  }
  o.append(text, at, std::string::npos);
  write_file(out, o);
  // The result must read back.
  Netlist chk = read_yosys_json(out);
  rep += "dup: " + std::to_string(dups.size()) + " nets, " + std::to_string(copies) + " copies, " +
         std::to_string(moved) + " sinks moved; netlist " + std::to_string(nl.cells.size()) + " -> " +
         std::to_string(chk.cells.size()) + " cells; " + std::to_string(t.secs()).substr(0, 5) + " s\n";
  if (!report.empty())
    write_file(report, rep);
  printf("%s", rep.c_str());
  return 0;
}

} // namespace qcv
