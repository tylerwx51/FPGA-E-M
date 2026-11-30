// Front end (b): netlist + .pack + .place -> route::Problem.
//
// UNTESTED: written against docs/formats.md before prepack (K2) and the
// placer (K3) produce real files. The physical-port conventions below are
// assumptions that K6 (assembler/decoder) must confirm; they are listed in
// docs/router.md. Handled: ALM outputs, LUT and adder inputs (as permutable
// sets per ALM half), FF clock / enable / clear (as sets over the LAB-wide
// lines). Not handled (reported as warnings): M10K, MLAB write ports, DSP,
// GPIO, PLL, HPS and any other block port; FF inputs fed from outside the ALM.
#include "route/frontend.h"

#include "device/device.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "netlist/netlist.h"
#include "route/graph.h"
#include "util/text.h"

#include <algorithm>
#include <cstring>
#include <map>
#include <unordered_map>

namespace qcv::route {

namespace {

struct AlmLoc {
  const PackedAlm *alm;
  Site site;
};

rnode_t port_node(const Device &dev, const Site &s, const char *port, int index, bool per_slot) {
  PortRef p;
  if (!port_type_from_name(port, p.pt))
    return 0;
  p.index = index;
  return dev.port_rnode(s, p, per_slot);
}

} // namespace

Problem from_netlist(const Device &dev, const Netlist &nl, const PackedNetlist &pk, const PlaceFile &pl,
                     const RouteFile *fixed, const FrontOptions &o, Mapping &m, RouteFile &skeleton) {
  Problem p;
  skeleton = RouteFile();
  skeleton.header.netlist = fmt_hex64(nl.hash);
  skeleton.header.device = dev.model();
  if (fixed) {
    skeleton.constraints = fixed->constraints;
    p.regions = fixed->constraints.regions;
  }
  // Cell -> (ALM, slot), ALM -> site.
  std::unordered_map<std::string, std::pair<const PackedAlm *, int>> cell_slot;
  for (const PackedAlm &a : pk.alms)
    for (int s = 0; s < SLOT_COUNT; s++)
      if (!a.cell[size_t(s)].empty())
        cell_slot[a.cell[size_t(s)]] = {&a, s};
  auto site_of = [&](const PackedAlm *a, Site &out) {
    const Placement *pp = pl.find(a->name);
    if (!pp || !pp->placed)
      return false;
    out = pp->site;
    return true;
  };
  std::map<std::string, const RoutedNet *> fixed_net;
  if (fixed)
    for (const RoutedNet &n : fixed->nets)
      fixed_net[n.name] = &n;

  static const char *const half_in[2][6] = {{"A", "B", "C", "D", "E0", "F0"}, {"A", "B", "C", "D", "E1", "F1"}};
  size_t unhandled = 0;
  for (size_t ni = NET_FIRST_REAL; ni < nl.nets.size(); ni++) {
    const qcv::Net &net = nl.nets[ni];
    if (net.dkind != DriverKind::CELL || net.sink_begin == net.sink_end)
      continue;
    NetSpec ns;
    ns.name = net.name;
    auto fi = fixed_net.find(net.name);
    const RoutedNet *fx = fi == fixed_net.end() ? nullptr : fi->second;
    float crit = 0;
    if (auto ci = o.crit.find(net.name); ci != o.crit.end())
      crit = ci->second;
    // Driver.
    const Pin &dp = nl.pins[size_t(net.driver)];
    const Cell &dc = nl.cells[dp.cell];
    auto ds = cell_slot.find(dc.name);
    Site site;
    if (ds == cell_slot.end() || !site_of(ds->second.first, site)) {
      unhandled++;
      if (m.warnings.size() < 50)
        m.warnings.push_back("net " + net.name + ": driver " + dc.name + " is not a placed ALM cell; skipped");
      continue;
    }
    int slot = ds->second.second;
    bool top = slot == SLOT_LUT6 || slot == SLOT_T_LUT || slot == SLOT_T_ARITH || slot == SLOT_T_MLAB ||
               slot == SLOT_T_FF0 || slot == SLOT_T_FF1;
    // Assumed: combinational outputs and ff0 leave on FFx0, ff1 on FFx1 and its local copy FFx1L.
    if (slot == SLOT_T_FF1 || slot == SLOT_B_FF1) {
      ns.roots.push_back(port_node(dev, site, top ? "FFT1" : "FFB1", -1, true));
      ns.roots.push_back(port_node(dev, site, top ? "FFT1L" : "FFB1L", -1, true));
    } else
      ns.roots.push_back(port_node(dev, site, top ? "FFT0" : "FFB0", -1, true));
    // Sinks.
    std::map<std::pair<std::string, int>, bool> seen; // (ALM or LAB key, half or line kind)
    for (uint32_t k = net.sink_begin; k < net.sink_end; k++) {
      const Pin &sp = nl.pins[nl.sinks[k]];
      const Cell &sc = nl.cells[sp.cell];
      auto ss = cell_slot.find(sc.name);
      Site s2;
      if (ss == cell_slot.end() || !site_of(ss->second.first, s2)) {
        unhandled++;
        if (m.warnings.size() < 50)
          m.warnings.push_back("net " + net.name + ": sink " + sc.name + " is not a placed ALM cell; not routed");
        continue;
      }
      int sl = ss->second.second;
      const std::string &port = nl.port_names[sp.port];
      Sink snk;
      snk.crit = crit;
      std::string key = ss->second.first->name;
      int kind;
      if (sc.kind == CellKind::FF) {
        Site lab = s2;
        lab.z = 0;
        const char *line = port == "CLK" ? "CLKIN" : port == "ACLR" ? "ACLR" : port == "ENA" ? "DATAIN" : nullptr;
        if (!line) {
          unhandled++;
          continue; // DATAIN from the ALM's own LUT; SCLR/SLOAD/SDATA: not handled
        }
        int lines = !strcmp(line, "DATAIN") ? 4 : 2;
        for (int i = 0; i < lines; i++)
          if (rnode_t r = port_node(dev, lab, line, i, false))
            snk.cands.push_back(r);
        key = site_name(lab) + ":" + line;
        kind = 2;
      } else {
        bool t = sl == SLOT_LUT6 || sl == SLOT_T_LUT || sl == SLOT_T_ARITH || sl == SLOT_T_MLAB;
        for (const char *pn : half_in[t ? 0 : 1])
          if (rnode_t r = port_node(dev, s2, pn, -1, true))
            snk.cands.push_back(r);
        kind = t ? 0 : 1;
        m.permutable_sinks++;
      }
      // One connection per (ALM half or LAB line) per net: the net needs one
      // physical input there, whatever number of logical pins it feeds.
      if (seen[{key, kind}] || snk.cands.empty())
        continue;
      seen[{key, kind}] = true;
      ns.sinks.push_back(std::move(snk));
      m.sink_is_pin.resize(p.nets.size() + 1);
      m.sink_is_pin[p.nets.size()].push_back(1);
    }
    if (fx) {
      ns.locked = fx->locked;
      if (!fx->region.empty())
        for (size_t r = 0; r < p.regions.size(); r++)
          if (p.regions[r].name == fx->region)
            ns.region = int(r);
      for (size_t k = 0; k < fx->nodes.size(); k++)
        ns.tree.push_back({fx->nodes[k].rnode(),
                           fx->parent[k] < 0 ? 0 : fx->nodes[size_t(fx->parent[k])].rnode()});
    }
    m.sink_is_pin.resize(p.nets.size() + 1);
    RoutedNet sk;
    sk.name = ns.name;
    if (fx) {
      sk.region = fx->region;
      if (fx->locked)
        sk.pins = fx->pins;
    }
    ns.roots.erase(std::remove(ns.roots.begin(), ns.roots.end(), rnode_t(0)), ns.roots.end());
    skeleton.nets.push_back(sk);
    p.nets.push_back(std::move(ns));
  }
  if (unhandled)
    m.warnings.push_back(std::to_string(unhandled) + " driver/sink pins not handled by the netlist front end");
  return p;
}

} // namespace qcv::route
