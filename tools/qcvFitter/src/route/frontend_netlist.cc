// Front end (b): netlist + .pack + .place -> route::Problem.
//
// Which physical port carries which net (ALM outputs FFx0/FFx1/FFx1L, ALM
// input pins, LAB-wide CLKIN/DATAIN/ACLR lines, pads, clock buffers) is
// decided by flow::physical_endpoints (src/flow/physmap.h), with the same
// rules the assembler encodes (docs/asm.md section 3). The result is a .route
// skeleton of roots and pin lines, routed like front end (a)'s input. Every
// sink is a fixed port: LUT input permutation is not used here, because which
// inputs are interchangeable depends on the ALM's mode. Anything the flow
// does not support yet is an error, not a warning, so nothing is silently
// left unrouted.
#include "route/frontend.h"

#include "device/device.h"
#include "blocks/dsp/dsp.h"
#include "flow/physmap.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "netlist/netlist.h"
#include "util/text.h"

#include <map>

namespace qcv::route {

Problem from_netlist(const Device &dev, const Netlist &nl, const PackedNetlist &pk, const PlaceFile &pl,
                     const RouteFile *fixed, const FrontOptions &o, Mapping &m, RouteFile &skeleton) {
  flow::PhysResult ph = flow::physical_endpoints(dev, nl, pk, pl);
  if (!ph.errors.empty()) {
    std::string msg = std::to_string(ph.errors.size()) + " errors in the physical endpoints:";
    for (size_t i = 0; i < ph.errors.size() && i < 20; i++)
      msg += "\n  " + ph.errors[i];
    throw Error(msg);
  }
  for (const auto &w : ph.warnings)
    m.warnings.push_back(w);
  skeleton = std::move(ph.endpoints);
  if (fixed) {
    // Locked nets of the fixed route replace the skeleton's; unlocked trees
    // become starting routes; its regions and bpins apply.
    skeleton.constraints = fixed->constraints;
    std::map<std::string, const RoutedNet *> fx;
    for (const RoutedNet &n : fixed->nets)
      fx[n.name] = &n;
    for (RoutedNet &n : skeleton.nets) {
      auto it = fx.find(n.name);
      if (it == fx.end())
        continue;
      const RoutedNet &f = *it->second;
      std::vector<PortNode> pins = n.pins;
      n = f;
      if (!f.locked)
        n.pins = pins;
    }
  }
  FrontOptions o2 = o;
  o2.reroute = false; // the skeleton has roots only; fixed unlocked trees are starting routes
  o2.permute_alm = false;
  Problem p = from_route_file(dev.cv(), skeleton, o2, m);
  // Exchangeable ALM input pins (flow::PhysResult::groups) become candidate
  // sets: the router picks one, the .route pin line records it, asm encodes it.
  const CV &cv = dev.cv();
  for (size_t i = 0; i < p.nets.size(); i++) {
    if (p.nets[i].locked)
      continue;
    for (Sink &s : p.nets[i].sinks) {
      if (s.cands.size() != 1)
        continue;
      auto g = ph.groups.find(dsp::rnode_to_pnode(cv, s.cands[0]));
      if (g == ph.groups.end())
        continue;
      std::vector<rnode_t> c;
      for (pnode_t pn : g->second)
        if (rnode_t r = cv.pnode_to_rnode(pn))
          c.push_back(r);
      s.cands = c;
      m.permutable_sinks++;
    }
  }
  m.warnings.push_back("netlist front end: " + std::to_string(ph.groups.size()) + " ALM pins with exchangeable alternatives");
  if (!ph.groups.empty() && m.permutable_sinks == 0)
    m.warnings.push_back("netlist front end: first group pin " + CV::pn2s(ph.groups.begin()->first) + " matched no sink");
  return p;
}

} // namespace qcv::route
