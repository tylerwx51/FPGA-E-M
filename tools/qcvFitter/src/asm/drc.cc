#include "asm/drc.h"
#include "blocks/dsp/dsp.h"
#include "asm/devextra.h"
#include "flow/physmap.h"
#include "physnet.h"

#include <algorithm>
#include <unordered_map>
#include <unordered_set>

namespace qcv {

DrcResult drc_route(const CV &cv, const RouteFile &rt, bool require_routed, const Netlist *nl) {
  DrcResult r;
  std::unordered_map<rnode_t, size_t> owner; // node -> net index
  std::unordered_map<pnode_t, size_t> pin_owner;
  for (size_t ni = 0; ni < rt.nets.size(); ni++) {
    const RoutedNet &n = rt.nets[ni];
    if (nl && nl->find_net(n.name) < 0 && !flow::is_feedback_net(n.name)) // F2a: PLL feedback (flow/physmap.h)
      r.errors.push_back("net " + n.name + ": not a netlist net");
    std::vector<rnode_t> rn(n.nodes.size(), 0);
    std::unordered_set<rnode_t> in_tree;
    for (size_t i = 0; i < n.nodes.size(); i++) {
      r.checked++;
      rn[i] = n.nodes[i].rnode();
      if (!rn[i] || !rnode_exists(cv, rn[i])) {
        r.errors.push_back("net " + n.name + ": node " + node_name(n.nodes[i]) + " does not exist");
        continue;
      }
      auto it = owner.find(rn[i]);
      if (it != owner.end()) {
        if (it->second == ni)
          r.errors.push_back("net " + n.name + ": node " + rnode_name(rn[i]) + " appears twice (two drivers)");
        else
          r.errors.push_back("node " + rnode_name(rn[i]) + " used by nets " + rt.nets[it->second].name + " and " +
                             n.name);
      } else
        owner[rn[i]] = ni;
      in_tree.insert(rn[i]);
    }
    for (size_t i = 0; i < n.nodes.size(); i++) {
      if (n.parent[i] < 0 || !rn[i] || !rn[size_t(n.parent[i])])
        continue;
      auto srcs = rnode_sources_of(cv, rn[i]);
      if (std::find(srcs.begin(), srcs.end(), rn[size_t(n.parent[i])]) == srcs.end())
        r.errors.push_back("net " + n.name + ": " + rnode_name(rn[i]) + " cannot select " +
                           rnode_name(rn[size_t(n.parent[i])]));
    }
    for (const auto &p : n.pins) {
      r.checked++;
      pnode_t pn = p.pnode();
      auto it = pin_owner.find(pn);
      if (it != pin_owner.end() && it->second != ni)
        r.errors.push_back("port " + portnode_name(p) + " driven by nets " + rt.nets[it->second].name + " and " + n.name);
      pin_owner[pn] = ni;
      rnode_t prn = cv.pnode_to_rnode(pn);
      if (require_routed && prn && !in_tree.count(prn))
        r.errors.push_back("net " + n.name + ": port " + portnode_name(p) + " not reached by its tree");
    }
  }
  return r;
}

DrcResult drc_config(const CV &cv) {
  DrcResult r;
  for (rnode_t rn : invalid_rmux_values(cv))
    r.errors.push_back("routing mux of " + rnode_name(rn) + " holds a value Mistral does not list");
  for (const auto &s : cv.bmux_get()) {
    r.checked++;
    bool bad = (s.type == CV::MT_MUX && s.s == CV::BMNONE) || (s.type == CV::MT_NUM && int32_t(s.s) == -1);
    if (bad)
      r.errors.push_back(std::string("block mux ") + CV::block_type_names[s.btype] + "(" +
                         std::to_string(CV::pos2x(s.pos)) + "," + std::to_string(CV::pos2y(s.pos)) + ")." +
                         CV::bmux_type_names[s.mux] + (s.midx >= 0 ? "[" + std::to_string(s.midx) + "]" : "") +
                         " holds a value Mistral does not list");
  }
  qfit::PhysNetlist pn;
  pn.extract(cv);
  for (const auto &n : pn.nets) {
    r.checked++;
    if (n.driver_port || dsp::rnode_to_pnode(cv, n.driver)) // B3: the top DSPs' upper tile, unmapped by Mistral
      continue;
    for (pnode_t p : n.sink_ports)
      if (p)
        r.errors.push_back("input " + CV::pn2s(p) + " reached from " + rnode_name(n.driver) +
                           ", which no block output drives");
  }
  return r;
}

} // namespace qcv
