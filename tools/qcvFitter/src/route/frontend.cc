#include "route/frontend.h"

#include "route/check.h"
#include "blocks/dsp/dsp.h"
#include "route/graph.h"
#include "util/text.h"

#include <algorithm>
#include <set>
#include <unordered_set>

namespace qcv::route {

namespace {

const char *const kAlmData[] = {"A", "B", "C", "D", "E0", "E1", "F0", "F1"};

// The 8 data-input nodes of the ALM behind pin p, p's own first.
std::vector<rnode_t> alm_data_nodes(const CV &cv, const PortNode &p) {
  std::vector<rnode_t> r{cv.pnode_to_rnode(p.pnode())};
  for (const char *n : kAlmData) {
    PortNode q = p;
    if (!port_type_from_name(n, q.port.pt) || q.port.pt == p.port.pt)
      continue;
    rnode_t x = cv.pnode_to_rnode(q.pnode());
    if (x)
      r.push_back(x);
  }
  return r;
}

} // namespace

Problem from_route_file(const CV &cv, const RouteFile &in, const FrontOptions &o, Mapping &m) {
  Problem p;
  p.regions = in.constraints.regions;
  std::unordered_map<std::string, std::vector<const BoundaryPin *>> bp;
  for (const BoundaryPin &b : in.constraints.bpins)
    bp[b.net].push_back(&b);
  m.sink_is_pin.assign(in.nets.size(), {});
  for (size_t i = 0; i < in.nets.size(); i++) {
    const RoutedNet &rn = in.nets[i];
    NetSpec ns;
    ns.name = rn.name;
    auto ci = o.crit.find(rn.name);
    float crit = ci == o.crit.end() ? 0.f : ci->second;
    for (const Node &n : rn.nodes)
      ns.clock |= is_clock_type(n.type);
    std::string reg = !rn.region.empty() ? rn.region : in.constraints.default_region;
    if (!reg.empty()) {
      for (size_t k = 0; k < p.regions.size(); k++)
        if (p.regions[k].name == reg)
          ns.region = int(k);
      if (ns.region < 0)
        throw Error("net " + rn.name + ": unknown region " + reg);
    }
    if (ns.clock)
      m.clock_nets++;
    bool keep = rn.locked || (ns.clock && o.lock_clocks && !rn.nodes.empty());
    if (keep && !rn.locked)
      m.clock_locked++;
    std::vector<rnode_t> tree_rn(rn.nodes.size());
    for (size_t k = 0; k < rn.nodes.size(); k++)
      tree_rn[k] = rn.nodes[k].rnode();
    if (keep || !o.reroute)
      for (size_t k = 0; k < rn.nodes.size(); k++)
        ns.tree.push_back({tree_rn[k], rn.parent[k] < 0 ? 0 : tree_rn[size_t(rn.parent[k])]});
    ns.locked = keep;
    for (size_t k = 0; k < rn.nodes.size(); k++)
      if (rn.parent[k] < 0)
        ns.roots.push_back(tree_rn[k]);
    std::unordered_set<rnode_t> sink_nodes;
    auto &isp = m.sink_is_pin[i];
    for (const PortNode &pin : rn.pins) {
      Sink s;
      s.crit = crit;
      if (o.permute_alm && !keep && is_alm_data_input(pin)) {
        s.cands = alm_data_nodes(cv, pin);
        m.permutable_sinks++;
      } else
        s.cands = {cv.pnode_to_rnode(pin.pnode())};
      if (!s.cands[0]) {
        // A dedicated connection (pad -> clock mux CLKPIN, PLL -> PLLIN,
        // pad -> FPLL CLKIN): nothing to route; to_route_file keeps the pin.
        m.dedicated_pins++;
        continue;
      }
      sink_nodes.insert(s.cands[0]);
      ns.sinks.push_back(std::move(s));
      isp.push_back(1);
    }
    for (const BoundaryPin *b : bp[rn.name]) {
      rnode_t r = b->node.rnode();
      if (!b->out) {
        if (std::find(ns.roots.begin(), ns.roots.end(), r) == ns.roots.end())
          ns.roots.push_back(r);
        continue;
      }
      if (!sink_nodes.insert(r).second)
        continue;
      Sink s;
      s.crit = crit;
      s.cands = {r};
      ns.sinks.push_back(std::move(s));
      isp.push_back(0);
      m.node_sinks++;
    }
    // Leaves of a discarded tree that no pin accounts for.
    if (o.reroute && !keep && !rn.nodes.empty()) {
      std::vector<bool> has_child(rn.nodes.size(), false);
      for (size_t k = 0; k < rn.nodes.size(); k++)
        if (rn.parent[k] >= 0)
          has_child[size_t(rn.parent[k])] = true;
      for (size_t k = 0; k < rn.nodes.size(); k++)
        if (!has_child[k] && rn.parent[k] >= 0 && sink_nodes.insert(tree_rn[k]).second) {
          Sink s;
          s.crit = crit;
          s.cands = {tree_rn[k]};
          ns.sinks.push_back(std::move(s));
          isp.push_back(0);
          m.node_sinks++;
        }
    }
    p.nets.push_back(std::move(ns));
  }
  return p;
}

RoutedNet to_routed_net(const CV &cv, const RouteFile &in, const Problem &p, const Mapping &m, size_t i,
                        const NetResult &nr) {
  const NetSpec &ns = p.nets[i];
  RoutedNet rn;
  rn.name = ns.name;
  rn.locked = ns.locked;
  if (i < in.nets.size())
    rn.region = in.nets[i].region;
  std::unordered_map<rnode_t, int32_t> idx;
  for (auto &e : nr.tree) {
    int32_t par = -1;
    if (e.second) {
      auto it = idx.find(e.second);
      par = it == idx.end() ? -1 : it->second;
    }
    idx[e.first] = rn.add(Node::from(e.first), par);
  }
  if (ns.locked && i < in.nets.size())
    rn.pins = in.nets[i].pins;
  else
    for (size_t k = 0; k < nr.sink_nodes.size(); k++) {
      if (!nr.sink_nodes[k] || !m.sink_is_pin[i][k])
        continue;
      pnode_t pn = dsp::rnode_to_pnode(cv, nr.sink_nodes[k]); // with the DSP ports Mistral does not map back (dsp.md 2.3)
      if (pn)
        rn.pins.push_back(PortNode::from(pn));
    }
  if (!ns.locked && i < in.nets.size()) // dedicated connections carry over
    for (const PortNode &pin : in.nets[i].pins)
      if (!cv.pnode_to_rnode(pin.pnode()))
        rn.pins.push_back(pin);
  return rn;
}

RouteFile to_route_file(const CV &cv, const RouteFile &in, const Problem &p, const Mapping &m, const Result &r) {
  RouteFile out;
  out.header = in.header;
  out.header.kind = "route";
  out.constraints = in.constraints;
  for (size_t i = 0; i < p.nets.size(); i++)
    out.nets.push_back(to_routed_net(cv, in, p, m, i, r.nets[i]));
  return out;
}

std::unordered_map<std::string, float> read_sta_crit(const std::string &path) {
  std::unordered_map<std::string, float> r;
  std::string text = read_file(path);
  LineReader lr(text, path);
  while (lr.next()) {
    const auto &t = lr.tok();
    if (t[0] == "net" && t.size() >= 4)
      r[unescape_name(t[1])] = std::stof(std::string(t[3]));
  }
  return r;
}

} // namespace qcv::route
