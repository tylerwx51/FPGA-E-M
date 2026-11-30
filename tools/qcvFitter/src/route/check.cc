#include "route/check.h"

#include <algorithm>
#include <map>
#include <set>
#include <unordered_map>
#include <unordered_set>

namespace qcv::route {

namespace {

struct DeviceEdges {
  // Sorted node list with its sources (straight from Mistral).
  std::vector<rnode_t> nodes;
  std::vector<uint32_t> start;
  std::vector<rnode_t> src;
  std::vector<std::pair<rnode_t, rnode_t>> fixed; // (source, child) of fixed links, sorted
  explicit DeviceEdges(const CV &cv) {
    std::vector<std::pair<rnode_t, std::vector<rnode_t>>> all;
    for (const auto &r : cv.rnodes()) {
      std::vector<rnode_t> s;
      if (r.pattern() != 0xff)
        for (rnode_t x : r.sources())
          s.push_back(x);
      if (r.pattern() == 0xfe && !s.empty())
        fixed.push_back({s[0], r.id()});
      all.push_back({r.id(), std::move(s)});
    }
    std::sort(all.begin(), all.end(), [](auto &a, auto &b) { return a.first < b.first; });
    start.push_back(0);
    for (auto &e : all) {
      nodes.push_back(e.first);
      for (rnode_t x : e.second)
        src.push_back(x);
      start.push_back(uint32_t(src.size()));
    }
    std::sort(fixed.begin(), fixed.end());
  }
  long find(rnode_t r) const {
    auto it = std::lower_bound(nodes.begin(), nodes.end(), r);
    return it != nodes.end() && *it == r ? long(it - nodes.begin()) : -1;
  }
  bool has_edge(rnode_t from, rnode_t to) const {
    long k = find(to);
    if (k < 0)
      return false;
    for (uint32_t i = start[size_t(k)]; i < start[size_t(k) + 1]; i++)
      if (src[i] == from)
        return true;
    return false;
  }
  template <class F> void fixed_children(rnode_t s, F f) const {
    auto it = std::lower_bound(fixed.begin(), fixed.end(), std::make_pair(s, rnode_t(0)));
    for (; it != fixed.end() && it->first == s; ++it)
      f(it->second);
  }
};

std::string pin_key(const PortNode &p, bool permute) {
  if (permute && is_alm_data_input(p))
    return std::string(CV::block_type_names[p.bt]) + "." + std::to_string(p.x) + "." + std::to_string(p.y) + "." +
           std::to_string(p.bindex) + ":ALMDATA";
  // An M10K's write enable, read enable and clock enable may each arrive on
  // input .0 or .1 (docs/m10k.md 6: the router's choice, which asm reads back).
  if (permute && p.bt == CV::M10K && (p.port.pt == CV::WREN || p.port.pt == CV::RDEN || p.port.pt == CV::ENABLE) &&
      (p.port.index == 0 || p.port.index == 1))
    return std::string("M10K.") + std::to_string(p.x) + "." + std::to_string(p.y) + ":" +
           CV::port_type_names[p.port.pt] + ".01";
  return portnode_name(p);
}

} // namespace

bool is_alm_data_input(const PortNode &p) {
  if ((p.bt != CV::LAB && p.bt != CV::MLAB) || p.bindex < 0)
    return false;
  static const char *const names[] = {"A", "B", "C", "D", "E0", "E1", "F0", "F1"};
  for (const char *n : names) {
    port_type_t pt;
    if (port_type_from_name(n, pt) && pt == p.port.pt)
      return true;
  }
  return false;
}

std::string CheckReport::summary() const {
  return std::string(ok ? "check OK" : "check FAILED") + ": " + std::to_string(nets) + " nets (" +
         std::to_string(locked) + " locked), " + std::to_string(nodes) + " routing nodes, " + std::to_string(pins) +
         " pins, " + std::to_string(dangling) + " dangling leaves, " + std::to_string(error_count) + " errors";
}

CheckReport check_route(const CV &cv, const RouteFile &in, const RouteFile &out, const CheckOptions &o) {
  CheckReport rep;
  auto err = [&](const std::string &m) {
    rep.ok = false;
    if (rep.errors.size() < o.max_errors)
      rep.errors.push_back(m);
    rep.error_count++;
  };
  DeviceEdges dev(cv);

  std::unordered_map<std::string, size_t> in_idx;
  for (size_t i = 0; i < in.nets.size(); i++)
    if (!in_idx.emplace(in.nets[i].name, i).second)
      err("input has net " + in.nets[i].name + " twice");
  std::map<std::string, std::vector<const BoundaryPin *>> bp;
  for (const BoundaryPin &b : in.constraints.bpins)
    bp[b.net].push_back(&b);

  std::unordered_map<rnode_t, size_t> owner; // node -> output net index
  std::vector<bool> seen(in.nets.size(), false);
  for (size_t oi = 0; oi < out.nets.size(); oi++) {
    const RoutedNet &on = out.nets[oi];
    auto ii = in_idx.find(on.name);
    if (ii == in_idx.end()) {
      err("output net " + on.name + " is not in the input");
      continue;
    }
    if (seen[ii->second])
      err("output has net " + on.name + " twice");
    seen[ii->second] = true;
    const RoutedNet &rn = in.nets[ii->second];
    rep.nets++;
    rep.nodes += on.nodes.size();

    // Allowed roots and required node sinks.
    std::set<rnode_t> roots, need_nodes;
    for (size_t k = 0; k < rn.nodes.size(); k++)
      if (rn.parent[k] < 0)
        roots.insert(rn.nodes[k].rnode());
    for (const BoundaryPin *b : bp[on.name])
      (b->out ? need_nodes : roots).insert(b->node.rnode());

    std::unordered_set<rnode_t> tree;
    std::unordered_set<rnode_t> has_child;
    for (size_t k = 0; k < on.nodes.size(); k++) {
      rnode_t v = on.nodes[k].rnode();
      if (!v || dev.find(v) < 0) {
        err("net " + on.name + ": " + node_name(on.nodes[k]) + " is not a routing node");
        continue;
      }
      tree.insert(v);
      if (on.parent[k] < 0) {
        if (!roots.count(v))
          err("net " + on.name + ": root " + node_name(on.nodes[k]) + " is not a source of the input net");
      } else {
        rnode_t p = on.nodes[size_t(on.parent[k])].rnode();
        has_child.insert(p);
        if (!dev.has_edge(p, v))
          err("net " + on.name + ": no edge " + rnode_name(p) + " -> " + rnode_name(v));
      }
      auto ow = owner.emplace(v, oi);
      if (!ow.second && ow.first->second != oi)
        err("node " + rnode_name(v) + " is used by nets " + out.nets[ow.first->second].name + " and " + on.name);
    }
    // Pins: every output pin is reached; input and output pins agree.
    std::multiset<std::string> want, got;
    std::set<std::string> got_exact;
    std::unordered_set<rnode_t> sink_nodes;
    for (const PortNode &p : rn.pins)
      want.insert(pin_key(p, o.permute_alm));
    for (const PortNode &p : on.pins) {
      rep.pins++;
      rnode_t r = cv.pnode_to_rnode(p.pnode());
      if (!r) {
        got.insert(pin_key(p, o.permute_alm));
        continue; // a dedicated connection (formats.md 5: no routing node, e.g. CMUX..:CLKPIN.n, ..:PLLIN.n)
      }
      if (!r || !tree.count(r))
        err("net " + on.name + ": pin " + portnode_name(p) + " is not reached by the tree");
      sink_nodes.insert(r);
      if (!got_exact.insert(portnode_name(p)).second)
        err("net " + on.name + ": pin " + portnode_name(p) + " listed twice");
      got.insert(pin_key(p, o.permute_alm));
    }
    if (want != got)
      err("net " + on.name + ": pins differ from the input (" + std::to_string(rn.pins.size()) + " in, " +
          std::to_string(on.pins.size()) + " out)");
    for (rnode_t r : need_nodes) {
      sink_nodes.insert(r);
      if (!tree.count(r))
        err("net " + on.name + ": boundary pin " + rnode_name(r) + " is not reached");
    }
    for (rnode_t v : tree)
      if (!has_child.count(v) && !sink_nodes.count(v) && !roots.count(v))
        rep.dangling++;

    // Locked nets unchanged.
    if (rn.locked) {
      rep.locked++;
      if (!on.locked)
        err("net " + on.name + " lost its lock");
      std::set<std::pair<rnode_t, rnode_t>> a, b;
      for (size_t k = 0; k < rn.nodes.size(); k++)
        a.insert({rn.nodes[k].rnode(), rn.parent[k] < 0 ? 0 : rn.nodes[size_t(rn.parent[k])].rnode()});
      for (size_t k = 0; k < on.nodes.size(); k++)
        b.insert({on.nodes[k].rnode(), on.parent[k] < 0 ? 0 : on.nodes[size_t(on.parent[k])].rnode()});
      if (a != b)
        err("locked net " + on.name + " was changed");
    }

    // Region.
    std::string reg = !rn.region.empty() ? rn.region : in.constraints.default_region;
    if (!reg.empty()) {
      const Region *R = in.constraints.region(reg);
      if (!R)
        err("net " + on.name + ": unknown region " + reg);
      else
        for (const Node &n : on.nodes)
          if (!R->contains(n.x, n.y)) {
            err("net " + on.name + ": node " + node_name(n) + " is outside region " + reg);
            break;
          }
    }
  }
  for (size_t i = 0; i < in.nets.size(); i++)
    if (!seen[i])
      err("input net " + in.nets[i].name + " is missing from the output");

  // Nodes driven through fixed links by a used node belong to its net too.
  for (auto &e : owner) {
    std::vector<rnode_t> st{e.first};
    int guard = 0;
    while (!st.empty() && guard++ < 64) {
      rnode_t s = st.back();
      st.pop_back();
      dev.fixed_children(s, [&](rnode_t c) {
        auto it = owner.find(c);
        if (it != owner.end() && it->second != e.second)
          err("node " + rnode_name(c) + " (net " + out.nets[it->second].name + ") is driven through a fixed link by " +
              rnode_name(e.first) + " of net " + out.nets[e.second].name);
        st.push_back(c);
      });
    }
  }
  return rep;
}

} // namespace qcv::route
