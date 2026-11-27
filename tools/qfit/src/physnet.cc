#include "physnet.h"

#include <cstdio>

namespace qfit {

void PhysNetlist::extract(const CV &cv) {
  nets.clear();
  wire_net.clear();

  // Each wire has at most one active source (its mux setting), so the active
  // links form a forest; the roots are wires nothing in the fabric drives.
  auto links = cv.route_all_active_links();
  std::unordered_map<rnode_t, std::vector<rnode_t>> fanout;
  std::unordered_map<rnode_t, rnode_t> source;
  fanout.reserve(links.size() * 2);
  source.reserve(links.size() * 2);
  for (const auto &l : links) {
    fanout[l.first].push_back(l.second);
    source[l.second] = l.first;
  }

  std::vector<rnode_t> stack;
  for (const auto &f : fanout) {
    rnode_t root = f.first;
    if (source.count(root))
      continue;
    PhysNet n;
    n.driver = root;
    n.driver_port = cv.rnode_to_pnode(root);
    stack.assign(1, root);
    while (!stack.empty()) {
      rnode_t w = stack.back();
      stack.pop_back();
      n.wires.push_back(w);
      auto it = fanout.find(w);
      if (it == fanout.end()) {
        n.sinks.push_back(w);
        n.sink_ports.push_back(cv.rnode_to_pnode(w));
        continue;
      }
      for (rnode_t d : it->second)
        stack.push_back(d);
    }
    uint32_t idx = nets.size();
    for (rnode_t w : n.wires)
      wire_net[w] = idx;
    nets.push_back(std::move(n));
  }
}

} // namespace qfit
