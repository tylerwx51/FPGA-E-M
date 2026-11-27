// Router over Mistral's routing graph, for ECO changes on top of a decoded
// base: rip up single sinks of existing nets and route new connections
// through wires no net uses (A* search, one sink at a time, branching from
// any wire the net already owns).
#pragma once

#include "physnet.h"

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace qfit {

class Router {
public:
  Router(CV &cv, const PhysNetlist &pn);

  // A new net rooted at block output wires (owned from now on); returns its id.
  int new_net(const std::vector<rnode_t> &roots);
  // Id of the base net owning wire w, or -1.
  int owner(rnode_t w) const;
  // Detach sink wire t from its net: unlink it and every wire above it that
  // no longer leads to another sink.
  void rip_sink(rnode_t t);
  // Route net `net` (any of its wires) to sink wire t. False if no path.
  bool route(int net, rnode_t t, std::string *err = nullptr);

  // Estimated delay (ps) from the net's root to wire t along its route, with
  // nextpnr-mistral's per-wire-type delays (1.1 V, 100 C).
  int path_delay(rnode_t t) const;
  // Never take wires from this net (clocks).
  void protect(int net);

  size_t wires_added = 0, wires_removed = 0, ripups = 0;
  int max_nodes = 3000000;

private:
  int id(rnode_t r) const;
  bool search(int net, int tk, bool steal, std::vector<int> &path, int &expanded);
  bool route_r(int net, rnode_t t, std::string *err, int depth);
  std::vector<uint8_t> protected_;
  CV &cv;
  std::unordered_map<rnode_t, int32_t> ids;
  std::vector<rnode_t> node;          // dense id -> rnode
  std::vector<uint32_t> fo_start;     // CSR fanout (programmable and fixed)
  std::vector<int32_t> fo;
  std::vector<int32_t> fixed_src;     // dense id -> its fixed source, or -1
  std::vector<int32_t> own;           // dense id -> net, -1 free
  std::vector<int32_t> parent;        // dense id -> source wire in its net, -1 root
  std::vector<int32_t> nchild;        // children within its net
  std::vector<std::vector<int32_t>> net_wires;
  int nets_base = 0;
};

} // namespace qfit
