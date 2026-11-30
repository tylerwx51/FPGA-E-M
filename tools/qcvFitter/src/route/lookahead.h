// A* distance estimate ("map lookahead", as in VPR): for each routing node
// type and tile offset (dx, dy), the cheapest base cost found from sample
// nodes of that type near the die centre to any GOUT at that offset. Built
// by Dijkstra from the samples at start-up (a few seconds on 16 threads) and
// cached on disk. It is a lower estimate on the samples, not a proven bound
// for every node, so the search is "admissible enough", not exact.
#pragma once

#include "route/graph.h"

#include <string>
#include <vector>

namespace qcv::route {

class Lookahead {
public:
  static constexpr int OFF = 128, DIM = 256, NTYPES = 64;

  // base_cost: per node type, the cost of entering a node of that type.
  void build(const Graph &g, const std::vector<float> &base_cost, int threads);
  bool load(const std::string &path, uint64_t key);
  void save(const std::string &path, uint64_t key) const;
  // Estimated cost from a node of type t to a GOUT at offset (dx, dy).
  float h(CV::rnode_type_t t, int dx, int dy) const {
    if (!has_[t])
      return 0;
    return tab_[(size_t(t) * DIM + size_t(dx + OFF)) * DIM + size_t(dy + OFF)];
  }
  bool empty() const { return tab_.empty(); }
  double build_secs = 0;
  int samples = 0;

private:
  std::vector<float> tab_;
  std::vector<uint8_t> has_ = std::vector<uint8_t>(NTYPES, 0);
};

// Path of the cache file for a device model, or "" when no cache directory
// can be found. $QCV_CACHE_DIR, else $XDG_CACHE_HOME/qcvfitter, else ~/.cache/qcvfitter.
std::string lookahead_cache_path(const std::string &model);

} // namespace qcv::route
