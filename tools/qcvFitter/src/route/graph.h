// Routing graph for the router: Mistral's routing nodes with dense ids, a
// fanout CSR (the reverse of Mistral's mux source lists, fixed links
// included) and a fanin CSR. Within each node's fanout, nodes that have a
// fanout of their own come first and leaves (block-input nodes such as GOUT
// and TCLK) last, so the search can skip leaves that are not its target.
#pragma once

#include "device/device.h"

#include <cstdint>
#include <vector>

namespace qcv::route {

constexpr uint32_t NO_ID = 0xffffffffu;

class Graph {
public:
  explicit Graph(const CV &cv);

  uint32_t size() const { return uint32_t(rn_.size()); }
  // Dense id of a routing node, NO_ID if the device has no such node.
  uint32_t id(rnode_t rn) const {
    uint32_t h = hash(rn);
    for (;;) {
      uint32_t k = keys_[h];
      if (k == rn)
        return vals_[h];
      if (k == 0)
        return NO_ID;
      h = (h + 1) & mask_;
    }
  }
  rnode_t rnode(uint32_t i) const { return rn_[i]; }
  CV::rnode_type_t type(uint32_t i) const { return CV::rn2t(rn_[i]); }
  int x(uint32_t i) const { return xs_[i]; }
  int y(uint32_t i) const { return ys_[i]; }

  // Fanout: [fo_begin, fo_leaf) lead on, [fo_leaf, fo_end) are leaves.
  const uint32_t *fo_begin(uint32_t i) const { return fo_.data() + fo_start_[i]; }
  const uint32_t *fo_leaf(uint32_t i) const { return fo_.data() + fo_leaf_[i]; }
  const uint32_t *fo_end(uint32_t i) const { return fo_.data() + fo_start_[i + 1]; }
  bool is_leaf(uint32_t i) const { return fo_start_[i] == fo_start_[i + 1]; }
  // Fanin (the node's possible sources).
  const uint32_t *fi_begin(uint32_t i) const { return fi_.data() + fi_start_[i]; }
  const uint32_t *fi_end(uint32_t i) const { return fi_.data() + fi_start_[i + 1]; }
  // Node driven through a fixed link (no mux): its single fanin always drives it.
  bool fixed_in(uint32_t i) const { return fixed_[i] != 0; }

  size_t edges() const { return fo_.size(); }
  double build_secs = 0;

private:
  uint32_t hash(rnode_t rn) const { return uint32_t((uint64_t(rn) * 0x9E3779B97F4A7C15ull) >> shift_) & mask_; }
  std::vector<rnode_t> rn_;
  std::vector<uint8_t> xs_, ys_, fixed_;
  std::vector<uint32_t> fo_start_, fo_leaf_, fo_, fi_start_, fi_;
  std::vector<uint32_t> keys_, vals_;
  uint32_t mask_ = 0;
  int shift_ = 0;
};

// Routing node types that belong to the clock networks (global, regional,
// periphery, sector, border, row and tile clock lines; not DCMUX/TDMUX,
// which also carry data). Nets using any of them are clock nets.
bool is_clock_type(CV::rnode_type_t t);

} // namespace qcv::route
