// Translation check of a region of the routing graph (design D, docs/tiles.md
// section 2), as a library: the node-level region comparison of G2's
// gates/G2/g2tiles.cc (`region_cmp`), which decided the table of valid tile
// shifts (gates/G2/REPORT.md).
//
// A box A and a shift d are compatible when: every tile of A has the same
// block type (and bels) as its translate; every data routing node owned in A
// exists at the same (type, z) in A+d, with the same block port behind it, the
// same inverter, and the same set of sources among the nodes owned in the
// region (as tile-relative references); A+d has no extra data nodes. Clock
// taps (TCLK, XCLKB*) are compared separately: same mux structure (clk_ok),
// sources at the same relative positions (clk_exact). Spine clock nodes
// (GCLK, RCLK, SCLK, HCLK, ...) are never part of a stamp and are skipped.
// With `timing`, per-node delay data is compared too (count of differing
// nodes; it is expected to differ, G2 step 5).
//
// A stamped tile may only use nodes owned inside its region; that is what
// makes two stamped copies disjoint, and what this check is about.
#pragma once

#include "device/device.h"
#include "formats/common.h"

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace qcv::tile {

struct RegionCmp {
  bool ok = true;        // block types, data routing and ports translate
  bool clk_ok = true;    // clock tap structure translates
  bool clk_exact = true; // clock tap sources at the same relative position
  int nodes = 0;         // data and tap nodes compared
  int tim_nodes = 0, tim_diff = 0;
  std::map<std::string, int> tim_causes;
  std::string why, clk_why;
  bool stampable() const { return ok && clk_ok; }
};

class RegionCheck {
public:
  explicit RegionCheck(const CV &cv);
  // Compares box a with a + (dx, dy). `timing`: also compare delay data.
  RegionCmp compare(const Rect &a, int dx, int dy, bool timing = false) const;
  // Block signature of a tile (type and bels), for quick filters.
  uint64_t block_sig(int x, int y) const;
  int width() const { return nx_; }
  int height() const { return ny_; }
  double build_secs = 0;

private:
  struct N {
    rnode_t id;
    const void *rb; // const CV::rnode_base *
  };
  int32_t find(rnode_t r) const;
  void local_sources(uint32_t ni, const Rect &box, std::vector<uint64_t> &v) const;
  uint64_t tap_hash(uint32_t ni, int x, int y, bool exact) const;
  uint64_t tim_hash(uint32_t ni, int x, int y) const;
  std::string tim_cause(uint32_t a, uint32_t b) const;
  const CV &cv_;
  int nx_ = 0, ny_ = 0;
  std::vector<N> nodes_;                 // sorted by id
  std::vector<uint32_t> tile_start_;     // per pos: range of tile_nodes_
  std::vector<uint32_t> tile_nodes_;
  std::vector<uint8_t> inv_;             // per node: has an inverter
  std::vector<uint64_t> blk_;            // per tile x * ny + y
};

} // namespace qcv::tile
