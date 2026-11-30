// Device model shared by the placer, router, timing and assembler: a thin
// layer over Mistral's CycloneV (the routing graph and block database). It
// adds site lists per block type, ALM slots, the routing nodes at each block
// port, package pins by name, and the text names used in the stage files.
//
// What qfit already does is reused, not rewritten: `cv()` is the Mistral
// model qfit's code takes, so qfit::PhysNetlist::extract (routing trees of a
// loaded bitstream), qfit::Design::decode (LAB logic) and qfit::Router
// (A* over the routing graph) work on it directly; this layer only adds the
// lookups they lack.
#pragma once

#include "cyclonev.h"

#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace qcv {

using CV = mistral::CycloneV;
using rnode_t = CV::rnode_t;
using pnode_t = CV::pnode_t;
using pos_t = CV::pos_t;
using block_type_t = CV::block_type_t;
using port_type_t = CV::port_type_t;

constexpr int ALMS_PER_LAB = 10;
constexpr const char *DEFAULT_MODEL = "5CSEBA6U23I7";

// A placement site: block type, tile, and slot. The slot is the ALM index
// (0..9) for LAB and MLAB, the pad index within the tile for GPIO, and 0 for
// every other block type. In the text formats a site is "BT.x.y.z", e.g.
// "LAB.12.30.3", "GPIO.89.4.1", "M10K.5.10.0".
struct Site {
  block_type_t bt = CV::BNONE;
  int x = 0, y = 0, z = 0;
  bool operator==(const Site &o) const { return bt == o.bt && x == o.x && y == o.y && z == o.z; }
  bool operator!=(const Site &o) const { return !(*this == o); }
  bool operator<(const Site &o) const {
    return bt != o.bt ? bt < o.bt : x != o.x ? x < o.x : y != o.y ? y < o.y : z < o.z;
  }
};

// ---- names (no model needed) ------------------------------------------------
// Block, port and routing-node type names are Mistral's (CV::*_type_names).
bool block_type_from_name(std::string_view s, block_type_t &bt);
bool port_type_from_name(std::string_view s, port_type_t &pt);
bool rnode_type_from_name(std::string_view s, CV::rnode_type_t &t);

// "BT.x.y.z", coordinates relative to (ox, oy). Accepts zero-padded and
// signed numbers on input.
std::string site_name(const Site &s, int ox = 0, int oy = 0);
bool parse_site(std::string_view s, Site &out, int ox = 0, int oy = 0);

// Routing nodes: "TYPE.x.y.z" (Mistral's rn2s without the zero padding).
// A relative name subtracts (ox, oy); parsing adds them back, and fails when
// the result is off the 7-bit coordinate range.
std::string rnode_name(rnode_t rn, int ox = 0, int oy = 0);
bool parse_rnode(std::string_view s, rnode_t &out, int ox = 0, int oy = 0);
// Same with the coordinates left as signed integers (for tile files).
struct RelNode {
  CV::rnode_type_t type;
  int x, y, z;
};
bool parse_rel_rnode(std::string_view s, RelNode &out);

// Block port: "PORT" or "PORT.index", e.g. "A", "DATAIN.2".
struct PortRef {
  port_type_t pt;
  int index = -1;     // pindex; -1 when the port is not indexed
};
std::string port_name(const PortRef &p);
bool parse_port(std::string_view s, PortRef &out);

// ---- device -------------------------------------------------------------------
class Device {
public:
  explicit Device(const std::string &model = DEFAULT_MODEL);
  ~Device();
  Device(const Device &) = delete;
  Device &operator=(const Device &) = delete;

  CV &cv() { return *cv_; }
  const CV &cv() const { return *cv_; }
  const std::string &model() const { return model_; }
  int width() const { return cv_->get_tile_sx(); }
  int height() const { return cv_->get_tile_sy(); }

  // Every site of a block type (LAB and MLAB: one per ALM; GPIO: one per
  // bonded pad of the package). Sorted by (x, y, z).
  const std::vector<Site> &sites(block_type_t bt) const;
  // Tiles holding a block type (one entry per block, z ignored).
  std::vector<pos_t> tiles(block_type_t bt) const;
  // Block types present in at least one tile, with their tile counts.
  std::vector<std::pair<block_type_t, size_t>> block_type_counts() const;
  bool site_exists(const Site &s) const;
  // Block types of a tile (LAB, MLAB, M10K, DSP, plus periphery).
  const std::vector<block_type_t> &tile_blocks(int x, int y) const { return cv_->pos_get_bels(CV::xy2pos(x, y)); }
  // A LAB-capable tile also holds MLAB memory when its type is MLAB.
  bool is_mlab(int x, int y) const;

  // Port node of a site; bindex is the slot for LAB/MLAB ALM ports and GPIO,
  // -1 for block-wide ports such as DATAIN or CLKIN (pass per_slot=false).
  pnode_t pnode(const Site &s, const PortRef &p, bool per_slot = true) const;
  // The routing node behind a block port, 0 if the port has none.
  rnode_t port_rnode(const Site &s, const PortRef &p, bool per_slot = true) const;
  // The block port behind a routing node, 0 if none.
  pnode_t rnode_port(rnode_t rn) const { return cv_->rnode_to_pnode(rn); }
  // All (port, routing node) pairs of the block at (bt, x, y), sorted. The
  // first call builds the index for the whole device (about a second).
  const std::vector<std::pair<pnode_t, rnode_t>> &block_ports(block_type_t bt, int x, int y) const;

  // Package pin by Quartus name ("PIN_V11" or "V11"), nullptr if unknown;
  // and the GPIO site that pin occupies.
  const CV::pin_info_t *pin(std::string_view name) const;
  bool pin_site(std::string_view name, Site &out) const;

private:
  const std::vector<pos_t> *periphery(block_type_t bt) const;
  std::string model_;
  std::unique_ptr<CV> cv_;
  mutable std::unordered_map<int, std::vector<Site>> sites_;
  mutable std::unordered_map<uint64_t, std::vector<std::pair<pnode_t, rnode_t>>> ports_;
  mutable bool ports_built_ = false;
};

} // namespace qcv
