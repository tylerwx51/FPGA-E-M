// D3/D4: fitting a kept module inside its region, storing the result relative
// to the region, stamping it at every instance of its translation class, and
// routing the nets between tiles and the glue (docs/tiles.md sections 3-5).
//
// A fitted tile ("TileResult") is the module's placement and routing in the
// class representative's region, written relative to the region's lower left
// corner with module-local names (the module pack's object names, the
// definition netlist's net names):
//   - every net routes only through nodes owned inside the region;
//   - a port net crosses the region edge at one boundary pin (`bpin`): an
//     input port net starts at its pin node (a wire owned in the region with
//     a source outside it), an output port net ends there (a wire with a
//     fanout outside it). The glue router reaches or leaves that node;
//   - clock port nets are not routed in the tile: the global network is the
//     glue's (it differs per clock sector), and the tile keeps their pins
//     (LAB CLKIN lines, block clock inputs) as a net with pins and no nodes.
// Stamping translates placement and routing by the class shift, verifies every
// node, edge, pin and site at the target (they exist by the class's
// definition: a failure is a bug, reported, and that net is left to the glue
// router), and renames: objects and internal nets get the instance path,
// port nets the instance's outer net.
#pragma once

#include "device/device.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "formats/route.h"
#include "netlist/netlist.h"
#include "tile/floorplan.h"

#include <map>
#include <string>
#include <vector>

namespace qcv {
struct Qsf;
namespace route {
struct Context;
}
} // namespace qcv

namespace qcv::tile {

constexpr const char *KERNEL_VERSION = "d3-7"; // bump when the tile fit's result changes for the same inputs

struct TileFitOptions {
  int seed = 1;
  int threads = 1;
  int lab_inputs = 0;         // LAB input limit (0: as build, --lab-inputs)
  int max_iters = 300;        // router iterations
  double period_ps = 10000;   // tile timing: clock period of the module's clock ports
  double budget = 0.3;        // share of the period given to the outside at each boundary
  bool verbose = true;
  std::string key() const;    // the options that change the result (part of the cache key)
};

struct TileResult {
  std::string module;
  uint64_t module_hash = 0;
  std::string key;            // cache key
  int cls = -1;
  Rect rect{0, 0, 0, 0};      // absolute region the tile was fitted in
  PlaceFile place;            // relative to (rect.x0, rect.y0), module-local object names
  RouteFile route;            // relative; module-local net names; bpins; clock nets with pins only
  std::vector<std::string> clock_nets; // local names of the clock nets (pins only)
  std::map<std::string, std::string> info; // report numbers (times, nodes, slack)
  bool ok = false;
  std::string error;
};

// Fits `def` (a kept module's definition netlist) with its module pack in
// `rect`. members_dy: shifts of the class's other members (the boundary pins
// must work at each); others: every other tile's region, which a boundary
// pin's outside neighbour should avoid.
TileResult fit_tile(Device &dev, route::Context &ctx, const Netlist &def, const PackedNetlist &mpack, const Rect &rect,
                    const std::vector<int> &members_dy, const std::vector<Rect> &others, const TileFitOptions &o);

void write_tile(const std::string &dir, const TileResult &t);
TileResult read_tile(const std::string &dir); // throws if absent or incomplete

// Cache key of a class's tile: module hash, the representative region, the
// members' shifts, the floorplan's layout, the kernel version and the options.
std::string tile_key(uint64_t module_hash, const Rect &rep, const std::vector<int> &members_dy,
                     const std::string &layout_key, const TileFitOptions &o);

// ---- stamping ------------------------------------------------------------------------------------------

enum class PortRole : uint8_t { INTERNAL, IN, OUT, CLOCK };

struct StampedNet {
  std::string name;           // global net name
  PortRole role = PortRole::INTERNAL;
  RoutedNet net;              // absolute, global name; tree and pins
  Node bpin;                  // IN/OUT: absolute boundary node
  bool verified = true;       // every node, edge and pin exists at the target
};

struct StampReport {
  size_t nodes = 0, edges = 0, pins = 0, sites = 0, nets = 0, objs = 0;
  std::vector<std::string> errors;
};

struct Stamp {
  int inst = -1;              // Floorplan::insts index
  std::vector<Placement> place; // global names, absolute, locked
  std::vector<StampedNet> nets;
  StampReport rep;
};

// Stamps `t` at instance fi (shift (0, fi.dy) from the class representative).
// graph_ok(r) tells whether routing node r exists; fanin(child, parent) whether
// parent is a source of child.
Stamp stamp_tile(const Device &dev, const Netlist &nl, const Netlist &def, const TileResult &t, const FpInst &fi,
                 int fi_index, const struct route::Context &ctx);

// ---- design pack, glue routing -----------------------------------------------------------------------

// Whole-design pack: the glue packed with glue_local, each kept module packed
// once with module_local and replicated (prepack_modules' naming).
struct DesignPack {
  PackedNetlist whole;
  std::vector<std::pair<int32_t, PackedNetlist>> modules; // module index, module-local pack
  std::string text;
};
DesignPack pack_design(const Netlist &nl, const Qsf *qsf, bool glue_local, bool module_local);

struct GlueResult {
  bool ok = false;
  RouteFile route;            // the whole design's routing
  RouteFile reference;        // roots and pins of every net, for the independent check
  size_t glue_nets = 0, tile_nets = 0, boundary_nets = 0, repaired = 0, nodes = 0, glue_nodes = 0;
  int iterations = 0;
  double secs = 0;
  std::vector<std::string> problems;
};
// Routes the nets the stamps do not hold (glue nets, the glue part of port
// nets, clocks, nets whose stamp failed verification) around the stamped
// trees, and merges everything into one .route.
GlueResult route_glue(const Device &dev, route::Context &ctx, const Netlist &nl, const PackedNetlist &pk,
                      const PlaceFile &pl, const Floorplan &fp, std::vector<Stamp> &stamps, int threads, int max_iters,
                      bool verbose);

} // namespace qcv::tile
