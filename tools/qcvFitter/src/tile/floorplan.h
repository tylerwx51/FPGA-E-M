// D2 floorplanner (docs/tiles.md section 2): gives every instance of each
// kept module a region, groups the regions into translation classes checked
// with tile::RegionCheck (G2's rule), and leaves the rest of the device to the
// glue.
//
// Nothing here knows fdtd2d. For each kept module with root instances:
//   - needs: ALMs, MLAB memory LABs, M10K and DSP blocks of its module pack;
//   - anchor: the scarcest hard block it uses (DSP, else M10K, else none);
//     a tile holds k anchor blocks of one anchor column (k = the module's
//     count), so its height is k block heights (LAB-only modules: 4 rows,
//     the routing graph's vertical period);
//   - bands: per span of an anchor column (a run of evenly spaced blocks),
//     the x range between neighbouring anchor columns, split to balance LAB
//     columns, its outer edges trimmed while slots of the span do not
//     translate (the I/O edge, the HPS);
//   - width: the narrowest range around the anchor column, inside its band,
//     whose LAB tiles hold the module at the fill target in every slot of the
//     span (the whole band, and a fill above the target, when none does);
//   - slots: consecutive tiles along the anchor column; classes by the region
//     check against each class's first member (shift (0, dy));
//   - selection: slots in snake order (up one band, down the next), slots of
//     one-member classes dropped first, then slots from the end; instances
//     (in instance-path order, numbers compared as numbers) take the slots in
//     that order, so instances k and k+1 sit next to each other. Instances
//     beyond the slots are fitted with the glue ("flat").
//   - glue: the device minus every tile, as rectangles.
#pragma once

#include "device/device.h"
#include "formats/common.h"
#include "formats/pack.h"
#include "netlist/netlist.h"
#include "tile/region_check.h"

#include <cstdint>
#include <string>
#include <vector>

namespace qcv::tile {

struct ModuleNeed {
  int32_t module = -1;        // Netlist::modules index
  std::string name;
  uint64_t hash = 0;
  size_t alms = 0, mlab_labs = 0, mlab_alms = 0, m10k = 0, dsp = 0, chains = 0, max_chain = 0, other_blocks = 0;
  size_t port_bits = 0;
  std::vector<int32_t> instances; // root ModInstance indices, instance-path order
};
ModuleNeed module_need(const Netlist &nl, int32_t module, const PackedNetlist &pack);

struct FpClass {
  int id = 0;
  int module = 0;             // index into Floorplan::modules
  Rect rep;                   // region of the first member (the one the tile is fitted in)
  std::vector<int> members;   // indices into Floorplan::insts, rep first
  bool clk_exact = true;      // clock tap sources at the same positions in every member
  int tim_diff = 0, tim_nodes = 0; // delay data differing (largest over members)
};

struct FpInst {
  std::string path;
  int32_t modinst = -1;       // Netlist::modinsts index
  int module = 0;             // index into Floorplan::modules
  int cls = -1;               // -1 = not tiled (fitted with the glue)
  Rect rect{0, 0, 0, 0};
  int dy = 0;                 // shift from the class representative
};

struct FpModule {
  ModuleNeed need;
  std::string anchor;         // DSP, M10K or LAB
  int height = 0;
  double fill_target = 0, fill_max = 0; // ALM fill of the tiles' LAB slots (largest)
  int labs_min = 0, labs_max = 0;
  size_t slots = 0;           // candidate slots found
};

struct FloorOptions {
  double fill = 0.9;          // target ALM fill of a tile's LAB slots
  std::vector<std::string> only; // module names to tile (empty: every kept module with instances)
  int max_tiles = -1;         // per module, at most this many tiles (-1: as many as slots allow)
  int min_instances = 2;      // modules with fewer root instances are left to the glue
  int min_rows = 4;           // tiles at least this tall (more anchor blocks per tile than the module uses);
                              // 4 = the routing graph's vertical period: thinner regions lose most wires to the edge
  bool verbose = true;
};

struct Floorplan {
  std::string netlist;        // design hash
  std::string device = DEFAULT_MODEL;
  std::vector<FpModule> modules;
  std::vector<FpClass> classes;
  std::vector<FpInst> insts;
  std::vector<Rect> glue;     // the rest of the device (inclusive rectangles)
  std::vector<std::string> notes;
  double secs = 0;

  std::string text() const;   // human-readable summary
  // Key of the tile rectangles (all modules): part of a tile fit's cache key,
  // since boundary pins avoid other tiles' regions.
  std::string layout_key() const;
};

Floorplan make_floorplan(const Device &dev, const RegionCheck &rc, const Netlist &nl,
                         const std::vector<std::pair<int32_t, const PackedNetlist *>> &module_packs,
                         const FloorOptions &o);

// Recomputes Floorplan::glue from the tiled instances (cls >= 0), e.g. after
// classes whose tile did not fit were given back to the glue.
void set_glue(Floorplan &f, int width, int height);

// After reading a floorplan: finds each instance in the netlist by path and
// checks the modules' hashes (throws when the netlist does not match).
void bind_floorplan(Floorplan &f, const Netlist &nl);

// File (docs/tiles.md 2.4): line-oriented, like the stage files.
std::string write_floorplan(const Floorplan &f);
Floorplan read_floorplan(const std::string &path);
Floorplan parse_floorplan(std::string_view text, const std::string &file);
// A picture of the device: block columns, tiles coloured by class, glue.
std::string floorplan_svg(const Device &dev, const Floorplan &f);

// Device resources in a rectangle (tiles whose position is inside).
struct RectRes {
  int labs = 0, mlabs = 0, m10k = 0, dsp = 0;
};
RectRes rect_resources(const Device &dev, const Rect &r);

// Compares instance paths with embedded numbers by value ("g[2]" < "g[10]").
bool path_less(const std::string &a, const std::string &b);

} // namespace qcv::tile
