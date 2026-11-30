// Design D inside `qcvfitter build --tiles` (docs/tiles.md 5): the steps
// before placement (pack, floorplan, tile fits from the cache or in
// subprocesses, stamping) and the routing step that replaces build's router.
#pragma once

#include "tile/tile.h"

#include <string>
#include <vector>

namespace qcv::tile {

struct BuildOptions {
  std::string cache;          // tile cache directory (default: <outdir>/tiles)
  std::string self;           // the qcvfitter binary, for tile-fit subprocesses
  FloorOptions floor;
  TileFitOptions fit;
  int jobs = 4;               // tile fits in parallel (subprocesses, one thread each)
  bool glue_local = true;     // prepack --local for the glue (build's default)
  int module_local = -1;      // and for kept modules: -1 as the glue (dense packing broke the LAB input limit of a chain LAB)
  int threads = 4;
  int max_iters = 500;        // glue router
};

// Writes P.pack, P.pack.modules/, P.floorplan, P.floorplan.svg, P.fixed.place
// (stamped objects locked, the glue's default region), P.tiles.txt (per class:
// cache hit or fit, times, results). Returns 0, or the step's failure code.
int prepare(const std::string &json, const std::string &qsf, const std::string &P, const BuildOptions &o);

// Routes P.pack + P.place with the stamped tiles locked: writes P.route,
// checks it with the independent checker. Returns 0 when routed and checked.
int route(const std::string &json, const std::string &P, const BuildOptions &o);

// Parses build's --tile-* options; false if `a` is not one.
bool parse_option(const std::string &a, const std::string &value, BuildOptions &o);

} // namespace qcv::tile
