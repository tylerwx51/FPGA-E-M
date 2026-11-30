// D1 per-module prepack (docs/modules.md section 4).
//
// A netlist read from the hierarchical Yosys flow (synth/run.sh, QCV_HIER=1)
// lists its kept modules and their instances (Netlist::modules, modinsts).
// prepack_modules() packs each kept module once, from its definition netlist,
// and replicates that packing to every instance, so all instances have the
// same ALMs, chains, MLAB groups and blocks up to naming. The glue (every cell
// outside kept instances) is packed on its own. Module ports are a hard
// boundary: the packer sees each port net as a top-level port on both sides,
// so nothing is absorbed or paired across it (an inverter on a port stays a
// LUT, a register on a port stays in the module that holds it, a DSP absorbs
// only registers on its own side).
#pragma once

#include "prepack/prepack.h"

#include <vector>

namespace qcv {

struct ModulePack {
  int32_t module = -1;     // Netlist::modules index
  PackedNetlist pack;      // module-local names; header netlist = module hash
  PrepackStats st;
  std::vector<int32_t> instances; // root instances (Netlist::modinsts) it was replicated to
};

struct HierPack {
  PackedNetlist whole;           // the whole design, global names, header netlist = Netlist::hash
  std::vector<ModulePack> modules;
  PrepackStats glue;             // the glue on its own
  size_t glue_alms = 0, module_alms = 0, cells = 0;
  std::string text() const;      // summary lines
};

// Units are the root kept instances (those in the top module); kept modules
// nested in them are packed as part of them. Throws if an instance has a port
// bit tied to a constant (synth/hier.py ties gives every such bit a driver).
HierPack prepack_modules(const Netlist &nl, const PrepackOptions &opt);

// The cells of nl with the given marks as a netlist of its own: same cell and
// net names; nets that also touch unmarked cells become top-level ports
// (input when driven outside, output otherwise), like the original ports.
Netlist extract_cells(const Netlist &nl, const std::vector<uint8_t> &mark, const std::string &top);

// Maps a module-local pack to an instance: object and cell names get the
// instance path prefix, nets map through ModInstance::nets.
PackedNetlist replicate_pack(const Netlist &nl, const Netlist &def, const PackedNetlist &local, int32_t inst);

// Per-module pack file: local names, header netlist = module hash, plus
// meta lines (module name, instances). Port nets keep their local names;
// the instance's port map gives the global net (write_port_map).
std::string write_module_pack(const Netlist &nl, const ModulePack &mp);
// "inst <path>" then "port <local net> <global net>" per port bit.
std::string write_port_map(const Netlist &nl, int32_t module);

} // namespace qcv
