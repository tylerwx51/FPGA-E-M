// asm: netlist + .pack + .place + .route (+ .bits side file) -> configured
// device -> uncompressed .rbf. Encodes ALMs (masks permuted to the pins the
// .route chose), LAB control lines, routing muxes along every net's tree,
// I/O pads and their options, clock buffers, and opaque blocks' raw
// settings, starting from the device defaults (Mistral's clear() plus the
// constant bits of devextra.h). Design and decisions: docs/asm.md.
#pragma once
#include "asm/unfit.h"
#include "constraints/constraints.h"
#include "device/device.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "formats/route.h"
#include "netlist/netlist.h"

#include <string>
#include <vector>

namespace qcv {

struct AsmOptions {
  const Qsf *qsf = nullptr;         // pad I/O standards and locations to check against
  std::string shell;                // HPS/DDR shell image file (H1, docs/hps.md)
  std::string shell_text;           // H1: the shell image's contents instead of a file (unfit's self-check)
  std::string qsys;                 // H1: the design's .qsys, checked against the shell's provenance
  bool verify = true;               // decode every encoded LAB again and compare with the logic
  bool use_hints = true;            // apply x.h.* / x.dc.* hints (off: canonical choices only)
};

struct AsmStats {
  size_t labs = 0, alms = 0, nets = 0, links = 0, pads = 0, clkbufs = 0, opaque = 0, hints = 0;
  size_t xreg_checked = 0; // ALMs whose prepack x.reg was checked against the cells (INT)
};

struct AsmResult {
  AsmStats stats;
  std::vector<std::string> errors;   // the bitstream is not trustworthy if non-empty
  std::vector<std::string> warnings;
};

// Configures `cv` (cleared first). `bits` may be null (no opaque blocks).
AsmResult assemble(CV &cv, const Netlist &nl, const PackedNetlist &pk, const PlaceFile &pl, const RouteFile &rt,
                   const BitsFile *bits, const AsmOptions &opt);

// Writes an uncompressed .rbf of a configured device.
std::vector<uint8_t> save_rbf(CV &cv);

// Sets a block mux from its text value (as bmux_value_text writes it).
bool set_bmux_text(CV &cv, block_type_t bt, pos_t pos, CV::bmux_type_t mux, int midx, const std::string &value);
bool bmux_from_name(const std::string &name, CV::bmux_type_t &out);

} // namespace qcv
