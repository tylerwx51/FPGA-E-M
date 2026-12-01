// Prepack (work package K2): netlist cells -> ALMs, carry chains, MLAB
// groups and blocks. No LAB assignment except MLAB memory (lab lines); LAB
// rules are the placer's legality check (alm/alm.h). docs/alm.md.
#pragma once

#include "formats/pack.h"
#include "netlist/netlist.h"

#include <map>
#include <string>

namespace qcv {

struct Qsf;

struct PrepackOptions {
  bool dense = true;       // pair unrelated LUTs and pack unrelated registers (same control set) into free slots
  bool chain_fill = true;  // lone registers may take free register slots of carry-chain ALMs
  bool route_through = true; // register-only ALMs feed one register per half through a route-through LUT
  bool dsp_regs = true;      // B3: DSP blocks absorb product/operand registers and operand inverters (docs/dsp.md)
  const Qsf *qsf = nullptr;  // F2a: FAST_OUTPUT_REGISTER pads take their register (flow/padpack.h)
  // K3b (docs/placer.md 9), local packing: LUTs pair only over nets of at most
  // 16 sinks or with a leftover in their netlist neighbourhood; lone registers
  // go only into ALMs within a few nets of them, never into an unrelated ALM
  // of the same control set; register-only ALMs gather registers by the ALM
  // they connect to. Off: the dense rules above, which pack cells of one
  // engine into ALMs of another (broadcast inputs, netlist order).
  bool local = false;
  // A1 (docs/area.md): `local` for kept modules (D1); -1 = as `local`. Inside one
  // kept module the dense rules cannot glue instances together (each instance is
  // its own unit), so a module may be packed dense while the glue stays local.
  int module_local = -1;
};

struct PrepackStats {
  size_t cells = 0, cells_accounted = 0;
  size_t alm_lut6 = 0, alm_lut2 = 0, alm_lut1 = 0, alm_arith = 0, alm_mlab = 0, alm_reg = 0;
  size_t alms = 0;
  size_t chains = 0, chain_alms = 0;
  std::map<int, size_t> chain_len; // length in ALMs -> chains
  size_t regs = 0, regs_comb = 0, regs_pin_logic = 0, regs_pin_alone = 0, regs_rt = 0;
  size_t not_total = 0, not_sink = 0, not_out = 0, not_kept = 0;
  size_t luts = 0, luts_6 = 0;
  size_t labs_mlab = 0, blocks = 0;
  double secs = 0;
  std::string dsp_text;    // B3: DSP pairing and absorption (dsp::PrepackStats::text)
  std::string pad_text;    // F2a: I/O registers, open-drain pads, PLL output buffers (flow/padpack.h)
  std::string text() const;
};

PackedNetlist prepack(const Netlist &nl, const PrepackOptions &opt, PrepackStats &st);

// Quartus fit report numbers for comparison (0 where absent).
struct FitReportNumbers {
  long alms_needed = 0, alms_used = 0, alms_lut_reg = 0, alms_lut = 0, alms_reg = 0, alms_mem = 0, labs = 0,
       registers = 0, route_through = 0, luts_logic = 0;
  bool ok = false;
};
FitReportNumbers read_fit_report(const std::string &path);

} // namespace qcv
