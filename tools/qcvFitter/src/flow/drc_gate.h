// The gate a bitstream must pass before it may be loaded on the board
// (`qcvfitter drc`, work package INT). Rules and their evidence: docs/flow.md
// section 4. Each rule reports how much it checked and every violation; a
// rule that cannot run (input missing) says so, and counts as failed unless
// the caller allows it.
#pragma once

#include "constraints/constraints.h"
#include "formats/route.h"

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace qcv {
class Device;
class Netlist;
} // namespace qcv

namespace qcv::flow {

struct DrcRule {
  std::string id, title;
  bool ran = false;
  std::string not_run; // why it did not run
  size_t checked = 0;
  std::vector<std::string> errors;
  std::vector<std::string> notes;
};

struct DrcInput {
  std::vector<uint8_t> rbf;
  const Qsf *qsf = nullptr;
  std::map<std::string, std::string> extra_locations; // port bit -> ball (Quartus .pin file), in addition to the .qsf
  const Netlist *netlist = nullptr;                   // port directions
  const RouteFile *route = nullptr;
  std::string sta_text;                               // contents of a .sta file
  bool allow_timing_fail = false;
  bool compressed_ok = false;                         // reference files from Quartus: skip the re-serialisation
  std::string shell_path;                             // F2c: the recorded HPS/DDR shell of a soc_system design
};

// The board's pins that something on the DE10-Nano drives (oscillators, keys,
// switches, the HDMI transmitter's interrupt): ball -> signal name.
const std::map<std::string, std::string> &board_driven_pins();

std::vector<DrcRule> run_drc(Device &dev, const DrcInput &in);

// F2a block rules (flow/drc_blocks.cc), run by run_drc on the loaded device:
//   D12 every M10K, DSP, FPLL and CTRL block decodes into cells (no setting
//       outside the decoders' model) and the blocks match the netlist's cells
//   D13 every clock input of a block (LAB, M10K, DSP global, I/O register,
//       PLL feedback) is fed by a global clock network (a clock mux output)
//   D14 every FPLL setting is one docs/pll.md lists as computed, fitted or
//       copied, the PLL implements the netlist's altera_pll request, and every
//       counter a clock mux takes is enabled
void drc_blocks(Device &dev, const DrcInput &in, std::vector<DrcRule> &rules);

// F2c HPS rules (flow/drc_hps.cc), run by run_drc:
//   D15 the shell-owned bits equal the recorded shell, and unfit's shell of
//       the bitstream has its key; without soc_system, the blank state
//   D16 every soc_system input routed or tied as the netlist says, generated
//       ties and RIGHT_CLOCK_SEL as the netlist requires, outputs with the
//       right polarity, port clocks from a global clock mux
//   D17 no routing into shell-owned inputs, pads or blocks
void drc_hps(Device &dev, const DrcInput &in, std::vector<DrcRule> &rules);

// Ball -> port name from a Quartus .pin file ("name : ball : dir : ...").
std::map<std::string, std::string> read_quartus_pins(const std::string &path);

} // namespace qcv::flow
