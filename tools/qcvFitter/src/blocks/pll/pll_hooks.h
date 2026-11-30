// B4 hooks called from the shared stages (src/asm/asm.cc, src/asm/unfit.cc).
#pragma once
#include "asm/lnetlist.h"
#include "asm/unfit.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "netlist/netlist.h"

#include <map>
#include <string>
#include <unordered_map>
#include <vector>

namespace qcv {
namespace pll {

// asm: configures the FPLL of a non-opaque block `B` (role pll=<altera_pll
// cell>) placed on FPLL site `s`: solves the cell's parameters, finds the
// reference input from the refclk pad's site, each output's counter from
// the block's x.pll.c<i> key or the output net's clock-mux PLLIN pin line,
// writes the FPLL, the feedback enable and the aux bit. Errors are appended.
void asm_block(CV &cv, const Netlist &nl, const PackedNetlist &pk, const PackedBlock &B, const Site &s,
               const std::map<std::string, Site> &site_of, const std::unordered_map<pnode_t, int32_t> &pin_net,
               std::vector<std::string> &errors);

// unfit: turns each opaque FPLL block that decode() understands into an
// altera_pll cell with parameters (block FPLL pll=<cell> x.pll.c<i>=<counter>
// plus hints), takes the feedback enable and the aux bit out of the clock
// mux's and FPLL(0,73)'s raw settings, and connects the reference pad.
// Called after the opaque blocks are made and before the routes are written.
// The reference frequency is not in the bitstream: 50 MHz (every DE10-Nano
// FPGA clock pin) unless QCV_PLL_REF_MHZ says otherwise.
void unfit_hook(const CV &cv, LNetlist &NL, PackedNetlist &PK, PlaceFile &PL, BitsFile &BF, UnfitStats &st);

} // namespace pll
} // namespace qcv
