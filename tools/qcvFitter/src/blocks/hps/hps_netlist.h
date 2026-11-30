// F2c: the soc_system cell in a netlist from Yosys (docs/hps.md 5).
//
// Two of the stub's outputs cannot reach the fabric as they are:
//
// - f2h_sdramN_waitrequest is the complement of the routed HPS output
//   (CMD_READY; the generated HDL has waitrequest = ~cmd_ready). The reader
//   rewrites W = waitrequest, read by the design's logic, into
//       u_soc.waitrequest -> W -> MISTRAL_NOT <cell>$<port>$not -> R    (R = cmd_ready, the routed net)
//       R -> MISTRAL_NOT <cell>$<port>$inv -> W'                       (W' = waitrequest again)
//   with every former reader of W reading W'. The function is unchanged
//   (W' = NOT NOT W). The first NOT is the port inverter: it is the form unfit
//   writes, so asm, drc and the round trip see the same netlist either way;
//   it belongs to the soc_system block (prepack role notK) and is never a LUT.
//   The second is an ordinary inverter, which prepack folds into the LUT
//   masks of the readers (or packs as a LUT where it cannot).
// - h2f_reset_reset_n leaves the HPS only on a clock-mux input (S2F_CLK_R.0 ->
//   CMUXHG/CMUXHR(89,35) PLLIN.0). The reader puts a MISTRAL_CLKBUF
//   <cell>$h2f_reset$clkbuf between it and its readers; the clock step
//   places that buffer on the right-edge mux.
//
// A netlist already in this form (unfit's, or one rewritten before) is left
// alone, so the rewrite is idempotent. It is called by read_yosys_json, so
// every stage sees the same netlist and the same hash.
#pragma once
#include "netlist/netlist.h"

#include <string>
#include <vector>

namespace qcv {
namespace hps {

// Applied by the Yosys JSON reader before Netlist::finalize() (sinks are not
// built yet). Appends one line per change to `notes`.
void rewrite_netlist(Netlist &nl, std::vector<std::string> &notes);

// The soc_system cell of a finalized netlist, or -1 (error text if two).
int32_t find_soc_cell(const Netlist &nl, std::string *err = nullptr);
// The port inverter of f2h_sdram<k>_waitrequest (k = 0, 1): the MISTRAL_NOT
// that is the only reader of the cell's waitrequest net; -1 if none.
int32_t port_inverter(const Netlist &nl, uint32_t soc, int k);
// The pad cells (MISTRAL_IB/OB/IO) whose data side is a memory_* bit of the
// soc_system cell: the DDR3 pads, which the shell configures.
std::vector<uint32_t> ddr_pads(const Netlist &nl, uint32_t soc);

// Where the recorded shells live: $QCV_SRC/shell, else tools/qcvFitter/shell
// beside the binary's build directory ("" if neither can be found).
std::string default_shell_dir();
// The first *.shell file in a directory (by name), "" if none.
std::string first_shell_in(const std::string &dir);

} // namespace hps
} // namespace qcv
