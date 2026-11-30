// B2: MLAB memory legality and packing rule (docs/mlab.md section 5): the
// parts the ALM/LAB model (alm/alm.cc, alm/packreq.cc) and prepack call.
// Kept apart from mlab.h so that the legality library needs only alm.h.
#pragma once
#include "alm/alm.h"

#include <cstdint>
#include <vector>

namespace qcv {
struct Netlist;
namespace mlab {

// ---- legality and packing (docs/mlab.md section 5) ---------------------------------
// HalfReq of an MLAB half (alm.h's convention for kind MLAB): in0 = read
// address bits 0..4 in order, in1 = {A1DATA, write address 0..4, A1EN, CLK1};
// NO_NET for constants. Empty vectors (Quartus validation) = not checked.
void fill_half_req(const Netlist &nl, uint32_t cell, std::vector<int32_t> &in0, std::vector<int32_t> &in1);
// check_alm for an MLAB ALM (req.mlab): halves, registers, pins. `pind`: the
// pin-path data per half check_alm found. Fills res.pin and res.mode.
bool check_alm(const alm::AlmReq &req, const int32_t pind[2], alm::AlmResult &res);
// Adds the write port to the LAB summary of an MLAB ALM (clock line 0 with
// the write enable, the write address and enable as LAB inputs).
void summarize(const alm::AlmReq &req, alm::AlmSummary &s);

// prepack: memory LABs from the netlist's MISTRAL_MLAB cells. Cells share a
// LAB when they share write address, write enable, write clock and read
// address; 20 per LAB, two per ALM in netlist order. A register whose D is a
// cell's read data, on the write clock, without enable, clears or load, goes
// into that ALM (t.ff0 / b.ff1) when `regs`.
struct PackAlm {
  int32_t cell[2] = {-1, -1};
  int32_t rreg[2] = {-1, -1};
};
struct PackGroups {
  std::vector<std::vector<PackAlm>> labs;
  std::vector<uint32_t> regs;  // absorbed registers
};
// `taken`: per cell, registers another block already absorbed (skipped).
PackGroups prepack_groups(const Netlist &nl, bool regs = true, const std::vector<uint8_t> *taken = nullptr);

} // namespace mlab
} // namespace qcv
