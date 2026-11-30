// Pads and clock buffers beyond plain in/out, for prepack (work package F2a,
// docs/flow.md section 8). Everything here copies what Quartus's own
// bitstream of the same design does (decoded by unfit, docs/bitsim.md 3):
//
//   output register  a MISTRAL_FF whose only sink is an output pad that the
//                    .qsf gives FAST_OUTPUT_REGISTER ON, with no clear, load
//                    or enable, goes into the pad (role ff.out): the pad gets
//                    Quartus's DQS16 settings (OUTREG_OUTPUT_SEL = SEL_SDR,
//                    ...), its data arrives on the pad's DATAOUT path, its
//                    clock on the pad's CLKOUT.0
//   open drain       Yosys writes `assign pin = x ? 1'b0 : 1'bz` as a $_TBUF_
//                    (A = 0, E = x) in front of a MISTRAL_IO with OE = 1. The
//                    pair becomes one open-drain pad (role tbuf):
//                    USE_OPEN_DRAIN = 1 and the DATAOUT inverter set, with x
//                    routed to DATAOUT, as Quartus encodes the I2C pins
//   PLL outputs      a PLL output reaches the fabric only through a clock mux
//                    (PLLCOUT -> PLLIN is dedicated). An output net no
//                    MISTRAL_CLKBUF reads (fdtd2d's HDMI_TX_CLK) gets a clock
//                    buffer of its own without a cell: block <net>$gbuf,
//                    role x.net=<net>, the same net on both sides
#pragma once

#include "formats/pack.h"
#include "netlist/netlist.h"

#include <map>
#include <string>
#include <vector>

namespace qcv {
struct Qsf;
}

namespace qcv::flow {

// The DQS16/GPIO keys of a pad with an SDR output register, and of an open-
// drain pad, exactly as unfit writes them for Quartus's fdtd2d pads.
const KeyValues &oreg_pad_keys();
const KeyValues &open_drain_pad_keys();

struct PadPack {
  std::map<uint32_t, KeyValues> pad_roles; // pad cell -> roles to add (ff.out, tbuf, x.*)
  std::vector<uint32_t> taken;             // cells now inside a pad block (FFs, $_TBUF_s)
  std::vector<PackedBlock> blocks;         // cell-less clock buffers for PLL outputs
  std::vector<std::string> notes, errors;
};

// `qsf` may be null (no output registers then).
PadPack prepack_pads(const Netlist &nl, const Qsf *qsf);

// Implicit clock buffer: the net a cell-less buffer carries ("" if B is none).
std::string implicit_buf_net(const PackedBlock &B);

} // namespace qcv::flow
