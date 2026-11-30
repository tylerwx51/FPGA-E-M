// ALMs of a .pack as legality requirements: the bridge between netlist cells
// (and prepack's inverter folding) and the model in alm.h. Prepack builds its
// ALMs as ProtoAlm; the placer reads a .pack and gets the same AlmReq and
// AlmSummary back with load_pack_reqs().
//
// Conventions of the .pack written by prepack (docs/alm.md, "Pack keys"):
//   t.mask/t.in  always written for a half with a LUT, adder or route-through.
//                LUT: mask over the listed inputs (support only, LSB = input
//                value 0). lut6: 64-bit mask, six inputs. Adder: LUT0 in bits
//                0-15, LUT1 in bits 16-31, inputs A,B,C,D0,D1 ("-" unused).
//                A mask and inputs without a cell = route-through LUT.
//   x.reg=XXXX   per register slot t.ff0 t.ff1 b.ff0 b.ff1: L = D from the
//                half's LUT/adder output, P = D from the E/F pin path, - empty.
//   x.tout/x.bout  net the half's output drives when it is not the cell's own
//                output (an inverter folded into the LUT on its output side).
//   absorbed=    MISTRAL_NOT cells folded into masks or control inversions.
//                A pin driven by an absorbed NOT reads the NOT's input,
//                inverted (control pins: inverted polarity on the LAB line).
#pragma once

#include "alm/alm.h"
#include "formats/pack.h"
#include "netlist/netlist.h"

#include <cstdint>
#include <vector>

namespace qcv::alm {

struct NetCtx {
  const Netlist &nl;
  std::vector<int32_t> not_in;       // per net: input of the absorbed NOT driving it, else -1
  std::vector<uint8_t> global;       // per net: a clock-network signal (port, CLKBUF, black box)
  std::vector<uint8_t> to_port;      // per net: feeds a top-level output
  std::vector<uint8_t> absorbed;     // per cell: an absorbed NOT
  std::vector<int32_t> driver_cell;  // per net: driving cell or -1
  std::vector<uint8_t> share_net;    // per net: driven by an absorbed share-out LUT (unfit's shared
                                     // arithmetic): an ALM-internal chain like the carry, never a pin

  explicit NetCtx(const Netlist &n);
  void absorb_not(uint32_t cell);
  // Base net behind absorbed NOTs; flips `inv` once per NOT.
  int32_t resolve(int32_t net, bool &inv) const;
  // Sink pins that physically read the net: its sinks, with absorbed NOTs
  // replaced by their own physical sinks.
  void phys_sinks(int32_t net, std::vector<uint32_t> &out) const;
  bool has_phys_sinks(int32_t net, const int32_t *ignore_cells = nullptr, int n_ignore = 0) const;
  // Control signal of a FF pin (CLK, ENA, ACLR, SCLR, SLOAD) with Yosys
  // semantics: ACLR is active low, the others active high.
  Sig ctl(uint32_t ff, const char *port) const;
};

struct ProtoHalf {
  int32_t cell = -1;        // LUT/NOT/ARITH/MLAB cell, -1 if none
  bool rt = false;          // route-through LUT (no cell)
  uint64_t mask = 0;        // see the header comment
  std::vector<int32_t> in;  // LUT: inputs (nets); ARITH: A,B,C,D0,D1 (-1 unused)
  int32_t out = -1;         // net the half drives (cell output, or the folded NOT's output)
  bool empty() const { return cell < 0 && !rt; }
};

struct ProtoAlm {
  bool lut6 = false;
  ProtoHalf h[2];
  int32_t ff[4] = {-1, -1, -1, -1};
  bool ffpin[4] = {false, false, false, false};
  std::vector<uint32_t> absorbed;
};

// The legality requirement of an ALM.
AlmReq make_req(const NetCtx &ctx, const ProtoAlm &a);

// .pack <-> ProtoAlm.
void proto_to_pack(const NetCtx &ctx, const ProtoAlm &a, PackedAlm &out);
ProtoAlm proto_from_pack(const NetCtx &ctx, const PackedAlm &p); // throws Error on unknown names

// Marks every absorbed NOT of the .pack in ctx.
void absorb_from_pack(NetCtx &ctx, const PackedNetlist &p);

// Every ALM of a .pack as requirement and LAB summary, in file order. MLAB
// ALMs get the index of their `lab mlab` line as group. `bad` lists ALMs the
// model rejects ("name: reason"); their summary is empty.
struct PackReqs {
  std::vector<AlmReq> req;
  std::vector<AlmSummary> sum;
  std::vector<std::string> bad;
  std::vector<std::string> trusted; // trust_decoded: rejected ALMs given a trusted_summary instead
};
// trust_decoded (packs from unfit, whose ALMs Quartus built and validate_rbf
// accepts): an ALM the model rejects gets alm::trusted_summary and is listed in
// `trusted` rather than `bad`, when its controls fit.
PackReqs load_pack_reqs(const Netlist &nl, const PackedNetlist &p, bool trust_decoded = false);

// Evaluates a mask: bit i of `vals` is input i.
inline int mask_eval(uint64_t mask, uint32_t vals) { return int(mask >> vals & 1); }

} // namespace qcv::alm
