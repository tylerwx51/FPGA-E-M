// Physical endpoints of a placed design (work package INT, docs/flow.md).
//
// Between placement and routing, something must decide which physical port
// carries which net: which ALM output (FFx0, FFx1, FFx1L) a LUT or register
// leaves on, which ALM input pin a LUT input or a register's pin-path data
// arrives on, which LAB-wide line (CLKIN, DATAIN, ACLR) carries each clock,
// enable, clear and load, and how pads and clock buffers connect. The router
// then only finds wires between fixed ports, and the assembler, which reads
// the same ports back from the .route pin lines, encodes exactly that.
//
// The choices follow docs/asm.md section 3 (what the bits can express):
//   ALM pins        alm::check_alm's pin assignment for the .pack's ALM
//   ALM outputs     ff0 on FFx0, ff1 on FFx1 (+ FFx1L), the LUT/adder output
//                   on the first of FFx0, FFx1 its registers leave free
//   LAB lines       a small search over the legal assignments (clock nets
//                   on CLKIN or DATAIN.0/1, enables on DATAIN.2/3/0 by clock
//                   line, sync clear on DATAIN.3/1, load on DATAIN.2/1,
//                   async clears on ACLR.j or DATAIN.3/2, a line-0 clear
//                   only when every register of the LAB has a clear)
//   pads            input data on the pad's DATAIN.0, output data on
//                   DATAOUT.0 (or the HMC bypass port in front of it)
//   clock buffers   the pad behind a dedicated clock input as a pin line
//                   without nodes (CMUX..:CLKPIN.n); the buffer's output tree
//                   rooted at the clock mux output CLKOUT.k
#pragma once

#include "formats/pack.h"
#include "formats/place.h"
#include "formats/route.h"

#include <map>
#include <string>
#include <vector>

namespace qcv {
class Device;
class Netlist;
} // namespace qcv

namespace qcv::flow {

struct PhysStats {
  size_t alms = 0, labs = 0, pads = 0, clkbufs = 0, nets = 0, roots = 0, pins = 0, dedicated = 0;
  size_t din_lines = 0, clkin_lines = 0, aclr_lines = 0;
  size_t pads_oreg = 0, pads_od = 0, m10k = 0, dsp = 0, plls = 0, ctrl = 0; // F2a
  size_t mlabs = 0, hps = 0, hps_in = 0, hps_out = 0, hps_clk = 0;        // F2c
};

struct PhysResult {
  // One net per netlist net that needs routing: roots as node lines with
  // parent -1, sinks as pin lines. Nets whose only sinks are dedicated
  // connections (no routing node) are written locked, with their pin lines.
  RouteFile endpoints;
  // ALM input pins the router may exchange: pin -> every pin that may carry
  // its net instead (itself first). Pins absent here are fixed. Two pins are
  // exchangeable when the nets on them are read by the same functions of the
  // ALM (top/bottom LUT, 6-LUT, top/bottom register pin path) and both pins
  // are legal for all of them (docs/asm.md section 3); free legal pins join.
  // Adder ALMs and nets on two pins of one ALM stay fixed.
  std::map<pnode_t, std::vector<pnode_t>> groups;
  std::vector<std::string> errors, warnings;
  PhysStats stats;
};

// A PLL's feedback is a route of no netlist net (docs/pll.md 5): it is
// written as net "$pllfb:<pll block>", root the feedback mux's CLKFBOUT
// line, sink the FPLL's FBCLK_IN pin. asm and drc accept these by name.
std::string feedback_net_name(const std::string &pll_block);
bool is_feedback_net(const std::string &route_net_name);

PhysResult physical_endpoints(const Device &dev, const Netlist &nl, const PackedNetlist &pk, const PlaceFile &pl);

// The clock step of `build` (after placement, which skips these blocks):
// each FPLL on a site its reference pad reaches with a feedback path; each
// clock buffer on a global clock mux output: a pad's through a dedicated
// clock input (CLKPIN), a PLL output's through the mux's PLLIN from a free
// counter (recorded as x.pllin), a clock from logic through a routed CLKIN.
// Sets the .pack block's type to the mux's type. Returns a description of
// each move; errors when something has no free legal site.
std::vector<std::string> place_clock_buffers(const Device &dev, const Netlist &nl, PackedNetlist &pk, PlaceFile &pl,
                                             std::vector<std::string> &errors);

} // namespace qcv::flow
