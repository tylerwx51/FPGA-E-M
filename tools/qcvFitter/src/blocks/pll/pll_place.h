// B4: where an FPLL can go and how it connects, from Mistral's dedicated
// connection (p2p) tables and routing graph. For prepack, the placer and asm.
#pragma once
#include "asm/periph.h"
#include "device/device.h"

#include <string>
#include <vector>

namespace qcv {
namespace pll {

// FPLL sites of the device, in Mistral's order.
std::vector<pos_t> sites(const CV &cv);

// A reference input: the pad GPIO(x, y).z reaches FPLL `fpll` on CLKIN.n.
struct RefInput {
  pos_t fpll;
  int clkin;
};
// Every FPLL (and input) a pad reaches through its dedicated clock path.
std::vector<RefInput> ref_inputs(const Periph &ph, pos_t gpio, int z);
// The pad on CLKIN.n of an FPLL (false if none).
bool ref_pad(const Periph &ph, pos_t fpll, int n, pos_t &gpio, int &z);

// An output path: counter C`c` of the FPLL drives input PLLIN.`pllin` of
// clock mux `bt` at `cmux` (dedicated, no routing).
struct OutPath {
  int c;
  block_type_t bt;
  pos_t cmux;
  int pllin;
};
std::vector<OutPath> out_paths(const Periph &ph, pos_t fpll);
// Counter of `fpll` that drives a clock mux's PLLIN pin; -1 if none.
int counter_of(const Periph &ph, pos_t fpll, pnode_t pllin);

// Feedback (normal mode, global clock feedback): the M counter output enters
// global clock mux `bt` at `cmux` on PLLMIN.j, which PLL_FEEDBACK_ENABLE_j
// (= PLL_MCNT0) puts on the clock network; the network brings it back to the
// FPLL's FBCLK_IN_L0 or FBCLK_IN_R0 through ordinary routing nodes.
struct Feedback {
  block_type_t bt;
  pos_t cmux;
  int j;
  std::string mux;  // "PLL_FEEDBACK_ENABLE_<j>"
};
bool feedback_mux(const Periph &ph, pos_t fpll, Feedback &fb);
// The shortest clock-network path from the feedback mux's CLKFBOUT node to
// one of the FPLL's FBCLK_IN pins: nodes root first, parent[i] the index of
// node i's parent (-1 for the root). Empty if none.
struct Path {
  std::vector<rnode_t> nodes;
  std::vector<int> parent;
  pnode_t sink = 0;
};
Path feedback_route(const CV &cv, const Periph &ph, pos_t fpll);

} // namespace pll
} // namespace qcv
