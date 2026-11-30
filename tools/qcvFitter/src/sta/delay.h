// K5 delay model: routing-node delays from Mistral's analog timing model,
// cell delays from a table, and cheap estimates for the placer and router.
//
// Routing. Mistral describes every routing node as a circuit: its driver
// (one of 76 driver models with transistor tables per speed grade and
// temperature), the wire's RC, and the load of every target mux along the
// wire, on or off depending on the configuration. `link()` builds that
// circuit with Mistral's rnode_timing_build_circuit for the current mux
// settings of the CycloneV object and simulates it (AnalogSim), giving the
// delay from the node's input to one target, for a rising and a falling
// input. The input is Mistral's own waveform where it has one (the LAB
// output stage, an I/O buffer, a global clock), else a nominal ramp.
// Results are memoised by a signature of everything the circuit depends on
// (driver, line, target positions, loads, on/off state, the output and the
// input wave), so identical nodes are simulated once; the memo can be
// saved to a cache file. Corner: slow, 1100 mV, 100 C, the part's speed
// grade (I7 -> 7), max delays; hold uses the same simulation's min scale.
//
// Cells. Mistral has no cell timing. `CellTiming` holds the delays used for
// LUTs, adders, registers, I/O and placeholder blocks (docs/sta.md says
// where each number comes from and which were fitted).
//
// Cheap queries for place and route: `node_typical(rn)` (a node's delay with
// one target switched on, no configuration needed, memoised) and
// `estimate(x0, y0, x1, y1)` (a table over tile distance, built from typical
// wire delays).
#pragma once

#include "device/device.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace qcv::sta {

// Delay of one link for a rising and a falling input, max and min scale (ps).
struct LinkDelay {
  int16_t max_r = 0, max_f = 0, min_r = 0, min_f = 0;
  int max() const { return max_r > max_f ? max_r : max_f; }
  int min() const { return min_r < min_f ? min_r : min_f; }
};

// Cell timing at the analysed corner, ps. Defaults: see docs/sta.md.
struct CellTiming {
  // LUT: physical ALM input A, B, C, D, E, F -> LUT output (max, min).
  std::array<int, 6> lut_max{605, 583, 510, 512, 400, 97};
  std::array<int, 6> lut_min{567, 560, 429, 432, 263, 83};
  int lut_internal = 97;       // LUT -> LUT inside one ALM (7-input mux, share-out)
  // Adder bit, logical inputs A B C D0 D1 CI -> CO and -> SO (max).
  std::array<int, 6> arith_co{1082, 1062, 813, 866, 1198, 36};
  std::array<int, 6> arith_so{1342, 1323, 927, 887, 785, 368};
  int carry_lab = 0;           // extra on the carry from one LAB into the next (y-1)
  // Register.
  int ff_tco = 731, ff_tsu = -196, ff_th = 485;  // ff_th fitted (docs/sta.md)
  int ff_pin = 0;              // register pin (E/F) -> register D (packed register)
  int lab_clk = 0;             // LAB CLKIN / DATAIN clock pin -> register clock
  // I/O: pad -> DATAIN.0 (input buffer), DATAOUT.0 -> pad (output buffer).
  int io_in = 700, io_out = 2000;
  // Placeholder for blocks not modelled (M10K, DSP, MLAB memory, PLL, HPS, ...):
  // registered boundaries.
  int opaque_tco = 1000, opaque_tsu = 200, opaque_th = 50;
  // Clock uncertainty added to setup and hold checks (derive_clock_uncertainty).
  int unc_pin = 20, unc_pll = 60;
  // Scale applied to all routing delays (1.0 = Mistral as is; 1.28 fitted
  // to Quartus on the three calibration designs, docs/sta.md).
  double route_scale = 1.28;
  double cell_scale = 1.0;     // scale applied to LUT/adder/register delays

  // "key=value" overrides, e.g. "ff_tco=500,route_scale=1.1"; throws on unknown keys.
  void set(const std::string &kv_list);
  std::string describe() const;
};

// Input waveform of a simulated node.
enum class InWave : uint8_t { RAMP, LAB_COMB_G, LAB_COMB_L, LAB_FF_G, LAB_FF_L, IO, GCLK, RCLK, NONE };

struct DelayStats {
  std::atomic<uint64_t> sims{0}, hits{0}, unsupported{0}, unmatched{0}, p2p{0};
};

class DelayModel {
public:
  // `cv` is the device whose mux settings define the loads; it must stay
  // alive. temp/delay pick Mistral's tables (speed grade from the model).
  explicit DelayModel(const CV &cv, CV::timing_slot_t temp = CV::T_100);

  CellTiming cells;

  // Delay from the input of `src` to its target `dst` (a node src drives in
  // the current configuration). Thread-safe; memoised.
  // `w` overrides the input waveform (NONE: Mistral's choice from the
  // configuration, see in_wave()).
  LinkDelay link(rnode_t src, rnode_t dst, InWave w = InWave::NONE);
  // Many links at once, in parallel; `out` is resized. Same results as
  // link(). Not to be called concurrently with link().
  struct LinkReq {
    rnode_t src, dst;
    InWave w = InWave::NONE;
  };
  void links(const std::vector<LinkReq> &in, std::vector<LinkDelay> &out, int threads = 0);

  // Typical delay of a node (ps, max over edges, routing scale applied),
  // independent of the configuration, O(1): the mean simulated delay of
  // nodes of the same type and line length (learnt from every link
  // simulated so far, else a built-in table from fdtd2d's routing). For the
  // router's cost function; the exact value is link() once the mux is set.
  int node_typical(rnode_t rn);
  // Estimated routing delay between two tiles (ps, unscaled: multiply by
  // cells.route_scale), for the placer: the
  // fastest mix of wire types covering (|dx|, |dy|), plus the output and
  // input stages. Built on first use.
  int estimate(int x0, int y0, int x1, int y1);

  // Memo file (binary; header names the model and corner). Missing or
  // mismatching files are ignored by load. Returns entries read / written.
  size_t load_cache(const std::string &path);
  size_t save_cache(const std::string &path) const;
  static std::string default_cache_path(const std::string &model);
  size_t memo_size() const;

  DelayStats stats;
  const CV &cv() const { return cv_; }
  // Fallback per node type (nextpnr-mistral's averages), for nodes Mistral
  // cannot simulate.
  static int fallback(CV::rnode_type_t t);
  // The input wave Mistral would use at `src` (RAMP if none).
  InWave in_wave(rnode_t src) const;
  // Routing mux helpers: the node a node's mux currently selects (0 if none
  // or a fixed connection), and putting a mux back to its default.
  static rnode_t mux_source(const CV &cv, rnode_t rn);
  static void mux_reset(CV &cv, rnode_t rn);

private:
  LinkDelay simulate(rnode_t src, rnode_t dst, InWave w, bool *matched) const;
  uint64_t signature(rnode_t src, rnode_t dst, InWave w) const;
  void build_estimate();
  int typical_raw(rnode_t rn);

  const CV &cv_;
  CV::timing_slot_t temp_;
  int didx_max_ = 0;
  mutable std::mutex mu_;
  std::unordered_map<uint64_t, LinkDelay> memo_;
  struct TypAcc { double sum = 0; uint32_t n = 0; };
  std::unordered_map<uint32_t, TypAcc> typical_;  // key: type << 16 | length bucket
  uint32_t typical_key(rnode_t rn) const;
  void learn(rnode_t src, const LinkDelay &d);
  std::vector<int> est_;  // [dx][dy] table
  int est_w_ = 0, est_h_ = 0;
};

} // namespace qcv::sta
