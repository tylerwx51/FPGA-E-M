// B4: the Cyclone V fractional PLL (FPLL block) for altera_pll.
//
//   Request   altera_pll's parameters (reference, outputs, phases, duties, mode)
//   Config    the physical settings: N, M, K, the C counters, loop filter, ...
//   solve     Request -> Config (Quartus's choices where they are known)
//   encode    Config -> FPLL block muxes (+ the feedback enable on the global
//             clock mux and the aux bandgap bit Quartus sets, docs/pll.md)
//   decode    FPLL block muxes -> Config, and Config -> altera_pll parameters
//
// Placement data (which FPLL a reference pin reaches, which clock-mux input
// each counter drives, the feedback path) is in pll_place.cc. The asm/unfit
// hooks are in pll_hooks.cc. Everything is described in docs/pll.md.
#pragma once
#include "device/device.h"

#include <cstdint>
#include <map>
#include <string>
#include <tuple>
#include <vector>

namespace qcv {
namespace pll {

constexpr int NCOUNT = 9;          // C0..C8 per FPLL
constexpr double VCO_MIN = 300.0;  // MHz, after the VCO post divider of 2 (600 MHz physical)
constexpr double VCO_MAX = 800.0;  // MHz, after the post divider (1600 MHz physical)
constexpr double PFD_MIN_INT = 5.0, PFD_MAX_INT = 325.0;   // MHz, integer mode
constexpr double PFD_MIN_FRAC = 50.0, PFD_MAX_FRAC = 160.0; // MHz, fractional mode
constexpr double FREQ_TOL = 1e-6;  // MHz: altera_pll gives frequencies to six decimals
constexpr double PHASE_TOL = 1.0;  // ps: altera_pll gives phases in whole ps

// One output of altera_pll.
struct OutReq {
  double freq = 0;     // MHz
  double phase = 0;    // ps
  int duty = 50;       // percent
};

struct Request {
  double fref = 0;     // MHz
  bool fractional = false;
  std::string mode = "direct";   // operation_mode (recorded; Quartus fits both samples in normal mode)
  std::vector<OutReq> out;
};

// A hi/lo counter: division hi + lo (or 1 when bypassed).
struct Counter {
  int hi = 1, lo = 1;
  bool bypass = false, odd = false;
  int div() const { return bypass ? 1 : hi + lo; }
};

struct OutCfg {
  int c = -1;          // physical counter C0..C8
  Counter cnt;
  int prst = 1;        // counter preset (whole VCO cycles + 1)
  int phmux = 0;       // VCO phase tap (eighths of a VCO cycle)
  // Achieved values.
  double freq = 0, phase = 0, duty = 0;
};

struct Config {
  double fref = 0;
  bool fractional = false;
  Counter n, m;
  uint32_t k = 1;      // FRACTIONAL_DIVISION_SETTING (Quartus writes 1 in integer mode)
  int cp_current = 2;  // index into {5, 10, 20, 30, 40} uA
  int bwctrl = 7;      // index into {18k, 16k, 14k, 12k, 10k, 8k, 6k, 4k, 2k, 1k, 500} ohm
  int clkin = 0;       // reference input CLKIN.n of the FPLL (CLKIN_0_SRC = clk_n)
  std::vector<OutCfg> out;
  double vco() const;  // MHz, after the post divider (the frequency Quartus reports)
};

// altera_pll parameter text -> Request. Values may be text ("74.250000 MHz")
// or Yosys bit strings of ASCII. Returns "" or an error.
std::string parse_request(const std::map<std::string, std::string> &params, Request &rq);
// Request -> altera_pll parameters (the inverse; frequencies to six decimals,
// phases in whole ps).
std::map<std::string, std::string> request_params(const Request &rq);

// Physical choices the request does not fix, carried as .pack keys
// (x.pll.<name>=<value>) where Quartus chose differently from solve().
struct Hints {
  std::map<std::string, std::string> kv;
};

// Request -> Config. Counters are taken from `counters` where >= 0 (one per
// output); others get the lowest free counter. Returns "" or why the request
// cannot be met. `hints` (optional) override free choices; a hint that would
// change an achieved frequency or phase is refused.
std::string solve(const Request &rq, const std::vector<int> &counters, Config &cfg, const Hints *hints = nullptr);
// Human-readable summary of a solution (N, M, K, VCO, per output).
std::string describe(const Config &cfg);

// Achieved output values of a config (fills out[].freq/phase/duty).
void compute_outputs(Config &cfg);

// ---- bits -------------------------------------------------------------------
// One FPLL setting as written: mux name, index (-1 for none), value text.
struct Setting {
  std::string mux;
  int midx;
  std::string value;
};
// The non-default FPLL settings of a config (what encode writes).
std::vector<Setting> settings(const Config &cfg);
// Writes the FPLL at `pos` (muxes start at Mistral's defaults: asm clears
// the device first), the NRESET0 inverter, the feedback enable on the global
// clock mux (feedback_mux()), and FPLL(0,73)'s aux bandgap bit. Returns errors.
std::vector<std::string> encode(CV &cv, pos_t pos, const Config &cfg);
// Reads the FPLL at `pos`. Returns false (with the reason in `why`) when a
// non-default setting is outside what decode understands; the FPLL then
// stays an opaque block.
bool decode(const CV &cv, pos_t pos, double fref, Config &cfg, std::string &why);
// The same from the block's non-default settings (mux name, index or -1, value).
bool decode_settings(const std::vector<std::tuple<std::string, int, uint64_t>> &nondef, double fref, Config &cfg,
                     std::string &why);
// Config -> the Request it implements (frequencies/phases as achieved).
Request to_request(const Config &cfg);
// Choices of `cfg` that solve(to_request(cfg)) makes differently, as hints.
Hints hints_for(const Config &cfg);

// Where the value of an FPLL setting comes from (docs/pll.md):
//   "computed"  from the request by understood arithmetic (N, M, C, phase, ...)
//   "fitted"    by a rule fitted to the two reference PLLs (K's rounding, the
//               M >= 8 preference, the charge pump current)
//   "copied"    a constant Quartus writes in both references, meaning unknown
//               or only partly known
const char *provenance(const std::string &mux);

// The aux bandgap bit Quartus sets in every bitstream with a fabric PLL
// (and the HPS; see docs/pll.md): FPLL(0,73).PL_AUX_BG_POWERDOWN = 1.
extern const int AUX_X, AUX_Y;

} // namespace pll
} // namespace qcv
