// Legality model of the Cyclone V ALM and LAB (work package K2).
//
// The placement unit is the ALM. This library answers two questions:
//   1. Does a set of cells fit one ALM?           check_alm(AlmReq)
//   2. Does a set of ALMs fit one LAB?             LabState (incremental)
// It works on nets as integers (netlist net indices, or decoded nets when it
// validates a Quartus bitstream) and knows nothing about names or files.
// docs/alm.md states every rule and where it comes from.
//
// Physical ALM (Mistral docs/lab-cell, qfit decode.cc): 8 input pins
// A B C D E0 F0 E1 F1; A and B are shared by both halves, C is the top
// half's private pin (P), D the bottom's; E0/F0 belong to the top half, E1/F1
// to the bottom. Each half has a 32-bit LUT (two 4-LUTs u, v over A, B, P,
// TA), an adder, two registers (ff0, ff1) and three outputs (FFx0, FFx1 to
// general routing, FFx1L to the LAB's local lines).
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace qcv::alm {

using Net = int32_t;
constexpr Net NO_NET = -1;    // unused / constant (constants are folded by the caller)
constexpr Net FEEDBACK = -2;  // pseudo-net: the half's own register feedback (FB modes); takes no pin
constexpr Net PIN_CONST = -3; // register pin data that is a constant: an E/F pin left unrouted (reads 1, qfit)

enum Pin : uint8_t { PA, PB, PC, PD, PE0, PF0, PE1, PF1, NPIN };
extern const char *const pin_names[NPIN];

// A LAB-wide control signal as a register sees it. `global`: the net arrives
// on the clock network (TCLK: LAB CLKIN or ACLR), otherwise over a DATAIN line.
struct Sig {
  Net net = NO_NET;
  bool inv = false;
  bool global = false;
  bool none() const { return net == NO_NET; }
  bool operator==(const Sig &o) const { return net == o.net && (net == NO_NET || inv == o.inv); }
  bool operator!=(const Sig &o) const { return !(*this == o); }
  bool operator<(const Sig &o) const { return net != o.net ? net < o.net : (net != NO_NET && inv < o.inv); }
};

struct RegCtl {
  Sig clk, ena, aclr, sclr, sload;
};

enum Out : uint8_t { OUT_NONE = 0, OUT_LOCAL = 1, OUT_GLOBAL = 2 }; // where a signal must go

enum class HalfKind : uint8_t { EMPTY, LUT, ARITH, MLAB };
// Half modes (Mistral TMODE/BMODE): where the 4th LUT address bit (TA) and the
// pair select (TS) come from. ANY = let the checker choose (E for LUT halves,
// E or PE for adder halves).
enum class HalfMode : uint8_t { ANY, E, FB, PE, PFB };

struct HalfReq {
  HalfKind kind = HalfKind::EMPTY;
  std::vector<Net> in0; // LUT: support of the function; ARITH: support of sub-LUT 0 (LUT0, read with TA)
  std::vector<Net> in1; // ARITH: support of sub-LUT 1 (LUT1, read with F); shared arith: the share-out LUT (read with TA)
  uint8_t out = OUT_NONE; // the comb/sum output is needed outside the ALM's own registers
  HalfMode mode = HalfMode::ANY;
};

struct RegReq {
  bool used = false;
  bool pin = false;     // D from the half's E/F pin path ("packed register"), else the half's LUT/adder output
  Net d = NO_NET;       // pin path data (pin == true); PIN_CONST for a constant
  Net sdata = NO_NET;   // synchronous-load data (also the pin path)
  uint8_t q = OUT_GLOBAL; // where Q must go (OUT_NONE: feedback only)
  RegCtl ctl;
};

// Registers: index h*2+f = t.ff0, t.ff1, b.ff0, b.ff1.
struct AlmReq {
  enum Topo : uint8_t { HALVES, LUT6 } topo = HALVES;
  bool share = false;       // shared arithmetic (Mistral SHARE): both halves ARITH, in1 = share-out LUT
  bool lut6_bottom = false; // LUT6: the 6-LUT also feeds the bottom half (E1/F1 duplicate E0/F0)
  bool mlab = false;        // MLAB memory mode (pins not modelled; see docs/alm.md)
  // All registers share one async clear: right whether xCLR_SEL pairs
  // registers per half or like xCLK_SEL (not calibrated, docs/flow.md). On
  // for packing; the Quartus validator turns it off (Quartus knows the pairing).
  bool aclr_shared = true;
  HalfReq h[2];             // LUT6: h[0] holds the function (in0, up to 6 nets)
  RegReq r[4];
  std::vector<Net> drives;  // nets this ALM drives (for the LAB input count), filled by the caller
};

// What one ALM asks of its LAB's shared control lines and inputs.
struct Line {
  Sig clk, ena;
  bool operator==(const Line &o) const { return clk == o.clk && ena == o.ena; }
  bool operator<(const Line &o) const { return clk != o.clk ? clk < o.clk : ena < o.ena; }
};
enum SloadReq : uint8_t { SLOAD_ANY = 0, SLOAD_SIG = 1, SLOAD_MUST_NONE = 2 };
struct AlmSummary {
  uint8_t nlines = 0;
  Line line[2];              // distinct clock lines (clock + enable) its registers use
  uint8_t naclr = 0;
  Sig aclr[2];               // distinct async clears of halves with registers ("none" counts)
  bool has_sclr = false;
  Sig sclr;
  uint8_t sload_req = SLOAD_ANY;
  Sig sload;
  bool mlab = false;
  int32_t group = -1;        // MLAB group (all ALMs of an MLAB memory LAB share it)
  std::vector<Net> in;       // distinct nets on the ALM's input pins, sorted
  std::vector<Net> out;      // nets it drives, sorted
};

struct AlmResult {
  bool ok = false;
  std::string why;                 // first reason for rejection
  HalfMode mode[2] = {HalfMode::E, HalfMode::E};
  std::array<Net, NPIN> pin;       // chosen pin assignment (NO_NET = free)
  bool sload_en[2] = {false, false}, sclr_on[2] = {false, false};
  AlmSummary sum;
};

// Checks one ALM. Fills res.sum when ok.
bool check_alm(const AlmReq &req, AlmResult &res);
// LAB summary of an ALM whose internal legality is known by provenance (an
// ALM decoded from a Quartus bitstream, in a mode the pack cannot describe,
// e.g. two 6-input LUTs sharing inputs): controls as check_alm finds them with
// the LUT inputs ignored, and every net the ALM reads as an input (an upper
// bound on its LAB input pins). False if even the controls do not fit.
bool trusted_summary(const AlmReq &req, AlmSummary &sum);
inline bool alm_ok(const AlmReq &req) {
  AlmResult r;
  return check_alm(req, r);
}

// ---------------------------------------------------------------- LAB

// Default for LabLimits::ext_inputs (46 unless set): `qcvfitter build`
// lowers it for prepack and place, because with fixed and partly fixed ALM
// pins the router cannot use all 46 TDs of a LAB (docs/flow.md).
int default_ext_inputs();
void set_default_ext_inputs(int n);
// make_req: count as driven inside the LAB only nets with a LAB-local copy
// (FFx1/FFx1L), not every output. Off by default; `qcvfitter build` turns it
// on (docs/flow.md 3.2). Off, a kept subset of a legal LAB stays legal, which
// the placer's partial placements assume.
bool local_drives_only();
void set_local_drives_only(bool on);

struct LabLimits {
  int alms = 10;
  int ext_inputs = default_ext_inputs(); // TD nodes per LAB tile (46, Mistral routing graph); nets driven inside the LAB may use LD
  int clk_nets = 2;     // CLKA / CLKB
  int lines = 3;        // CLK0..2, each with its enable EN0..2
  int aclr = 2;         // ACLR0 / ACLR1
};

// Feasibility of a LAB's distinct control signals on its lines: two clock
// sources (CLKIN or DATAIN0/1), three clock lines with enables on DATAIN2/3/0,
// two async clears (TCLK or DATAIN3/2), one sync clear (DATAIN3/1), one sync
// load (DATAIN2/1); each DATAIN carries one net. Empty string = feasible.
std::string control_feasible(const std::vector<Line> &lines, const std::vector<Sig> &aclr, const Sig *sclr,
                             const Sig *sload, int *datain_used = nullptr);

// Incremental LAB state for the placer: add/remove ALM summaries, O(size of
// the summary) each; legal() re-solves the control lines only when the set of
// distinct control signals changed.
class LabState {
public:
  explicit LabState(bool mlab_tile = false, LabLimits lim = {}) : mlab_tile_(mlab_tile), lim_(lim) {}
  void add(const AlmSummary &s);
  void remove(const AlmSummary &s);
  // add() if the LAB stays legal; returns false (unchanged) otherwise.
  bool try_add(const AlmSummary &s);
  bool legal() const { return why().empty(); }
  std::string why() const;  // "" when legal
  int alms() const { return n_alms_; }
  int ext_inputs() const { return n_ext_; }       // distinct input nets not driven inside the LAB
  int inputs() const { return int(in_.size()); }  // distinct input nets
  int datain_used() const;                         // DATAIN lines the control solution needs
  // Distinct signals, for statistics.
  int n_lines() const { return int(lines_.size()); }
  int n_clk_nets() const;
  int n_enables() const;
  int n_aclr() const;       // distinct real async clears (none excluded)
  bool has_sclr() const { return !sclr_.empty(); }
  bool has_sload() const { return !sload_.empty(); }

private:
  template <class T> using Counted = std::vector<std::pair<T, int>>;
  template <class T> static bool inc(Counted<T> &v, const T &x);
  template <class T> static bool dec(Counted<T> &v, const T &x);
  bool mlab_tile_;
  LabLimits lim_;
  int n_alms_ = 0, n_mlab_ = 0, n_ext_ = 0, sload_none_ = 0;
  Counted<Line> lines_;
  Counted<Sig> aclr_, sclr_, sload_;
  Counted<int32_t> groups_;
  Counted<Net> in_, out_;
  mutable bool ctl_dirty_ = true;
  mutable std::string ctl_why_;
  mutable int ctl_din_ = 0;
};

// Carry chains: a chain's ALMs occupy consecutive ALM indices, continuing from
// ALM 9 of LAB (x, y) to ALM 0 of LAB (x, y-1). The carry into ALM 0 and ALM 5
// can be cut to the constant 0 (TTO_DIS / BTO_DIS clear), and nowhere else, so
// a chain whose carry-in is the constant 0 must start at ALM 0 or 5.
inline bool chain_head_ok(int alm_index) { return alm_index == 0 || alm_index == 5; }

// A MISTRAL_ALUT_ARITH half whose carry out does not depend on its carry in:
// CO = maj(q0, !q1, CI) with q0 = LUT0(A,B,C,D0), q1 = LUT1(A,B,C,D1) (index
// bit 3 = D), so CO is independent of CI exactly when q0 == !q1 for every
// input. Such a half (its sum unused, since sum = !CI then) initialises a
// carry chain at any ALM, as Quartus's chains starting at ALM 4 do (alm.md 4).
inline bool arith_carry_initialiser(uint32_t lut0, uint32_t lut1) {
  for (int abc = 0; abc < 8; abc++)
    for (int d0 = 0; d0 < 2; d0++)
      for (int d1 = 0; d1 < 2; d1++)
        if (((lut0 >> (abc + 8 * d0)) & 1) == ((lut1 >> (abc + 8 * d1)) & 1))
          return false;
  return true;
}

// Support of a LUT mask over n inputs: bit i set when the function depends on input i.
uint32_t lut_support(uint64_t mask, int n);

} // namespace qcv::alm
