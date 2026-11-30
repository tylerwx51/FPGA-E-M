// LAB logic in logical form (what the netlist cells and the .pack say) and
// the two directions between it and the physical configuration (lab.h):
//
//   decode_lab: physical LAB + the nets on its pins -> logical ALMs
//   encode_lab: logical ALMs + the nets on its pins (the router's choice,
//               from the .route pin lines) -> physical LAB
//
// Nets are integers in the caller's space; 0 and 1 are the constants
// (NET_CONST0 / NET_CONST1, as in qcv::Netlist), -1 means "none".
// The encoder is the assembler's: it must reproduce Quartus's bits from the
// decoder's output, and must also work on logic that never came from a
// bitstream. Choices the logic leaves open are made canonically (docs/asm.md);
// where Quartus chose otherwise, the choice travels as a hint (AlmHints).
#pragma once
#include "asm/lab.h"

#include <cstdint>
#include <string>
#include <vector>

namespace qcv::lab {

constexpr int32_t NONE = -1, K0 = 0, K1 = 1; // no net, constant 0, constant 1

// A function of nets: bit i of the truth table = output for input value i
// (in[0] = LSB). Up to 8 inputs (an ALM half's output can depend on 7:
// Cyclone V's extended LUT, two 5-input sub-LUTs selected by a 7th input).
struct Fn {
  std::vector<int32_t> in;
  uint64_t tt[4] = {0, 0, 0, 0};
  uint64_t mask() const { return tt[0]; } // up to 6 inputs
  bool bit(uint32_t i) const { return (tt[i >> 6] >> (i & 63)) & 1; }
  void set(uint32_t i) { tt[i >> 6] |= uint64_t(1) << (i & 63); }
  int eval(const std::vector<uint8_t> &val_of_input) const;
  bool is_identity() const { return in.size() == 1 && bit(1) && !bit(0); }
  // Folds constant inputs (nets 0/1) and drops inputs the function does not
  // depend on; merges repeated nets.
  void reduce();
};

// A control signal as the register sees it: net, optionally inverted.
struct Sig {
  int32_t net = NONE;
  bool inv = false;
  bool operator==(const Sig &o) const { return net == o.net && inv == o.inv; }
  bool operator!=(const Sig &o) const { return !(*this == o); }
  bool is_const() const { return net == K0 || net == K1; }
  int const_value() const { return (net == K1) ^ inv; } // only for is_const()
};

struct FF {
  bool used = false;
  int32_t q = NONE;        // output net
  int32_t d = NONE;        // DATAIN
  Sig clk, ena, aclr, sclr, sload;
  int32_t sdata = NONE;
};

enum HalfKind : uint8_t { HK_NONE, HK_LUT, HK_ARITH };

struct HalfLogic {
  HalfKind kind = HK_NONE;
  int32_t out = NONE;      // LUT output / adder sum net (always set when kind != NONE)
  Fn lut;                  // HK_LUT: up to 6 inputs (6 only with AlmLogic::lut6)
  // HK_ARITH (MISTRAL_ALUT_ARITH): q0 = lut0[{D0,C,B,A}], q1 = lut1[{D1,C,B,A}],
  // {CO,SO} = q0 + !q1 + CI. ain = A,B,C,D0,D1.
  int32_t ain[5] = {NONE, NONE, NONE, NONE, NONE};
  uint16_t lut0 = 0, lut1 = 0;
  int32_t ci = NONE, co = NONE;
  // Shared arithmetic (SHARE): D1 is the share-in net and lut1 = !D1; the
  // share-out is a separate function of (A, B, C, D0) of this half.
  bool share = false;
  int32_t share_out = NONE;
  uint16_t share_lut = 0;
  FF ff[2];
};

struct AlmLogic {
  HalfLogic h[2];
  bool lut6 = false;       // h[lut6_half].lut is a 6-input function using the whole ALM
  int lut6_half = 0;
  bool used() const;
};

// The router's choices around one LAB (from .route pin lines and roots).
struct LabPins {
  int32_t pin[ALMS_PER_LAB][P_COUNT];   // net on each ALM input, NONE if unrouted
  int32_t out[ALMS_PER_LAB][O_COUNT];   // net whose tree starts at each ALM output, NONE if unused
  int32_t din[4], cin[2], aclr[2];      // LAB-wide inputs DATAIN.0-3, CLKIN.0-1, ACLR.0-1
  LabPins();
};

// Physical choices the logic leaves open, recorded when Quartus's choice is
// not the canonical one. Each is a Mistral mux setting of this LAB, applied
// after the canonical encoding (only where the encoder marked the setting
// free, see EncodeResult::free_mask / dc). Text form in .pack: x.h.<MUX>[.i]=<value>.
struct Hint {
  CV::bmux_type_t mux;
  int midx;                // -1 for LAB-wide
  uint32_t value;          // mux value / number / bool
};

struct DecodeResult {
  AlmLogic alm[ALMS_PER_LAB];
  std::vector<std::string> problems; // logic that cannot be expressed (cell kinds, > 6 inputs, ...)
  std::vector<std::string> notes;    // assumptions taken (see docs/asm.md)
};

// `new_net(tag)` creates a net for an internal signal (LUT outputs, carries,
// register outputs that do not leave the ALM, ...); `out_net` gives the net of
// an ALM output source if one exists (from the routed output ports).
struct DecodeNets {
  // Net of source (alm, half, what) where what = 0 LUT/sum, 1 ff0 Q, 2 ff1 Q, 3 carry out, 4 share out.
  virtual int32_t source(int alm, int half, int what) = 0;
  virtual ~DecodeNets() = default;
};

// carry_in: the carry entering the LAB from the LAB above (its carry out:
// ALM 9's, or ALM 4's for an MLAB with carry bypass), or NONE; share_in
// likewise. ALM 0 takes it when TTO_DIS is set; ALM 5 of a LAB with carry
// bypass when BTO_DIS is set. used[alm][half][what] (what as above, 0..2):
// sources the caller already knows are used (routed outputs).
DecodeResult decode_lab(const Lab &L, const LabPins &P, DecodeNets &nets, int32_t carry_in, int32_t share_in,
                        const bool used[ALMS_PER_LAB][2][3]);

struct EncodeResult {
  Lab lab;
  std::vector<std::string> errors;
  // Settings the logic does not determine (hints may set them).
  std::vector<std::pair<CV::bmux_type_t, int>> free_settings;
  uint64_t dc[ALMS_PER_LAB] = {};       // LUT_MASK bits no used output reads
};

// carry_into_lab: the net that arrives on ALM 0's carry input from the LAB
// above (NONE if the chain does not continue into this LAB).
// `mode_hints`: TMODE/BMODE (and x_FEEDBACK_SEL) settings to try first;
// the encoder uses them when they realise the logic, and its own order
// otherwise.
// carry_out_from_alm4: an MLAB whose carry out (to the LAB below) is ALM 4's
// (carry bypass of ALMs 5-9).
EncodeResult encode_lab(block_type_t bt, pos_t pos, const AlmLogic alm[ALMS_PER_LAB], const LabPins &P,
                        int32_t carry_into_lab, int32_t share_into_lab, const std::vector<Hint> *mode_hints = nullptr,
                        bool carry_out_from_alm4 = false);
// True for the hints encode_lab takes as `mode_hints`.
bool is_mode_hint(const Hint &h);

// Applies hints to an encoded LAB (`dc_fill[a]`: values for LUT_MASK
// don't-care bits, applied under EncodeResult::dc).
void apply_hints(Lab &L, const std::vector<Hint> &hints);

// Hints that turn `enc` into `actual`, restricted to free settings; anything
// else that differs is returned in `unexplained` (a decoder/encoder bug, or
// logic the model cannot carry).
std::vector<Hint> diff_hints(const EncodeResult &enc, const Lab &actual, std::vector<std::string> &unexplained);
std::string hint_text(const Hint &h, block_type_t bt);
// Differences between two logical ALMs, compared as functions of nets
// (input order and pin choice do not matter). Empty when equivalent.
std::vector<std::string> compare_logic(const AlmLogic &want, const AlmLogic &got);

// Human-readable dump of one ALM (physical settings, pins, logic), for debugging.
std::string dump_alm(const Lab &L, int a, const LabPins &P, const AlmLogic *AL);
bool parse_hint(const std::string &key, const std::string &value, block_type_t bt, Hint &out);

} // namespace qcv::lab
