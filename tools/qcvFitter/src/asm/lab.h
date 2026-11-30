// Physical configuration of one LAB or MLAB (logic mode): every block mux of
// the LAB as typed fields, and the ALM's combinational semantics.
//
// The semantics are qfit's calibrated decoder (tools/qfit/src/decode.cc,
// Conventions at their measured defaults; 0 errors over 5,383 registers
// against Quartus): physical LUT inputs and outputs are inverted relative to
// the logical signal (pin = !net, output = !mask[bit]), an unrouted ALM input
// reads physical 0, and the register paths follow decode.cc's Sim. This file
// restates them in one place for both directions (unfit and asm), so they
// cannot drift apart.
#pragma once
#include "device/device.h"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace qcv::lab {

// ALM inputs, in the order used everywhere in K6: A B C D E0 F0 E1 F1.
enum Pin : uint8_t { P_A, P_B, P_C, P_D, P_E0, P_F0, P_E1, P_F1, P_COUNT };
extern const port_type_t pin_ports[P_COUNT];
extern const char *const pin_names[P_COUNT];
// ALM outputs: FFT0 FFT1 FFT1L FFB0 FFB1 FFB1L (half h = i / 3, k = i % 3).
enum Out : uint8_t { O_T0, O_T1, O_T1L, O_B0, O_B1, O_B1L, O_COUNT };
extern const port_type_t out_ports[O_COUNT];

// Where a half's TA (4th LUT address bit) and TS (which half's sub-LUT pair
// the output reads) come from. Own E/F: E0/F0 (top), E1/F1 (bottom).
// "Other P": the other half's private input (D for the top, C for the
// bottom). FB: the half's register feedback.
enum HalfMode : uint8_t {
  HM_E,   // TA = own E,   TS = own half     (TMODE e_0 / BMODE e_1)
  HM_FB,  // TA = FB,      TS = own half     (f_0 / f_1)
  HM_PE,  // TA = other P, TS = own E        (d_e / c_e, the default: 6-LUT)
  HM_PFB, // TA = other P, TS = FB           (d_f / c_f)
  HM_RAM, // MLAB memory (ram / rom): not decoded here
};
extern const char *const half_mode_names[5]; // "e" "fb" "pe" "pfb" "ram"

struct Half {
  uint8_t mode = HM_PE;
  bool ef_f = false;        // xEF_SEL = f: register pin data from F (top: F1, bottom: F0), else E (top E0, bottom E1)
  bool pk[2] = {false, false}; // xPKREG0/1. Register f of this half takes the pin data when pk[1-f] is set.
  bool sload_en = false;    // xSLOAD_EN
  bool sclr_dis = false;    // xSCLR_DIS
  uint8_t clk = 0;          // xCLK_SEL: 0 off, 1..3 = LAB clock line 0..2. Drives top FF0 + bottom FF1 (TCLK_SEL) or top FF1 + bottom FF0 (BCLK_SEL)
  uint8_t clr = 0;          // xCLR_SEL: LAB async clear line 0/1 (same register pairing as clk)
  uint8_t fb = 0;           // x_FEEDBACK_SEL: which register (0/1) of this half feeds FB
  bool reg[3] = {true, true, true}; // xDFF0, xDFF1, xDFF1L: port carries the register (else the LUT/adder output)
};

struct Alm {
  uint64_t mask = 0;        // LUT_MASK as stored (MLAB: already unpermuted)
  bool arith = false;       // ARITH_SEL = adder
  bool share = false;       // SHARE
  Half h[2];
};

struct Lab {
  block_type_t bt = CV::LAB;
  pos_t pos = 0;
  Alm a[ALMS_PER_LAB];
  // LAB-wide muxes (Mistral defaults).
  bool clka_din0 = false, clkb_din1 = false; // CLKA_SEL = din0 / CLKB_SEL = din1 (else CLKIN.0 / CLKIN.1)
  bool clk_b[3] = {};       // CLKk_SEL = clkb   (in qfit's calibration: inverts line k)
  bool clk_inv[3] = {};     // CLKk_INV          (in qfit's calibration: picks source B over A)
  bool en_en[3] = {true, true, true};     // ENk_EN: enable k comes from its DATAIN line (else always enabled)
  bool en_ninv[3] = {true, true, true};   // ENk_NINV: set = enable inverted (qfit calibration)
  bool sclr_din1 = false, sclr_dis = false, sclr_inv = false; // SCLR_SEL = din1 (else din3)
  bool sload_din1 = true, sload_en = true, sload_inv = false; // SLOAD_SEL = din1 (else din2)
  bool aclr_glob[2] = {};   // ACLR0_SEL = aclr0 (global ACLR.0, else DATAIN.3); ACLR1_SEL = aclr1 (else DATAIN.2)
  bool aclr_inv[2] = {};
  bool tto_dis = false, bto_dis = false; // set: carry/share pass into ALM 0 / ALM 5 (clear: cut)
  bool bypass_dis = true;
  // Non-default settings of muxes not modelled above (DFT_MODE,
  // REGSCAN_LATCH_EN, MLAB memory muxes, RAM-mode ALMs' extra state).
  std::vector<CV::bmux_setting_t> other;

  Lab() = default;
  Lab(block_type_t bt_, pos_t pos_) : bt(bt_), pos(pos_) {}
  // From the settings Mistral reports for this block (bmux_get()).
  static Lab from_settings(block_type_t bt, pos_t pos, const std::vector<CV::bmux_setting_t> &s);
  // Writes every modelled mux and the `other` settings.
  void write(CV &cv) const;
  bool any_ram() const;
  int x() const { return CV::pos2x(pos); }
  int y() const { return CV::pos2y(pos); }
};

// Reads all block-mux settings of the LAB/MLAB at pos.
std::vector<CV::bmux_setting_t> lab_settings(const CV &cv, block_type_t bt, pos_t pos);

// ---- combinational semantics (physical domain) --------------------------------
// ph[P_COUNT]: physical pin values (net value complemented, unrouted = 0);
// fbp[2]: physical feedback per half (= !Q of the register `fb` selects).

// TA and TS of half h.
uint8_t half_ta(const Alm &a, int h, const uint8_t *ph, const uint8_t *fbp);
uint8_t half_ts(const Alm &a, int h, const uint8_t *ph, const uint8_t *fbp);
// Mask bit read by the LUT output of half h; logical output = !mask[bit].
int comb_bit(const Alm &a, int h, const uint8_t *ph, const uint8_t *fbp);
// Arithmetic mode, half h: f0 = q0 (sub-LUT addressed by TA), f2 = q1
// (addressed by own F), share-out (second sub-LUT addressed by TA).
int f0_bit(const Alm &a, int h, const uint8_t *ph, const uint8_t *fbp);
int f2_bit(const Alm &a, int h, const uint8_t *ph);
int shareout_bit(const Alm &a, int h, const uint8_t *ph, const uint8_t *fbp);
inline uint8_t lut_out(uint64_t mask, int bit) { return !((mask >> bit) & 1); }

// Register pairing: which half's clk/clr setting drives register f of half h.
inline int ctl_half(int h, int f) { return h ^ f; }
// Pin that feeds the register data path of half h: top E0 or F1, bottom E1 or F0.
inline int reg_pin(const Half &hh, int h) { return h == 0 ? (hh.ef_f ? P_F1 : P_E0) : (hh.ef_f ? P_F0 : P_E1); }
// Register f of half h takes the pin data (packed register) when this is set.
inline bool from_pin(const Alm &a, int h, int f) { return a.h[h].pk[1 - f]; }
// The synchronous clear acts on register f of half h (qfit's sclr_mode 3).
inline bool sclr_applies(const Alm &a, int h, int f) {
  return !a.h[h].sclr_dis && (a.h[h].sload_en || from_pin(a, h, f));
}
// LAB enable line k is driven by DATAIN en_din[k].
extern const int en_din[3];

// MLAB LUT masks are stored permuted (nextpnr-mistral; decode.cc).
uint64_t mlab_unpermute(uint64_t stored);
uint64_t mlab_permute(uint64_t logical);

} // namespace qcv::lab
