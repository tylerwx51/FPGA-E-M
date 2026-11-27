// Logic decoded from a configured Cyclone V: LAB/MLAB ALMs and their LAB-wide
// control signals, connected through the routed nets of a PhysNetlist. Also a
// cycle simulator over it, used to check the decode against the RTL.
//
// Semantics follow Mistral's LAB documentation (docs/lab-cell, lab-common)
// and nextpnr-mistral's encoder. The points neither pins down are flags in
// Conventions, settled empirically by the calibration suite (calib/).
#pragma once

#include "physnet.h"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace qfit {

enum AlmIn { IN_A, IN_B, IN_C, IN_D, IN_E0, IN_F0, IN_E1, IN_F1, IN_COUNT };
enum AlmOut { OUT_FFT0, OUT_FFT1, OUT_FFT1L, OUT_FFB0, OUT_FFB1, OUT_FFB1L, OUT_COUNT };

struct Conventions {
  bool lut_in_inv = true;    // LUT address bits are the complement of the net values
  bool lut_out_inv = true;   // LUT outputs are the complement of the stored mask bit
  bool pk_sel_pin_when_set = true; // xPKREG set: register D from the E/F pin
  bool pk_swap = true;       // register f is selected by xPKREG(1-f) of its controlling half
  bool pin_d_inv = false;    // E/F pin data to the register is inverted
  bool feedback_inv = false; // register feedback into TF/BF is inverted
  bool powerup_one = false;  // registers power up holding 1
  bool undriven_one = false; // unrouted inputs read as 1
  bool aclr_active_low = false;
  bool sclr_ignore = false;  // experiment: no synchronous clears
  // Which half's per-half setting controls register f of half h:
  // 0 = h, 1 = h^f (top 0 and bottom 1 share), 2 = h^f^1, 3 = the other half.
  int clk_half = 1, sclr_half = 0, sload_half = 0, pk_half = 0;
  int carry_lab_in = 4;      // carry into ALM 0: 0 from the LAB above, 1 cut, 2 constant 1, 3 cut by TTO_DIS, 4 cut unless TTO_DIS
  bool carry_block_cut = false; // BTO_DIS cuts the carry into ALM 5
  bool sum_inv = false;      // the sum reaches the register inverted
  bool sload_const = false;
  bool clk_bits_swapped = true;
  int clk_sel_flip = 0;      // per LAB clock line (bit k): CLKk_SEL meaning flipped
  int clk_inv_flip = 0;      // per LAB clock line (bit k): CLKk_INV meaning flipped
  int sclr_mode = 3;         // clear enabled by: 0 !xSCLR_DIS, 1 xSLOAD_EN, 2 both, 3 !xSCLR_DIS on the pin path
  int sload_mode = 0;        // load enabled by: 0 xSLOAD_EN, 1 !xSCLR_DIS, 2 never   // SLOAD line value when SLOAD_EN is clear
  bool carry_block_cut_unless_bto = true; // BTO_DIS set lets the carry into ALM 5 through
  int alm5_force = -1;       // experiment: carry into ALM 5 forced to 0/1
  bool cut_carry = false;    // logical value of a cut carry / share chain
  bool datain_inv = false;   // LAB DATAIN lines read the complement of the net
  bool datain_undriven_one = false; // unrouted DATAIN reads physical 1
  bool sclr_active_low = false;
  bool en_flip = true;       // EN*_NINV set means the enable is inverted
};

struct Half {
  uint8_t mode = 0;        // TA/TS source, see decode.cc
  bool arith_ff_src = false;
  bool ef_sel_f = false;   // register pin data from F (else E)
  bool pkreg[2] = {false, false};
  bool sload_en = false;
  bool sclr_dis = false;
  uint8_t clk_sel = 0;     // 0 off, 1..3 = LAB CLK0..2
  uint8_t clr_sel = 0;     // ACLR0 / ACLR1
  bool feedback_ff1 = false;
  bool out_reg[3] = {true, true, true}; // FFx0, FFx1, FFx1L: register (else LUT)
};

struct Alm {
  CV::block_type_t bt;
  CV::pos_t pos;
  uint8_t idx;
  uint64_t mask = 0;
  bool arith = false, share = false, ram = false;
  Half h[2];
  int32_t in[IN_COUNT];    // net index, -1 when unrouted
  int32_t out[OUT_COUNT];  // net index, -1 when unused
};

struct Lab {
  CV::block_type_t bt;
  CV::pos_t pos;
  int32_t datain[4], clkin[2];
  bool clka_din0 = false, clkb_din1 = false;
  bool clk_b[3] = {}, clk_inv[3] = {};
  bool en_en[3] = {}, en_ninv[3] = {};
  bool sclr_din1 = false, sclr_dis = false, sclr_inv = false;
  bool sload_din1 = true, sload_en = true, sload_inv = false;
  bool aclr_global[2] = {}, aclr_inv[2] = {};
  bool tto_dis = false, bto_dis = false, bypass_dis = true;
  int first_alm = 0;       // index of ALM 0 in Design::alms
};

struct OutPin {
  std::string name;
  int32_t net;
  bool inv;
};

struct Design {
  PhysNetlist pn;
  std::vector<Lab> labs;
  std::vector<Alm> alms;
  std::vector<OutPin> outputs;
  std::vector<uint8_t> clock_net; // per net: 1 when driven by the clock network
  std::vector<int32_t> carry_prev; // per ALM: ALM whose carry-out feeds it, -1 none
  std::string warnings;

  void decode(const CV &cv);
};

class Sim {
public:
  Sim(const Design &d, const Conventions &c);
  void cycle();                     // one full clock period, rising edge first
  uint64_t outputs() const;         // output pins, in Design::outputs order
  int comb_passes = 0;              // passes the last settle needed
  uint8_t ff(size_t alm, int half, int f) const { return q[alm][half * 2 + f]; }
  void set_ff(size_t alm, int half, int f, uint8_t v) { q[alm][half * 2 + f] = v; }
  void resettle() { settle(); }

private:
  void settle();
  void eval_alm(size_t i, bool &changed);
  uint8_t net(int32_t n) const;
  uint8_t datain(int32_t n) const;
  const Design &d;
  Conventions c;
  std::vector<uint8_t> val;          // per net
  std::vector<std::array<uint8_t, 4>> q; // per ALM: FF T0, T1, B0, B1
  std::vector<std::array<uint8_t, 4>> dnext;
  std::vector<uint8_t> cout;         // per ALM carry out
  std::vector<uint8_t> shout;        // per ALM share out
  std::vector<uint8_t> clkprev;      // per ALM-half clock value before the edge
  uint8_t clk = 0;
  int trace_alm = -1;                // QFIT_TRACE=x,y,alm prints one ALM's evaluation
};

} // namespace qfit
