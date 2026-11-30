#include "asm/lab.h"
#include "asm/bitclass.h"

#include <map>

namespace qcv::lab {

const port_type_t pin_ports[P_COUNT] = {CV::A, CV::B, CV::C, CV::D, CV::E0, CV::F0, CV::E1, CV::F1};
const char *const pin_names[P_COUNT] = {"A", "B", "C", "D", "E0", "F0", "E1", "F1"};
const port_type_t out_ports[O_COUNT] = {CV::FFT0, CV::FFT1, CV::FFT1L, CV::FFB0, CV::FFB1, CV::FFB1L};
const char *const half_mode_names[5] = {"e", "fb", "pe", "pfb", "ram"};
const int en_din[3] = {2, 3, 0};

namespace {

const int mlab_perm[64] = {0,  1,  4,  5,  8,  9,  12, 13, 29, 28, 25, 24, 21, 20, 17, 16,
                           2,  3,  6,  7,  10, 11, 14, 15, 31, 30, 27, 26, 23, 22, 19, 18,
                           32, 33, 36, 37, 40, 41, 44, 45, 61, 60, 57, 56, 53, 52, 49, 48,
                           34, 35, 38, 39, 42, 43, 46, 47, 63, 62, 59, 58, 55, 54, 51, 50};

uint8_t mode_from(uint32_t m, bool top) {
  if (top) {
    if (m == CV::E_0) return HM_E;
    if (m == CV::F_0) return HM_FB;
    if (m == CV::D_E) return HM_PE;
    if (m == CV::D_F) return HM_PFB;
  } else {
    if (m == CV::E_1) return HM_E;
    if (m == CV::F_1) return HM_FB;
    if (m == CV::C_E) return HM_PE;
    if (m == CV::C_F) return HM_PFB;
  }
  return HM_RAM;
}

CV::bmux_type_t mode_to(uint8_t m, bool top) {
  static const CV::bmux_type_t t[4] = {CV::E_0, CV::F_0, CV::D_E, CV::D_F};
  static const CV::bmux_type_t b[4] = {CV::E_1, CV::F_1, CV::C_E, CV::C_F};
  return top ? t[m] : b[m];
}

uint8_t clk_from(uint32_t s) {
  if (s == CV::CLK0) return 1;
  if (s == CV::CLK1) return 2;
  if (s == CV::CLK2) return 3;
  return 0;
}
const CV::bmux_type_t clk_to[4] = {CV::OFF, CV::CLK0, CV::CLK1, CV::CLK2};

} // namespace

uint64_t mlab_unpermute(uint64_t stored) {
  uint64_t m = 0;
  for (int i = 0; i < 64; i++)
    if ((stored >> mlab_perm[i]) & 1)
      m |= uint64_t(1) << i;
  return m;
}

uint64_t mlab_permute(uint64_t logical) {
  uint64_t m = 0;
  for (int i = 0; i < 64; i++)
    if ((logical >> i) & 1)
      m |= uint64_t(1) << mlab_perm[i];
  return m;
}

std::vector<CV::bmux_setting_t> lab_settings(const CV &cv, block_type_t bt, pos_t pos) {
  // The mux list is the one Mistral reports for a LAB/MLAB; take it from a
  // full listing once (the names and spans are the same for every block).
  static std::vector<std::pair<CV::bmux_type_t, int>> lab_list, mlab_list;
  auto &list = bt == CV::MLAB ? mlab_list : lab_list;
  if (list.empty()) {
    pos_t p0 = bt == CV::MLAB ? cv.mlab_get_pos()[0] : cv.lab_get_pos()[0];
    for (auto &s : cv.bmux_get())
      if (s.btype == bt && s.pos == p0)
        list.push_back({s.mux, s.midx});
  }
  std::vector<CV::bmux_setting_t> r;
  r.reserve(list.size());
  for (auto &e : list) {
    CV::bmux_setting_t s;
    if (cv.bmux_get(bt, pos, e.first, e.second < 0 ? 0 : e.second, s)) {
      s.midx = e.second;
      r.push_back(s);
    }
  }
  return r;
}

Lab Lab::from_settings(block_type_t bt, pos_t pos, const std::vector<CV::bmux_setting_t> &ss) {
  Lab L(bt, pos);
  for (const auto &s : ss) {
    int i = s.midx < 0 ? 0 : s.midx;
    Alm &a = L.a[i];
    uint32_t v = s.s;
    switch (s.mux) {
    case CV::LUT_MASK: {
      uint64_t m = 0;
      for (size_t k = 0; k < s.r.size() && k < 8; k++)
        m |= uint64_t(s.r[k]) << (8 * k);
      a.mask = bt == CV::MLAB ? mlab_unpermute(m) : m;
      break;
    }
    case CV::ARITH_SEL: a.arith = v == CV::ADDER; break;
    case CV::SHARE: a.share = v; break;
    case CV::TMODE:
    case CV::BMODE: {
      int h = s.mux == CV::BMODE;
      a.h[h].mode = mode_from(v, h == 0);
      if (a.h[h].mode == HM_RAM)
        L.other.push_back(s); // ram / rom: written back verbatim
      break;
    }
    case CV::TEF_SEL: a.h[0].ef_f = v == CV::F; break;
    case CV::BEF_SEL: a.h[1].ef_f = v == CV::F; break;
    case CV::TPKREG0: a.h[0].pk[0] = v; break;
    case CV::TPKREG1: a.h[0].pk[1] = v; break;
    case CV::BPKREG0: a.h[1].pk[0] = v; break;
    case CV::BPKREG1: a.h[1].pk[1] = v; break;
    case CV::TSLOAD_EN: a.h[0].sload_en = v; break;
    case CV::BSLOAD_EN: a.h[1].sload_en = v; break;
    case CV::TSCLR_DIS: a.h[0].sclr_dis = v; break;
    case CV::BSCLR_DIS: a.h[1].sclr_dis = v; break;
    case CV::TCLK_SEL: a.h[0].clk = clk_from(v); break;
    case CV::BCLK_SEL: a.h[1].clk = clk_from(v); break;
    case CV::TCLR_SEL: a.h[0].clr = v; break;
    case CV::BCLR_SEL: a.h[1].clr = v; break;
    case CV::T_FEEDBACK_SEL: a.h[0].fb = v; break;
    case CV::B_FEEDBACK_SEL: a.h[1].fb = v; break;
    case CV::TDFF0: a.h[0].reg[0] = v != CV::NLUT; break;
    case CV::TDFF1: a.h[0].reg[1] = v != CV::NLUT; break;
    case CV::TDFF1L: a.h[0].reg[2] = v != CV::NLUT; break;
    case CV::BDFF0: a.h[1].reg[0] = v != CV::NLUT; break;
    case CV::BDFF1: a.h[1].reg[1] = v != CV::NLUT; break;
    case CV::BDFF1L: a.h[1].reg[2] = v != CV::NLUT; break;
    case CV::CLKA_SEL: L.clka_din0 = v == CV::DIN0; break;
    case CV::CLKB_SEL: L.clkb_din1 = v == CV::DIN1; break;
    case CV::CLK0_SEL: L.clk_b[0] = v == CV::CLKB; break;
    case CV::CLK1_SEL: L.clk_b[1] = v == CV::CLKB; break;
    case CV::CLK2_SEL: L.clk_b[2] = v == CV::CLKB; break;
    case CV::CLK0_INV: L.clk_inv[0] = v; break;
    case CV::CLK1_INV: L.clk_inv[1] = v; break;
    case CV::CLK2_INV: L.clk_inv[2] = v; break;
    case CV::EN0_EN: L.en_en[0] = v; break;
    case CV::EN1_EN: L.en_en[1] = v; break;
    case CV::EN2_EN: L.en_en[2] = v; break;
    case CV::EN0_NINV: L.en_ninv[0] = v; break;
    case CV::EN1_NINV: L.en_ninv[1] = v; break;
    case CV::EN2_NINV: L.en_ninv[2] = v; break;
    case CV::SCLR_SEL: L.sclr_din1 = v == CV::DIN1; break;
    case CV::SCLR_DIS: L.sclr_dis = v; break;
    case CV::SCLR_INV: L.sclr_inv = v; break;
    case CV::SLOAD_SEL: L.sload_din1 = v == CV::DIN1; break;
    case CV::SLOAD_EN: L.sload_en = v; break;
    case CV::SLOAD_INV: L.sload_inv = v; break;
    case CV::ACLR0_SEL: L.aclr_glob[0] = v == CV::ACLR0; break;
    case CV::ACLR1_SEL: L.aclr_glob[1] = v == CV::ACLR1; break;
    case CV::ACLR0_INV: L.aclr_inv[0] = v; break;
    case CV::ACLR1_INV: L.aclr_inv[1] = v; break;
    case CV::TTO_DIS: L.tto_dis = v; break;
    case CV::BTO_DIS: L.bto_dis = v; break;
    case CV::BYPASS_DIS: L.bypass_dis = v; break;
    default:
      if (!s.def)
        L.other.push_back(s);
      break;
    }
  }
  return L;
}

bool Lab::any_ram() const {
  for (const Alm &a : this->a)
    if (a.h[0].mode == HM_RAM || a.h[1].mode == HM_RAM)
      return true;
  return false;
}

void Lab::write(CV &cv) const {
  auto B = [&](CV::bmux_type_t m, int i, bool v) { cv.bmux_b_set(bt, pos, m, i, v); };
  auto M = [&](CV::bmux_type_t m, int i, CV::bmux_type_t v) { cv.bmux_m_set(bt, pos, m, i, v); };
  auto N = [&](CV::bmux_type_t m, int i, uint32_t v) { cv.bmux_n_set(bt, pos, m, i, v); };
  for (int i = 0; i < ALMS_PER_LAB; i++) {
    const Alm &al = a[i];
    cv.bmux_r_set(bt, pos, CV::LUT_MASK, i, bt == CV::MLAB ? mlab_permute(al.mask) : al.mask);
    M(CV::ARITH_SEL, i, al.arith ? CV::ADDER : CV::LUT);
    B(CV::SHARE, i, al.share);
    if (al.h[0].mode != HM_RAM)
      M(CV::TMODE, i, mode_to(al.h[0].mode, true));
    if (al.h[1].mode != HM_RAM)
      M(CV::BMODE, i, mode_to(al.h[1].mode, false));
    static const CV::bmux_type_t ef[2] = {CV::TEF_SEL, CV::BEF_SEL};
    static const CV::bmux_type_t pk[2][2] = {{CV::TPKREG0, CV::TPKREG1}, {CV::BPKREG0, CV::BPKREG1}};
    static const CV::bmux_type_t sl[2] = {CV::TSLOAD_EN, CV::BSLOAD_EN}, sc[2] = {CV::TSCLR_DIS, CV::BSCLR_DIS};
    static const CV::bmux_type_t ck[2] = {CV::TCLK_SEL, CV::BCLK_SEL}, cr[2] = {CV::TCLR_SEL, CV::BCLR_SEL};
    static const CV::bmux_type_t fb[2] = {CV::T_FEEDBACK_SEL, CV::B_FEEDBACK_SEL};
    static const CV::bmux_type_t dff[2][3] = {{CV::TDFF0, CV::TDFF1, CV::TDFF1L}, {CV::BDFF0, CV::BDFF1, CV::BDFF1L}};
    for (int h = 0; h < 2; h++) {
      const Half &hh = al.h[h];
      M(ef[h], i, hh.ef_f ? CV::F : CV::E);
      B(pk[h][0], i, hh.pk[0]);
      B(pk[h][1], i, hh.pk[1]);
      B(sl[h], i, hh.sload_en);
      B(sc[h], i, hh.sclr_dis);
      M(ck[h], i, clk_to[hh.clk & 3]);
      N(cr[h], i, hh.clr);
      N(fb[h], i, hh.fb);
      for (int k = 0; k < 3; k++)
        M(dff[h][k], i, hh.reg[k] ? CV::REG : CV::NLUT);
    }
  }
  M(CV::CLKA_SEL, 0, clka_din0 ? CV::DIN0 : CV::CIN0);
  M(CV::CLKB_SEL, 0, clkb_din1 ? CV::DIN1 : CV::CIN1);
  static const CV::bmux_type_t csel[3] = {CV::CLK0_SEL, CV::CLK1_SEL, CV::CLK2_SEL};
  static const CV::bmux_type_t cinv[3] = {CV::CLK0_INV, CV::CLK1_INV, CV::CLK2_INV};
  static const CV::bmux_type_t een[3] = {CV::EN0_EN, CV::EN1_EN, CV::EN2_EN};
  static const CV::bmux_type_t enin[3] = {CV::EN0_NINV, CV::EN1_NINV, CV::EN2_NINV};
  for (int k = 0; k < 3; k++) {
    M(csel[k], 0, clk_b[k] ? CV::CLKB : CV::CLKA);
    B(cinv[k], 0, clk_inv[k]);
    B(een[k], 0, en_en[k]);
    B(enin[k], 0, en_ninv[k]);
  }
  M(CV::SCLR_SEL, 0, sclr_din1 ? CV::DIN1 : CV::DIN3);
  B(CV::SCLR_DIS, 0, sclr_dis);
  B(CV::SCLR_INV, 0, sclr_inv);
  M(CV::SLOAD_SEL, 0, sload_din1 ? CV::DIN1 : CV::DIN2);
  B(CV::SLOAD_EN, 0, sload_en);
  B(CV::SLOAD_INV, 0, sload_inv);
  M(CV::ACLR0_SEL, 0, aclr_glob[0] ? CV::ACLR0 : CV::DIN3);
  M(CV::ACLR1_SEL, 0, aclr_glob[1] ? CV::ACLR1 : CV::DIN2);
  B(CV::ACLR0_INV, 0, aclr_inv[0]);
  B(CV::ACLR1_INV, 0, aclr_inv[1]);
  B(CV::TTO_DIS, 0, tto_dis);
  B(CV::BTO_DIS, 0, bto_dis);
  B(CV::BYPASS_DIS, 0, bypass_dis);
  for (const auto &s : other) {
    CV::bmux_setting_t t = s;
    t.btype = bt;
    t.pos = pos;
    bmux_apply(cv, t);
  }
}

// ---- semantics -------------------------------------------------------------

uint8_t half_ta(const Alm &a, int h, const uint8_t *ph, const uint8_t *fbp) {
  switch (a.h[h].mode) {
  case HM_E: return ph[h ? P_E1 : P_E0];
  case HM_FB: return fbp[h];
  case HM_PE:
  case HM_PFB: return ph[h ? P_C : P_D];
  default: return 0;
  }
}

uint8_t half_ts(const Alm &a, int h, const uint8_t *ph, const uint8_t *fbp) {
  switch (a.h[h].mode) {
  case HM_PE: return ph[h ? P_E1 : P_E0];
  case HM_PFB: return fbp[h];
  default: return uint8_t(h);
  }
}

static inline int own_p(int h, const uint8_t *ph) { return ph[h ? P_D : P_C]; }

int comb_bit(const Alm &a, int h, const uint8_t *ph, const uint8_t *fbp) {
  int pair = half_ts(a, h, ph, fbp);
  int f = ph[h ? P_F1 : P_F0];
  return 32 * pair + 16 * f + (ph[P_A] | ph[P_B] << 1 | own_p(pair, ph) << 2 | half_ta(a, pair, ph, fbp) << 3);
}

int f0_bit(const Alm &a, int h, const uint8_t *ph, const uint8_t *fbp) {
  return 32 * h + (ph[P_A] | ph[P_B] << 1 | own_p(h, ph) << 2 | half_ta(a, h, ph, fbp) << 3);
}

int f2_bit(const Alm &a, int h, const uint8_t *ph) {
  (void)a;
  return 32 * h + 16 + (ph[P_A] | ph[P_B] << 1 | own_p(h, ph) << 2 | ph[h ? P_F1 : P_F0] << 3);
}

int shareout_bit(const Alm &a, int h, const uint8_t *ph, const uint8_t *fbp) { return f0_bit(a, h, ph, fbp) + 16; }

} // namespace qcv::lab
