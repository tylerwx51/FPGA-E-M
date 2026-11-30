// B2: MLAB memory codec (docs/mlab.md).
#include "blocks/mlab/mlab.h"
#include "asm/lab.h"

#include <cstdio>

namespace qcv {
namespace mlab {

using lab::NONE;

const int waddr_alm[ABITS] = {2, 3, 7, 6, 1};
const int raddr_pin[ABITS] = {lab::P_A, lab::P_B, lab::P_C, lab::P_D, lab::P_F0};

int content_bit(int half, int word) {
  // The read goes through the half's LUT tree as in logic mode with the
  // other half's private pin as TA (the PE arrangement) and the half's own
  // sub-LUT pair; F0 selects the 16-bit sub-LUT in both halves. Physical pin
  // values are the complements of the address bits. (Hypothesis: no
  // reference bitstream has non-zero MLAB contents; docs/mlab.md 2.4.)
  int pa = !(word & 1), pb = !(word >> 1 & 1), pc = !(word >> 2 & 1), pd = !(word >> 3 & 1), pf = !(word >> 4 & 1);
  int own = half ? pd : pc, ta = half ? pc : pd;
  return 32 * half + 16 * pf + (pa | pb << 1 | own << 2 | ta << 3);
}

MemLab::MemLab() {
  for (auto &r : raddr)
    for (auto &x : r)
      x = NOPIN;
}

int MemLab::bits_used() const {
  int n = 0;
  for (auto &a : bit)
    n += a[0].used + a[1].used;
  return n;
}

// ---- settings ------------------------------------------------------------------

Settings read_settings(const CV &cv, pos_t pos, bool nondefault_only) {
  Settings s;
  for (auto &e : lab::lab_settings(cv, CV::MLAB, pos)) {
    if (nondefault_only && e.def)
      continue;
    uint64_t v = e.s;
    if (e.type == CV::MT_RAM) {
      v = 0;
      for (size_t k = 0; k < e.r.size() && k < 8; k++)
        v |= uint64_t(e.r[k]) << (8 * k);
    }
    s[{int(e.mux), e.midx}] = v;
  }
  return s;
}

bool write_settings(CV &cv, pos_t pos, const Settings &s, std::string *err) {
  for (auto &e : s) {
    CV::bmux_type_t mux = CV::bmux_type_t(e.first.first);
    int idx = e.first.second < 0 ? 0 : e.first.second;
    CV::bmux_setting_t cur;
    bool ok = cv.bmux_get(CV::MLAB, pos, mux, idx, cur);
    if (ok)
      switch (cur.type) {
      case CV::MT_MUX: ok = cv.bmux_m_set(CV::MLAB, pos, mux, idx, CV::bmux_type_t(e.second)); break;
      case CV::MT_NUM: ok = cv.bmux_n_set(CV::MLAB, pos, mux, idx, uint32_t(e.second)); break;
      case CV::MT_BOOL: ok = cv.bmux_b_set(CV::MLAB, pos, mux, idx, e.second != 0); break;
      default: ok = cv.bmux_r_set(CV::MLAB, pos, mux, idx, e.second); break;
      }
    if (!ok) {
      if (err)
        *err = "cannot set " + setting_text(e.first, e.second);
      return false;
    }
  }
  return true;
}

std::string setting_text(const std::pair<int, int> &k, uint64_t v) {
  std::string s = CV::bmux_type_names[k.first];
  if (k.second >= 0)
    s += "." + std::to_string(k.second);
  char b[32];
  if (CV::bmux_type_t(k.first) == CV::LUT_MASK)
    snprintf(b, sizeof b, "0x%016llx", (unsigned long long)v);
  else if (v < 2 || k.first == CV::WRITE_PULSE_LENGTH || k.first == CV::BCLR_SEL || k.first == CV::TCLR_SEL ||
           k.first == CV::T_FEEDBACK_SEL || k.first == CV::B_FEEDBACK_SEL)
    snprintf(b, sizeof b, "%llu", (unsigned long long)v);
  else
    snprintf(b, sizeof b, "%s", CV::bmux_type_names[v]);
  return s + "=" + b;
}

bool is_memory_lab(const CV &cv, pos_t pos) {
  CV::bmux_setting_t s;
  for (int a = 0; a < ALMS_PER_LAB; a++)
    for (CV::bmux_type_t m : {CV::TMODE, CV::BMODE})
      if (!cv.bmux_get(CV::MLAB, pos, m, a, s) || s.s != CV::RAM)
        return false;
  return cv.bmux_get(CV::MLAB, pos, CV::RAM_DIS, 0, s) && !s.s;
}

// ---- encode ----------------------------------------------------------------------

namespace {

bool is_net(int32_t n) { return n >= 2; }
int32_t norm(int32_t n) { return n == NOPIN ? K1 : n; } // an unrouted input reads 1

uint64_t stored_mask(const MemLab &m, int a) {
  uint64_t logical = 0;
  for (int h = 0; h < 2; h++)
    for (int w = 0; w < WORDS; w++)
      if (!(m.bit[a][h].init >> w & 1)) // stored bit = complement of the read value
        logical |= uint64_t(1) << content_bit(h, w);
  return lab::mlab_permute(logical);
}

} // namespace

bool encode(const MemLab &m, const lab::LabPins &P, Settings &S, std::string &err, std::vector<std::string> *extrap) {
  S.clear();
  auto fail = [&](const std::string &s) {
    err = s;
    return false;
  };
  auto ex = [&](const std::string &s) {
    if (extrap)
      extrap->push_back(s);
  };
  // An input pin must carry the net, or be unrouted for the constant 1.
  auto want_pin = [&](int32_t want, int32_t have, const std::string &what) -> bool {
    want = norm(want);
    if (want == K0)
      return fail(what + " is tied to 0 (an unrouted input reads 1; no inverter on ALM inputs)");
    if (want == K1)
      return have == NONE || fail(what + ": pin carries a net but the cell has the constant 1");
    return have == want || fail(what + ": pin does not carry the cell's net");
  };
  if (m.bits_used() == 0)
    return fail("no memory bit in use");
  // Clock.
  if (!is_net(m.clk))
    return fail("write clock is not a net");
  int ck = P.cin[0] == m.clk ? 0 : P.cin[1] == m.clk ? 1 : -1;
  if (ck < 0)
    return fail("write clock is not on CLKIN.0 or CLKIN.1 (clocks from DATAIN are not supported)");
  if (P.cin[1 - ck] != NONE)
    return fail("both CLKIN inputs in use");
  for (int i = 0; i < 2; i++)
    if (P.aclr[i] != NONE)
      return fail("ACLR." + std::to_string(i) + " in use");
  for (int i : {0, 1, 3})
    if (P.din[i] != NONE)
      return fail("DATAIN." + std::to_string(i) + " in use");
  // Write enable.
  int32_t we = norm(m.we);
  if (we == K0)
    return fail("write enable tied to 0 (MLAB ROM mode is not supported)");
  if (we == K1) {
    if (P.din[2] != NONE)
      return fail("DATAIN.2 carries a net but the write enable is the constant 1");
    ex("write enable always on (EN0_EN = 0)");
  } else if (P.din[2] != we)
    return fail("DATAIN.2 does not carry the write enable");
  // Write address on F1 of ALMs 2 3 7 6 1; F1 of the others unused.
  for (int i = 0; i < ABITS; i++)
    if (!want_pin(m.waddr[i], P.pin[waddr_alm[i]][lab::P_F1], "write address bit " + std::to_string(i)))
      return false;
  bool any_rreg = false;
  for (int a = 0; a < ALMS_PER_LAB; a++) {
    std::string an = "ALM " + std::to_string(a);
    bool waddr_alm_here = false;
    for (int i = 0; i < ABITS; i++)
      waddr_alm_here |= waddr_alm[i] == a;
    if (!waddr_alm_here && P.pin[a][lab::P_F1] != NONE)
      return fail(an + ": F1 in use");
    bool used = m.alm_used(a);
    for (int k = 0; k < ABITS; k++) {
      int p = raddr_pin[k];
      if (used) {
        if (!want_pin(m.raddr[a][k], P.pin[a][p], an + " read address bit " + std::to_string(k)))
          return false;
      } else if (P.pin[a][p] != NONE)
        return fail(an + ": pin " + lab::pin_names[p] + " in use, ALM unused");
    }
    for (int h = 0; h < 2; h++) {
      const Bit &B = m.bit[a][h];
      int ep = h ? lab::P_E1 : lab::P_E0;
      if (B.used) {
        if (!want_pin(B.wdata, P.pin[a][ep], an + (h ? " bottom" : " top") + " write data"))
          return false;
      } else if (P.pin[a][ep] != NONE)
        return fail(an + ": " + lab::pin_names[ep] + " in use, half unused");
      if (B.rreg != NOPIN && !B.used)
        return fail(an + ": read register in an unused half");
    }
    // Outputs.
    bool nlut[2][3] = {};
    for (int k = 0; k < lab::O_COUNT; k++) {
      int32_t n = P.out[a][k];
      if (n == NONE)
        continue;
      int h = k / 3, kk = k % 3;
      const Bit &B = m.bit[a][h];
      if (!B.used)
        return fail(an + ": output " + std::to_string(k) + " of an unused half in use");
      bool reg_port = h == 0 ? kk == 0 : kk >= 1; // top FF0 -> FFT0; bottom FF1 -> FFB1, FFB1L
      if (B.rdata != NOPIN && n == B.rdata)
        nlut[h][kk] = true;
      else if (B.rreg != NOPIN && n == B.rreg && reg_port)
        ;
      else
        return fail(an + ": output " + std::to_string(k) + " carries neither the read data nor the read register");
    }
    if (!used) {
      S[{CV::TMODE, a}] = CV::RAM;
      S[{CV::BMODE, a}] = CV::RAM;
      S[{CV::T_FEEDBACK_SEL, a}] = 1;
      continue;
    }
    S[{CV::TMODE, a}] = CV::RAM;
    S[{CV::BMODE, a}] = CV::RAM;
    S[{CV::T_FEEDBACK_SEL, a}] = 1;
    uint64_t mask = stored_mask(m, a);
    if (mask)
      S[{CV::LUT_MASK, a}] = mask;
    S[{CV::TPKREG0, a}] = 1;  // top FF1 takes the write data from E0
    S[{CV::BPKREG1, a}] = 1;  // bottom FF0 from E1
    S[{CV::TSCLR_DIS, a}] = 1;
    S[{CV::BSCLR_DIS, a}] = 1;
    S[{CV::BCLK_SEL, a}] = CV::CLK0; // the write-data registers: clock line 0 (write clock, enable = write enable)
    S[{CV::BCLR_SEL, a}] = 1;
    if (m.bit[a][0].rreg != NOPIN || m.bit[a][1].rreg != NOPIN) {
      S[{CV::TCLK_SEL, a}] = CV::CLK2; // read registers: clock line 2 (no enable)
      any_rreg = true;
    }
    static const CV::bmux_type_t dff[2][3] = {{CV::TDFF0, CV::TDFF1, CV::TDFF1L}, {CV::BDFF0, CV::BDFF1, CV::BDFF1L}};
    for (int h = 0; h < 2; h++)
      for (int kk = 0; kk < 3; kk++)
        if (nlut[h][kk])
          S[{dff[h][kk], a}] = CV::NLUT;
  }
  (void)any_rreg;
  S[{CV::ACLR0_SEL, -1}] = CV::ACLR0;
  S[{CV::ACLR1_SEL, -1}] = CV::ACLR1;
  S[{CV::EN0_NINV, -1}] = 0;
  if (we == K1)
    S[{CV::EN0_EN, -1}] = 0;
  S[{CV::EN2_EN, -1}] = 0;
  S[{CV::MCRG_VOLTAGE, -1}] = CV::VCCL;
  S[{CV::RAM_DIS, -1}] = 0;
  S[{CV::SCLR_DIS, -1}] = 1;
  S[{CV::WRITE_EN, -1}] = 1;
  S[{CV::WRITE_PULSE_LENGTH, -1}] = 650;
  if (ck == 1) {
    // Clock on CLKIN.1: lines 0 and 2 take source B; source A is switched to
    // gin2 (Quartus, 11 of 224 LABs in base.rbf).
    S[{CV::CLKA_SEL, -1}] = CV::GIN2;
    S[{CV::CLK0_INV, -1}] = 1;
    S[{CV::CLK2_INV, -1}] = 1;
  }
  return true;
}

// ---- decode ------------------------------------------------------------------------

bool decode(const Settings &actual, const lab::LabPins &P, const std::function<int32_t(int, int, int)> &src,
            MemLab &m, std::string &why) {
  m = MemLab();
  auto get = [&](CV::bmux_type_t mux, int idx, uint64_t def) {
    auto it = actual.find({int(mux), idx});
    return it == actual.end() ? def : it->second;
  };
  auto in = [](int32_t n) { return n == NONE ? K1 : n; };
  int ck = get(CV::CLK0_INV, -1, 0) ? 1 : 0;
  m.clk = P.cin[ck];
  if (m.clk == NONE) {
    why = "no write clock on CLKIN." + std::to_string(ck);
    return false;
  }
  m.we = get(CV::EN0_EN, -1, 1) ? (P.din[2] == NONE ? K0 : P.din[2]) : K1;
  for (int i = 0; i < ABITS; i++)
    m.waddr[i] = in(P.pin[waddr_alm[i]][lab::P_F1]);
  static const CV::bmux_type_t dff[2][3] = {{CV::TDFF0, CV::TDFF1, CV::TDFF1L}, {CV::BDFF0, CV::BDFF1, CV::BDFF1L}};
  for (int a = 0; a < ALMS_PER_LAB; a++) {
    uint64_t logical = lab::mlab_unpermute(get(CV::LUT_MASK, a, 0));
    for (int h = 0; h < 2; h++) {
      Bit &B = m.bit[a][h];
      int ep = h ? lab::P_E1 : lab::P_E0;
      bool comb = false, reg = false;
      for (int kk = 0; kk < 3; kk++) {
        if (P.out[a][h * 3 + kk] == NONE)
          continue;
        if (get(dff[h][kk], a, CV::REG) == CV::NLUT)
          comb = true;
        else
          reg = true;
      }
      B.used = comb || reg || P.pin[a][ep] != NONE;
      if (!B.used)
        continue;
      B.wdata = in(P.pin[a][ep]);
      B.rdata = src(a, h, 0);
      if (reg)
        B.rreg = src(a, h, h == 0 ? 1 : 2);
      for (int w = 0; w < WORDS; w++)
        if (!(logical >> content_bit(h, w) & 1))
          B.init |= 1u << w;
    }
    if (m.alm_used(a))
      for (int k = 0; k < ABITS; k++)
        m.raddr[a][k] = in(P.pin[a][raddr_pin[k]]);
  }
  Settings enc;
  std::string err;
  if (!encode(m, P, enc, err)) {
    why = err;
    return false;
  }
  if (enc != actual) {
    std::string d;
    int n = 0;
    for (auto &e : actual) {
      auto it = enc.find(e.first);
      if (it == enc.end() || it->second != e.second) {
        if (n++ < 4)
          d += " " + setting_text(e.first, e.second) + "(model " +
               (it == enc.end() ? std::string("default") : setting_text(e.first, it->second)) + ")";
      }
    }
    for (auto &e : enc)
      if (!actual.count(e.first) && n++ < 4)
        d += " " + setting_text(e.first, e.second) + "(actual default)";
    why = "settings differ from the model:" + d;
    return false;
  }
  return true;
}

std::vector<std::string> compare(const MemLab &a, const MemLab &b) {
  std::vector<std::string> d;
  if (a.clk != b.clk)
    d.push_back("write clock");
  if (norm(a.we) != norm(b.we))
    d.push_back("write enable");
  for (int i = 0; i < ABITS; i++)
    if (norm(a.waddr[i]) != norm(b.waddr[i]))
      d.push_back("write address bit " + std::to_string(i));
  for (int al = 0; al < ALMS_PER_LAB; al++) {
    std::string an = "ALM " + std::to_string(al);
    for (int h = 0; h < 2; h++) {
      const Bit &x = a.bit[al][h], &y = b.bit[al][h];
      std::string hn = an + (h ? " bottom" : " top");
      if (x.used != y.used) {
        d.push_back(hn + ": used");
        continue;
      }
      if (!x.used)
        continue;
      if (norm(x.wdata) != norm(y.wdata))
        d.push_back(hn + ": write data");
      if (x.rdata != NOPIN && y.rdata != NOPIN && x.rdata != y.rdata)
        d.push_back(hn + ": read data net");
      if ((x.rreg != NOPIN) != (y.rreg != NOPIN) || (x.rreg != NOPIN && x.rreg != y.rreg))
        d.push_back(hn + ": read register");
      if (x.init != y.init)
        d.push_back(hn + ": contents");
    }
    if (a.alm_used(al) && b.alm_used(al))
      for (int k = 0; k < ABITS; k++)
        if (norm(a.raddr[al][k]) != norm(b.raddr[al][k]))
          d.push_back(an + ": read address bit " + std::to_string(k));
  }
  return d;
}

} // namespace mlab
} // namespace qcv
