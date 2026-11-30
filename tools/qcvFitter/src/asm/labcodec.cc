#include "asm/labcodec.h"

#include <algorithm>
#include <functional>
#include <cstdio>
#include <map>
#include <set>

namespace qcv::lab {

int Fn::eval(const std::vector<uint8_t> &v) const {
  uint32_t idx = 0;
  for (size_t i = 0; i < v.size(); i++)
    idx |= uint32_t(v[i] & 1) << i;
  return bit(idx);
}

void Fn::reduce() {
  // Distinct non-constant nets, in first-appearance order.
  std::vector<int32_t> nets;
  for (int32_t n : in)
    if (n >= 2 && std::find(nets.begin(), nets.end(), n) == nets.end())
      nets.push_back(n);
  auto value = [&](uint32_t b) {
    std::vector<uint8_t> v(in.size());
    for (size_t k = 0; k < in.size(); k++) {
      int32_t n = in[k];
      if (n == K0 || n == NONE)
        v[k] = 0;
      else if (n == K1)
        v[k] = 1;
      else
        v[k] = (b >> (std::find(nets.begin(), nets.end(), n) - nets.begin())) & 1;
    }
    return eval(v);
  };
  uint32_t N = 1u << nets.size();
  std::vector<int> keep;
  for (size_t i = 0; i < nets.size(); i++) {
    bool dep = false;
    for (uint32_t b = 0; b < N && !dep; b++)
      dep = value(b) != value(b ^ (1u << i));
    if (dep)
      keep.push_back(int(i));
  }
  Fn r;
  for (int i : keep)
    r.in.push_back(nets[size_t(i)]);
  for (uint32_t j = 0; j < (1u << keep.size()); j++) {
    uint32_t b = 0;
    for (size_t k = 0; k < keep.size(); k++)
      if ((j >> k) & 1)
        b |= 1u << keep[k];
    if (value(b))
      r.set(j);
  }
  *this = r;
}

bool AlmLogic::used() const {
  for (const auto &hh : h)
    if (hh.kind != HK_NONE || hh.ff[0].used || hh.ff[1].used)
      return true;
  return false;
}

LabPins::LabPins() {
  for (auto &a : pin)
    for (auto &p : a)
      p = NONE;
  for (auto &a : out)
    for (auto &p : a)
      p = NONE;
  for (auto &d : din)
    d = NONE;
  for (auto &c : cin)
    c = NONE;
  for (auto &c : aclr)
    c = NONE;
}

namespace {

// Carry and share into ALM a of a LAB: cut at ALM 0 unless TTO_DIS, at ALM 5
// unless BTO_DIS (qfit calibration: carry_lab_in 4, carry_block_cut_unless_bto).
bool carry_cut(const Lab &L, int a) { return (a == 0 && !L.tto_dis) || (a == 5 && !L.bto_dis); }

// Variables of an enumeration: distinct nets (constants excluded).
struct Vars {
  std::vector<int32_t> nets;
  int add(int32_t n) {
    if (n < 2)
      return -1;
    for (size_t i = 0; i < nets.size(); i++)
      if (nets[i] == n)
        return int(i);
    nets.push_back(n);
    return int(nets.size() - 1);
  }
  int find(int32_t n) const {
    for (size_t i = 0; i < nets.size(); i++)
      if (nets[i] == n)
        return int(i);
    return -1;
  }
  // Logical value of net n under assignment bits.
  uint8_t val(int32_t n, uint32_t bits) const {
    if (n == K0)
      return 0;
    if (n == K1)
      return 1;
    int i = find(n);
    return i < 0 ? 0 : (bits >> i) & 1;
  }
};

} // namespace

// ============================================================== decode

DecodeResult decode_lab(const Lab &L, const LabPins &P, DecodeNets &nets, int32_t carry_in, int32_t share_in,
                        const bool used_in[ALMS_PER_LAB][2][3]) {
  DecodeResult R;
  bool used[ALMS_PER_LAB][2][3];
  for (int a = 0; a < ALMS_PER_LAB; a++)
    for (int h = 0; h < 2; h++)
      for (int w = 0; w < 3; w++)
        used[a][h][w] = used_in[a][h][w];

  auto qnet = [&](int a, int h, int f) { return nets.source(a, h, 1 + f); };
  char buf[200];

  // Register data paths make the LUT output used; LUT feedback makes a
  // register used. Iterate to a fixpoint (LUT support depends on usage only
  // through which registers exist, so two passes settle it).
  struct HalfSupport {
    std::vector<int32_t> in;
    Fn fn;
    bool fb_dep[2] = {false, false};
  };
  HalfSupport sup[ALMS_PER_LAB][2];
  for (int pass = 0; pass < 4; pass++) {
    bool changed = false;
    for (int a = 0; a < ALMS_PER_LAB; a++) {
      const Alm &al = L.a[a];
      for (int h = 0; h < 2; h++)
        for (int f = 0; f < 2; f++)
          if (used[a][h][1 + f] && !from_pin(al, h, f) && !used[a][h][0]) {
            used[a][h][0] = true;
            changed = true;
          }
      if (al.arith)
        continue;
      for (int h = 0; h < 2; h++) {
        if (!used[a][h][0])
          continue;
        // Enumerate the distinct nets on the routed pins and the feedbacks.
        Vars V;
        for (int p = 0; p < P_COUNT; p++)
          V.add(P.pin[a][p]);
        // Feedback: a variable when the half's mode reads it and the selected
        // register is clocked; an unclocked register holds its power-up 0.
        int fbvar[2] = {-1, -1};
        for (int g = 0; g < 2; g++) {
          bool reads = al.h[g].mode == HM_FB || al.h[g].mode == HM_PFB;
          int f = al.h[g].fb;
          if (reads && (al.h[ctl_half(g, f)].clk != 0 || used[a][g][1 + f]))
            fbvar[g] = V.add(qnet(a, g, f));
        }
        if (V.nets.size() > 12) {
          R.problems.push_back("too many variables");
          continue;
        }
        uint32_t n = 1u << V.nets.size();
        std::vector<uint8_t> outv(n);
        for (uint32_t b = 0; b < n; b++) {
          uint8_t ph[P_COUNT], fbp[2];
          for (int p = 0; p < P_COUNT; p++)
            ph[p] = P.pin[a][p] == NONE ? 0 : !V.val(P.pin[a][p], b);
          for (int g = 0; g < 2; g++)
            fbp[g] = fbvar[g] < 0 ? 1 : !((b >> fbvar[g]) & 1);
          outv[b] = lut_out(al.mask, comb_bit(al, h, ph, fbp));
        }
        std::vector<int> sv;
        for (size_t i = 0; i < V.nets.size(); i++) {
          bool dep = false;
          for (uint32_t b = 0; b < n && !dep; b++)
            dep = outv[b] != outv[b ^ (1u << i)];
          if (dep)
            sv.push_back(int(i));
        }
        HalfSupport &S = sup[a][h];
        S.in.clear();
        S.fn = Fn();
        S.fb_dep[0] = S.fb_dep[1] = false;
        for (int i : sv) {
          S.in.push_back(V.nets[i]);
          for (int g = 0; g < 2; g++)
            if (i == fbvar[g])
              S.fb_dep[g] = true;
        }
        if (sv.size() > 8) {
          snprintf(buf, sizeof buf, "ALM %d half %d: LUT output depends on %zu signals", a, h, sv.size());
          R.problems.push_back(buf);
          continue;
        }
        for (uint32_t i = 0; i < (1u << sv.size()); i++) {
          uint32_t b = 0;
          for (size_t k = 0; k < sv.size(); k++)
            if ((i >> k) & 1)
              b |= 1u << sv[k];
          if (outv[b])
            S.fn.set(i);
        }
        for (int g = 0; g < 2; g++)
          if (S.fb_dep[g] && !used[a][g][1 + al.h[g].fb]) {
            used[a][g][1 + al.h[g].fb] = true;
            changed = true;
          }
      }
    }
    // Arithmetic: a sum feeding a register is used (done above); a register
    // feeding the adder through FB (mode f_0 / f_1) is used.
    for (int a = 0; a < ALMS_PER_LAB; a++) {
      const Alm &al = L.a[a];
      if (!al.arith)
        continue;
      for (int h = 0; h < 2; h++)
        if (used[a][h][0] && al.h[h].mode == HM_FB && !used[a][h][1 + al.h[h].fb]) {
          used[a][h][1 + al.h[h].fb] = true;
          changed = true;
        }
    }
    if (!changed)
      break;
  }

  // Arithmetic halves to emit: sum used, or carry/share consumed by an
  // emitted later half. The caller marks ALM 9's bottom carry as used (via
  // used[9][1][0]) when the LAB below continues the chain.
  // Carry bypass (BYPASS_DIS clear; measured on fdtd2d, docs/asm.md): in a
  // LAB the carry entering the LAB goes to ALM 5 (when BTO_DIS lets it in),
  // skipping ALMs 0-4; in an MLAB the LAB's carry out is ALM 4's, skipping
  // ALMs 5-9 (the caller passes that on to the LAB below).
  const bool lab_bypass_in = L.bt == CV::LAB && !L.bypass_dis && L.bto_dis;
  bool emit[ALMS_PER_LAB][2] = {};
  bool need_next = false; // the half after the current one is emitted and takes its carry/share
  for (int a = ALMS_PER_LAB - 1; a >= 0; a--) {
    const Alm &al = L.a[a];
    for (int h = 1; h >= 0; h--) {
      if (!al.arith) {
        need_next = false;
        continue;
      }
      emit[a][h] = used[a][h][0] || need_next;
      need_next = emit[a][h] && !(h == 0 && (carry_cut(L, a) || (a == 5 && lab_bypass_in)));
    }
  }
  // Carry into the first half of the LAB from the ALM before.
  for (int a = 0; a < ALMS_PER_LAB; a++) {
    const Alm &al = L.a[a];
    AlmLogic &AL = R.alm[a];
    for (int h = 0; h < 2; h++) {
      HalfLogic &H = AL.h[h];
      if (al.arith) {
        if (!emit[a][h])
          continue;
        H.kind = HK_ARITH;
        H.out = nets.source(a, h, 0);
        int own_p = h ? P_D : P_C, oth_p = h ? P_C : P_D, own_e = h ? P_E1 : P_E0, own_f = h ? P_F1 : P_F0;
        auto pn = [&](int p) { return P.pin[a][p] == NONE ? K1 : P.pin[a][p]; };
        H.ain[0] = pn(P_A);
        H.ain[1] = pn(P_B);
        H.ain[2] = pn(own_p);
        switch (al.h[h].mode) {
        case HM_E: H.ain[3] = pn(own_e); break;
        case HM_FB: H.ain[3] = qnet(a, h, al.h[h].fb); break;
        case HM_PE:
        case HM_PFB: H.ain[3] = pn(oth_p); break;
        default: H.ain[3] = K1; break;
        }
        H.ain[4] = pn(own_f);
        H.lut0 = H.lut1 = 0;
        for (int i = 0; i < 16; i++) {
          if (lut_out(al.mask, 32 * h + (15 ^ i)))
            H.lut0 |= 1 << i;
          if (lut_out(al.mask, 32 * h + 16 + (15 ^ i)))
            H.lut1 |= 1 << i;
        }
        // Carry in.
        bool cut = h == 0 && carry_cut(L, a);
        if (h == 1)
          H.ci = nets.source(a, 0, 3);
        else if (cut)
          H.ci = K0;
        else if (a == 0 || (a == 5 && lab_bypass_in))
          H.ci = carry_in == NONE ? K0 : carry_in;
        else if (L.a[a - 1].arith)
          H.ci = nets.source(a - 1, 1, 3);
        else {
          // Chain starting after a LUT-mode ALM (Quartus does this mid-LAB):
          // the first half is a carry initialiser whose carry out does not
          // depend on its carry in (q0 == !q1), so CI is irrelevant; take 0.
          H.ci = K0;
          bool indep = true;
          for (int i = 0; i < 32 && indep; i++) {
            int i0 = i & 15, i1 = (i & 7) | ((i >> 4) & 1) << 3;
            uint8_t q0 = lut_out(al.mask, 32 * h + (15 ^ i0)), q1 = lut_out(al.mask, 32 * h + 16 + (15 ^ i1));
            indep = q0 == !q1;
          }
          if (!indep || used[a][h][0]) {
            // Quartus starts chains like this at ALM 5 with BTO_DIS set (37
            // LABs in fdtd2d): a LUT-mode ALM is taken to pass carry 0.
            snprintf(buf, sizeof buf, "ALM %d: carry in from LUT-mode ALM %d taken as 0", a, a - 1);
            R.notes.push_back(buf);
          }
        }
        H.co = nets.source(a, h, 3);
        if (al.share) {
          H.share = true;
          int32_t sin;
          if (h == 1)
            sin = nets.source(a, 0, 4);
          else if (cut)
            sin = K0;
          else if (a == 0 || (a == 5 && lab_bypass_in))
            sin = share_in == NONE ? K0 : share_in;
          else if (L.a[a - 1].arith)
            sin = nets.source(a - 1, 1, 4);
          else
            sin = K0; // after a LUT-mode ALM, as for the carry
          H.ain[4] = sin;
          H.lut1 = 0x00ff;
          H.share_out = nets.source(a, h, 4);
          H.share_lut = 0;
          for (int i = 0; i < 16; i++)
            if (lut_out(al.mask, 32 * h + 16 + (15 ^ i)))
              H.share_lut |= 1 << i;
        }
        // Inputs no sub-LUT reads are tied to a constant: whatever net sits
        // on that pin is not part of the function, and naming it can make a
        // false combinational loop (a carry generator's D0 on its own ALM's
        // sum, INT; Yosys's adder model then holds X forever).
        auto dep = [](uint16_t lut, int var) {
          for (int i = 0; i < 16; i++)
            if (!(i >> var & 1) && ((lut >> i) & 1) != ((lut >> (i | 1 << var)) & 1))
              return true;
          return false;
        };
        for (int k = 0; k < 5; k++) {
          if (k == 4 && H.share)
            continue; // the share-in
          bool d = false;
          if (k < 3)
            d = dep(H.lut0, k) || (H.share ? dep(H.share_lut, k) : dep(H.lut1, k));
          else if (k == 3)
            d = dep(H.lut0, 3) || (H.share && dep(H.share_lut, 3));
          else
            d = dep(H.lut1, 3);
          if (!d)
            H.ain[k] = K1;
        }
      } else if (used[a][h][0]) {
        H.kind = HK_LUT;
        H.out = nets.source(a, h, 0);
        H.lut = sup[a][h].fn;
        H.lut.in = sup[a][h].in;
        // A 6-input function with the other half unused: the lut6 slot.
        // (Two 6-input functions in one ALM share their mask and five inputs.)
        if (H.lut.in.size() == 6 && !used[a][1 - h][0]) {
          AL.lut6 = true;
          AL.lut6_half = h;
        }
      }
    }
    // Registers.
    for (int h = 0; h < 2; h++)
      for (int f = 0; f < 2; f++) {
        if (!used[a][h][1 + f])
          continue;
        FF &F = AL.h[h].ff[f];
        F.used = true;
        F.q = qnet(a, h, f);
        int32_t pinnet = P.pin[a][reg_pin(al.h[h], h)];
        if (pinnet == NONE)
          pinnet = K1; // an unrouted input reads logical 1
        bool fp = from_pin(al, h, f);
        F.d = fp ? pinnet : nets.source(a, h, 0);
        if (!fp && al.h[h].sload_en) {
          F.sload = L.sload_en ? Sig{P.din[L.sload_din1 ? 1 : 2], L.sload_inv} : Sig{K0, false};
          F.sdata = pinnet;
        } else {
          F.sload = Sig{K0, false};
          F.sdata = K0;
        }
        if (sclr_applies(al, h, f) && !L.sclr_dis) {
          F.sclr = Sig{P.din[L.sclr_din1 ? 1 : 3], L.sclr_inv};
        } else
          F.sclr = Sig{K0, false};
        int line = al.h[ctl_half(h, f)].clk;
        if (line == 0) {
          F.clk = Sig{K0, false};
          F.ena = Sig{K1, false};
        } else {
          int k = line - 1;
          bool b = L.clk_inv[k]; // picks source B (calibrated: CLKk_INV)
          int32_t src = b ? (L.clkb_din1 ? P.din[1] : P.cin[1]) : (L.clka_din0 ? P.din[0] : P.cin[0]);
          F.clk = Sig{src == NONE ? K0 : src, L.clk_b[k]};
          if (L.en_en[k]) {
            int32_t e = P.din[en_din[k]];
            F.ena = Sig{e == NONE ? K0 : e, L.en_ninv[k]};
          } else
            F.ena = Sig{K1, false};
        }
        int cl = al.h[ctl_half(h, f)].clr & 1;
        int32_t asrc = L.aclr_glob[cl] ? P.aclr[cl] : P.din[cl == 0 ? 3 : 2];
        // Clear active when (line ^ ACLRj_INV) is 0, so MISTRAL_FF's
        // active-low ACLR is line ^ ACLRj_INV. Calibrated by B5 on the SLD
        // hub in base.rbf (docs/jtag.md): with the opposite polarity the
        // decoded hub stays in reset.
        // INT reached the same result on ddr_test's rst_sr registers
        // (cleared by !locked; nextpnr-mistral agrees; docs/flow.md).
        F.aclr = asrc == NONE ? Sig{K1, false} : Sig{asrc, L.aclr_inv[cl]};
      }
  }
  // Unrouted DATAIN lines feeding a used control: physical 0.
  for (auto &AL : R.alm)
    for (auto &H : AL.h)
      for (auto &F : H.ff) {
        if (!F.used)
          continue;
        for (Sig *s : {&F.sclr, &F.sload})
          if (s->net == NONE)
            *s = Sig{K0, s->inv};
      }
  return R;
}

// ============================================================== encode

namespace {

struct Req {
  // Which mask bit, value required.
  int kind;   // 0 comb(h), 1 f0(h), 2 f2(h), 3 shareout(h)
  int h;
  const Fn *fn = nullptr;     // for comb
  const HalfLogic *H = nullptr; // for arith
};

// Mode preference: the order the encoder tries (half modes top, bottom).
// First the default 6-LUT arrangement, then own-E, then feedback variants.
const uint8_t mode_order[] = {HM_PE, HM_E, HM_FB, HM_PFB};

} // namespace

bool is_mode_hint(const Hint &h) {
  return h.mux == CV::TMODE || h.mux == CV::BMODE || h.mux == CV::T_FEEDBACK_SEL || h.mux == CV::B_FEEDBACK_SEL;
}

EncodeResult encode_lab(block_type_t bt, pos_t pos, const AlmLogic alm[ALMS_PER_LAB], const LabPins &P,
                        int32_t carry_into_lab, int32_t share_into_lab, const std::vector<Hint> *mode_hints,
                        bool carry_out_from_alm4) {
  EncodeResult E;
  Lab &L = E.lab;
  L = Lab(bt, pos);
  char buf[256];
  auto err = [&](const std::string &s) { E.errors.push_back(s); };
  auto freeset = [&](CV::bmux_type_t m, int i) { E.free_settings.push_back({m, i}); };
  (void)share_into_lab;

  bool any_used = false;
  for (int a = 0; a < ALMS_PER_LAB; a++)
    any_used |= alm[a].used();

  for (int a = 0; a < ALMS_PER_LAB; a++) {
    const AlmLogic &AL = alm[a];
    Alm &al = L.a[a];
    bool arith = AL.h[0].kind == HK_ARITH || AL.h[1].kind == HK_ARITH;
    al.arith = arith;
    al.share = AL.h[0].share || AL.h[1].share;
    if (arith && (AL.h[0].kind == HK_LUT || AL.h[1].kind == HK_LUT)) {
      snprintf(buf, sizeof buf, "ALM %d: LUT and adder in one ALM", a);
      err(buf);
    }
    // Requirements on the mask.
    std::vector<Req> reqs;
    for (int h = 0; h < 2; h++) {
      const HalfLogic &H = AL.h[h];
      if (H.kind == HK_LUT)
        reqs.push_back({0, h, &H.lut, &H});
      else if (H.kind == HK_ARITH) {
        reqs.push_back({1, h, nullptr, &H});
        if (H.share) {
          if (H.share_out != NONE)
            reqs.push_back({3, h, nullptr, &H});
        } else
          reqs.push_back({2, h, nullptr, &H});
      }
    }
    // Feedback register per half: the one whose Q a function of this half
    // reads without it being on a pin of this ALM.
    auto on_pin = [&](int32_t n) {
      for (int p = 0; p < P_COUNT; p++)
        if (P.pin[a][p] == n)
          return true;
      return false;
    };
    int fbsel[2] = {0, 0}, fbprio[2] = {0, 0};
    bool fb_needed[2] = {false, false}, fb_wanted[2] = {false, false};
    for (int h = 0; h < 2; h++)
      for (int f = 0; f < 2; f++) {
        const FF &F = AL.h[h].ff[f];
        if (!F.used)
          continue;
        bool read = false;
        for (int g = 0; g < 2; g++) {
          const HalfLogic &H = AL.h[g];
          if (H.kind == HK_LUT)
            for (int32_t n : H.lut.in)
              read |= n == F.q;
          if (H.kind == HK_ARITH)
            for (int32_t n : H.ain)
              read |= n == F.q;
        }
        // The feedback register of half h: one its own function reads and
        // cannot get from a pin of the ALM first, then one read only by the
        // other half (through this half's sub-LUT in the 6-LUT modes).
        auto reads_q = [&](const HalfLogic &H) {
          bool r = false;
          if (H.kind == HK_LUT)
            for (int32_t n : H.lut.in)
              r |= n == F.q;
          if (H.kind == HK_ARITH)
            for (int32_t n : H.ain)
              r |= n == F.q;
          return r;
        };
        int prio = !read ? 0 : !reads_q(AL.h[h]) ? 1 : on_pin(F.q) ? 2 : 3;
        if (prio > fbprio[h]) {
          fbprio[h] = prio;
          fbsel[h] = f;
          fb_needed[h] = true;
        }
        // Quartus reads a half's own register through FB when the register
        // is fed by that half (a loop), unless the net is on one of the
        // half's private pins (own P, E, F); a shared pin (A, B) carrying it
        // does not count.
        const HalfLogic &Hh = AL.h[h];
        bool own = P.pin[a][h ? P_D : P_C] == F.q || P.pin[a][h ? P_E1 : P_E0] == F.q ||
                   P.pin[a][h ? P_F1 : P_F0] == F.q;
        bool loop = F.d == Hh.out && Hh.kind != HK_NONE; // register fed by this half's own output
        if (!own && loop) {
          if (Hh.kind == HK_LUT)
            for (int32_t n : Hh.lut.in)
              fb_wanted[h] |= n == F.q;
          if (Hh.kind == HK_ARITH)
            fb_wanted[h] |= Hh.ain[3] == F.q;
        }
      }
    // Enumeration variables.
    Vars V;
    for (int p = 0; p < P_COUNT; p++)
      V.add(P.pin[a][p]);
    int fbvar[2];
    for (int h = 0; h < 2; h++) {
      int32_t q = AL.h[h].ff[fbsel[h]].used ? AL.h[h].ff[fbsel[h]].q : NONE;
      fbvar[h] = q != NONE ? V.add(q) : -1;
    }
    for (int h = 0; h < 2; h++) {
      const HalfLogic &H = AL.h[h];
      if (H.kind == HK_LUT)
        for (int32_t n : H.lut.in)
          V.add(n);
      if (H.kind == HK_ARITH)
        for (int32_t n : H.ain)
          V.add(n);
    }
    // Free feedback variables (register not used): extra variables.
    int nfree = 0;
    int freevar[2] = {-1, -1};
    for (int h = 0; h < 2; h++)
      if (fbvar[h] < 0)
        freevar[h] = int(V.nets.size()) + nfree++;
    int nv = int(V.nets.size()) + nfree;
    if (nv > 14) {
      snprintf(buf, sizeof buf, "ALM %d: too many signals (%d)", a, nv);
      err(buf);
      continue;
    }
    bool solved = reqs.empty();
    uint64_t care = 0, val = 0;
    // Candidate (top, bottom) modes, in the order Quartus prefers them
    // (measured on the calibration designs, docs/asm.md): both halves used
    // or an adder -> 5-LUT halves (e/e) first; one half used -> the 6-LUT
    // arrangement (pe/pe) first, except a single-input buffer, which Quartus
    // places in e/e. The remaining combinations follow, for feedback and the
    // 7-input extended LUT.
    std::vector<std::pair<uint8_t, uint8_t>> cands;
    bool hinted_mode = false, used_hint = false;
    {
      bool two = AL.h[0].kind != HK_NONE && AL.h[1].kind != HK_NONE;
      // One half used: a buffer of one input or the constant 1 go to e/e,
      // like an ALM that holds only registers; everything else (the
      // constant 0 included) to pe/pe.
      auto trivial = [](const HalfLogic &H) {
        return H.kind == HK_LUT && (H.lut.is_identity() || (H.lut.in.empty() && H.lut.bit(0)));
      };
      bool buf1 = !two && !arith && (trivial(AL.h[0]) || trivial(AL.h[1]));
      const uint8_t five_t[2] = {fb_wanted[0] ? HM_FB : HM_E, fb_wanted[0] ? HM_E : HM_FB};
      const uint8_t five_b[2] = {fb_wanted[1] ? HM_FB : HM_E, fb_wanted[1] ? HM_E : HM_FB};
      const uint8_t six_t[2] = {fb_wanted[0] ? HM_PFB : HM_PE, fb_wanted[0] ? HM_PE : HM_PFB};
      const uint8_t six_b[2] = {fb_wanted[1] ? HM_PFB : HM_PE, fb_wanted[1] ? HM_PE : HM_PFB};
      auto add = [&](uint8_t m0, uint8_t m1) {
        for (auto &c : cands)
          if (c.first == m0 && c.second == m1)
            return;
        cands.push_back({m0, m1});
      };
      if (two || arith || buf1) {
        for (uint8_t m0 : five_t)
          for (uint8_t m1 : five_b)
            add(m0, m1);
      }
      for (uint8_t m0 : six_t)
        for (uint8_t m1 : six_b)
          add(m0, m1);
      for (uint8_t m0 : mode_order)
        for (uint8_t m1 : mode_order)
          add(m0, m1);
      if (mode_hints) {
        int hm[2] = {-1, -1};
        static const CV::bmux_type_t tv[4] = {CV::E_0, CV::F_0, CV::D_E, CV::D_F};
        static const CV::bmux_type_t bv[4] = {CV::E_1, CV::F_1, CV::C_E, CV::C_F};
        for (const Hint &h : *mode_hints) {
          if (h.midx != a)
            continue;
          for (int m = 0; m < 4; m++) {
            if (h.mux == CV::TMODE && h.value == uint32_t(tv[m]))
              hm[0] = m;
            if (h.mux == CV::BMODE && h.value == uint32_t(bv[m]))
              hm[1] = m;
          }
          if (h.mux == CV::T_FEEDBACK_SEL && AL.h[0].ff[h.value & 1].used) {
            fbsel[0] = int(h.value & 1);
            fb_needed[0] = true;
          }
          if (h.mux == CV::B_FEEDBACK_SEL && AL.h[1].ff[h.value & 1].used) {
            fbsel[1] = int(h.value & 1);
            fb_needed[1] = true;
          }
        }
        if (hm[0] >= 0 || hm[1] >= 0) {
          uint8_t m0 = hm[0] >= 0 ? uint8_t(hm[0]) : cands[0].first, m1 = hm[1] >= 0 ? uint8_t(hm[1]) : cands[0].second;
          cands.insert(cands.begin(), {m0, m1});
          hinted_mode = true;
        }
      }
    }
    if (hinted_mode) {
      // The hint may name another feedback register: rebuild the variables.
      for (int h = 0; h < 2; h++) {
        int32_t q = AL.h[h].ff[fbsel[h]].used ? AL.h[h].ff[fbsel[h]].q : NONE;
        fbvar[h] = q != NONE ? V.add(q) : -1;
      }
      nfree = 0;
      for (int h = 0; h < 2; h++)
        freevar[h] = fbvar[h] < 0 ? int(V.nets.size()) + nfree++ : -1;
      nv = int(V.nets.size()) + nfree;
    }
    for (auto &cm : cands) {
      uint8_t m0 = cm.first, m1 = cm.second;
      if (solved)
        break;
      {
        // Feedback modes only where a register is read through FB (or a
        // hint asks for them).
        bool hinted = hinted_mode && &cm == &cands[0];
        if (!hinted && (m0 == HM_FB || m0 == HM_PFB) && !fb_needed[0])
          continue;
        if (!hinted && (m1 == HM_FB || m1 == HM_PFB) && !fb_needed[1])
          continue;
        al.h[0].mode = m0;
        al.h[1].mode = m1;
        care = val = 0;
        bool ok = true;
        std::vector<uint8_t> fin;
        for (uint32_t b = 0; b < (1u << nv) && ok; b++) {
          uint8_t ph[P_COUNT], fbp[2];
          for (int p = 0; p < P_COUNT; p++)
            ph[p] = P.pin[a][p] == NONE ? 0 : !V.val(P.pin[a][p], b);
          for (int h = 0; h < 2; h++)
            fbp[h] = fbvar[h] >= 0 ? !((b >> fbvar[h]) & 1) : (b >> freevar[h]) & 1;
          for (const Req &r : reqs) {
            int bit;
            uint8_t want;
            const HalfLogic &H = *r.H;
            if (r.kind == 0) {
              int oh = AL.lut6 ? AL.lut6_half : r.h;
              bit = comb_bit(al, oh, ph, fbp);
              fin.assign(r.fn->in.size(), 0);
              for (size_t k = 0; k < fin.size(); k++)
                fin[k] = V.val(r.fn->in[k], b);
              want = r.fn->eval(fin);
            } else {
              auto av = [&](int k) { return V.val(H.ain[k], b); };
              uint32_t i0 = av(0) | av(1) << 1 | av(2) << 2 | av(3) << 3;
              if (r.kind == 1) {
                bit = f0_bit(al, r.h, ph, fbp);
                want = (H.lut0 >> i0) & 1;
              } else if (r.kind == 2) {
                bit = f2_bit(al, r.h, ph);
                uint32_t i1 = av(0) | av(1) << 1 | av(2) << 2 | av(4) << 3;
                want = (H.lut1 >> i1) & 1;
              } else {
                bit = shareout_bit(al, r.h, ph, fbp);
                want = (H.share_lut >> i0) & 1;
              }
            }
            uint64_t m = uint64_t(1) << bit;
            uint64_t stored = want ? 0 : m; // stored complemented
            if (care & m) {
              if ((val & m) != stored) {
                ok = false;
                break;
              }
            } else {
              care |= m;
              val |= stored;
            }
          }
        }
        solved = ok;
        if (ok && hinted) {
          used_hint = true;
          freeset(CV::TMODE, a);
          freeset(CV::BMODE, a);
          freeset(CV::T_FEEDBACK_SEL, a);
          freeset(CV::B_FEEDBACK_SEL, a);
        }
      }
    }
    if (!solved) {
      snprintf(buf, sizeof buf, "ALM %d: no LUT arrangement realises its functions on the routed pins", a);
      err(buf);
      al.h[0].mode = al.h[1].mode = HM_PE;
    }
    for (int h = 0; h < 2; h++) {
      bool reads = al.h[h].mode == HM_FB || al.h[h].mode == HM_PFB;
      al.h[h].fb = reads ? fbsel[h] : 0;
      if (!reads)
        fb_needed[h] = false; // the setting is free (see below)
    }
    (void)used_hint;
    if (reqs.empty()) {
      // No LUT: registers only (fed from the E/F pins) -> e/e; unused -> default.
      bool ffs = AL.h[0].ff[0].used || AL.h[0].ff[1].used || AL.h[1].ff[0].used || AL.h[1].ff[1].used;
      al.h[0].mode = ffs ? HM_E : HM_PE;
      al.h[1].mode = ffs ? HM_E : HM_PE;
    }
    // Don't-care bits. Quartus's fill (measured): a half in a 5-LUT mode
    // (e, fb) and an adder half hold their function replicated over unrouted
    // inputs; the 6-LUT arrangement (pe, pfb) and unused halves are 0.
    // Other differences travel as x.dc hints.
    const uint64_t care0 = care;
    // Don't-care bits. Quartus's fill (measured, docs/asm.md): a half in a
    // 5-LUT mode (e, fb) and an adder half hold their function as if each
    // logical input were read from one pin only -- its own private pin first
    // (P, then E/TA, then F), then B, then A -- so the mask does not depend
    // on unrouted pins nor on a second pin carrying the same net. The 6-LUT
    // arrangement (pe, pfb) and unused halves are filled with 0.
    for (int h = 0; h < 2; h++) {
      bool five = arith || al.h[h].mode == HM_E || al.h[h].mode == HM_FB;
      if (!five || AL.h[h].kind == HK_NONE)
        continue;
      const HalfLogic &H = AL.h[h];
      int own_p = h ? P_D : P_C, own_e = h ? P_E1 : P_E0, own_f = h ? P_F1 : P_F0;
      bool fbmode = al.h[h].mode == HM_FB;
      int32_t fbq = fbvar[h] >= 0 ? V.nets[fbvar[h]] : NONE;
      // Address slots: 0 a, 1 b, 2 p, 3 ta (E own or FB), 4 F own.
      const int slot_pin[5] = {P_A, P_B, own_p, fbmode ? -1 : own_e, own_f};
      auto chosen_slot = [&](int32_t n, bool use_f, bool use_ta) -> int {
        if (n < 2)
          return -1;
        static const int pref[5] = {2, 3, 4, 1, 0};
        for (int k : pref) {
          if ((k == 4 && !use_f) || (k == 3 && !use_ta))
            continue;
          if (k == 3 && fbmode) {
            if (n == fbq)
              return 3;
            continue;
          }
          if (slot_pin[k] >= 0 && P.pin[a][slot_pin[k]] == n)
            return k;
        }
        return -1;
      };
      auto value = [&](int32_t n, int slot, uint32_t addr) -> uint8_t {
        if (n == K0 || n == K1)
          return n == K1;
        if (slot < 0)
          return 0;
        return !((addr >> slot) & 1); // physical bit -> logical
      };
      for (int i = 0; i < 32; i++) {
        int bit = 32 * h + i;
        if ((care >> bit) & 1)
          continue;
        uint8_t want;
        if (!arith) {
          // comb = F ? v : u; u/v addressed by a b p ta; bit 4 = F.
          uint32_t addr = (i & 15) | ((i >> 4) & 1) << 4;
          std::vector<uint8_t> fin(H.lut.in.size());
          for (size_t k = 0; k < fin.size(); k++)
            fin[k] = value(H.lut.in[k], chosen_slot(H.lut.in[k], true, true), addr);
          want = H.lut.eval(fin);
        } else {
          bool hi = i >= 16;
          uint32_t addr = i & 15; // a b p + bit 3 (ta for f0 / share-out, F for f2)
          auto av = [&](int k) {
            int32_t n = H.ain[k];
            int sl;
            if (k == 3)
              sl = chosen_slot(n, false, true) == 3 ? 3 : chosen_slot(n, false, false);
            else if (k == 4)
              sl = chosen_slot(n, true, false) == 4 ? 3 : chosen_slot(n, false, false); // F sits on address bit 3 in f2
            else
              sl = chosen_slot(n, false, false);
            return value(n, sl, addr);
          };
          uint32_t i0 = av(0) | av(1) << 1 | av(2) << 2 | av(3) << 3;
          if (!hi)
            want = (H.lut0 >> i0) & 1;
          else if (H.share)
            want = (H.share_lut >> i0) & 1;
          else
            want = (H.lut1 >> (av(0) | av(1) << 1 | av(2) << 2 | av(4) << 3)) & 1;
        }
        if (!want)
          val |= uint64_t(1) << bit;
        else
          val &= ~(uint64_t(1) << bit);
      }
    }
    al.mask = val;
    E.dc[a] = ~care0;

    // Registers.
    for (int h = 0; h < 2 && !AL.used(); h++) {
      static const CV::bmux_type_t frees[2][6] = {
          {CV::TPKREG0, CV::TPKREG1, CV::TSLOAD_EN, CV::TSCLR_DIS, CV::TEF_SEL, CV::T_FEEDBACK_SEL},
          {CV::BPKREG0, CV::BPKREG1, CV::BSLOAD_EN, CV::BSCLR_DIS, CV::BEF_SEL, CV::B_FEEDBACK_SEL}};
      for (auto m : frees[h])
        freeset(m, a);
      static const CV::bmux_type_t dff[2][3] = {{CV::TDFF0, CV::TDFF1, CV::TDFF1L}, {CV::BDFF0, CV::BDFF1, CV::BDFF1L}};
      for (auto m : dff[h])
        freeset(m, a);
      freeset(h ? CV::BMODE : CV::TMODE, a);
    }
    for (int h = 0; h < 2 && AL.used(); h++) {
      const HalfLogic &H = AL.h[h];
      Half &hh = al.h[h];
      int32_t pinneed = NONE;
      bool any_sclr = false;
      for (int f = 0; f < 2; f++) {
        const FF &F = H.ff[f];
        if (!F.used) {
          hh.pk[1 - f] = true; // Quartus: unused register -> PKREG set
          freeset(h ? (f ? CV::BPKREG0 : CV::BPKREG1) : (f ? CV::TPKREG0 : CV::TPKREG1), a);
          continue;
        }
        bool fp = F.d != H.out || H.kind == HK_NONE;
        hh.pk[1 - f] = fp;
        if (fp)
          pinneed = F.d;
        if (!fp && !(F.sload.net == K0 && !F.sload.inv)) {
          hh.sload_en = true;
          pinneed = F.sdata;
        }
        if (!(F.sclr.net == K0 && !F.sclr.inv))
          any_sclr = true;
      }
      hh.sclr_dis = !any_sclr;
      {
        // The setting only matters for registers on the pin path or with load enabled.
        bool matters = false;
        for (int f = 0; f < 2; f++)
          matters |= H.ff[f].used && (hh.sload_en || hh.pk[1 - f]);
        if (!matters)
          freeset(h ? CV::BSCLR_DIS : CV::TSCLR_DIS, a);
      }
      if (pinneed != NONE && pinneed != K1) {
        int pe = h ? P_E1 : P_E0, pf = h ? P_F0 : P_F1;
        if (P.pin[a][pe] == pinneed && P.pin[a][pf] == pinneed)
          freeset(h ? CV::BEF_SEL : CV::TEF_SEL, a); // both pins carry it (ddr_test): either will do
        if (P.pin[a][pe] == pinneed)
          hh.ef_f = false;
        else if (P.pin[a][pf] == pinneed)
          hh.ef_f = true;
        else {
          snprintf(buf, sizeof buf, "ALM %d half %d: register data not on %s or %s", a, h, pin_names[pe], pin_names[pf]);
          err(buf);
        }
      } else if (pinneed == K1) {
        // Constant 1 on the pin path: an unrouted E/F pin (reads logical 1).
        int pe = h ? P_E1 : P_E0, pf = h ? P_F0 : P_F1;
        if (P.pin[a][pe] == NONE && P.pin[a][pf] == NONE)
          freeset(h ? CV::BEF_SEL : CV::TEF_SEL, a);
        else if (P.pin[a][pe] != NONE && P.pin[a][pf] == NONE)
          hh.ef_f = true;
        else if (P.pin[a][pe] != NONE) {
          snprintf(buf, sizeof buf, "ALM %d half %d: constant register data needs %s or %s unrouted", a, h,
                   pin_names[pe], pin_names[pf]);
          err(buf);
        }
      } else
        freeset(h ? CV::BEF_SEL : CV::TEF_SEL, a);
      if (!H.ff[0].used && !H.ff[1].used) {
        freeset(h ? CV::BSLOAD_EN : CV::TSLOAD_EN, a);
        freeset(h ? CV::BSCLR_DIS : CV::TSCLR_DIS, a);
      }
      // Output ports.
      for (int k = 0; k < 3; k++) {
        int32_t n = P.out[a][h * 3 + k];
        const FF &F = H.ff[k == 0 ? 0 : 1];
        static const CV::bmux_type_t dff[2][3] = {{CV::TDFF0, CV::TDFF1, CV::TDFF1L}, {CV::BDFF0, CV::BDFF1, CV::BDFF1L}};
        if (n == NONE) {
          freeset(dff[h][k], a);
          continue;
        }
        if (F.used && n == F.q)
          hh.reg[k] = true;
        else if (H.kind != HK_NONE && n == H.out)
          hh.reg[k] = false;
        else {
          snprintf(buf, sizeof buf, "ALM %d output %d: net is neither the register nor the LUT output", a, h * 3 + k);
          err(buf);
        }
      }
      if (!fb_needed[h])
        freeset(h ? CV::B_FEEDBACK_SEL : CV::T_FEEDBACK_SEL, a);
    }
  }

  // ---- LAB-wide control lines --------------------------------------------
  // Clock line = (clock, enable). Registers T0+B1 share the top half's
  // TCLK_SEL, T1+B0 the bottom's BCLK_SEL.
  struct Line {
    Sig clk, ena;
  };
  std::vector<Line> lines;
  int line_of[ALMS_PER_LAB][2] = {}; // per ALM half (clk setting owner): 0 = none, else line+1
  auto din_of = [&](int32_t n, int which) { return P.din[which] == n; };
  for (int a = 0; a < ALMS_PER_LAB; a++)
    for (int g = 0; g < 2; g++) { // g = owner half of the clk setting
      const FF *F1 = alm[a].h[g].ff[0].used ? &alm[a].h[g].ff[0] : nullptr; // (g,0): owner g^0 = g
      const FF *F2 = alm[a].h[1 - g].ff[1].used ? &alm[a].h[1 - g].ff[1] : nullptr; // (1-g,1): owner (1-g)^1 = g
      const FF *F = F1 ? F1 : F2;
      if (!F) {
        freeset(g ? CV::BCLK_SEL : CV::TCLK_SEL, a);
        freeset(g ? CV::BCLR_SEL : CV::TCLR_SEL, a);
        continue;
      }
      if (F1 && F2 && (F1->clk != F2->clk || F1->ena != F2->ena)) {
        snprintf(buf, sizeof buf, "ALM %d: registers sharing clock select %d differ in clock or enable", a, g);
        err(buf);
      }
      {
        bool noclr = (!F1 || (F1->aclr.net == K1 && !F1->aclr.inv)) && (!F2 || (F2->aclr.net == K1 && !F2->aclr.inv));
        if (noclr)
          freeset(g ? CV::BCLR_SEL : CV::TCLR_SEL, a); // any inactive clear line will do
      }
      if (F->clk.net == K0) // no clock: line off
        continue;
      int li = -1;
      for (size_t i = 0; i < lines.size(); i++)
        if (lines[i].clk == F->clk && lines[i].ena == F->ena)
          li = int(i);
      if (li < 0) {
        lines.push_back({F->clk, F->ena});
        li = int(lines.size() - 1);
      }
      line_of[a][g] = li + 1;
    }
  if (lines.size() > 3)
    err("more than 3 clock/enable combinations in one LAB");
  // Assign lines to LAB clock lines 0..2: a line with an enable must use the
  // line whose enable comes from the DATAIN carrying it.
  int phys_of[3] = {-1, -1, -1};
  bool taken[3] = {};
  for (size_t i = 0; i < lines.size() && i < 3; i++) {
    if (lines[i].ena.is_const())
      continue;
    for (int k = 0; k < 3; k++)
      if (!taken[k] && din_of(lines[i].ena.net, en_din[k])) {
        phys_of[i] = k;
        taken[k] = true;
        break;
      }
    if (phys_of[i] < 0)
      err("clock enable not on a DATAIN line that drives an enable");
  }
  // Lines without an enable take the free physical lines in order of first
  // use (ALM 0 to 9). With two or more such lines Quartus's numbering is not
  // a function of the logic (measured on fdtd2d), so it is a free choice.
  std::vector<size_t> rest;
  for (size_t i = 0; i < lines.size() && i < 3; i++)
    if (phys_of[i] < 0)
      rest.push_back(i);
  if (rest.size() >= 2) {
    static const CV::bmux_type_t lm[12] = {CV::CLK0_SEL, CV::CLK1_SEL, CV::CLK2_SEL, CV::CLK0_INV, CV::CLK1_INV, CV::CLK2_INV,
                                           CV::EN0_EN,   CV::EN1_EN,   CV::EN2_EN,   CV::EN0_NINV, CV::EN1_NINV, CV::EN2_NINV};
    for (auto m : lm)
      freeset(m, -1);
    for (int a = 0; a < ALMS_PER_LAB; a++) {
      freeset(CV::TCLK_SEL, a);
      freeset(CV::BCLK_SEL, a);
    }
  }
  for (size_t i : rest) {
    for (int k = 0; k < 3; k++)
      if (!taken[k]) {
        phys_of[i] = k;
        taken[k] = true;
        break;
      }
  }
  for (size_t i = 0; i < lines.size() && i < 3; i++) {
    int k = phys_of[i];
    if (k < 0)
      continue;
    const Line &ln = lines[i];
    // Clock source: CLKIN.0 / DATAIN.0 (A) or CLKIN.1 / DATAIN.1 (B).
    bool b;
    if (P.cin[0] == ln.clk.net)
      b = false;
    else if (P.cin[1] == ln.clk.net)
      b = true;
    else if (P.din[0] == ln.clk.net) {
      b = false;
      L.clka_din0 = true;
    } else if (P.din[1] == ln.clk.net) {
      b = true;
      L.clkb_din1 = true;
    } else {
      err("clock not on CLKIN.0/1 or DATAIN.0/1");
      b = false;
    }
    L.clk_inv[k] = b;
    L.clk_b[k] = ln.clk.inv;
    if (ln.ena.is_const()) {
      if (!ln.ena.const_value())
        err("register enable tied to 0");
      L.en_en[k] = false;
    } else {
      L.en_en[k] = true;
      L.en_ninv[k] = ln.ena.inv;
    }
  }
  for (int a = 0; a < ALMS_PER_LAB; a++)
    for (int g = 0; g < 2; g++)
      if (line_of[a][g])
        L.a[a].h[g].clk = uint8_t(phys_of[line_of[a][g] - 1] + 1);
  // Unused lines: Quartus selects the other clock source (B when the used
  // lines take A, and the reverse).
  if (!lines.empty()) {
    int k0 = phys_of[0];
    for (int k = 0; k < 3; k++)
      if (!taken[k] && k0 >= 0)
        L.clk_inv[k] = !L.clk_inv[k0];
  }

  // Synchronous clear and load.
  Sig sclr{NONE, false}, sload{NONE, false};
  bool sclr_needs_sload_off = false;
  for (int a = 0; a < ALMS_PER_LAB; a++)
    for (int h = 0; h < 2; h++)
      for (int f = 0; f < 2; f++) {
        const FF &F = alm[a].h[h].ff[f];
        if (!F.used)
          continue;
        if (!(F.sclr.net == K0 && !F.sclr.inv)) {
          if (sclr.net != NONE && sclr != F.sclr)
            err("two synchronous clears in one LAB");
          sclr = F.sclr;
          if (!from_pin(L.a[a], h, f) && !L.a[a].h[h].sload_en) {
            L.a[a].h[h].sload_en = true; // the clear acts only on the pin path or with load enabled
            sclr_needs_sload_off = true;
          }
        }
        if (!(F.sload.net == K0 && !F.sload.inv)) {
          if (sload.net != NONE && sload != F.sload)
            err("two synchronous loads in one LAB");
          sload = F.sload;
        }
      }
  if (sclr.net != NONE) {
    if (P.din[1] == sclr.net)
      L.sclr_din1 = true;
    else if (P.din[3] != sclr.net)
      err("synchronous clear not on DATAIN.1 or DATAIN.3");
    L.sclr_inv = sclr.inv;
  } else {
    freeset(CV::SCLR_SEL, -1);
    freeset(CV::SCLR_INV, -1);
    freeset(CV::SCLR_DIS, -1);
  }
  if (sload.net != NONE) {
    if (sclr_needs_sload_off)
      err("synchronous clear without load on a register in a LAB that also loads");
    L.sload_en = true;
    if (P.din[2] == sload.net)
      L.sload_din1 = false;
    else if (P.din[1] != sload.net)
      err("synchronous load not on DATAIN.1 or DATAIN.2");
    L.sload_inv = sload.inv;
  } else {
    L.sload_en = !sclr_needs_sload_off;
    if (!sclr_needs_sload_off)
      freeset(CV::SLOAD_EN, -1);
    freeset(CV::SLOAD_SEL, -1);
    freeset(CV::SLOAD_INV, -1);
  }
  // Asynchronous clears.
  Sig aclr[2] = {{NONE, false}, {NONE, false}};
  int nclr = 0;
  for (int a = 0; a < ALMS_PER_LAB; a++)
    for (int h = 0; h < 2; h++)
      for (int f = 0; f < 2; f++) {
        const FF &F = alm[a].h[h].ff[f];
        if (!F.used || (F.aclr.net == K1 && !F.aclr.inv))
          continue;
        int j = -1;
        for (int i = 0; i < nclr; i++)
          if (aclr[i] == F.aclr)
            j = i;
        if (j < 0) {
          if (nclr == 2) {
            err("more than two asynchronous clears in one LAB");
            continue;
          }
          aclr[nclr++] = F.aclr;
        }
      }
  bool line_used[2] = {false, false};
  for (int j = 0; j < nclr; j++) {
    int jj = j;
    // The clear's line follows the router's pin: ACLR.j, or DATAIN.3 (line 0) / DATAIN.2 (line 1).
    if (P.aclr[0] == aclr[j].net || P.din[3] == aclr[j].net)
      jj = 0;
    else if (P.aclr[1] == aclr[j].net || P.din[2] == aclr[j].net)
      jj = 1;
    line_used[jj] = true;
    L.aclr_glob[jj] = P.aclr[jj] == aclr[j].net;
    L.aclr_inv[jj] = aclr[j].inv;
    for (int a = 0; a < ALMS_PER_LAB; a++)
      for (int h = 0; h < 2; h++)
        for (int f = 0; f < 2; f++) {
          const FF &F = alm[a].h[h].ff[f];
          if (F.used && F.aclr == aclr[j])
            L.a[a].h[ctl_half(h, f)].clr = uint8_t(jj);
        }
  }
  bool any_ff = false;
  for (int a = 0; a < ALMS_PER_LAB; a++)
    for (int h = 0; h < 2; h++)
      any_ff |= alm[a].h[h].ff[0].used || alm[a].h[h].ff[1].used;
  (void)any_used;
  if (any_ff && !line_used[0])
    L.aclr_glob[0] = true; // Quartus: line 0 not used by a clear -> ACLR0_SEL = aclr0 (global line, unused; ddr_test)
  // The pairing of xCLR_SEL with registers is not calibrated (ctl_half or per
  // half, docs/flow.md): a half without registers of its own pairing takes the
  // other half's line, so the ALM is right under both readings when all its
  // registers share one clear (alm::check_alm requires that).
  for (int a = 0; a < ALMS_PER_LAB; a++)
    for (int g = 0; g < 2; g++) {
      bool own = alm[a].h[g].ff[0].used || alm[a].h[1 - g].ff[1].used;
      bool other = alm[a].h[1 - g].ff[0].used || alm[a].h[g].ff[1].used;
      if (!own && other)
        L.a[a].h[g].clr = L.a[a].h[1 - g].clr;
    }
  for (int j = 0; j < 2; j++) {
    if (line_used[j])
      continue;
    freeset(j ? CV::ACLR1_SEL : CV::ACLR0_SEL, -1);
    freeset(j ? CV::ACLR1_INV : CV::ACLR0_INV, -1);
  }

  // Carry chain cuts: let the carry into ALM 0 / ALM 5 through when the
  // chain continues there.
  auto ci_continues = [&](int a) {
    const HalfLogic &H = alm[a].h[0];
    if (H.kind != HK_ARITH || H.ci == K0 || H.ci == NONE)
      return false;
    if (a == 0)
      return carry_into_lab != NONE && H.ci == carry_into_lab;
    const HalfLogic &Pv = alm[a - 1].h[1];
    return Pv.kind == HK_ARITH && H.ci == Pv.co;
  };
  L.tto_dis = ci_continues(0);
  L.bto_dis = ci_continues(5);
  bool bypass = false;
  {
    // The carry entering the LAB taken by ALM 5 directly (LAB bypass).
    const HalfLogic &H5 = alm[5].h[0];
    if (bt == CV::LAB && !L.bto_dis && H5.kind == HK_ARITH && carry_into_lab != NONE && H5.ci == carry_into_lab) {
      L.bto_dis = true;
      bypass = true;
    }
    if (bt == CV::MLAB && carry_out_from_alm4)
      bypass = true;
  }
  L.bypass_dis = !bypass;
  if (!bypass)
    freeset(CV::BYPASS_DIS, -1);
  if (!L.tto_dis)
    freeset(CV::TTO_DIS, -1);
  if (!L.bto_dis)
    freeset(CV::BTO_DIS, -1);
  for (int k = 0; k < 3; k++)
    if (!taken[k]) {
      static const CV::bmux_type_t cs[3] = {CV::CLK0_SEL, CV::CLK1_SEL, CV::CLK2_SEL};
      static const CV::bmux_type_t ci[3] = {CV::CLK0_INV, CV::CLK1_INV, CV::CLK2_INV};
      static const CV::bmux_type_t ee[3] = {CV::EN0_EN, CV::EN1_EN, CV::EN2_EN};
      static const CV::bmux_type_t en[3] = {CV::EN0_NINV, CV::EN1_NINV, CV::EN2_NINV};
      freeset(cs[k], -1);
      freeset(ci[k], -1);
      freeset(ee[k], -1);
      freeset(en[k], -1);
    }
  freeset(CV::CLKA_SEL, -1);
  freeset(CV::CLKB_SEL, -1);
  return E;
}

// ============================================================== hints

namespace {

// All settings of a Lab in a comparable form: (mux, midx) -> value.
std::map<std::pair<int, int>, uint64_t> lab_values(const Lab &L) {
  std::map<std::pair<int, int>, uint64_t> v;
  auto put = [&](CV::bmux_type_t m, int i, uint64_t x) { v[{int(m), i}] = x; };
  static const CV::bmux_type_t md_t[4] = {CV::E_0, CV::F_0, CV::D_E, CV::D_F};
  static const CV::bmux_type_t md_b[4] = {CV::E_1, CV::F_1, CV::C_E, CV::C_F};
  static const CV::bmux_type_t ck[4] = {CV::OFF, CV::CLK0, CV::CLK1, CV::CLK2};
  for (int i = 0; i < ALMS_PER_LAB; i++) {
    const Alm &a = L.a[i];
    put(CV::LUT_MASK, i, a.mask);
    put(CV::ARITH_SEL, i, a.arith ? CV::ADDER : CV::LUT);
    put(CV::SHARE, i, a.share);
    if (a.h[0].mode != HM_RAM)
      put(CV::TMODE, i, md_t[a.h[0].mode]);
    if (a.h[1].mode != HM_RAM)
      put(CV::BMODE, i, md_b[a.h[1].mode]);
    const CV::bmux_type_t T[2][14] = {
        {CV::TEF_SEL, CV::TPKREG0, CV::TPKREG1, CV::TSLOAD_EN, CV::TSCLR_DIS, CV::TCLK_SEL, CV::TCLR_SEL,
         CV::T_FEEDBACK_SEL, CV::TDFF0, CV::TDFF1, CV::TDFF1L},
        {CV::BEF_SEL, CV::BPKREG0, CV::BPKREG1, CV::BSLOAD_EN, CV::BSCLR_DIS, CV::BCLK_SEL, CV::BCLR_SEL,
         CV::B_FEEDBACK_SEL, CV::BDFF0, CV::BDFF1, CV::BDFF1L}};
    for (int h = 0; h < 2; h++) {
      const Half &hh = a.h[h];
      put(T[h][0], i, hh.ef_f ? CV::F : CV::E);
      put(T[h][1], i, hh.pk[0]);
      put(T[h][2], i, hh.pk[1]);
      put(T[h][3], i, hh.sload_en);
      put(T[h][4], i, hh.sclr_dis);
      put(T[h][5], i, ck[hh.clk & 3]);
      put(T[h][6], i, hh.clr);
      put(T[h][7], i, hh.fb);
      for (int k = 0; k < 3; k++)
        put(T[h][8 + k], i, hh.reg[k] ? CV::REG : CV::NLUT);
    }
  }
  put(CV::CLKA_SEL, -1, L.clka_din0 ? CV::DIN0 : CV::CIN0);
  put(CV::CLKB_SEL, -1, L.clkb_din1 ? CV::DIN1 : CV::CIN1);
  const CV::bmux_type_t cs[3] = {CV::CLK0_SEL, CV::CLK1_SEL, CV::CLK2_SEL};
  const CV::bmux_type_t ci[3] = {CV::CLK0_INV, CV::CLK1_INV, CV::CLK2_INV};
  const CV::bmux_type_t ee[3] = {CV::EN0_EN, CV::EN1_EN, CV::EN2_EN};
  const CV::bmux_type_t en[3] = {CV::EN0_NINV, CV::EN1_NINV, CV::EN2_NINV};
  for (int k = 0; k < 3; k++) {
    put(cs[k], -1, L.clk_b[k] ? CV::CLKB : CV::CLKA);
    put(ci[k], -1, L.clk_inv[k]);
    put(ee[k], -1, L.en_en[k]);
    put(en[k], -1, L.en_ninv[k]);
  }
  put(CV::SCLR_SEL, -1, L.sclr_din1 ? CV::DIN1 : CV::DIN3);
  put(CV::SCLR_DIS, -1, L.sclr_dis);
  put(CV::SCLR_INV, -1, L.sclr_inv);
  put(CV::SLOAD_SEL, -1, L.sload_din1 ? CV::DIN1 : CV::DIN2);
  put(CV::SLOAD_EN, -1, L.sload_en);
  put(CV::SLOAD_INV, -1, L.sload_inv);
  put(CV::ACLR0_SEL, -1, L.aclr_glob[0] ? CV::ACLR0 : CV::DIN3);
  put(CV::ACLR1_SEL, -1, L.aclr_glob[1] ? CV::ACLR1 : CV::DIN2);
  put(CV::ACLR0_INV, -1, L.aclr_inv[0]);
  put(CV::ACLR1_INV, -1, L.aclr_inv[1]);
  put(CV::TTO_DIS, -1, L.tto_dis);
  put(CV::BTO_DIS, -1, L.bto_dis);
  put(CV::BYPASS_DIS, -1, L.bypass_dis);
  return v;
}

bool is_mux_valued(CV::bmux_type_t m) {
  switch (m) {
  case CV::ARITH_SEL: case CV::TMODE: case CV::BMODE: case CV::TEF_SEL: case CV::BEF_SEL: case CV::TCLK_SEL:
  case CV::BCLK_SEL: case CV::TDFF0: case CV::TDFF1: case CV::TDFF1L: case CV::BDFF0: case CV::BDFF1: case CV::BDFF1L:
  case CV::CLKA_SEL: case CV::CLKB_SEL: case CV::CLK0_SEL: case CV::CLK1_SEL: case CV::CLK2_SEL: case CV::SCLR_SEL:
  case CV::SLOAD_SEL: case CV::ACLR0_SEL: case CV::ACLR1_SEL:
    return true;
  default:
    return false;
  }
}

} // namespace

void apply_hints(Lab &L, const std::vector<Hint> &hints) {
  for (const Hint &h : hints) {
    int i = h.midx < 0 ? 0 : h.midx;
    Alm &a = L.a[i];
    uint32_t v = h.value;
    switch (h.mux) {
    case CV::TMODE: case CV::BMODE: {
      static const CV::bmux_type_t t[4] = {CV::E_0, CV::F_0, CV::D_E, CV::D_F};
      static const CV::bmux_type_t b[4] = {CV::E_1, CV::F_1, CV::C_E, CV::C_F};
      int hh = h.mux == CV::BMODE;
      for (int m = 0; m < 4; m++)
        if ((hh ? b : t)[m] == v)
          a.h[hh].mode = uint8_t(m);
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
    case CV::TCLK_SEL: case CV::BCLK_SEL: {
      int hh = h.mux == CV::BCLK_SEL;
      a.h[hh].clk = v == CV::CLK0 ? 1 : v == CV::CLK1 ? 2 : v == CV::CLK2 ? 3 : 0;
      break;
    }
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
    default: break;
    }
  }
}

std::vector<Hint> diff_hints(const EncodeResult &enc, const Lab &actual, std::vector<std::string> &unexplained) {
  std::vector<Hint> hints;
  auto ev = lab_values(enc.lab), av = lab_values(actual);
  std::set<std::pair<int, int>> freeset;
  for (auto &f : enc.free_settings)
    freeset.insert({int(f.first), f.second});
  char buf[200];
  for (auto &e : av) {
    auto it = ev.find(e.first);
    uint64_t want = e.second, got = it == ev.end() ? ~want : it->second;
    if (want == got)
      continue;
    CV::bmux_type_t m = CV::bmux_type_t(e.first.first);
    int i = e.first.second;
    if (m == CV::LUT_MASK) {
      uint64_t d = (want ^ got);
      if (d & ~enc.dc[i]) {
        snprintf(buf, sizeof buf, "LUT_MASK[%d] care bits differ: actual %016llx encoded %016llx care %016llx", i,
                 (unsigned long long)want, (unsigned long long)got, (unsigned long long)~enc.dc[i]);
        unexplained.push_back(buf);
      }
      continue; // don't-care fill is carried separately (x.dc)
    }
    if (freeset.count(e.first))
      hints.push_back({m, i, uint32_t(want)});
    else {
      snprintf(buf, sizeof buf, "%s%s actual %s encoded %s", CV::bmux_type_names[m],
               i >= 0 ? ("[" + std::to_string(i) + "]").c_str() : "",
               is_mux_valued(m) ? CV::bmux_type_names[want] : std::to_string(want).c_str(),
               is_mux_valued(m) ? CV::bmux_type_names[got] : std::to_string(got).c_str());
      unexplained.push_back(buf);
    }
  }
  return hints;
}

std::string hint_text(const Hint &h, block_type_t bt) {
  (void)bt;
  std::string k = std::string("x.h.") + CV::bmux_type_names[h.mux];
  if (h.midx >= 0)
    k += "." + std::to_string(h.midx);
  k += "=";
  k += is_mux_valued(h.mux) ? CV::bmux_type_names[h.value] : std::to_string(h.value);
  return k;
}

bool parse_hint(const std::string &key, const std::string &value, block_type_t bt, Hint &out) {
  (void)bt;
  if (key.rfind("x.h.", 0) != 0)
    return false;
  std::string m = key.substr(4);
  int idx = -1;
  auto dot = m.find('.');
  if (dot != std::string::npos) {
    idx = std::stoi(m.substr(dot + 1));
    m = m.substr(0, dot);
  }
  CV::bmux_type_t mt = CV::bmux_type_t(0);
  bool found = false;
  for (int i = 0; CV::bmux_type_names[i]; i++)
    if (m == CV::bmux_type_names[i]) {
      mt = CV::bmux_type_t(i);
      found = true;
      break;
    }
  if (!found)
    return false;
  out.mux = mt;
  out.midx = idx;
  if (is_mux_valued(mt)) {
    for (int i = 0; CV::bmux_type_names[i]; i++)
      if (value == CV::bmux_type_names[i]) {
        out.value = uint32_t(i);
        return true;
      }
    return false;
  }
  out.value = uint32_t(std::stoul(value));
  return true;
}

namespace {

// Equal as functions over the union of their input nets?
bool same_function(const std::vector<int32_t> &ia, const std::function<int(const std::vector<uint8_t> &)> &fa,
                   const std::vector<int32_t> &ib, const std::function<int(const std::vector<uint8_t> &)> &fb) {
  Vars V;
  for (int32_t n : ia)
    V.add(n);
  for (int32_t n : ib)
    V.add(n);
  if (V.nets.size() > 16)
    return false;
  std::vector<uint8_t> va(ia.size()), vb(ib.size());
  for (uint32_t b = 0; b < (1u << V.nets.size()); b++) {
    for (size_t k = 0; k < ia.size(); k++)
      va[k] = V.val(ia[k] == NONE ? K1 : ia[k], b);
    for (size_t k = 0; k < ib.size(); k++)
      vb[k] = V.val(ib[k] == NONE ? K1 : ib[k], b);
    if (fa(va) != fb(vb))
      return false;
  }
  return true;
}

Sig norm(Sig s) {
  if (s.net == NONE)
    s.net = K0;
  if (s.net == K0 || s.net == K1)
    return Sig{(s.net == K1) ^ s.inv ? K1 : K0, false};
  return s;
}

} // namespace

std::vector<std::string> compare_logic(const AlmLogic &W, const AlmLogic &G) {
  std::vector<std::string> d;
  auto tt4 = [](uint16_t lut) {
    return [lut](const std::vector<uint8_t> &v) { return (lut >> (v[0] | v[1] << 1 | v[2] << 2 | v[3] << 3)) & 1; };
  };
  for (int h = 0; h < 2; h++) {
    const HalfLogic &w = W.h[h], &g = G.h[h];
    std::string hn = h ? "bottom" : "top";
    if (w.kind != g.kind) {
      d.push_back(hn + ": kind differs");
      continue;
    }
    if (w.kind != HK_NONE && w.out != g.out)
      d.push_back(hn + ": output net differs");
    if (w.kind == HK_LUT) {
      auto fw = [&](const std::vector<uint8_t> &v) { return w.lut.eval(v); };
      auto fg = [&](const std::vector<uint8_t> &v) { return g.lut.eval(v); };
      if (!same_function(w.lut.in, fw, g.lut.in, fg))
        d.push_back(hn + ": LUT function differs");
    } else if (w.kind == HK_ARITH) {
      std::vector<int32_t> w0(w.ain, w.ain + 4), g0(g.ain, g.ain + 4);
      if (!same_function(w0, tt4(w.lut0), g0, tt4(g.lut0)))
        d.push_back(hn + ": adder LUT0 differs");
      if (w.share != g.share)
        d.push_back(hn + ": shared mode differs");
      else if (!w.share) {
        std::vector<int32_t> w1 = {w.ain[0], w.ain[1], w.ain[2], w.ain[4]}, g1 = {g.ain[0], g.ain[1], g.ain[2], g.ain[4]};
        if (!same_function(w1, tt4(w.lut1), g1, tt4(g.lut1)))
          d.push_back(hn + ": adder LUT1 differs");
      } else {
        if (w.ain[4] != g.ain[4])
          d.push_back(hn + ": share-in differs");
        if (w.share_out != NONE && (w.share_out != g.share_out || !same_function(w0, tt4(w.share_lut), g0, tt4(g.share_lut))))
          d.push_back(hn + ": share-out differs");
      }
      if ((w.ci == NONE ? K0 : w.ci) != (g.ci == NONE ? K0 : g.ci))
        d.push_back(hn + ": carry in differs");
    }
    for (int f = 0; f < 2; f++) {
      const FF &a = w.ff[f], &b = g.ff[f];
      std::string fn = hn + " FF" + std::to_string(f);
      if (a.used != b.used) {
        d.push_back(fn + ": presence differs");
        continue;
      }
      if (!a.used)
        continue;
      if (a.q != b.q || a.d != b.d)
        d.push_back(fn + ": Q or D differs");
      if (norm(a.clk) != norm(b.clk))
        d.push_back(fn + ": clock differs");
      if (norm(a.ena) != norm(b.ena))
        d.push_back(fn + ": enable differs");
      if (norm(a.aclr) != norm(b.aclr))
        d.push_back(fn + ": async clear differs");
      if (norm(a.sclr) != norm(b.sclr))
        d.push_back(fn + ": sync clear differs");
      if (norm(a.sload) != norm(b.sload))
        d.push_back(fn + ": sync load differs");
      else if (!(norm(a.sload).net == K0) && a.sdata != b.sdata)
        d.push_back(fn + ": load data differs");
    }
  }
  return d;
}

std::string dump_alm(const Lab &L, int a, const LabPins &P, const AlmLogic *AL) {
  const Alm &al = L.a[a];
  char b[512];
  std::string o;
  snprintf(b, sizeof b, "  ALM %d mask %016llx arith %d share %d modes %s/%s\n", a, (unsigned long long)al.mask, al.arith,
           al.share, half_mode_names[al.h[0].mode], half_mode_names[al.h[1].mode]);
  o += b;
  for (int h = 0; h < 2; h++) {
    const Half &hh = al.h[h];
    snprintf(b, sizeof b, "    %c: ef_f %d pk %d%d sload_en %d sclr_dis %d clk %d clr %d fb %d reg %d%d%d\n", h ? 'b' : 't',
             hh.ef_f, hh.pk[0], hh.pk[1], hh.sload_en, hh.sclr_dis, hh.clk, hh.clr, hh.fb, hh.reg[0], hh.reg[1], hh.reg[2]);
    o += b;
  }
  o += "    pins:";
  for (int p = 0; p < P_COUNT; p++)
    o += std::string(" ") + pin_names[p] + "=" + (P.pin[a][p] == NONE ? "-" : std::to_string(P.pin[a][p]));
  o += "\n    outs:";
  for (int k = 0; k < O_COUNT; k++)
    o += " " + (P.out[a][k] == NONE ? std::string("-") : std::to_string(P.out[a][k]));
  o += "\n";
  if (AL)
    for (int h = 0; h < 2; h++) {
      const HalfLogic &H = AL->h[h];
      if (H.kind == HK_LUT) {
        o += std::string("    ") + (h ? "b" : "t") + " LUT out " + std::to_string(H.out) + " in";
        for (auto n : H.lut.in)
          o += " " + std::to_string(n);
        snprintf(b, sizeof b, " tt %llx%s\n", (unsigned long long)H.lut.tt[0], AL->lut6 ? " (lut6)" : "");
        o += b;
      } else if (H.kind == HK_ARITH) {
        snprintf(b, sizeof b, "    %c ARITH out %d co %d ci %d in %d %d %d %d %d lut0 %04x lut1 %04x share %d\n", h ? 'b' : 't',
                 H.out, H.co, H.ci, H.ain[0], H.ain[1], H.ain[2], H.ain[3], H.ain[4], H.lut0, H.lut1, H.share);
        o += b;
      }
      for (int f = 0; f < 2; f++) {
        const FF &F = H.ff[f];
        if (!F.used)
          continue;
        snprintf(b, sizeof b, "    %c FF%d q %d d %d clk %d%s ena %d%s sclr %d%s sload %d%s sdata %d aclr %d%s\n", h ? 'b' : 't', f,
                 F.q, F.d, F.clk.net, F.clk.inv ? "~" : "", F.ena.net, F.ena.inv ? "~" : "", F.sclr.net,
                 F.sclr.inv ? "~" : "", F.sload.net, F.sload.inv ? "~" : "", F.sdata, F.aclr.net, F.aclr.inv ? "~" : "");
        o += b;
      }
    }
  return o;
}

} // namespace qcv::lab
