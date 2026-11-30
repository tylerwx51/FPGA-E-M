// Quartus bitstream -> legality model, through qfit's calibrated decoder.
// The register semantics below are qfit's Conventions defaults (decode.h),
// which reproduce Quartus's registers with zero errors on the calibration
// suite: clk_half=1, pk_half=0, pk_swap, sclr_mode=3, sload_mode=0,
// en_flip, clk_bits_swapped.
#include "alm/quartus.h"

#include "decode.h"
#include "util/text.h"

#include <algorithm>
#include <cstdio>
#include <memory>
#include <unordered_map>

namespace qcv::alm {

namespace {

using qfit::Alm;
using qfit::CV;
using qfit::Design;
using qfit::Lab;

// qfit's half modes (decode.cc): 0 E, 1 FB, 2 PE (default), 3 PFB, 4 RAM.
HalfMode mode_of(uint8_t m) {
  switch (m) {
  case 0: return HalfMode::E;
  case 1: return HalfMode::FB;
  case 3: return HalfMode::PFB;
  default: return HalfMode::PE;
  }
}

// Pins (and feedbacks, bits 8/9) the output of half h depends on, by
// exhaustive evaluation of qfit's LUT structure. Inversions of pins and
// outputs do not change the support, so raw bits are used.
uint32_t half_support(const Alm &A, int h) {
  uint32_t sup = 0;
  auto out = [&](uint32_t v) {
    int pin[8];
    for (int i = 0; i < 8; i++)
      pin[i] = v >> i & 1;
    int fb[2] = {int(v >> 8 & 1), int(v >> 9 & 1)};
    int P[2] = {pin[PC], pin[PD]}, E[2] = {pin[PE0], pin[PE1]}, F[2] = {pin[PF0], pin[PF1]};
    int ta[2], ts[2];
    for (int k = 0; k < 2; k++) {
      switch (A.h[k].mode) {
      case 0: ta[k] = E[k]; ts[k] = k; break;
      case 1: ta[k] = fb[k]; ts[k] = k; break;
      case 2: ta[k] = P[1 - k]; ts[k] = E[k]; break;
      case 3: ta[k] = P[1 - k]; ts[k] = fb[k]; break;
      default: ta[k] = 0; ts[k] = k; break;
      }
    }
    int pair = ts[h];
    int idx = 32 * pair + (pin[PA] | pin[PB] << 1 | P[pair] << 2 | ta[pair] << 3) + (F[h] ? 16 : 0);
    return int(A.mask >> idx & 1);
  };
  for (int b = 0; b < 10; b++)
    for (uint32_t v = 0; v < 1024; v++) {
      if (v >> b & 1)
        continue;
      if (out(v) != out(v | 1u << b)) {
        sup |= 1u << b;
        break;
      }
    }
  return sup;
}

std::vector<Net> nets_of(const Alm &A, int h, uint32_t sup) {
  std::vector<Net> v;
  for (int p = 0; p < 8; p++)
    if (sup >> p & 1 && A.in[p] >= 0)
      v.push_back(A.in[p]);
  if (sup & (3u << 8)) {
    (void)h;
    v.push_back(FEEDBACK);
  }
  std::sort(v.begin(), v.end());
  v.erase(std::unique(v.begin(), v.end()), v.end());
  return v;
}

// Support of a 16-bit sub-LUT over (A, B, P_h, X) mapped to nets; X is a pin
// index, or -1 for the feedback, or -2 when the 4th address is unused.
std::vector<Net> sub_nets(const Alm &A, int h, int off, int x) {
  uint64_t m = A.mask >> (32 * h + off) & 0xffff;
  uint32_t s = lut_support(m, 4);
  int pins[4] = {PA, PB, h ? PD : PC, x};
  std::vector<Net> v;
  for (int i = 0; i < 4; i++) {
    if (!(s >> i & 1))
      continue;
    if (pins[i] == -1)
      v.push_back(FEEDBACK);
    else if (pins[i] >= 0 && A.in[pins[i]] >= 0)
      v.push_back(A.in[pins[i]]);
  }
  std::sort(v.begin(), v.end());
  v.erase(std::unique(v.begin(), v.end()), v.end());
  return v;
}

// The carry a half produces when its adder is not used (ARITH_SEL = lut):
// cout = maj(cin, f0, !f2) (qfit's lcell model, logical values with
// lut_out_inv). 0: passes cin for every input, 1: a constant, 2: depends on data.
int half_carry(const Alm &A, int h) {
  bool pass = true, gen = true;
  int gv = -1;
  for (int v = 0; v < 32; v++) {
    int abc = v & 7, ta = v >> 3 & 1, f = v >> 4 & 1, base = 32 * h;
    int f0 = !(A.mask >> (base + (abc | ta << 3)) & 1);
    int f2 = !(A.mask >> (base + 16 + (abc | f << 3)) & 1);
    int op2 = !f2;
    if (f0 == op2) {
      pass = false;
      if (gv < 0)
        gv = f0;
      else if (gv != f0)
        gen = false;
    } else {
      gen = false;
    }
  }
  return pass ? 0 : gen ? 1 : 2;
}

// Why the carry into a chain head that is not at a cut point is known:
// 1 = its own top half generates the carry (injector), 2 = a constant reaches
// it through ALMs that pass or generate a constant carry, 3 = it is computed
// by the adder of a logic ALM (a Quartus trick the model does not generate).
int carry_in_kind(const Design &d, size_t ai) {
  const Alm &A = d.alms[ai];
  if (!A.share && half_carry(A, 0) == 1)
    return 1;
  size_t cur = ai;
  for (int steps = 0; steps < 64; steps++) {
    const Lab &L = d.labs[cur / 10];
    int idx = int(cur % 10);
    if ((idx == 0 && !L.tto_dis) || (idx == 5 && !L.bto_dis))
      return 2;
    int32_t p = d.carry_prev[cur];
    if (p < 0)
      return 2; // edge of the column: constant
    const Alm &P = d.alms[p];
    if (P.arith)
      return 3;
    int hb = half_carry(P, 1), ht = half_carry(P, 0);
    if (hb == 1 || (hb == 0 && ht == 1))
      return 2;
    if (hb == 2 || ht == 2)
      return 3;
    cur = size_t(p);
  }
  return 3;
}

int ta_pin(const Alm &A, int h) {
  switch (A.h[h].mode) {
  case 0: return h ? PE1 : PE0;
  case 1: return -1;
  default: return h ? PC : PD; // other half's private pin
  }
}

} // namespace

std::string QuartusReport::text() const {
  std::string s;
  char b[512];
  snprintf(b, sizeof b,
           "ALMs: %zu used, %zu accepted (%zu arith, %zu shared-arith, %zu MLAB memory, %zu with a 6+ input LUT)\n"
           "LABs: %zu used, %zu accepted (%zu MLAB memory LABs)\n"
           "registers: %zu used, %zu fed from the pin path; %zu odd configurations\n"
           "carry chain heads: %zu, %zu with a known carry-in (cut at ALM 0/5: %zu, own carry generator: %zu, "
           "constant through empty ALMs: %zu; from a logic ALM's adder: %zu)\n",
           alms_used, alms_ok, alms_arith, alms_share, alms_mlab, alms_lut6, labs_used, labs_ok, mlab_mem_labs, regs,
           regs_pin, weird, chain_heads, chain_heads_ok, head_kind[0], head_kind[1], head_kind[2], head_kind[3]);
  s += b;
  snprintf(b, sizeof b,
           "maxima per LAB (Quartus / model limit): ALMs %d/10, clock nets %d/2, clock lines %d/3, enables %d/3, "
           "async clears %d/2, DATAIN %d/4, external inputs %d/46, all input nets %d\n"
           "LABs with a sync clear %d, with a sync load %d\n",
           max_alms, max_clk_nets, max_lines, max_enables, max_aclr, max_datain, max_ext_inputs, max_inputs, labs_sclr,
           labs_sload);
  s += b;
  if (!ext_hist.empty()) {
    s += "external inputs per LAB:";
    for (int lo = 0; lo <= 60; lo += 5) {
      size_t n = 0;
      for (auto &p : ext_hist)
        if (p.first >= lo && p.first < lo + 5)
          n += p.second;
      if (n) {
        snprintf(b, sizeof b, " %d-%d:%zu", lo, lo + 4, n);
        s += b;
      }
    }
    s += "\n";
  }
  for (auto &p : alm_reject)
    s += "  ALM rejected (" + std::to_string(p.second) + "): " + p.first + "\n";
  for (auto &p : lab_reject)
    s += "  LAB rejected (" + std::to_string(p.second) + "): " + p.first + "\n";
  for (auto &e : examples)
    s += "  e.g. " + e + "\n";
  return s;
}

QuartusReport validate_quartus(const Design &d, const void *cvp, int max_examples) {
  (void)cvp;
  QuartusReport R;
  // Block input -> net, for the LAB ACLR (TCLK) inputs the decoder does not keep.
  std::unordered_map<CV::pnode_t, int32_t> sink_net;
  for (size_t i = 0; i < d.pn.nets.size(); i++)
    for (CV::pnode_t p : d.pn.nets[i].sink_ports)
      if (p && CV::pn2pt(p) == CV::ACLR)
        sink_net[p] = int32_t(i);
  auto loc = [](const Lab &L, int a) {
    char b[64];
    snprintf(b, sizeof b, "%s.%d.%d.%d", L.bt == CV::MLAB ? "MLAB" : "LAB", int(CV::pos2x(L.pos)),
             int(CV::pos2y(L.pos)), a);
    return std::string(b);
  };

  for (size_t li = 0; li < d.labs.size(); li++) {
    const Lab &L = d.labs[li];
    R.labs++;
    Net aclr_tclk[2];
    for (int c = 0; c < 2; c++) {
      auto it = sink_net.find(CV::pnode(L.bt, L.pos, CV::ACLR, -1, c));
      aclr_tclk[c] = it == sink_net.end() ? NO_NET : it->second;
    }
    LabState lab(L.bt == CV::MLAB);
    int used = 0, rejected_alms = 0, mlab_alms = 0;
    for (int a = 0; a < 10; a++) {
      size_t ai = L.first_alm + a;
      const Alm &A = d.alms[ai];
      bool any_out = false;
      for (int k = 0; k < qfit::OUT_COUNT; k++)
        any_out |= A.out[k] >= 0;
      if (!any_out)
        continue;
      used++;
      AlmReq q;
      q.aclr_shared = false; // Quartus built it under the real xCLR_SEL pairing
      q.mlab = A.ram;
      q.share = A.share && A.arith;
      if (A.ram)
        mlab_alms++;
      for (int k = 0; k < qfit::OUT_COUNT; k++)
        if (A.out[k] >= 0)
          q.drives.push_back(A.out[k]);
      // Outputs of each half.
      bool regq[2][2] = {}, fbuse[2] = {};
      uint8_t regq_kind[2][2] = {}, comb_out[2] = {};
      for (int h = 0; h < 2; h++) {
        const qfit::Half &H = A.h[h];
        const int32_t *o = &A.out[h * 3];
        if (o[0] >= 0) {
          if (H.out_reg[0])
            regq[h][0] = true, regq_kind[h][0] = OUT_GLOBAL;
          else
            comb_out[h] = OUT_GLOBAL;
        }
        if (o[1] >= 0) {
          if (H.out_reg[1])
            regq[h][1] = true, regq_kind[h][1] = OUT_GLOBAL;
          else
            comb_out[h] = OUT_GLOBAL;
        }
        if (o[2] >= 0) {
          if (H.out_reg[2]) {
            regq[h][1] = true;
            regq_kind[h][1] = std::max<uint8_t>(regq_kind[h][1], OUT_LOCAL);
          } else {
            comb_out[h] = std::max<uint8_t>(comb_out[h], OUT_LOCAL);
          }
        }
      }
      // Functions.
      uint32_t sup[2] = {0, 0};
      if (!A.ram && !A.arith)
        for (int h = 0; h < 2; h++)
          sup[h] = half_support(A, h);
      for (int h = 0; h < 2; h++)
        if (sup[h] & (3u << 8)) {
          // A function reading feedback: the half whose mode supplies it.
          for (int k = 0; k < 2; k++)
            if (sup[h] >> (8 + k) & 1)
              fbuse[k] = true;
        }
      if (A.arith) {
        for (int h = 0; h < 2; h++) {
          int x = ta_pin(A, h);
          if (A.h[h].mode == 1 || A.h[h].mode == 3)
            fbuse[h] |= true;
          q.h[h].kind = HalfKind::ARITH;
          q.h[h].mode = A.h[h].mode == 1 ? HalfMode::FB : (A.h[h].mode == 0 ? HalfMode::E : HalfMode::PE);
          q.h[h].in0 = sub_nets(A, h, 0, x);
          q.h[h].in1 = q.share ? sub_nets(A, h, 16, x) : sub_nets(A, h, 16, h ? PF1 : PF0);
          q.h[h].out = comb_out[h];
        }
        R.alms_arith++;
        R.alms_share += q.share;
      }
      // Registers.
      int nreg = 0;
      bool comb_needed[2] = {comb_out[0] != OUT_NONE, comb_out[1] != OUT_NONE};
      for (int h = 0; h < 2; h++) {
        const qfit::Half &H = A.h[h];
        Net pd = h == 0 ? (H.ef_sel_f ? A.in[qfit::IN_F1] : A.in[qfit::IN_E0])
                        : (H.ef_sel_f ? A.in[qfit::IN_F0] : A.in[qfit::IN_E1]);
        for (int f = 0; f < 2; f++) {
          bool fb = fbuse[h] && (H.feedback_ff1 ? 1 : 0) == f;
          if (!regq[h][f] && !fb)
            continue;
          RegReq &r = q.r[h * 2 + f];
          r.used = true;
          r.q = regq[h][f] ? regq_kind[h][f] : OUT_NONE;
          nreg++;
          R.regs++;
          bool pk = A.h[h].pkreg[1 - f];
          // Clock line: xCLK_SEL of half h^f (TCLK_SEL: t.ff0, b.ff1).
          uint8_t sel = A.h[h ^ f].clk_sel;
          if (!sel) {
            R.weird++;
          } else {
            int k = sel - 1;
            bool selb = L.clk_inv[k]; // Mistral's CLKk_INV picks CLKB (names swapped, qfit)
            bool inv = L.clk_b[k];
            bool din = selb ? L.clkb_din1 : L.clka_din0;
            Net n = din ? L.datain[selb ? 1 : 0] : L.clkin[selb ? 1 : 0];
            if (n < 0)
              R.weird++;
            else
              r.ctl.clk = Sig{n, inv, !din};
            static const int en_din[3] = {2, 3, 0};
            if (L.en_en[k]) {
              Net e = L.datain[en_din[k]];
              bool einv = L.en_ninv[k]; // en = DATAIN ^ EN_NINV (qfit en_flip)
              if (e >= 0)
                r.ctl.ena = Sig{e, einv, false};
              else if (!einv)
                R.weird++; // never enabled
            }
          }
          // Async clear: per half (xCLR_SEL), TCLK ACLR or DATAIN3/DATAIN2.
          {
            int c = H.clr_sel;
            Net n = L.aclr_global[c] ? aclr_tclk[c] : L.datain[c == 0 ? 3 : 2];
            if (n >= 0)
              r.ctl.aclr = Sig{n, L.aclr_inv[c], L.aclr_global[c]};
            else if (L.aclr_inv[c])
              R.weird++; // always cleared
          }
          // Sync clear: !xSCLR_DIS && (xSLOAD_EN || packed), from DATAIN3/1.
          bool clr_en = !H.sclr_dis && (H.sload_en || pk);
          if (clr_en && !L.sclr_dis) {
            Net n = L.datain[L.sclr_din1 ? 1 : 3];
            if (n >= 0)
              r.ctl.sclr = Sig{n, L.sclr_inv, false};
            else if (L.sclr_inv)
              R.weird++;
          }
          // Sync load: xSLOAD_EN and the LAB SLOAD line (DATAIN2/1).
          bool from_pin = pk;
          if (H.sload_en && L.sload_en) {
            Net n = L.datain[L.sload_din1 ? 1 : 2];
            if (n >= 0 && !pk) {
              r.ctl.sload = Sig{n, L.sload_inv, false};
              r.sdata = pd >= 0 ? pd : PIN_CONST;
            } else if (n < 0 && L.sload_inv) {
              from_pin = true; // load always active: the register takes the pin
            }
          }
          r.pin = from_pin;
          if (from_pin) {
            r.d = pd >= 0 ? pd : PIN_CONST;
            R.regs_pin++;
          } else {
            comb_needed[h] = true;
          }
        }
      }
      if (!A.ram && !A.arith) {
        for (int h = 0; h < 2; h++) {
          if (!comb_needed[h])
            continue;
          q.h[h].kind = HalfKind::LUT;
          q.h[h].mode = mode_of(A.h[h].mode);
          q.h[h].in0 = nets_of(A, h, sup[h] & ((1u << 8) - 1));
          if (sup[h] & (3u << 8))
            q.h[h].in0.push_back(FEEDBACK);
          q.h[h].out = comb_out[h];
        }
        if (__builtin_popcount(sup[0]) >= 6 || __builtin_popcount(sup[1]) >= 6)
          R.alms_lut6++;
        // The function of a PE/PFB half reads the other half's TA: if that is
        // the other half's feedback, check it is available there.
        for (int h = 0; h < 2; h++)
          if (q.h[h].kind == HalfKind::LUT && q.h[1 - h].kind == HalfKind::EMPTY)
            q.h[1 - h].mode = mode_of(A.h[1 - h].mode);
      }
      if (A.ram) {
        R.alms_mlab++;
        q.h[0].kind = q.h[1].kind = HalfKind::MLAB;
      }
      AlmResult res;
      if (check_alm(q, res)) {
        R.alms_ok++;
        res.sum.mlab = A.ram;
        res.sum.group = int32_t(li);
        lab.add(res.sum);
      } else {
        rejected_alms++;
        R.alm_reject[res.why]++;
        if (int(R.examples.size()) < max_examples)
          R.examples.push_back("ALM " + loc(L, a) + ": " + res.why);
      }
      // Carry chain heads.
      if (A.arith) {
        int32_t prev = d.carry_prev[ai];
        bool cut = (a == 0 && !L.tto_dis) || (a == 5 && !L.bto_dis);
        bool head = cut || prev < 0 || !d.alms[prev].arith;
        if (head) {
          R.chain_heads++;
          int kind = cut ? 0 : carry_in_kind(d, ai);
          R.head_kind[kind]++;
          if (kind < 3)
            R.chain_heads_ok++;
          else if (int(R.examples.size()) < max_examples)
            R.examples.push_back("chain head at " + loc(L, a) + ": carry-in computed by a logic ALM's adder");
        }
      }
    }
    if (!used)
      continue;
    R.alms_used += used;
    R.labs_used++;
    if (mlab_alms)
      R.mlab_mem_labs++;
    std::string why = lab.why();
    if (why.empty() && !rejected_alms) {
      R.labs_ok++;
    } else if (!why.empty()) {
      R.lab_reject[why]++;
      if (int(R.examples.size()) < max_examples)
        R.examples.push_back("LAB " + loc(L, -1) + ": " + why);
    } else {
      R.lab_reject["contains a rejected ALM"]++;
    }
    int din = 0;
    for (int i = 0; i < 4; i++)
      din += L.datain[i] >= 0;
    R.max_alms = std::max(R.max_alms, used);
    R.max_clk_nets = std::max(R.max_clk_nets, lab.n_clk_nets());
    R.max_lines = std::max(R.max_lines, lab.n_lines());
    R.max_enables = std::max(R.max_enables, lab.n_enables());
    R.max_aclr = std::max(R.max_aclr, lab.n_aclr());
    R.max_ext_inputs = std::max(R.max_ext_inputs, lab.ext_inputs());
    R.max_inputs = std::max(R.max_inputs, lab.inputs());
    R.max_datain = std::max(R.max_datain, din);
    R.labs_sclr += lab.has_sclr();
    R.labs_sload += lab.has_sload();
    R.ext_hist[lab.ext_inputs()]++;
  }
  return R;
}

QuartusReport validate_rbf(const std::string &rbf_path, const std::string &model) {
  std::unique_ptr<CV> cv(CV::get_model(model));
  if (!cv)
    throw Error("unknown device model " + model);
  std::string rbf = read_file(rbf_path);
  cv->rbf_load(rbf.data(), uint32_t(rbf.size()));
  Design d;
  d.decode(*cv);
  return validate_quartus(d, cv.get());
}

} // namespace qcv::alm
