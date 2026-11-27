#include "decode.h"

#include <cstdio>
#include <cstdlib>
#include <map>
#include <unordered_map>

namespace qfit {

namespace {

int ctl_half(int pattern, int h, int f) {
  switch (pattern) {
  case 1: return h ^ f;
  case 2: return h ^ f ^ 1;
  case 3: return 1 - h;
  default: return h;
  }
}

// Half modes: where the half's TA (4th LUT address bit) and TS (the select
// between the two halves' 5-LUTs) come from. Own E/F are E0/F0 for the top
// half and E1/F1 for the bottom; "other P" is the other half's private input
// (D for the top, C for the bottom); FB is the register feedback (TF/BF).
enum HalfMode : uint8_t {
  HM_E,   // TA = own E, TS = own half      (E_0 / E_1)
  HM_FB,  // TA = FB,    TS = own half      (F_0 / F_1)
  HM_PE,  // TA = other P, TS = own E       (D_E / C_E, the default: 6-LUT)
  HM_PFB, // TA = other P, TS = FB          (D_F / C_F)
  HM_RAM,
};

// MLAB LUT masks are stored permuted (nextpnr-mistral lab.cc).
const int mlab_permute[64] = {0,  1,  4,  5,  8,  9,  12, 13, 29, 28, 25, 24, 21, 20, 17, 16,
                              2,  3,  6,  7,  10, 11, 14, 15, 31, 30, 27, 26, 23, 22, 19, 18,
                              32, 33, 36, 37, 40, 41, 44, 45, 61, 60, 57, 56, 53, 52, 49, 48,
                              34, 35, 38, 39, 42, 43, 46, 47, 63, 62, 59, 58, 55, 54, 51, 50};

uint64_t unpermute_mlab(uint64_t stored) {
  uint64_t m = 0;
  for (int i = 0; i < 64; i++)
    if ((stored >> mlab_permute[i]) & 1)
      m |= uint64_t(1) << i;
  return m;
}

struct Getter {
  const CV &cv;
  CV::block_type_t bt;
  CV::pos_t pos;
  uint32_t get(CV::bmux_type_t mux, int midx) const {
    CV::bmux_setting_t s;
    if (!cv.bmux_get(bt, pos, mux, midx, s))
      return 0;
    return s.s;
  }
  uint64_t get_r(CV::bmux_type_t mux, int midx) const {
    CV::bmux_setting_t s;
    if (!cv.bmux_get(bt, pos, mux, midx, s))
      return 0;
    uint64_t v = 0;
    for (size_t i = 0; i < s.r.size() && i < 8; i++)
      v |= uint64_t(s.r[i]) << (8 * i);
    return v;
  }
};

uint8_t half_mode(uint32_t m, bool top) {
  if (m == CV::RAM || m == CV::ROM)
    return HM_RAM;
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

uint8_t clk_index(uint32_t s) {
  if (s == CV::CLK0) return 1;
  if (s == CV::CLK1) return 2;
  if (s == CV::CLK2) return 3;
  return 0;
}

} // namespace

void Design::decode(const CV &cv) {
  pn.extract(cv);
  labs.clear();
  alms.clear();
  outputs.clear();

  std::unordered_map<pnode_t, int32_t> sink_net, drv_net;
  for (size_t i = 0; i < pn.nets.size(); i++) {
    const auto &n = pn.nets[i];
    if (n.driver_port)
      drv_net[n.driver_port] = i;
    for (pnode_t p : n.sink_ports)
      if (p)
        sink_net[p] = i;
  }
  auto sink = [&](pnode_t p) {
    auto it = sink_net.find(p);
    return it == sink_net.end() ? -1 : it->second;
  };
  auto drv = [&](pnode_t p) {
    auto it = drv_net.find(p);
    return it == drv_net.end() ? -1 : it->second;
  };

  static const CV::port_type_t in_ports[IN_COUNT] = {CV::A, CV::B, CV::C, CV::D, CV::E0, CV::F0, CV::E1, CV::F1};
  static const CV::port_type_t out_ports[OUT_COUNT] = {CV::FFT0, CV::FFT1, CV::FFT1L, CV::FFB0, CV::FFB1, CV::FFB1L};

  std::map<CV::pos_t, int> lab_at;
  for (CV::block_type_t bt : {CV::LAB, CV::MLAB}) {
    const auto &poss = bt == CV::LAB ? cv.lab_get_pos() : cv.mlab_get_pos();
    for (CV::pos_t pos : poss) {
      Getter g{cv, bt, pos};
      Lab L;
      L.bt = bt;
      L.pos = pos;
      for (int i = 0; i < 4; i++)
        L.datain[i] = sink(CV::pnode(bt, pos, CV::DATAIN, -1, i));
      for (int i = 0; i < 2; i++)
        L.clkin[i] = sink(CV::pnode(bt, pos, CV::CLKIN, -1, i));
      if (bt == CV::LAB) {
        L.clka_din0 = g.get(CV::CLKA_SEL, 0) == CV::DIN0;
        L.clkb_din1 = g.get(CV::CLKB_SEL, 0) == CV::DIN1;
      }
      static const CV::bmux_type_t clk_sel[3] = {CV::CLK0_SEL, CV::CLK1_SEL, CV::CLK2_SEL};
      static const CV::bmux_type_t clk_inv[3] = {CV::CLK0_INV, CV::CLK1_INV, CV::CLK2_INV};
      static const CV::bmux_type_t en_en[3] = {CV::EN0_EN, CV::EN1_EN, CV::EN2_EN};
      static const CV::bmux_type_t en_ninv[3] = {CV::EN0_NINV, CV::EN1_NINV, CV::EN2_NINV};
      for (int i = 0; i < 3; i++) {
        L.clk_b[i] = g.get(clk_sel[i], 0) == CV::CLKB;
        L.clk_inv[i] = g.get(clk_inv[i], 0);
        L.en_en[i] = g.get(en_en[i], 0);
        L.en_ninv[i] = g.get(en_ninv[i], 0);
      }
      L.sclr_din1 = g.get(CV::SCLR_SEL, 0) == CV::DIN1;
      L.sclr_dis = g.get(CV::SCLR_DIS, 0);
      L.sclr_inv = g.get(CV::SCLR_INV, 0);
      L.sload_din1 = g.get(CV::SLOAD_SEL, 0) == CV::DIN1;
      L.sload_en = g.get(CV::SLOAD_EN, 0);
      L.sload_inv = g.get(CV::SLOAD_INV, 0);
      L.aclr_global[0] = g.get(CV::ACLR0_SEL, 0) == CV::ACLR0;
      L.aclr_global[1] = g.get(CV::ACLR1_SEL, 0) == CV::ACLR1;
      L.aclr_inv[0] = g.get(CV::ACLR0_INV, 0);
      L.aclr_inv[1] = g.get(CV::ACLR1_INV, 0);
      L.tto_dis = g.get(CV::TTO_DIS, 0);
      L.bto_dis = g.get(CV::BTO_DIS, 0);
      L.bypass_dis = g.get(CV::BYPASS_DIS, 0);
      L.first_alm = alms.size();

      for (int a = 0; a < 10; a++) {
        Alm A;
        A.bt = bt;
        A.pos = pos;
        A.idx = a;
        A.mask = g.get_r(CV::LUT_MASK, a);
        if (bt == CV::MLAB)
          A.mask = unpermute_mlab(A.mask);
        A.arith = g.get(CV::ARITH_SEL, a) == CV::ADDER;
        A.share = g.get(CV::SHARE, a);
        for (int i = 0; i < IN_COUNT; i++)
          A.in[i] = sink(CV::pnode(bt, pos, in_ports[i], a, -1));
        for (int i = 0; i < OUT_COUNT; i++)
          A.out[i] = drv(CV::pnode(bt, pos, out_ports[i], a, -1));
        A.h[0].mode = half_mode(g.get(CV::TMODE, a), true);
        A.h[1].mode = half_mode(g.get(CV::BMODE, a), false);
        A.ram = A.h[0].mode == HM_RAM || A.h[1].mode == HM_RAM;
        A.h[0].ef_sel_f = g.get(CV::TEF_SEL, a) == CV::F;
        A.h[1].ef_sel_f = g.get(CV::BEF_SEL, a) == CV::F;
        A.h[0].pkreg[0] = g.get(CV::TPKREG0, a);
        A.h[0].pkreg[1] = g.get(CV::TPKREG1, a);
        A.h[1].pkreg[0] = g.get(CV::BPKREG0, a);
        A.h[1].pkreg[1] = g.get(CV::BPKREG1, a);
        A.h[0].sload_en = g.get(CV::TSLOAD_EN, a);
        A.h[1].sload_en = g.get(CV::BSLOAD_EN, a);
        A.h[0].sclr_dis = g.get(CV::TSCLR_DIS, a);
        A.h[1].sclr_dis = g.get(CV::BSCLR_DIS, a);
        A.h[0].clk_sel = clk_index(g.get(CV::TCLK_SEL, a));
        A.h[1].clk_sel = clk_index(g.get(CV::BCLK_SEL, a));
        A.h[0].clr_sel = g.get(CV::TCLR_SEL, a);
        A.h[1].clr_sel = g.get(CV::BCLR_SEL, a);
        A.h[0].feedback_ff1 = g.get(CV::T_FEEDBACK_SEL, a);
        A.h[1].feedback_ff1 = g.get(CV::B_FEEDBACK_SEL, a);
        A.h[0].out_reg[0] = g.get(CV::TDFF0, a) != CV::NLUT;
        A.h[0].out_reg[1] = g.get(CV::TDFF1, a) != CV::NLUT;
        A.h[0].out_reg[2] = g.get(CV::TDFF1L, a) != CV::NLUT;
        A.h[1].out_reg[0] = g.get(CV::BDFF0, a) != CV::NLUT;
        A.h[1].out_reg[1] = g.get(CV::BDFF1, a) != CV::NLUT;
        A.h[1].out_reg[2] = g.get(CV::BDFF1L, a) != CV::NLUT;
        alms.push_back(A);
      }
      lab_at[pos] = labs.size();
      labs.push_back(L);
    }
  }

  // Carry chain: LAB (x, y+1) ALM 9 -> ALMs 0..9 of LAB (x, y) -> LAB (x, y-1).
  carry_prev.assign(alms.size(), -1);
  for (const auto &L : labs) {
    for (int a = 1; a < 10; a++)
      carry_prev[L.first_alm + a] = L.first_alm + a - 1;
    auto above = lab_at.find(CV::xy2pos(CV::pos2x(L.pos), CV::pos2y(L.pos) + 1));
    if (above != lab_at.end())
      carry_prev[L.first_alm] = labs[above->second].first_alm + 9;
  }

  // Output pins and their programmable inverters.
  std::unordered_map<rnode_t, bool> inv;
  for (const auto &s : cv.inv_get())
    inv[s.node] = s.value;
  for (size_t i = 0; i < pn.nets.size(); i++) {
    const auto &n = pn.nets[i];
    for (size_t k = 0; k < n.sinks.size(); k++) {
      pnode_t p = n.sink_ports[k];
      // Pins in banks shared with the hard memory controller are driven
      // through its bypass ports (IOINT*DOUT); Mistral's pin lookup resolves those.
      bool hmc_out = p && CV::pn2bt(p) == CV::HMC && CV::port_type_names[CV::pn2pt(p)][0] == 'I' &&
                     std::string(CV::port_type_names[CV::pn2pt(p)]).find("DOUT") != std::string::npos;
      if (!hmc_out && (!p || CV::pn2bt(p) != CV::GPIO || CV::pn2pt(p) != CV::DATAOUT || CV::pn2pi(p) != 0))
        continue;
      const auto *pin = cv.pin_find_pnode(p);
      auto it = inv.find(n.sinks[k]);
      outputs.push_back({pin ? pin->name : CV::pn2s(p), int32_t(i), it != inv.end() && it->second});
    }
  }

  // Nets not driven by logic blocks are treated as the clock.
  clock_net.assign(pn.nets.size(), 0);
  size_t unknown = 0;
  for (size_t i = 0; i < pn.nets.size(); i++) {
    pnode_t p = pn.nets[i].driver_port;
    CV::block_type_t bt = p ? CV::pn2bt(p) : CV::block_type_t(0);
    if (bt == CV::LAB || bt == CV::MLAB)
      continue;
    clock_net[i] = 1;
    if (p && bt != CV::CMUXVG && bt != CV::CMUXHG && bt != CV::CMUXCR && bt != CV::GPIO)
      unknown++;
  }
  size_t ram = 0, share = 0;
  for (const auto &A : alms) {
    ram += A.ram && A.mask != 0;
    share += A.share;
  }
  char buf[256];
  snprintf(buf, sizeof buf, "%zu nets from non-logic drivers treated as clock; %zu RAM ALMs; %zu shared-arith ALMs\n",
           unknown, ram, share);
  warnings += buf;
}

// ---------------------------------------------------------------- simulator

Sim::Sim(const Design &d_, const Conventions &c_) : d(d_), c(c_) {
  if (const char *t = getenv("QFIT_TRACE")) {
    int x, y, a;
    if (sscanf(t, "%d,%d,%d", &x, &y, &a) == 3)
      for (size_t i = 0; i < d.alms.size(); i++)
        if (int(CV::pos2x(d.alms[i].pos)) == x && int(CV::pos2y(d.alms[i].pos)) == y && d.alms[i].idx == a)
          trace_alm = i;
  }
  val.assign(d.pn.nets.size(), c.undriven_one);
  q.assign(d.alms.size(), {0, 0, 0, 0});
  for (auto &f : q)
    f.fill(c.powerup_one);
  dnext = q;
  cout.assign(d.alms.size(), 0);
  shout.assign(d.alms.size(), 0);
  clkprev.assign(d.alms.size() * 2, 0);
  settle();
}

// Physical value of a LAB DATAIN line.
uint8_t Sim::datain(int32_t n) const {
  if (n < 0)
    return c.datain_undriven_one;
  return net(n) ^ c.datain_inv;
}

uint8_t Sim::net(int32_t n) const {
  if (n < 0)
    return c.undriven_one;
  if (d.clock_net[n])
    return clk;
  return val[n];
}

void Sim::eval_alm(size_t i, bool &changed) {
  const Alm &A = d.alms[i];
  uint8_t in[IN_COUNT];
  for (int k = 0; k < IN_COUNT; k++)
    in[k] = A.in[k] >= 0 ? net(A.in[k]) : uint8_t(c.lut_in_inv); // unrouted LUT pins read physical 0
  // Physical LUT address bits.
  auto pin = [&](uint8_t v) -> uint8_t { return c.lut_in_inv ? !v : v; };
  auto lut = [&](int bit) -> uint8_t {
    uint8_t s = (A.mask >> bit) & 1;
    return c.lut_out_inv ? !s : s;
  };
  uint8_t fb[2];
  for (int h = 0; h < 2; h++) {
    uint8_t f = q[i][h * 2 + (A.h[h].feedback_ff1 ? 1 : 0)];
    fb[h] = c.feedback_inv ? !f : f;
  }
  uint8_t pa = pin(in[IN_A]), pb = pin(in[IN_B]);
  uint8_t own_p[2] = {pin(in[IN_C]), pin(in[IN_D])};
  uint8_t own_e[2] = {pin(in[IN_E0]), pin(in[IN_E1])};
  uint8_t own_f[2] = {pin(in[IN_F0]), pin(in[IN_F1])};
  uint8_t ta[2], ts[2];
  for (int h = 0; h < 2; h++) {
    uint8_t fbp = pin(fb[h]);
    switch (A.h[h].mode) {
    case HM_E: ta[h] = own_e[h]; ts[h] = h; break;
    case HM_FB: ta[h] = fbp; ts[h] = h; break;
    case HM_PE: ta[h] = own_p[1 - h]; ts[h] = own_e[h]; break;
    case HM_PFB: ta[h] = own_p[1 - h]; ts[h] = fbp; break;
    default: ta[h] = 0; ts[h] = h; break;
    }
  }
  // Each half holds two 4-input functions of (A, B, its own C/D, its TA):
  // u in mask bits 0-15 and v in bits 16-31 of the half. A half's output
  // mux picks a pair with its TS and, within the pair, u or v with its own F.
  uint8_t u[2], v[2];
  for (int h = 0; h < 2; h++) {
    int idx = 32 * h + (pa | pb << 1 | own_p[h] << 2 | ta[h] << 3);
    u[h] = lut(idx);
    v[h] = lut(idx + 16);
  }
  uint8_t comb[2];
  for (int h = 0; h < 2; h++) {
    int pair = ts[h] ? 1 : 0;
    comb[h] = own_f[h] ? v[pair] : u[pair];
  }
  // Adders, following Quartus's cyclonev_lcell_comb model (one lcell per
  // half): sum = cin ^ f0 ^ op2, cout = majority, where f0 is the half's
  // first sub-LUT addressed by TA, op2 = !f2 with f2 the second sub-LUT
  // addressed by F, or in shared mode the share-in. The share-out is the
  // second sub-LUT addressed by TA (v). Shares run top -> bottom -> next ALM.
  // The carry runs ALM 0 -> 9 in two 5-ALM blocks; TTO_DIS / BTO_DIS cut
  // the carry into ALM 0 / ALM 5. Signals are physically inverted, so a cut
  // carry (physical 0) enters as logical 1 (Conventions::cut_carry).
  const Lab &LC = d.labs[i / 10];
  uint8_t ci;
  bool cut = (A.idx == 0 && (c.carry_lab_in == 1 || (c.carry_lab_in == 3 && LC.tto_dis) ||
                             (c.carry_lab_in == 4 && !LC.tto_dis))) ||
             (A.idx == 5 && ((c.carry_block_cut && LC.bto_dis) || (c.carry_block_cut_unless_bto && !LC.bto_dis)));
  if (A.idx == 5 && c.alm5_force >= 0) {
    cut = true;
  }
  if (cut || d.carry_prev[i] < 0)
    ci = (A.idx == 5 && c.alm5_force >= 0) ? c.alm5_force : c.cut_carry;
  else
    ci = cout[d.carry_prev[i]];
  uint8_t shin = (cut || d.carry_prev[i] < 0) ? c.cut_carry : shout[d.carry_prev[i]];
  uint8_t so[2];
  for (int h = 0; h < 2; h++) {
    int base = 32 * h + (pa | pb << 1 | own_p[h] << 2);
    uint8_t f0 = u[h];
    uint8_t f2f = lut(base + 16 + (own_f[h] << 3));
    uint8_t op2 = A.share ? shin : !f2f;
    so[h] = (ci ^ f0 ^ op2) ^ c.sum_inv;
    ci = (ci & f0) | (ci & op2) | (f0 & op2);
    shin = v[h]; // share-out of this half feeds the next
  }
  if (shout[i] != shin) {
    shout[i] = shin;
    changed = true;
  }
  if (cout[i] != ci) {
    cout[i] = ci;
    changed = true;
  }
  uint8_t res[2];
  for (int h = 0; h < 2; h++)
    res[h] = A.arith ? so[h] : comb[h];
  if (trace_alm == int(i))
    fprintf(stderr, "  alm in A%d B%d C%d D%d E0%d F0%d E1%d F1%d ta%d%d ts%d%d u%d%d v%d%d comb%d%d q%d%d%d%d\n",
            in[0], in[1], in[2], in[3], in[4], in[5], in[6], in[7], ta[0], ta[1], ts[0], ts[1], u[0], u[1], v[0], v[1],
            comb[0], comb[1], q[i][0], q[i][1], q[i][2], q[i][3]);

  // Register D inputs, captured at the edge in cycle().
  const Lab &LL = d.labs[i / 10];
  uint8_t din[4];
  for (int k = 0; k < 4; k++)
    din[k] = datain(LL.datain[k]);
  uint8_t sclr = LL.sclr_dis ? 0 : ((LL.sclr_din1 ? din[1] : din[3]) ^ LL.sclr_inv ^ c.sclr_active_low);
  // SLOAD_EN clear selects a constant: the load line is always active, which
  // Quartus uses to feed registers straight from the E/F pins.
  uint8_t sload = LL.sload_en ? ((LL.sload_din1 ? din[1] : din[2]) ^ LL.sload_inv) : c.sload_const;
  for (int h = 0; h < 2; h++) {
    const Half &H = A.h[h];
    // Top: E0 or F1; bottom: E1 or F0 (lab-cell diagram).
    uint8_t pd = h == 0 ? (H.ef_sel_f ? in[IN_F1] : in[IN_E0]) : (H.ef_sel_f ? in[IN_F0] : in[IN_E1]);
    if (c.pin_d_inv)
      pd = !pd;
    for (int f = 0; f < 2; f++) {
      bool pk = A.h[ctl_half(c.pk_half, h, f)].pkreg[c.pk_swap ? 1 - f : f];
      bool from_pin = c.pk_sel_pin_when_set ? pk : !pk;
      const Half &HL = A.h[ctl_half(c.sload_half, h, f)];
      const Half &HC = A.h[ctl_half(c.sclr_half, h, f)];
      bool load_en = c.sload_mode == 0 ? HL.sload_en : c.sload_mode == 1 ? !HL.sclr_dis : false;
      if (load_en && sload)
        from_pin = true;
      uint8_t dv = from_pin ? pd : res[h];
      bool clr_en;
      switch (c.sclr_mode) {
      case 0: clr_en = !HC.sclr_dis; break;
      case 1: clr_en = HC.sload_en; break;
      case 2: clr_en = HC.sload_en && !HC.sclr_dis; break;
      default: // the clear acts on the E/F pin data path: packed or load-enabled registers
        clr_en = !HC.sclr_dis && (HC.sload_en || (c.pk_sel_pin_when_set ? pk : !pk));
        break;
      }
      if (!c.sclr_ignore && clr_en && sclr)
        dv = 0;
      dnext[i][h * 2 + f] = dv;
    }
  }

  // Outputs.
  for (int h = 0; h < 2; h++) {
    for (int k = 0; k < 3; k++) {
      int32_t n = A.out[h * 3 + k];
      if (n < 0)
        continue;
      uint8_t v = A.h[h].out_reg[k] ? q[i][h * 2 + (k == 0 ? 0 : 1)] : res[h];
      if (val[n] != v) {
        val[n] = v;
        changed = true;
      }
    }
  }
}

void Sim::settle() {
  for (comb_passes = 1; comb_passes < 1000; comb_passes++) {
    bool changed = false;
    for (size_t i = 0; i < d.alms.size(); i++)
      eval_alm(i, changed);
    if (!changed)
      return;
  }
}

void Sim::cycle() {
  // Rising edge of the clock pin, then the falling edge; registers capture
  // on a rising edge of their LAB clock line, gated by its enable.
  for (int phase = 0; phase < 2; phase++) {
    uint8_t newclk = phase == 0 ? 1 : 0;
    std::vector<std::pair<size_t, int>> fire;
    for (size_t i = 0; i < d.alms.size(); i++) {
      const Alm &A = d.alms[i];
      const Lab &L = d.labs[i / 10];
      for (int r = 0; r < 4; r++) {
        int h = r / 2, f = r % 2;
        uint8_t sel = A.h[ctl_half(c.clk_half, h, f)].clk_sel;
        if (!sel)
          continue;
        int k = sel - 1;
        auto lineval = [&](uint8_t cv) {
          uint8_t saved = clk;
          clk = cv;
          uint8_t a = L.clka_din0 ? datain(L.datain[0]) : net(L.clkin[0]);
          uint8_t b = L.clkb_din1 ? datain(L.datain[1]) : net(L.clkin[1]);
          clk = saved;
          // Mistral's CLKk_SEL and CLKk_INV are swapped: a LAB survey shows
          // CLKk_INV picks CLKIN.1 over CLKIN.0 (Conventions::clk_bits_swapped).
          bool selb = c.clk_bits_swapped ? L.clk_inv[k] : L.clk_b[k];
          bool inv = c.clk_bits_swapped ? L.clk_b[k] : L.clk_inv[k];
          selb ^= (c.clk_sel_flip >> k) & 1;
          inv ^= (c.clk_inv_flip >> k) & 1;
          return uint8_t((selb ? b : a) ^ inv);
        };
        uint8_t before = lineval(clk), after = lineval(newclk);
        if (before || !after)
          continue;
        // Enables: EN0 <- DATAIN.2, EN1 <- DATAIN.3, EN2 <- DATAIN.0.
        static const int en_din[3] = {2, 3, 0};
        uint8_t en = 1;
        if (L.en_en[k])
          en = datain(L.datain[en_din[k]]) ^ !L.en_ninv[k] ^ c.en_flip;
        if (en)
          fire.emplace_back(i, r);
        if (int(i) == trace_alm)
          fprintf(stderr, "  edge ff %d en %d d %d\n", r, en, dnext[i][r]);
      }
    }
    for (auto &f : fire)
      q[f.first][f.second] = dnext[f.first][f.second];
    clk = newclk;
    settle();
  }
}

uint64_t Sim::outputs() const {
  uint64_t v = 0;
  for (size_t i = 0; i < d.outputs.size(); i++)
    v |= uint64_t(net(d.outputs[i].net) ^ d.outputs[i].inv) << i;
  return v;
}

} // namespace qfit
