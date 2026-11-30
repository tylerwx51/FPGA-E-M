#include "asm/asm.h"
#include "asm/bitclass.h"
#include "asm/devextra.h"
#include "asm/labcodec.h"
#include "asm/periph.h"
#include "blocks/pll/pll_hooks.h"
#include "blocks/hps/hps_hooks.h"
#include "blocks/dsp/dsp.h"
#include "blocks/m10k/m10k.h"
#include "blocks/mlab/mlab.h"
#include "blocks/jtag/jtag.h"
#include "flow/physmap.h"
#include "formats/common.h"
#include "util/text.h"

#include <algorithm>
#include <cstdio>
#include <functional>
#include <map>
#include <set>
#include <unordered_map>

namespace qcv {

using namespace lab;

bool bmux_from_name(const std::string &name, CV::bmux_type_t &out) {
  static std::unordered_map<std::string, int> m;
  if (m.empty())
    for (int i = 0; CV::bmux_type_names[i]; i++)
      m[CV::bmux_type_names[i]] = i;
  auto it = m.find(name);
  if (it == m.end())
    return false;
  out = CV::bmux_type_t(it->second);
  return true;
}

bool set_bmux_text(CV &cv, block_type_t bt, pos_t pos, CV::bmux_type_t mux, int midx, const std::string &value) {
  CV::bmux_setting_t cur;
  int i = midx < 0 ? 0 : midx;
  if (!cv.bmux_get(bt, pos, mux, i, cur))
    return false;
  switch (cur.type) {
  case CV::MT_MUX: {
    CV::bmux_type_t v;
    if (!bmux_from_name(value, v))
      return false;
    return cv.bmux_m_set(bt, pos, mux, i, v);
  }
  case CV::MT_NUM: {
    int64_t n;
    return parse_int(value, n) && cv.bmux_n_set(bt, pos, mux, i, uint32_t(n));
  }
  case CV::MT_BOOL:
    if (value != "0" && value != "1")
      return false;
    return cv.bmux_b_set(bt, pos, mux, i, value == "1");
  default: {
    if (value.size() < 3 || value[0] != '0' || value[1] != 'x')
      return false;
    std::string hex = value.substr(2);
    if (hex.size() % 2)
      hex = "0" + hex;
    std::vector<uint8_t> r;
    for (int k = int(hex.size()) - 2; k >= 0; k -= 2)
      r.push_back(uint8_t(std::stoul(hex.substr(size_t(k), 2), nullptr, 16)));
    r.resize(cur.r.size(), 0);
    return cv.bmux_r_set(bt, pos, mux, i, r);
  }
  }
}

std::vector<uint8_t> save_rbf(CV &cv) {
  cv.opt_b_set(CV::COMPRESSION_DIS, true);
  set_uncompressed_option_field(cv);
  std::vector<uint8_t> out;
  cv.rbf_save(out);
  return out;
}

namespace {

struct Ctx {
  CV &cv;
  const Netlist &nl;
  AsmResult &R;
  Periph PH;
  // Net index -> route net.
  std::vector<int32_t> route_of;
  // Pin lines: port pnode -> net.
  std::unordered_map<pnode_t, int32_t> pin_net;
  // Roots: output port pnode -> net.
  std::unordered_map<pnode_t, int32_t> root_net;
  std::map<std::string, Site> site_of;
  std::set<int32_t> absorbed; // cells some ALM lists as absorbed= (folded inverters)
  Ctx(CV &c, const Netlist &n, AsmResult &r) : cv(c), nl(n), R(r), PH(c) {}
  void err(const std::string &s) { R.errors.push_back(s); }
  void warn(const std::string &s) { R.warnings.push_back(s); }
  int32_t cnet(uint32_t cell, const char *port) const {
    int32_t n = nl.pin_net(cell, port);
    if (n < 0 || n == NET_CONSTX || n == NET_CONSTZ)
      return n < 0 ? NONE : K0;
    return n;
  }
  int32_t cell_of(const std::string &name) const { return nl.find_cell(name); }
  // Driver cell of a net (-1 if none / a port).
  int32_t driver_cell(int32_t net) const {
    if (net < NET_FIRST_REAL || size_t(net) >= nl.nets.size())
      return -1;
    const Net &N = nl.nets[size_t(net)];
    if (N.dkind != DriverKind::CELL)
      return -1;
    return int32_t(nl.pins[size_t(N.driver)].cell);
  }
};

// A control-signal pin as (net, inverted): through a MISTRAL_NOT the .pack
// absorbed (a LAB line inversion). A NOT that is its own LUT drives the line.
Sig control(const Ctx &C, int32_t net) {
  if (net == NONE)
    return Sig{K0, false};
  int32_t d = C.driver_cell(net);
  if (d >= 0 && C.nl.cells[size_t(d)].kind == CellKind::NOT && C.absorbed.count(d))
    return Sig{C.cnet(uint32_t(d), "A"), true};
  return Sig{net, false};
}

// Truth table of a LUT-like cell over its inputs (ALUTn, NOT); false if not one.
bool cell_fn(const Ctx &C, uint32_t cell, Fn &f) {
  const Cell &c = C.nl.cells[cell];
  static const char *const in_names[6] = {"A", "B", "C", "D", "E", "F"};
  int n;
  switch (c.kind) {
  case CellKind::ALUT2: n = 2; break;
  case CellKind::ALUT3: n = 3; break;
  case CellKind::ALUT4: n = 4; break;
  case CellKind::ALUT5: n = 5; break;
  case CellKind::ALUT6: n = 6; break;
  case CellKind::NOT:
    f = Fn();
    f.in = {C.cnet(cell, "A")};
    f.tt[0] = 1; // Q = !A
    return true;
  default: return false;
  }
  f = Fn();
  for (int k = 0; k < n; k++)
    f.in.push_back(C.cnet(cell, in_names[k]));
  f.tt[0] = C.nl.lut_mask(cell);
  if (n < 6)
    f.tt[0] &= (uint64_t(1) << (1 << n)) - 1;
  return true;
}

// Substitutes inputs driven by `inner` cells (absorbed LUTs of the same ALM)
// into f: the result is a function of the leaf nets (at most 8).
bool compose(const Ctx &C, Fn &f, const std::set<int32_t> &inner) {
  bool any = false;
  for (int32_t n : f.in)
    any |= inner.count(C.driver_cell(n)) > 0;
  if (!any)
    return true;
  // Leaves.
  std::vector<int32_t> leaves;
  std::map<int32_t, Fn> sub;
  auto addleaf = [&](int32_t n) {
    if (n < 2)
      return;
    if (std::find(leaves.begin(), leaves.end(), n) == leaves.end())
      leaves.push_back(n);
  };
  for (int32_t n : f.in) {
    int32_t d = C.driver_cell(n);
    if (inner.count(d)) {
      Fn g;
      if (!cell_fn(C, uint32_t(d), g))
        return false;
      for (int32_t m : g.in)
        addleaf(m);
      sub[n] = g;
    } else
      addleaf(n);
  }
  if (leaves.size() > 8)
    return false;
  Fn r;
  r.in = leaves;
  auto val = [&](int32_t n, uint32_t b) -> uint8_t {
    if (n == K0 || n == K1)
      return n == K1;
    auto it = std::find(leaves.begin(), leaves.end(), n);
    return it == leaves.end() ? 0 : (b >> (it - leaves.begin())) & 1;
  };
  for (uint32_t b = 0; b < (1u << leaves.size()); b++) {
    std::vector<uint8_t> v(f.in.size());
    for (size_t k = 0; k < f.in.size(); k++) {
      auto it = sub.find(f.in[k]);
      if (it != sub.end()) {
        std::vector<uint8_t> w(it->second.in.size());
        for (size_t j = 0; j < w.size(); j++)
          w[j] = val(it->second.in[j], b);
        v[k] = uint8_t(it->second.eval(w));
      } else
        v[k] = val(f.in[k], b);
    }
    if (f.eval(v))
      r.set(b);
  }
  f = r;
  return true;
}

// Logical ALM from a .pack ALM and its cells.
bool alm_logic(Ctx &C, const PackedAlm &PA, AlmLogic &AL, int alm_index, const LabPins &P) {
  auto cell = [&](int slot) -> int32_t {
    if (PA.cell[size_t(slot)].empty())
      return -1;
    int32_t c = C.cell_of(PA.cell[size_t(slot)]);
    if (c < 0)
      C.err("ALM " + PA.name + ": cell " + PA.cell[size_t(slot)] + " not in the netlist");
    return c;
  };
  std::set<int32_t> inner;
  for (auto &a : PA.absorbed) {
    int32_t c = C.cell_of(a);
    if (c < 0)
      C.err("ALM " + PA.name + ": absorbed cell " + a + " not in the netlist");
    else
      inner.insert(c);
  }
  // LUT halves.
  for (int h = 0; h < 2; h++) {
    int32_t c = cell(h ? SLOT_B_LUT : SLOT_T_LUT);
    if (c < 0)
      continue;
    HalfLogic &H = AL.h[h];
    H.kind = HK_LUT;
    if (!cell_fn(C, uint32_t(c), H.lut)) {
      C.err("ALM " + PA.name + ": " + C.nl.cells[size_t(c)].name + " is not a LUT");
      return false;
    }
    H.out = C.cnet(uint32_t(c), "Q");
    if (const std::string *o = PA.get_ext(h ? "x.bout" : "x.tout")) // prepack: inverter folded on the output
      H.out = C.nl.find_net(unescape_name(*o));
    if (!PA.mask[size_t(h)].empty()) {
      uint64_t m = std::stoull(PA.mask[size_t(h)], nullptr, 16);
      H.lut.tt[0] = m;
    }
    if (!PA.in[size_t(h)].empty()) {
      H.lut.in.clear();
      for (auto &n : PA.in[size_t(h)])
        H.lut.in.push_back(n == "-" ? K0 : C.nl.find_net(n));
    }
    if (!compose(C, H.lut, inner)) {
      C.err("ALM " + PA.name + ": absorbed LUTs give more than 8 inputs");
      return false;
    }
    H.lut.reduce();
  }
  int32_t c6 = cell(SLOT_LUT6);
  if (c6 >= 0) {
    // The half whose output ports carry the net (or whose register takes it).
    Fn f;
    if (!cell_fn(C, uint32_t(c6), f)) {
      C.err("ALM " + PA.name + ": lut6 cell is not a LUT");
      return false;
    }
    if (!PA.mask[0].empty())
      f.tt[0] = std::stoull(PA.mask[0], nullptr, 16);
    int32_t out = C.cnet(uint32_t(c6), "Q");
    int h = 0;
    for (int k = 0; k < O_COUNT; k++)
      if (P.out[alm_index][k] == out)
        h = k / 3;
    for (int slot : {SLOT_B_FF0, SLOT_B_FF1})
      if (!PA.cell[size_t(slot)].empty() && C.cnet(uint32_t(C.cell_of(PA.cell[size_t(slot)])), "DATAIN") == out &&
          !(P.out[alm_index][0] == out || P.out[alm_index][1] == out || P.out[alm_index][2] == out))
        h = 1;
    f.reduce();
    AL.lut6 = f.in.size() == 6 && AL.h[1 - h].kind == HK_NONE;
    AL.lut6_half = h;
    AL.h[h].kind = HK_LUT;
    AL.h[h].lut = f;
    AL.h[h].out = out;
  }
  // Adder halves.
  for (int h = 0; h < 2; h++) {
    int32_t c = cell(h ? SLOT_B_ARITH : SLOT_T_ARITH);
    if (c < 0)
      continue;
    HalfLogic &H = AL.h[h];
    H.kind = HK_ARITH;
    static const char *const an[5] = {"A", "B", "C", "D0", "D1"};
    for (int k = 0; k < 5; k++) {
      H.ain[k] = C.cnet(uint32_t(c), an[k]);
      if (H.ain[k] == NONE)
        H.ain[k] = K1;
    }
    H.lut0 = uint16_t(C.nl.param_bits(uint32_t(c), "LUT0"));
    H.lut1 = uint16_t(C.nl.param_bits(uint32_t(c), "LUT1"));
    // prepack's masks and inputs after inverter folding (alm.md: LUT0 in bits
    // 0-15, LUT1 in 16-31, inputs A B C D0 D1, "-" for constants).
    if (!PA.mask[size_t(h)].empty() && PA.in[size_t(h)].size() == 5) {
      uint64_t m = std::stoull(PA.mask[size_t(h)], nullptr, 16);
      H.lut0 = uint16_t(m & 0xffff);
      H.lut1 = uint16_t(m >> 16 & 0xffff);
      for (int k = 0; k < 5; k++) {
        const std::string &n = PA.in[size_t(h)][size_t(k)];
        H.ain[k] = n == "-" ? K1 : C.nl.find_net(n);
        if (H.ain[k] < 0) {
          C.err("ALM " + PA.name + ": adder input " + n + " not in the netlist");
          H.ain[k] = K1;
        }
      }
    }
    H.ci = C.cnet(uint32_t(c), "CI");
    H.co = C.cnet(uint32_t(c), "CO");
    H.out = C.cnet(uint32_t(c), "SO");
  }
  // Shared arithmetic: absorbed ALUT4 cells over a half's A B C D0. The top
  // half's share-out is the cell feeding the bottom's D1 (share-in); the
  // bottom's is the other one.
  {
    std::vector<int32_t> shares;
    for (int32_t s : inner)
      if (C.nl.cells[size_t(s)].kind == CellKind::ALUT4)
        shares.push_back(s);
    auto matches = [&](int32_t s, const HalfLogic &H) {
      static const char *const sn[4] = {"A", "B", "C", "D"};
      for (int k = 0; k < 4; k++) {
        int32_t n = C.cnet(uint32_t(s), sn[k]);
        if ((n == NONE ? K1 : n) != H.ain[k])
          return false;
      }
      return true;
    };
    auto take = [&](HalfLogic &H, int32_t s) {
      H.share = true;
      H.share_out = C.cnet(uint32_t(s), "Q");
      H.share_lut = uint16_t(C.nl.lut_mask(uint32_t(s)));
      shares.erase(std::find(shares.begin(), shares.end(), s));
    };
    if (AL.h[0].kind == HK_ARITH)
      for (int32_t s : shares)
        if (matches(s, AL.h[0]) && AL.h[1].kind == HK_ARITH && C.cnet(uint32_t(s), "Q") == AL.h[1].ain[4]) {
          take(AL.h[0], s);
          break;
        }
    for (int h = 0; h < 2; h++)
      if (AL.h[h].kind == HK_ARITH && !AL.h[h].share)
        for (int32_t s : shares)
          if (matches(s, AL.h[h])) {
            take(AL.h[h], s);
            break;
          }
  }
  if (AL.h[0].share || AL.h[1].share)
    for (int h = 0; h < 2; h++)
      if (AL.h[h].kind == HK_ARITH)
        AL.h[h].share = true;
  // Registers.
  static const int ffslot[2][2] = {{SLOT_T_FF0, SLOT_T_FF1}, {SLOT_B_FF0, SLOT_B_FF1}};
  for (int h = 0; h < 2; h++)
    for (int f = 0; f < 2; f++) {
      int32_t c = cell(ffslot[h][f]);
      if (c < 0)
        continue;
      FF &F = AL.h[h].ff[f];
      F.used = true;
      F.q = C.cnet(uint32_t(c), "Q");
      F.d = C.cnet(uint32_t(c), "DATAIN");
      if (F.d == NONE)
        F.d = K0;
      F.clk = control(C, C.cnet(uint32_t(c), "CLK"));
      int32_t ena = C.cnet(uint32_t(c), "ENA");
      F.ena = ena == NONE ? Sig{K1, false} : control(C, ena);
      int32_t aclr = C.cnet(uint32_t(c), "ACLR");
      F.aclr = aclr == NONE ? Sig{K1, false} : control(C, aclr);
      F.sclr = control(C, C.cnet(uint32_t(c), "SCLR"));
      F.sload = control(C, C.cnet(uint32_t(c), "SLOAD"));
      F.sdata = C.cnet(uint32_t(c), "SDATA");
      if (F.sdata == NONE)
        F.sdata = K0;
      // Constants through a NOT fold (Sig with a constant net).
      for (Sig *s : {&F.clk, &F.ena, &F.aclr, &F.sclr, &F.sload})
        if (s->net == NONE)
          *s = Sig{K0, s->inv};
    }
  // Route-through halves (prepack: a mask and inputs without a cell): a LUT
  // whose output is the D of the half's LUT-fed register (x.reg L). Its
  // output has no netlist net of its own; it takes the register's D net,
  // which is the one input of the identity it computes.
  const std::string *xr = PA.get_ext("x.reg");
  for (int h = 0; h < 2; h++) {
    if (AL.h[h].kind != HK_NONE || PA.mask[size_t(h)].empty() || !PA.cell[SLOT_LUT6].empty())
      continue;
    HalfLogic &H = AL.h[h];
    H.kind = HK_LUT;
    H.lut = Fn();
    for (auto &n : PA.in[size_t(h)])
      H.lut.in.push_back(n == "-" ? K0 : C.nl.find_net(n));
    H.lut.tt[0] = std::stoull(PA.mask[size_t(h)], nullptr, 16);
    H.lut.reduce();
    for (int f = 0; f < 2 && H.out == NONE; f++)
      if (H.ff[f].used && xr && xr->size() == 4 && (*xr)[size_t(h * 2 + f)] == 'L')
        H.out = H.ff[f].d;
    // A constant D (no inputs) is a constant LUT.
    bool ok = H.lut.in.empty() ? (H.out == K0 && !H.lut.bit(0)) || (H.out == K1 && H.lut.bit(0))
                               : H.out != NONE && H.lut.is_identity() && H.lut.in[0] == H.out;
    if (!ok)
      C.err("ALM " + PA.name + ": route-through half " + std::to_string(h) + " does not feed its register's D");
  }
  // Prepack's register choices (x.reg: L = D from the half's LUT/adder, P =
  // from the E/F pin path) must be what the encoder derives from the cells
  // (D is the half's output or not), or the packer and the bits disagree.
  if (xr && xr->size() == 4) {
    C.R.stats.xreg_checked++;
    for (int i = 0; i < 4; i++) {
      const HalfLogic &H = AL.h[i / 2];
      const FF &F = H.ff[i % 2];
      char want = (*xr)[size_t(i)];
      char got = !F.used ? '-' : (H.kind != HK_NONE && F.d == H.out) ? 'L' : 'P';
      if (want != got)
        C.err("ALM " + PA.name + ": x.reg slot " + std::to_string(i) + " is " + want + " but the cells give " + got);
    }
  }
  return true;
}

} // namespace

AsmResult assemble(CV &cv, const Netlist &nl, const PackedNetlist &pk, const PlaceFile &pl, const RouteFile &rt,
                   const BitsFile *bits, const AsmOptions &opt) {
  AsmResult R;
  Ctx C(cv, nl, R);
  for (const Header *h : {&pk.header, &pl.header, &rt.header}) {
    std::string m = check_netlist_hash(*h, nl.hash);
    if (!m.empty())
      C.err(h->kind + ": " + m);
    if (h->relative)
      C.err(h->kind + ": relative coordinates (translate to absolute first)");
  }
  if (bits && bits->netlist != "-" && bits->netlist != fmt_hex64(nl.hash))
    C.err("bits: netlist hash differs");
  hps::AsmState hs; // H1/H2: soc_system and the shell image (src/blocks/hps)
  hps::asm_begin(hs, nl, pk, opt, R.errors, R.warnings);
  if (!R.errors.empty())
    return R;

  // ---- defaults -------------------------------------------------------------
  cv.clear();
  apply_quartus_constants(cv);
  hps::asm_defaults(cv, hs);
  if (bits && bits->has_oram)
    for (int s = 0; s < 32; s++)
      set_oram_strip(cv, s, bits->oram[s]);

  for (const auto &a : pk.alms)
    for (const auto &c : a.absorbed)
      if (int32_t ci = nl.find_cell(c); ci >= 0)
        C.absorbed.insert(ci);

  // ---- placement ------------------------------------------------------------
  for (const auto &p : pl.objs)
    if (p.placed)
      C.site_of[p.obj] = p.site;

  // ---- routing --------------------------------------------------------------
  std::set<rnode_t> used_nodes;
  for (const auto &n : rt.nets) {
    int32_t net = nl.find_net(n.name);
    bool fb = net < 0 && flow::is_feedback_net(n.name); // F2a: a PLL's feedback route (flow/physmap.h)
    if (net < 0 && !fb) {
      C.err("route: net " + n.name + " is not in the netlist");
      continue;
    }
    R.stats.nets++;
    std::vector<rnode_t> rn(n.nodes.size());
    for (size_t i = 0; i < n.nodes.size(); i++) {
      rn[i] = n.nodes[i].rnode();
      if (!rn[i]) {
        C.err("route: net " + n.name + ": node " + node_name(n.nodes[i]) + " off the device");
        continue;
      }
      if (!used_nodes.insert(rn[i]).second)
        C.err("route: node " + rnode_name(rn[i]) + " used twice (net " + n.name + ")");
    }
    for (size_t i = 0; i < n.nodes.size(); i++) {
      if (n.parent[i] < 0) {
        pnode_t p = cv.rnode_to_pnode(rn[i]);
        if (p && !fb)
          C.root_net[p] = net;
        continue;
      }
      if (!try_link(cv, rn[size_t(n.parent[i])], rn[i]))
        C.err("route: net " + n.name + ": " + rnode_name(rn[i]) + " cannot select " +
              rnode_name(rn[size_t(n.parent[i])]));
      else
        R.stats.links++;
    }
    for (const auto &p : n.pins) {
      if (fb)
        break;
      pnode_t pn = p.pnode();
      auto it = C.pin_net.find(pn);
      if (it != C.pin_net.end() && it->second != net)
        C.err("route: port " + portnode_name(p) + " reached by two nets");
      C.pin_net[pn] = net;
    }
  }

  // ---- LABs -----------------------------------------------------------------
  std::map<std::pair<int, pos_t>, std::vector<std::pair<int, const PackedAlm *>>> labs;
  for (const auto &a : pk.alms) {
    auto it = C.site_of.find(a.name);
    if (it == C.site_of.end()) {
      C.err("ALM " + a.name + " is not placed");
      continue;
    }
    const Site &s = it->second;
    if ((s.bt != CV::LAB && s.bt != CV::MLAB) || s.z < 0 || s.z >= ALMS_PER_LAB) {
      C.err("ALM " + a.name + " placed on " + site_name(s));
      continue;
    }
    labs[{int(s.bt), CV::xy2pos(s.x, s.y)}].push_back({s.z, &a});
  }
  for (auto it = labs.begin(); it != labs.end();) // B2: MLAB memory LABs (src/blocks/mlab)
    it = mlab::asm_lab(cv, nl, block_type_t(it->first.first), it->first.second, it->second, C.pin_net, C.root_net,
                       R.errors, R.warnings) ? labs.erase(it) : std::next(it);
  std::map<pos_t, std::array<AlmLogic, ALMS_PER_LAB>> logic;
  std::map<pos_t, LabPins> lpins;
  std::map<pos_t, std::vector<Hint>> hints;
  std::map<pos_t, std::map<int, uint64_t>> dcfill;
  for (auto &e : labs) {
    block_type_t bt = block_type_t(e.first.first);
    pos_t pos = e.first.second;
    LabPins &P = lpins[pos];
    for (int a = 0; a < ALMS_PER_LAB; a++) {
      for (int k = 0; k < P_COUNT; k++) {
        auto it = C.pin_net.find(CV::pnode(bt, pos, pin_ports[k], a, -1));
        if (it != C.pin_net.end())
          P.pin[a][k] = it->second;
      }
      for (int k = 0; k < O_COUNT; k++) {
        auto it = C.root_net.find(CV::pnode(bt, pos, out_ports[k], a, -1));
        if (it != C.root_net.end())
          P.out[a][k] = it->second;
      }
    }
    for (int i = 0; i < 4; i++) {
      auto it = C.pin_net.find(CV::pnode(bt, pos, CV::DATAIN, -1, i));
      if (it != C.pin_net.end())
        P.din[i] = it->second;
    }
    for (int i = 0; i < 2; i++) {
      auto it = C.pin_net.find(CV::pnode(bt, pos, CV::CLKIN, -1, i));
      if (it != C.pin_net.end())
        P.cin[i] = it->second;
      it = C.pin_net.find(CV::pnode(bt, pos, CV::ACLR, -1, i));
      if (it != C.pin_net.end())
        P.aclr[i] = it->second;
    }
    auto &AL = logic[pos];
    std::set<int> seen;
    for (auto &pa : e.second) {
      if (!seen.insert(pa.first).second)
        C.err("two ALMs on " + std::string(CV::block_type_names[bt]) + "." + std::to_string(CV::pos2x(pos)) + "." +
              std::to_string(CV::pos2y(pos)) + "." + std::to_string(pa.first));
      alm_logic(C, *pa.second, AL[size_t(pa.first)], pa.first, P);
      for (auto &kv : pa.second->ext) {
        Hint h;
        if (kv.first.rfind("x.h.", 0) == 0) {
          if (!parse_hint(kv.first, kv.second, bt, h))
            C.err("ALM " + pa.second->name + ": bad hint " + kv.first + "=" + kv.second);
          else
            hints[pos].push_back(h);
        } else if (kv.first.rfind("x.dc.", 0) == 0)
          dcfill[pos][std::stoi(kv.first.substr(5))] = std::stoull(kv.second, nullptr, 16);
      }
    }
  }
  for (auto &e : labs) {
    block_type_t bt = block_type_t(e.first.first);
    pos_t pos = e.first.second;
    auto &AL = logic[pos];
    // Carry from the LAB above: its ALM 9 bottom adder's carry out.
    // Carry from the LAB above: its ALM 9 bottom adder's carry out, or ALM
    // 4's for an MLAB with carry bypass (the chain continues from there).
    int32_t cin = NONE, sin = NONE;
    pos_t above = CV::xy2pos(CV::pos2x(pos), CV::pos2y(pos) + 1);
    auto ai = logic.find(above);
    auto takes = [&](int32_t co) {
      return co != NONE && ((AL[0].h[0].kind == HK_ARITH && AL[0].h[0].ci == co) ||
                            (AL[5].h[0].kind == HK_ARITH && AL[5].h[0].ci == co));
    };
    if (ai != logic.end()) {
      const HalfLogic &A9 = ai->second[9].h[1], &A4 = ai->second[4].h[1];
      bool above_mlab = labs.count({int(CV::MLAB), above}) > 0;
      if (above_mlab && A4.kind == HK_ARITH && takes(A4.co) && !(A9.kind == HK_ARITH && takes(A9.co))) {
        cin = A4.co;
        sin = A4.share_out;
      } else if (A9.kind == HK_ARITH) {
        cin = A9.co;
        sin = A9.share_out;
      }
    }
    bool out4 = false;
    {
      auto bl = logic.find(CV::xy2pos(CV::pos2x(pos), CV::pos2y(pos) - 1));
      const HalfLogic &B4 = AL[4].h[1], &B9 = AL[9].h[1];
      if (bt == CV::MLAB && bl != logic.end() && B4.kind == HK_ARITH)
        for (int a : {0, 5}) {
          const HalfLogic &H = bl->second[size_t(a)].h[0];
          if (H.kind == HK_ARITH && H.ci == B4.co && !(B9.kind == HK_ARITH && H.ci == B9.co))
            out4 = true;
        }
    }
    std::vector<Hint> mode_hints;
    if (opt.use_hints)
      for (auto &h : hints[pos])
        if (is_mode_hint(h))
          mode_hints.push_back(h);
    EncodeResult E = encode_lab(bt, pos, AL.data(), lpins[pos], cin, sin, &mode_hints, out4);
    std::string where = std::string(CV::block_type_names[bt]) + "." + std::to_string(CV::pos2x(pos)) + "." +
                        std::to_string(CV::pos2y(pos));
    for (auto &er : E.errors)
      C.err(where + ": " + er);
    Lab L = E.lab;
    if (opt.use_hints) {
      std::set<std::pair<int, int>> freeset;
      for (auto &f : E.free_settings)
        freeset.insert({int(f.first), f.second});
      std::vector<Hint> ok;
      for (auto &h : hints[pos]) {
        if (freeset.count({int(h.mux), h.midx}))
          ok.push_back(h);
        else
          C.warn(where + ": hint " + hint_text(h, bt) + " ignored (the logic fixes that setting)");
      }
      apply_hints(L, ok);
      R.stats.hints += ok.size();
      for (auto &d : dcfill[pos])
        if (d.first >= 0 && d.first < ALMS_PER_LAB)
          L.a[d.first].mask = (L.a[d.first].mask & ~E.dc[d.first]) | (d.second & E.dc[d.first]);
    }
    if (opt.verify) {
      // Decode what was encoded and compare with the logic asked for.
      struct Nets : DecodeNets {
        std::array<AlmLogic, ALMS_PER_LAB> *al;
        std::map<std::tuple<int, int, int>, int32_t> extra;
        int32_t next = -1000;
        int32_t source(int a, int h, int w) override {
          const HalfLogic &H = (*al)[size_t(a)].h[h];
          int32_t n = NONE;
          switch (w) {
          case 0: n = H.out; break;
          case 1: n = H.ff[0].q; break;
          case 2: n = H.ff[1].q; break;
          case 3: n = H.co; break;
          case 4: n = H.share_out; break;
          }
          if (n != NONE)
            return n;
          auto key = std::make_tuple(a, h, w);
          auto it = extra.find(key);
          if (it != extra.end())
            return it->second;
          return extra[key] = next--;
        }
      } nets;
      nets.al = &AL;
      bool used[ALMS_PER_LAB][2][3] = {};
      const LabPins &P = lpins[pos];
      for (int a = 0; a < ALMS_PER_LAB; a++)
        for (int k = 0; k < O_COUNT; k++)
          if (P.out[a][k] != NONE) {
            int h = k / 3, kk = k % 3;
            used[a][h][L.a[a].h[h].reg[kk] ? (kk == 0 ? 1 : 2) : 0] = true;
          }
      // Internal uses the decoder cannot see from routing: LUT outputs only
      // feeding their own register, registers only fed back.
      for (int a = 0; a < ALMS_PER_LAB; a++)
        for (int h = 0; h < 2; h++) {
          if (AL[size_t(a)].h[h].kind != HK_NONE)
            used[a][h][0] = true;
          for (int f = 0; f < 2; f++)
            if (AL[size_t(a)].h[h].ff[f].used)
              used[a][h][1 + f] = true;
        }
      bool takes_in = L.tto_dis || (bt == CV::LAB && !L.bypass_dis && L.bto_dis);
      DecodeResult D = decode_lab(L, P, nets, takes_in ? cin : NONE, takes_in ? sin : NONE, used);
      for (auto &p : D.problems)
        C.err(where + ": self-check decode: " + p);
      for (int a = 0; a < ALMS_PER_LAB; a++)
        for (auto &d : compare_logic(AL[size_t(a)], D.alm[a]))
          C.err(where + " ALM " + std::to_string(a) + ": self-check: " + d);
    }
    L.write(cv);
    R.stats.labs++;
    R.stats.alms += e.second.size();
  }

  // ---- blocks ---------------------------------------------------------------
  for (const auto &B : pk.blocks) {
    auto it = C.site_of.find(B.name);
    if (it == C.site_of.end()) {
      C.err("block " + B.name + " is not placed");
      continue;
    }
    const Site &s = it->second;
    pos_t pos = CV::xy2pos(s.x, s.y);
    const std::string *opaque = B.get("x.opaque");
    if (opaque && *opaque == "1") {
      R.stats.opaque++;
      if (!bits) {
        C.err("block " + B.name + ": opaque, but no .bits side file");
        continue;
      }
      auto bi = bits->blocks.find(B.name);
      if (bi == bits->blocks.end())
        continue; // no settings (ports only)
      for (auto &m : bi->second.muxes) {
        CV::bmux_setting_t cur;
        int idx = m.midx < 0 ? 0 : m.midx;
        if (!cv.bmux_get(s.bt, pos, m.mux, idx, cur)) {
          C.err("block " + B.name + ": no mux " + CV::bmux_type_names[m.mux]);
          continue;
        }
        bool ok;
        switch (cur.type) {
        case CV::MT_MUX: ok = cv.bmux_m_set(s.bt, pos, m.mux, idx, CV::bmux_type_t(m.value)); break;
        case CV::MT_NUM: ok = cv.bmux_n_set(s.bt, pos, m.mux, idx, m.value); break;
        case CV::MT_BOOL: ok = cv.bmux_b_set(s.bt, pos, m.mux, idx, m.value != 0); break;
        default: {
          std::vector<uint8_t> r = m.ram;
          r.resize(cur.r.size(), 0);
          ok = cv.bmux_r_set(s.bt, pos, m.mux, idx, r);
        }
        }
        if (!ok)
          C.err("block " + B.name + ": cannot set " + CV::bmux_type_names[m.mux]);
      }
      for (auto &iv : bi->second.invs)
        if (!cv.inv_set(iv.first, iv.second))
          C.err("block " + B.name + ": no inverter on " + rnode_name(iv.first));
      if (bi->second.mlab_ram >= 0)
        set_mlab_ram_bit(cv, pos, bi->second.mlab_ram);
      for (auto &rb : bi->second.raw)
        set_raw_bit(cv, rb);
      continue;
    }
    if (B.get("hps")) { // H2: the soc_system cell (src/blocks/hps)
      hps::asm_block(cv, hs, nl, B, s, C.pin_net, C.root_net, R.errors);
      continue;
    }
    if (s.bt == CV::FPLL) { // B4: altera_pll cell (src/blocks/pll)
      pll::asm_block(cv, nl, pk, B, s, C.site_of, C.pin_net, R.errors);
      continue;
    }
    if (s.bt == CV::M10K) { // B1
      m10k::asm_block(cv, nl, B, s, C.pin_net, C.root_net, R.errors, R.warnings);
      continue;
    }
    if (s.bt == CV::CTRL) { // B5: hard JTAG block (src/blocks/jtag)
      jtag::asm_ctrl(cv, nl, B, s, R.errors);
      continue;
    }
    if (s.bt == CV::GPIO) {
      // I/O pad: direction from the cell, options from defaults and keys.
      const std::string *pc = B.get("pad");
      int32_t cell = pc ? C.cell_of(*pc) : -1;
      if (cell < 0) {
        C.err("pad " + B.name + ": no pad cell");
        continue;
      }
      CellKind k = nl.cells[size_t(cell)].kind;
      bool out = k == CellKind::OB || k == CellKind::IO, in = k == CellKind::IB || k == CellKind::IO;
      R.stats.pads++;
      std::vector<std::pair<std::string, std::string>> opts;
      for (auto &d : default_pad_options(out, in))
        opts.push_back({std::string(d.where == PadOption::GPIO_MUX ? "io." : d.where == PadOption::DQS_MUX ? "dqs." : "inv.") + d.name,
                        d.value});
      for (auto &r : B.roles)
        if (r.first.rfind("x.io.", 0) == 0 || r.first.rfind("x.dqs.", 0) == 0 || r.first.rfind("x.inv.", 0) == 0)
          opts.push_back({r.first.substr(2), r.second});
      if (opt.qsf) {
        int32_t padnet = C.cnet(uint32_t(cell), "PAD");
        if (padnet >= 0) {
          std::string port = nl.nets[size_t(padnet)].name;
          auto as = opt.qsf->assignments(port);
          auto io = as.find("IO_STANDARD");
          bool explicit_keys = false;
          for (auto &r : B.roles)
            explicit_keys |= r.first.rfind("x.io.", 0) == 0;
          if (io != as.end() && io->second != "3.3-V LVTTL" && !explicit_keys)
            C.err("pad " + port + ": I/O standard " + io->second + " has no option set yet (only 3.3-V LVTTL)");
          std::string loc = opt.qsf->location(port);
          Site want;
          Device *dummy = nullptr;
          (void)dummy;
          if (!loc.empty()) {
            const CV::pin_info_t *pi = cv.pin_find_name(loc.substr(0, 4) == "PIN_" ? loc.substr(4) : loc);
            if (pi) {
              pos_t pp = pi->pad & 0x3fff;
              if (pp != pos || int(pi->pad >> 14) != s.z)
                C.err("pad " + port + ": placed on " + site_name(s) + " but the .qsf says " + loc);
            }
          }
        }
      }
      // Later entries override earlier ones; "default" leaves Mistral's default.
      std::map<std::string, std::string> fin;
      for (auto &o : opts)
        fin[o.first] = o.second;
      for (auto &o : fin) {
        if (o.second == "default")
          continue;
        if (o.first.rfind("io.", 0) == 0) {
          CV::bmux_type_t m;
          if (!bmux_from_name(o.first.substr(3), m) || !set_bmux_text(cv, CV::GPIO, pos, m, s.z, o.second))
            C.err("pad " + B.name + ": cannot set " + o.first + "=" + o.second);
        } else if (o.first.rfind("dqs.", 0) == 0) {
          pos_t dq;
          int idx;
          CV::bmux_type_t m;
          if (!C.PH.dqs16_slot(pos, s.z, dq, idx))
            C.err("pad " + B.name + ": no DQS16 slot for " + o.first);
          else if (!bmux_from_name(o.first.substr(4), m) || !set_bmux_text(cv, CV::DQS16, dq, m, idx, o.second))
            C.err("pad " + B.name + ": cannot set " + o.first + "=" + o.second);
        } else if (o.first.rfind("inv.", 0) == 0) {
          std::string port = o.first.substr(4);
          auto dot = port.find('.');
          PortRef pr;
          if (!parse_port(port, pr)) {
            C.err("pad " + B.name + ": bad port " + port);
            continue;
          }
          (void)dot;
          pnode_t g = CV::pnode(CV::GPIO, pos, pr.pt, s.z, pr.index);
          pnode_t f = C.PH.fabric_port(g);
          rnode_t rn = cv.pnode_to_rnode(f);
          if (!rn || !cv.inv_set(rn, o.second == "1"))
            C.err("pad " + B.name + ": no inverter on " + port);
        }
      }
      continue;
    }
    if (Periph::cmux_outputs(s.bt) > 0) {
      const std::string *bc = B.get("buf");
      const std::string *xnet = B.get("x.net"); // F2a: a cell-less buffer of a PLL output (flow/padpack.h)
      int32_t cell = bc ? C.cell_of(*bc) : -1;
      int32_t in = cell >= 0 ? C.cnet(uint32_t(cell), "A") : xnet ? nl.find_net(*xnet) : -1;
      if (cell < 0 && in < NET_FIRST_REAL) {
        C.err("clock buffer " + B.name + ": no cell");
        continue;
      }
      R.stats.clkbufs++;
      // The input's route pin on this clock mux says which input it uses.
      int kind = -1, n = -1;
      for (int pi = 0; pi < 32 && kind < 0; pi++) {
        static const port_type_t pts[3] = {CV::CLKPIN, CV::CLKIN, CV::PLLIN};
        static const int kinds[3] = {CV::CMUX_CLKPIN, CV::CMUX_CLKIN, CV::CMUX_PLLIN};
        for (int t = 0; t < 3; t++) {
          auto it = C.pin_net.find(CV::pnode(s.bt, pos, pts[t], -1, pi));
          if (it != C.pin_net.end() && it->second == in) {
            kind = kinds[t];
            n = pi;
          }
        }
      }
      if (kind < 0) {
        // A clock pin without a pin line: the pad that drives it.
        int32_t d = C.driver_cell(in);
        if (d >= 0 && nl.cells[size_t(d)].kind == CellKind::IB) {
          for (auto &B2 : pk.blocks) {
            const std::string *p2 = B2.get("pad");
            if (!p2 || *p2 != nl.cells[size_t(d)].name || !C.site_of.count(B2.name))
              continue;
            const Site &ps = C.site_of[B2.name];
            pnode_t comb = CV::pnode(CV::GPIO, CV::xy2pos(ps.x, ps.y), CV::COMBOUT, ps.z, 0);
            for (pnode_t dst : C.PH.p2p_dests(comb))
              if (CV::pn2bt(dst) == s.bt && CV::pn2p(dst) == pos && CV::pn2pt(dst) == CV::CLKPIN) {
                kind = CV::CMUX_CLKPIN;
                n = CV::pn2pi(dst);
              }
          }
        }
      }
      int v = kind < 0 ? -1 : Periph::cmux_value(s.bt, s.z, kind, n);
      if (v < 0) {
        C.err("clock buffer " + B.name + ": its input reaches " + site_name(s) + " through no clock-mux input");
        continue;
      }
      cv.bmux_r_set(s.bt, pos, CV::INPUT_SEL, s.z, uint64_t(v));
      for (auto &r : B.roles)
        if (r.first.rfind("x.cm.", 0) == 0) {
          CV::bmux_type_t m;
          if (!bmux_from_name(r.first.substr(5), m) || !set_bmux_text(cv, s.bt, pos, m, s.z, r.second))
            C.err("clock buffer " + B.name + ": cannot set " + r.first + "=" + r.second);
        }
      continue;
    }
    if (s.bt == CV::DSP) { // B3
      dsp::assemble_block(cv, nl, B, s, C.pin_net, R.errors);
      continue;
    }
    C.err("block " + B.name + ": type " + B.type + " is not supported by asm (only GPIO, clock muxes and opaque)");
  }
  hps::asm_end(cv, hs, R.errors); // H1: the shell image, over shell bits the design left alone
  return R;
}

} // namespace qcv
