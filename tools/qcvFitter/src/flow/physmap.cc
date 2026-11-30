#include "flow/physmap.h"

#include "alm/packreq.h"
#include "asm/lab.h"
#include "asm/periph.h"
#include "blocks/dsp/dsp.h"
#include "blocks/hps/hps_map.h"
#include "blocks/hps/hps_netlist.h"
#include "blocks/jtag/jtag.h"
#include "blocks/m10k/m10k.h"
#include "blocks/mlab/mlab.h"
#include "blocks/pll/pll_place.h"
#include "flow/padpack.h"
#include "device/device.h"
#include "netlist/netlist.h"
#include "util/text.h"

#include <algorithm>
#include <functional>
#include <map>
#include <set>
#include <unordered_map>

namespace qcv::flow {

namespace {

struct NetEp {
  std::vector<rnode_t> roots;
  std::vector<PortNode> pins;
  std::vector<PortNode> dedicated; // pin lines without a routing node
};

struct Acc {
  std::map<int32_t, NetEp> nets;
  PhysResult &R;
  const Netlist &nl;
  explicit Acc(PhysResult &r, const Netlist &n) : R(r), nl(n) {}
  void root(int32_t net, rnode_t rn, const std::string &what) {
    if (!rn) {
      R.errors.push_back("net " + nl.nets[size_t(net)].name + ": " + what + " has no routing node");
      return;
    }
    auto &v = nets[net].roots;
    if (std::find(v.begin(), v.end(), rn) == v.end())
      v.push_back(rn);
  }
  void pin(int32_t net, pnode_t pn) {
    if (net < NET_FIRST_REAL)
      return;
    PortNode p = PortNode::from(pn);
    auto &v = nets[net].pins;
    if (std::find(v.begin(), v.end(), p) == v.end())
      v.push_back(p);
  }
};

// A LAB's control demands, from the registers' RegCtl (alm/packreq.h).
struct LabCtl {
  block_type_t bt;
  int x, y;
  std::vector<alm::RegCtl> regs;
};

// Assignment of a LAB's control nets to its lines (docs/asm.md section 3).
struct LineAssign {
  int32_t din[4] = {-1, -1, -1, -1};
  int32_t cin[2] = {-1, -1};
  int32_t aclr[2] = {-1, -1};
};

bool same_net(const alm::Sig &a, const alm::Sig &b) { return a.net == b.net; }

// Searches the legal assignments; returns "" or the reason none exists.
std::string assign_lines(const LabCtl &L, LineAssign &out) {
  struct Line {
    alm::Sig clk, ena;
  };
  std::vector<Line> lines;
  std::vector<alm::Sig> clocks, aclrs;
  alm::Sig sclr, sload;
  bool noclr = false;
  auto add_unique = [](std::vector<alm::Sig> &v, const alm::Sig &s) {
    for (auto &x : v)
      if (same_net(x, s))
        return;
    v.push_back(s);
  };
  for (const auto &r : L.regs) {
    if (!r.clk.none()) {
      bool f = false;
      for (auto &l : lines)
        f |= l.clk == r.clk && l.ena == r.ena;
      if (!f)
        lines.push_back({r.clk, r.ena});
      add_unique(clocks, r.clk);
    }
    if (r.aclr.none())
      noclr = true;
    else {
      bool f = false;
      for (auto &a : aclrs)
        f |= a == r.aclr;
      if (!f)
        aclrs.push_back(r.aclr);
    }
    if (!r.sclr.none()) {
      if (!sclr.none() && sclr != r.sclr)
        return "two synchronous clears";
      sclr = r.sclr;
    }
    if (!r.sload.none()) {
      if (!sload.none() && sload != r.sload)
        return "two synchronous loads";
      sload = r.sload;
    }
  }
  if (clocks.size() > 2)
    return "more than two clock nets";
  if (lines.size() > 3)
    return "more than three clock/enable lines";
  if (aclrs.size() > 2 || (aclrs.size() == 2 && noclr))
    return "more than two async clear lines (no clear counts as one)";
  // Variables: clock source (A/B) per clock net, physical line per enabled
  // line, DATAIN of sclr and sload, line of each async clear.
  std::vector<int> enl; // lines with an enable
  for (size_t i = 0; i < lines.size(); i++)
    if (!lines[i].ena.none())
      enl.push_back(int(i));
  LineAssign A;
  std::string why = "no assignment of the control nets to DATAIN/CLKIN/ACLR lines";
  // Puts net on DATAIN k; false if k carries another net.
  auto put = [](LineAssign &a, int k, int32_t net) {
    if (a.din[k] >= 0 && a.din[k] != net)
      return false;
    a.din[k] = net;
    return true;
  };
  static const int en_din[3] = {2, 3, 0}; // enable of clock line k comes from DATAIN en_din[k]
  bool found = false;
  // Order of the search: clock sources, enabled lines, sclr, sload, aclrs.
  std::function<void(int, LineAssign, int, unsigned)> rec;
  rec = [&](int stage, LineAssign a, int idx, unsigned used_lines) {
    if (found)
      return;
    switch (stage) {
    case 0: // clocks: source A (CLKIN.0 / DATAIN.0) or B (CLKIN.1 / DATAIN.1), one clock net each
      if (idx == int(clocks.size()))
        return rec(1, a, 0, 0);
      for (int s = 0; s < 2; s++) {
        if (used_lines >> s & 1)
          continue;
        LineAssign b = a;
        bool ok = true;
        if (clocks[size_t(idx)].global)
          b.cin[s] = clocks[size_t(idx)].net;
        else
          ok = put(b, s, clocks[size_t(idx)].net);
        if (ok)
          rec(0, b, idx + 1, used_lines | 1u << s);
      }
      return;
    case 1: // enabled lines -> physical line k (DATAIN en_din[k])
      if (idx == int(enl.size()))
        return rec(2, a, 0, 0);
      for (int k = 0; k < 3; k++) {
        if (used_lines >> k & 1)
          continue;
        LineAssign b = a;
        if (put(b, en_din[k], lines[size_t(enl[size_t(idx)])].ena.net))
          rec(1, b, idx + 1, used_lines | 1u << k);
      }
      return;
    case 2: // sync clear
      if (sclr.none())
        return rec(3, a, 0, 0);
      for (int k : {3, 1}) {
        LineAssign b = a;
        if (put(b, k, sclr.net))
          rec(3, b, 0, 0);
      }
      return;
    case 3: // sync load
      if (sload.none())
        return rec(4, a, 0, 0);
      for (int k : {2, 1}) {
        LineAssign b = a;
        if (put(b, k, sload.net))
          rec(4, b, 0, 0);
      }
      return;
    case 4: // async clears: line j (ACLR.j or DATAIN 3 - j); line 0 only if every register has a clear
      if (idx == int(aclrs.size())) {
        out = a;
        found = true;
        return;
      }
      for (int j = noclr ? 1 : 0; j < 2; j++) {
        if (used_lines >> j & 1)
          continue;
        LineAssign b = a;
        const alm::Sig &s = aclrs[size_t(idx)];
        bool ok;
        if (s.global) {
          ok = b.aclr[j] < 0;
          b.aclr[j] = s.net;
        } else
          ok = put(b, 3 - j, s.net);
        if (ok)
          rec(4, b, idx + 1, used_lines | 1u << j);
      }
      return;
    }
  };
  rec(0, A, 0, 0);
  return found ? "" : why;
}

bool is_lab(block_type_t bt) { return bt == CV::LAB || bt == CV::MLAB; }

} // namespace

PhysResult physical_endpoints(const Device &dev, const Netlist &nl, const PackedNetlist &pk, const PlaceFile &pl) {
  PhysResult R;
  Acc acc(R, nl);
  const CV &cv = dev.cv();
  Periph PH(cv);
  alm::NetCtx ctx(nl);
  alm::absorb_from_pack(ctx, pk);
  auto err = [&](const std::string &s) { R.errors.push_back(s); };

  std::map<std::string, Site> site_of;
  for (const auto &p : pl.objs)
    if (p.placed)
      site_of[p.obj] = p.site;

  // ---- ALMs -----------------------------------------------------------------
  std::map<std::tuple<int, int, int>, LabCtl> labs;
  std::map<std::pair<int, int>, std::vector<std::pair<int, const PackedAlm *>>> mem_labs; // F2c: MLAB memory
  for (const PackedAlm &PA : pk.alms) {
    auto si = site_of.find(PA.name);
    if (si == site_of.end()) {
      err("ALM " + PA.name + " is not placed");
      continue;
    }
    const Site &s = si->second;
    if (!is_lab(s.bt)) {
      err("ALM " + PA.name + " placed on " + site_name(s));
      continue;
    }
    alm::ProtoAlm proto = alm::proto_from_pack(ctx, PA);
    alm::AlmReq req = alm::make_req(ctx, proto);
    if (req.mlab) {
      if (s.bt != CV::MLAB)
        err("ALM " + PA.name + ": MLAB memory placed on " + site_name(s) + ", not an MLAB tile");
      else
        mem_labs[{s.x, s.y}].push_back({s.z, &PA});
      continue;
    }
    alm::AlmResult res;
    if (!alm::check_alm(req, res)) {
      err("ALM " + PA.name + ": " + res.why);
      continue;
    }
    R.stats.alms++;
    pos_t pos = CV::xy2pos(s.x, s.y);
    for (int p = 0; p < alm::NPIN; p++)
      if (res.pin[size_t(p)] >= NET_FIRST_REAL)
        acc.pin(res.pin[size_t(p)], CV::pnode(s.bt, pos, lab::pin_ports[p], s.z, -1));
    // Exchangeable pins (LUT and register-only ALMs; adders keep their pins).
    if (req.h[0].kind != alm::HalfKind::ARITH && req.h[1].kind != alm::HalfKind::ARITH && !req.lut6_bottom) {
      enum { TL = 1, BL = 2, L6 = 4, TR = 8, BR = 16 };
      auto bit = [](int p) { return 1u << p; };
      auto legal = [&](unsigned rd) {
        unsigned m = 0xff;
        if (rd & TL)
          m &= bit(alm::PA) | bit(alm::PB) | bit(alm::PC) | bit(alm::PE0) | bit(alm::PF0);
        if (rd & BL)
          m &= bit(alm::PA) | bit(alm::PB) | bit(alm::PD) | bit(alm::PE1) | bit(alm::PF1);
        if (rd & L6)
          m &= bit(alm::PA) | bit(alm::PB) | bit(alm::PC) | bit(alm::PD) | bit(alm::PE0) | bit(alm::PF0);
        if (rd & TR)
          m &= bit(alm::PE0) | bit(alm::PF1);
        if (rd & BR)
          m &= bit(alm::PE1) | bit(alm::PF0);
        return m;
      };
      auto has = [](const std::vector<alm::Net> &v, alm::Net n) { return std::find(v.begin(), v.end(), n) != v.end(); };
      unsigned rd[alm::NPIN] = {};
      int count[alm::NPIN] = {};
      for (int p = 0; p < alm::NPIN; p++) {
        alm::Net n = res.pin[size_t(p)];
        if (n < NET_FIRST_REAL)
          continue;
        for (int q = 0; q < alm::NPIN; q++)
          count[p] += res.pin[size_t(q)] == n;
        if (req.topo == alm::AlmReq::LUT6) {
          if (has(req.h[0].in0, n))
            rd[p] |= L6;
        } else {
          if (has(req.h[0].in0, n))
            rd[p] |= TL;
          if (has(req.h[1].in0, n))
            rd[p] |= BL;
        }
        for (int f = 0; f < 4; f++) {
          const alm::RegReq &r = req.r[f];
          if (r.used && ((r.pin && r.d == n) || (!r.ctl.sload.none() && r.sdata == n)))
            rd[p] |= f < 2 ? TR : BR;
        }
      }
      for (int p = 0; p < alm::NPIN; p++) {
        if (res.pin[size_t(p)] < NET_FIRST_REAL || count[p] != 1 || !rd[p])
          continue;
        unsigned lg = legal(rd[p]);
        std::vector<pnode_t> g{CV::pnode(s.bt, pos, lab::pin_ports[p], s.z, -1)};
        for (int q = 0; q < alm::NPIN; q++) {
          if (q == p || !(lg >> q & 1))
            continue;
          alm::Net m = res.pin[size_t(q)];
          bool free = m == alm::NO_NET;
          bool same = m >= NET_FIRST_REAL && count[q] == 1 && rd[q] == rd[p];
          if (free || same)
            g.push_back(CV::pnode(s.bt, pos, lab::pin_ports[q], s.z, -1));
        }
        if (g.size() > 1)
          R.groups[g[0]] = g;
      }
    }
    // Outputs, per half.
    for (int h = 0; h < 2; h++) {
      int32_t lut_net = -1;
      bool lut_need = false;
      if (proto.lut6) {
        if (h == 0) {
          lut_net = proto.h[0].out;
          lut_need = req.h[0].out == alm::OUT_GLOBAL;
        }
      } else if (!proto.h[h].empty()) {
        lut_net = proto.h[h].out;
        lut_need = req.h[h].out == alm::OUT_GLOBAL;
      }
      int32_t q[2] = {-1, -1};
      for (int f = 0; f < 2; f++) {
        const alm::RegReq &r = req.r[h * 2 + f];
        if (r.used && r.q != alm::OUT_NONE)
          q[f] = nl.pin_net(uint32_t(proto.ff[h * 2 + f]), "Q");
      }
      auto port = [&](int k) { return cv.pnode_to_rnode(CV::pnode(s.bt, pos, lab::out_ports[h * 3 + k], s.z, -1)); };
      std::string where = site_name(s) + (h ? " bottom" : " top");
      if (q[0] >= 0)
        acc.root(q[0], port(0), where + " FF0");
      if (q[1] >= 0) {
        acc.root(q[1], port(1), where + " FF1");
        acc.root(q[1], port(2), where + " FF1L");
      }
      if (lut_need && lut_net >= 0) {
        // FFx1 has a LAB-local copy (FFx1L), so it is the LUT's first choice.
        if (q[1] < 0) {
          acc.root(lut_net, port(1), where + " LUT on FF1");
          acc.root(lut_net, port(2), where + " LUT on FF1L");
        } else if (q[0] < 0)
          acc.root(lut_net, port(0), where + " LUT on FF0");
        else
          err("ALM " + PA.name + ": LUT output and both registers need general routing");
      }
    }
    LabCtl &L = labs[{int(s.bt), s.x, s.y}];
    L.bt = s.bt;
    L.x = s.x;
    L.y = s.y;
    for (int i = 0; i < 4; i++)
      if (req.r[i].used)
        L.regs.push_back(req.r[i].ctl);
  }
  // ---- LAB lines ------------------------------------------------------------
  for (auto &e : labs) {
    const LabCtl &L = e.second;
    R.stats.labs++;
    LineAssign A;
    std::string why = assign_lines(L, A);
    if (!why.empty()) {
      err(std::string(CV::block_type_names[L.bt]) + "." + std::to_string(L.x) + "." + std::to_string(L.y) + ": " + why);
      continue;
    }
    pos_t pos = CV::xy2pos(L.x, L.y);
    for (int k = 0; k < 4; k++)
      if (A.din[k] >= 0) {
        acc.pin(A.din[k], CV::pnode(L.bt, pos, CV::DATAIN, -1, k));
        R.stats.din_lines++;
      }
    for (int k = 0; k < 2; k++) {
      if (A.cin[k] >= 0) {
        acc.pin(A.cin[k], CV::pnode(L.bt, pos, CV::CLKIN, -1, k));
        R.stats.clkin_lines++;
      }
      if (A.aclr[k] >= 0) {
        acc.pin(A.aclr[k], CV::pnode(L.bt, pos, CV::ACLR, -1, k));
        R.stats.aclr_lines++;
      }
    }
  }

  // ---- MLAB memory LABs (F2c, docs/mlab.md 2.2 and 5) -------------------------
  // The memory LAB as mlab::from_pack reads it (constant address bits folded):
  // write address on F1 of ALMs 2 3 7 6 1, write data on E0/E1, write enable
  // on DATAIN.2, write clock on CLKIN.0 (global only), read address on A B C
  // D F0 of each ALM; read data on FFT1 / FFB0, read registers on FFT0 / FFB1.
  for (auto &e : mem_labs) {
    pos_t pos = CV::xy2pos(e.first.first, e.first.second);
    std::string where = "MLAB." + std::to_string(e.first.first) + "." + std::to_string(e.first.second) + " (memory)";
    mlab::MemLab m;
    std::string why;
    if (!mlab::from_pack(nl, e.second, m, why)) {
      err(where + ": " + why);
      continue;
    }
    R.stats.alms += e.second.size();
    R.stats.mlabs++;
    auto real = [](int32_t n) { return n >= NET_FIRST_REAL; };
    auto alm_pin = [&](int a, int p) { return CV::pnode(CV::MLAB, pos, lab::pin_ports[p], a, -1); };
    auto in = [&](int32_t n, pnode_t pn, const char *what) {
      if (!real(n))
        return;
      bool inv = false;
      if (ctx.resolve(n, inv) != n) {
        err(where + ": " + what + " " + nl.nets[size_t(n)].name + " comes from an inverter folded into its sinks");
        return;
      }
      acc.pin(n, pn);
    };
    if (!real(m.clk) || !ctx.global[size_t(m.clk)]) {
      err(where + ": write clock is not a global clock");
      continue;
    }
    acc.pin(m.clk, CV::pnode(CV::MLAB, pos, CV::CLKIN, -1, 0));
    R.stats.clkin_lines++;
    in(m.we, CV::pnode(CV::MLAB, pos, CV::DATAIN, -1, 2), "write enable");
    for (int i = 0; i < mlab::ABITS; i++)
      in(m.waddr[i], alm_pin(mlab::waddr_alm[i], lab::P_F1), "write address");
    for (int a = 0; a < ALMS_PER_LAB; a++) {
      if (!m.alm_used(a))
        continue;
      for (int i = 0; i < mlab::ABITS; i++)
        in(m.raddr[a][i], alm_pin(a, mlab::raddr_pin[i]), "read address");
      for (int h = 0; h < 2; h++) {
        const mlab::Bit &B = m.bit[a][h];
        if (!B.used)
          continue;
        in(B.wdata, alm_pin(a, h ? lab::P_E1 : lab::P_E0), "write data");
        auto port = [&](int k) { return cv.pnode_to_rnode(CV::pnode(CV::MLAB, pos, lab::out_ports[h * 3 + k], a, -1)); };
        std::string ww = where + " ALM " + std::to_string(a) + (h ? " bottom" : " top");
        // One output each: a memory LAB has no logic to read the LAB-local
        // FFx1L copy, and an output the routing leaves unused would carry a
        // setting (xDFFk = nlut) the decoder cannot explain.
        if (real(B.rdata))
          acc.root(B.rdata, port(h == 0 ? 1 : 0), ww + (h == 0 ? " read data on FF1" : " read data on FF0"));
        if (B.rreg != mlab::NOPIN)
          acc.root(B.rreg, port(h == 0 ? 0 : 1), ww + (h == 0 ? " read register on FF0" : " read register on FF1"));
      }
    }
  }

  // ---- blocks ---------------------------------------------------------------
  // Pads first (clock buffers need the pad sites).
  std::map<std::string, Site> pad_site; // pad cell -> site
  for (const PackedBlock &B : pk.blocks) {
    auto si = site_of.find(B.name);
    if (si == site_of.end()) {
      err("block " + B.name + " is not placed");
      continue;
    }
    if (B.type == "GPIO")
      if (const std::string *pc = B.get("pad"))
        pad_site[*pc] = si->second;
  }
  std::map<std::string, Site> pll_site; // altera_pll cell -> FPLL site
  for (const PackedBlock &B : pk.blocks)
    if (const std::string *pc = B.get("pll"))
      if (auto si = site_of.find(B.name); si != site_of.end())
        pll_site[*pc] = si->second;
  std::vector<RoutedNet> extra_nets; // routes of no netlist net (PLL feedback)

  // A net into a block input: the physical net (a NOT the .pack folded into
  // its sinks has no driver of its own; a block input cannot absorb it).
  auto in_net = [&](int32_t n, const std::string &what) -> int32_t {
    if (n < NET_FIRST_REAL)
      return -1;
    bool inv = false;
    int32_t r = ctx.resolve(n, inv);
    if (r != n) {
      err(what + ": net " + nl.nets[size_t(n)].name + " comes from an inverter folded into its sinks");
      return -1;
    }
    return n;
  };
  auto port_node = [&](pnode_t pn, const std::string &what) -> rnode_t {
    rnode_t r = cv.pnode_to_rnode(pn);
    if (!r)
      err(what + ": port " + CV::pn2s(pn) + " has no routing node");
    return r;
  };

  // M10K (docs/m10k.md 6): every pin use of the cell; WE, RE and CE are the
  // router's choice between their .0 and .1 inputs (an exchangeable group).
  auto block_m10k = [&](const PackedBlock &B, const Site &s) -> bool {
    const std::string *rc = B.get("ram");
    int32_t ci = rc ? nl.find_cell(*rc) : -1;
    std::string where = "M10K " + B.name;
    if (ci < 0) {
      err(where + ": no ram cell");
      return false;
    }
    m10k::Cell c;
    std::string e;
    if (!m10k::cell_from_netlist(nl, uint32_t(ci), c, e)) {
      err(where + ": " + e);
      return false;
    }
    pos_t pos = CV::xy2pos(s.x, s.y);
    auto pn = [&](const m10k::Port &p) { return CV::pnode(CV::M10K, pos, p.pt, -1, int16_t(p.pi)); };
    for (const auto &u : m10k::pin_uses(c)) {
      int32_t n = m10k::pin_value(c, u.pin, u.bit);
      if (n < NET_FIRST_REAL)
        continue; // unconnected or constant: unrouted (or the input inverter)
      if (u.output) {
        acc.root(n, port_node(pn(u.ports[0]), where), where + " " + m10k::port_text(u.ports[0]));
        continue;
      }
      if ((u.pin == "CLK0" || u.pin == "CLK1") && !ctx.global[size_t(n)]) {
        err(where + ": clock " + nl.nets[size_t(n)].name + " is not on a global clock buffer");
        continue;
      }
      if ((n = in_net(n, where)) < 0)
        continue;
      if (u.choice) {
        std::vector<pnode_t> g;
        for (const auto &p : u.ports)
          g.push_back(pn(p));
        acc.pin(n, g[0]);
        R.groups[g[0]] = g;
      } else
        for (const auto &p : u.ports)
          acc.pin(n, pn(p));
    }
    return true;
  };

  // DSP (docs/dsp.md 4): dsp::plan_block's pins; a slot's clock on CLKIN.k
  // when it is a global clock, else on CLKIN.k+3 (general routing).
  auto block_dsp = [&](const PackedBlock &B, const Site &s) -> bool {
    std::string where = "DSP " + B.name;
    dsp::Plan P = dsp::plan_block(nl, B);
    for (auto &e : P.errors)
      err(where + ": " + e);
    if (!P.errors.empty())
      return false;
    pos_t pos = CV::xy2pos(s.x, s.y);
    for (auto &d : P.data)
      if (int32_t n = in_net(d.second, where); n >= 0)
        acc.pin(n, dsp::data_pnode(pos, d.first));
    for (int k = 0; k < 3; k++) {
      if (P.clk[k] < NET_FIRST_REAL)
        continue;
      int32_t c = in_net(P.clk[k], where);
      if (c >= 0)
        acc.pin(c, CV::pnode(CV::DSP, pos, CV::CLKIN, -1, int16_t(ctx.global[size_t(c)] ? k : k + 3)));
      if (P.ena[k] >= NET_FIRST_REAL)
        if (int32_t en = in_net(P.ena[k], where); en >= 0)
          acc.pin(en, CV::pnode(CV::DSP, pos, CV::ENABLE, -1, int16_t(k)));
    }
    for (auto &r : P.result)
      if (r.second >= NET_FIRST_REAL)
        acc.root(r.second, port_node(CV::pnode(CV::DSP, pos, CV::RESULT, -1, int16_t(r.first)), where),
                 where + " RESULT." + std::to_string(r.first));
    return true;
  };

  // FPLL (docs/pll.md 4, 5): reference from its pad on a dedicated CLKIN,
  // outputs through clock buffers (their PLLIN), locked from LOCK0, reset to
  // NRESET0, feedback routed from the feedback mux's CLKFBOUT to FBCLK_IN.
  auto block_pll = [&](const PackedBlock &B, const Site &s) -> bool {
    std::string where = "PLL " + B.name;
    const std::string *pc = B.get("pll");
    int32_t cell = pc ? nl.find_cell(*pc) : -1;
    if (cell < 0) {
      err(where + ": no altera_pll cell");
      return false;
    }
    pos_t pos = CV::xy2pos(s.x, s.y);
    // Reference: a pad, directly or through the clock buffer it also feeds.
    int32_t ref = nl.pin_net(uint32_t(cell), "refclk");
    int32_t padnet = ref;
    if (ref >= NET_FIRST_REAL) {
      int32_t d = ctx.driver_cell[size_t(ref)];
      if (d >= 0 && nl.cells[size_t(d)].kind == CellKind::CLKBUF)
        padnet = nl.pin_net(uint32_t(d), "A");
    }
    int32_t pd = padnet >= NET_FIRST_REAL ? ctx.driver_cell[size_t(padnet)] : -1;
    auto ps = pd >= 0 && nl.cells[size_t(pd)].kind == CellKind::IB ? pad_site.find(nl.cells[size_t(pd)].name)
                                                                   : pad_site.end();
    if (ps == pad_site.end()) {
      err(where + ": refclk is not an input pad (or a clock buffer of one)");
      return false;
    }
    int clkin = -1;
    for (auto &r : pll::ref_inputs(PH, CV::xy2pos(ps->second.x, ps->second.y), ps->second.z))
      if (r.fpll == pos)
        clkin = r.clkin;
    if (clkin < 0) {
      err(where + ": the reference pad " + site_name(ps->second) + " has no dedicated path to " + site_name(s));
      return false;
    }
    acc.nets[padnet].dedicated.push_back(PortNode::from(CV::pnode(CV::FPLL, pos, CV::CLKIN, -1, int16_t(clkin))));
    R.stats.dedicated++;
    int32_t rst = nl.pin_net(uint32_t(cell), "rst");
    if (rst == NET_CONST1)
      err(where + ": rst tied high");
    else if ((rst = in_net(rst, where)) >= 0)
      acc.pin(rst, CV::pnode(CV::FPLL, pos, CV::NRESET0, -1, -1));
    int32_t lk = nl.pin_net(uint32_t(cell), "locked");
    if (lk >= NET_FIRST_REAL)
      acc.root(lk, port_node(CV::pnode(CV::FPLL, pos, CV::LOCK0, -1, -1), where), where + " LOCK0");
    int32_t fb = nl.pin_net(uint32_t(cell), "fbclk");
    if (fb >= NET_FIRST_REAL)
      err(where + ": fbclk is connected (only internal global-clock feedback is supported)");
    pll::Path fp = pll::feedback_route(cv, PH, pos);
    if (fp.nodes.empty()) {
      err(where + ": no feedback path from the global clock mux to " + site_name(s) + " (docs/pll.md 5)");
      return false;
    }
    RoutedNet rn;
    rn.name = feedback_net_name(B.name);
    rn.add(Node::from(fp.nodes[0]), -1);
    rn.pins.push_back(PortNode::from(fp.sink));
    extra_nets.push_back(rn);
    return true;
  };

  // The hard JTAG block (docs/jtag.md 5): TDOUTAP in, the TAP signals out.
  auto block_ctrl = [&](const PackedBlock &B, const Site &s) -> bool {
    std::string where = "JTAG " + B.name;
    const std::string *jc = B.get(jtag::ROLE);
    int32_t cell = jc ? nl.find_cell(*jc) : -1;
    if (cell < 0) {
      err(where + ": no cyclonev_jtag cell");
      return false;
    }
    pos_t pos = CV::xy2pos(s.x, s.y);
    for (const auto &d : jtag::ports()) {
      int32_t n = nl.pin_net(uint32_t(cell), d.cell);
      if (n < NET_FIRST_REAL)
        continue;
      port_type_t pt;
      if (!port_type_from_name(d.mistral, pt)) {
        err(where + ": no port " + d.mistral);
        continue;
      }
      pnode_t pn = CV::pnode(CV::CTRL, pos, pt, -1, -1);
      if (!cv.pnode_to_rnode(pn))
        pn = CV::pnode(CV::CTRL, pos, pt, -1, 0);
      if (d.input) {
        if ((n = in_net(n, where)) >= 0)
          acc.pin(n, pn);
      } else
        acc.root(n, port_node(pn, where), where + " " + d.mistral);
    }
    return true;
  };

  // The soc_system block (F2c, docs/hps.md 3 and 5): each non-constant input
  // bit a pin on its HPS port (a fixed GOUT / DCMUX node), constants left to
  // asm's inverters, outputs rooted at their GIN nodes; an inverted output
  // (waitrequest) is rooted on its port inverter's output, the routed
  // cmd_ready. h2f_reset leaves through its clock buffer (below); the DDR3
  // pads (roles ddr) belong to the shell and get nothing.
  auto block_hps = [&](const PackedBlock &B, const Site &s) -> bool {
    std::string where = "soc_system " + B.name;
    const std::string *hc = B.get("hps");
    int32_t cell = hc ? nl.find_cell(*hc) : -1;
    if (cell < 0) {
      err(where + ": no soc_system cell");
      return false;
    }
    if (s != hps::fixed_site()) {
      err(where + ": placed on " + site_name(s) + ", its only site is " + site_name(hps::fixed_site()));
      return false;
    }
    const hps::PortMap &PM = hps::port_map();
    for (const auto &c : PM.in) {
      int32_t n = nl.pin_net(uint32_t(cell), c.port, c.bit);
      if (n == NET_CONST0 || n == NET_CONST1)
        continue; // asm ties it (inverter), never routed
      if (n < NET_FIRST_REAL) {
        err(where + ": input " + c.port + "[" + std::to_string(c.bit) + "] is unconnected or x (tie it to a constant)");
        continue;
      }
      if ((n = in_net(n, where)) < 0)
        continue;
      if (c.port == "clk_clk") {
        if (!ctx.global[size_t(n)]) {
          err(where + ": clk_clk " + nl.nets[size_t(n)].name + " is not on a global clock buffer");
          continue;
        }
        R.stats.hps_clk++;
      } else
        R.stats.hps_in++;
      acc.pin(n, c.pn);
    }
    for (const auto &c : PM.out) {
      int32_t n = nl.pin_net(uint32_t(cell), c.port, c.bit);
      if (n < NET_FIRST_REAL)
        continue;
      if (c.inv) {
        int k = c.port == "f2h_sdram0_waitrequest" ? 0 : c.port == "f2h_sdram1_waitrequest" ? 1 : -1;
        int32_t inv = k >= 0 ? hps::port_inverter(nl, uint32_t(cell), k) : -1;
        if (inv < 0) {
          const Net &N = nl.nets[size_t(n)];
          if (N.sink_end > N.sink_begin)
            err(where + ": " + c.port + " is read without its port inverter (docs/hps.md 5)");
          continue;
        }
        n = nl.pin_net(uint32_t(inv), "Q");
        if (n < NET_FIRST_REAL)
          continue;
      }
      acc.root(n, port_node(c.pn, where), where + " " + hps::pn_text(c.pn));
      R.stats.hps_out++;
    }
    return true;
  };

  for (const PackedBlock &B : pk.blocks) {
    auto si = site_of.find(B.name);
    if (si == site_of.end())
      continue;
    const Site &s = si->second;
    pos_t pos = CV::xy2pos(s.x, s.y);
    if (s.bt == CV::HPS_FPGA2SDRAM) {
      if (block_hps(B, s))
        R.stats.hps++;
      continue;
    }
    if (s.bt == CV::GPIO) {
      const std::string *pc = B.get("pad");
      int32_t cell = pc ? nl.find_cell(*pc) : -1;
      if (cell < 0) {
        err("pad " + B.name + ": no pad cell");
        continue;
      }
      R.stats.pads++;
      CellKind k = nl.cells[size_t(cell)].kind;
      pnode_t dataout = PH.fabric_port(CV::pnode(CV::GPIO, pos, CV::DATAOUT, s.z, 0));
      pnode_t datain = PH.fabric_port(CV::pnode(CV::GPIO, pos, CV::DATAIN, s.z, 0));
      const std::string *ffo = B.get("ff.out"), *tbuf = B.get("tbuf");
      for (const auto &r : B.roles)
        if (r.first.rfind("ff.", 0) == 0 && r.first != "ff.out")
          err("pad " + B.name + ": I/O register " + r.first + " is not supported by the flow yet");
      // Data into the pad: a net routed to the DATAOUT path (resolved through
      // absorbed inverters, which a pad input cannot take).
      auto data_to_pad = [&](int32_t i, const std::string &what) {
        if (i < NET_FIRST_REAL) {
          R.warnings.push_back("pad " + B.name + ": constant " + what + " (no route; asm leaves DATAOUT unconnected)");
          return;
        }
        bool inv = false;
        int32_t r = ctx.resolve(i, inv);
        if (inv || r != i)
          err("pad " + B.name + ": " + what + " through an absorbed inverter");
        acc.pin(r, dataout);
      };
      if (k == CellKind::IO) {
        if (!tbuf) {
          err("pad " + B.name + ": bidirectional pads other than open drain (flow/padpack.h) are not supported yet");
          continue;
        }
        int32_t tb = nl.find_cell(*tbuf);
        if (tb < 0) {
          err("pad " + B.name + ": tristate cell " + *tbuf + " not in the netlist");
          continue;
        }
        // Open drain: the tristate's enable drives DATAOUT (inverted by the
        // pad's DATAOUT inverter: pull low while it is 1); its output net is
        // the pin, read through the pad's input buffer, as is the pad's O.
        data_to_pad(nl.pin_net(uint32_t(tb), "E"), "open-drain enable");
        for (int32_t n : {nl.pin_net(uint32_t(tb), "Y"), nl.pin_net(uint32_t(cell), "O")})
          if (n >= NET_FIRST_REAL)
            acc.root(n, cv.pnode_to_rnode(datain), "pad " + site_name(s) + " DATAIN.0");
        R.stats.pads_od++;
        continue;
      }
      if (k == CellKind::IB) {
        int32_t o = nl.pin_net(uint32_t(cell), "O");
        if (o >= NET_FIRST_REAL)
          acc.root(o, cv.pnode_to_rnode(datain), "pad " + site_name(s) + " DATAIN.0");
      } else if (k == CellKind::OB) {
        if (ffo) {
          // Output register in the I/O cell: its data on the DATAOUT path,
          // its clock on the pad's CLKOUT.0 (as Quartus: docs/bitsim.md 3).
          int32_t ff = nl.find_cell(*ffo);
          if (ff < 0 || nl.cells[size_t(ff)].kind != CellKind::FF) {
            err("pad " + B.name + ": ff.out " + *ffo + " is not a register");
            continue;
          }
          data_to_pad(nl.pin_net(uint32_t(ff), "DATAIN"), "output register data");
          int32_t clk = nl.pin_net(uint32_t(ff), "CLK");
          if (clk < NET_FIRST_REAL || !ctx.global[size_t(clk)])
            err("pad " + B.name + ": output register clock is not a global clock");
          else
            acc.pin(clk, CV::pnode(CV::GPIO, pos, CV::CLKOUT, s.z, 0));
          R.stats.pads_oreg++;
        } else
          data_to_pad(nl.pin_net(uint32_t(cell), "I"), "output");
      }
      continue;
    }
    if (Periph::cmux_outputs(s.bt) > 0) {
      // A MISTRAL_CLKBUF (role buf: input A, output Q), or a cell-less buffer
      // of a PLL output (role x.net: the same net on both sides).
      const std::string *bc = B.get("buf");
      std::string xnet = implicit_buf_net(B);
      int32_t cell = bc ? nl.find_cell(*bc) : -1;
      int32_t in = -1, q = -1;
      if (cell >= 0) {
        in = nl.pin_net(uint32_t(cell), "A");
        q = nl.pin_net(uint32_t(cell), "Q");
      } else if (!xnet.empty()) {
        in = q = nl.find_net(xnet);
      }
      if (in < NET_FIRST_REAL) {
        err("clock buffer " + B.name + ": no cell, or no net on its input");
        continue;
      }
      R.stats.clkbufs++;
      int32_t d = ctx.driver_cell[size_t(in)];
      CellKind dk = d >= 0 ? nl.cells[size_t(d)].kind : CellKind::COUNT;
      bool from_pll = d >= 0 && nl.type_name(nl.cells[size_t(d)]).find("altera_pll") != std::string::npos;
      bool from_hps = d >= 0 && dk == CellKind::BLACKBOX && hps::is_soc_system_type(nl.type_name(nl.cells[size_t(d)]));
      bool done = false;
      if (dk == CellKind::IB) {
        // A pad through a dedicated clock input.
        auto ps = pad_site.find(nl.cells[size_t(d)].name);
        if (ps != pad_site.end())
          for (int n = 0; n < 32 && !done; n++) {
            pnode_t cp = CV::pnode(s.bt, pos, CV::CLKPIN, -1, n);
            pnode_t g = PH.p2p_source(cp);
            if (g && CV::pn2bt(g) == CV::GPIO && CV::pn2p(g) == CV::xy2pos(ps->second.x, ps->second.y) &&
                CV::pn2bi(g) == ps->second.z) {
              acc.nets[in].dedicated.push_back(PortNode::from(cp));
              R.stats.dedicated++;
              done = true;
            }
          }
      } else if (from_hps) {
        // h2f_reset (F2c, docs/hps.md 4): HPS_CLOCKS(56,79) S2F_CLK_R.0 on the
        // mux's PLLIN.0, dedicated; asm sets RIGHT_CLOCK_SEL[0] for it.
        if (nl.pin_net(uint32_t(d), "h2f_reset_reset_n") != in)
          err("clock buffer " + B.name + ": its input is a soc_system output other than h2f_reset_reset_n");
        else
          for (int n = 0; n < 32 && !done; n++) {
            pnode_t cp = CV::pnode(s.bt, pos, CV::PLLIN, -1, n);
            if (PH.p2p_source(cp) == hps::port_map().h2f_reset_src) {
              acc.nets[in].dedicated.push_back(PortNode::from(cp));
              R.stats.dedicated++;
              done = true;
            }
          }
      } else if (from_pll) {
        // A PLL counter through the clock mux's PLLIN (dedicated); which one
        // place_clock_buffers chose (x.pllin).
        const std::string *pi = B.get("x.pllin");
        auto fs = pll_site.find(nl.cells[size_t(d)].name);
        if (!pi || fs == pll_site.end())
          err("clock buffer " + B.name + ": PLL output without a chosen PLLIN (x.pllin) or with an unplaced PLL");
        else {
          pnode_t cp = CV::pnode(s.bt, pos, CV::PLLIN, -1, atoi(pi->c_str()));
          pnode_t g = PH.p2p_source(cp);
          if (!g || CV::pn2bt(g) != CV::FPLL || CV::pn2p(g) != CV::xy2pos(fs->second.x, fs->second.y))
            err("clock buffer " + B.name + ": " + CV::pn2s(cp) + " is not driven by the PLL on " + site_name(fs->second));
          else {
            acc.nets[in].dedicated.push_back(PortNode::from(cp));
            R.stats.dedicated++;
            done = true;
          }
        }
      } else {
        // A clock from logic (an inverted clock, the JTAG TCK): routed to a
        // CLKIN input of the clock mux (through its DCMUX node) that output k
        // can select.
        for (int n = 0; n < 32 && !done; n++) {
          pnode_t cp = CV::pnode(s.bt, pos, CV::CLKIN, -1, n);
          if (Periph::cmux_value(s.bt, s.z, CV::CMUX_CLKIN, n) >= 0 && cv.pnode_to_rnode(cp)) {
            acc.pin(in, cp);
            done = true;
          }
        }
      }
      if (!done) {
        err("clock buffer " + B.name + " on " + site_name(s) +
            ": its input is neither a pad on a dedicated clock input, a PLL output, nor routable to a CLKIN of the mux");
        continue;
      }
      if (q >= NET_FIRST_REAL)
        acc.root(q, cv.pnode_to_rnode(CV::pnode(s.bt, pos, CV::CLKOUT, s.z, -1)), site_name(s) + " CLKOUT");
      continue;
    }
    if (s.bt == CV::M10K) {
      if (block_m10k(B, s))
        R.stats.m10k++;
      continue;
    }
    if (s.bt == CV::DSP) {
      if (block_dsp(B, s))
        R.stats.dsp++;
      continue;
    }
    if (s.bt == CV::FPLL) {
      if (block_pll(B, s))
        R.stats.plls++;
      continue;
    }
    if (s.bt == CV::CTRL) {
      if (block_ctrl(B, s))
        R.stats.ctrl++;
      continue;
    }
    err("block " + B.name + ": type " + B.type + " is not supported by the flow (MLAB memory, HPS, ...)");
  }

  // ---- nets -----------------------------------------------------------------
  RouteFile &rf = R.endpoints;
  rf.header.kind = "route";
  rf.header.netlist = fmt_hex64(nl.hash);
  rf.header.device = dev.model();
  // D3: nets on a top-level output port that no pad reads (a kept module's
  // outputs) keep their roots: the tile fit routes them to a boundary pin.
  std::vector<uint8_t> out_port(nl.nets.size(), 0);
  for (const TopPort &tp : nl.ports)
    if (tp.dir == PinDir::OUT || tp.dir == PinDir::INOUT)
      for (int32_t n : tp.nets)
        if (n >= NET_FIRST_REAL)
          out_port[size_t(n)] = 1;
  for (auto &e : acc.nets) {
    const NetEp &N = e.second;
    if (N.pins.empty() && N.dedicated.empty() && !(out_port[size_t(e.first)] && !N.roots.empty()))
      continue; // nothing to reach (internal to its ALM, or no sinks)
    const std::string &name = nl.nets[size_t(e.first)].name;
    // D3 (docs/tiles.md 3): a net driven by a top-level port that reaches
    // logic directly exists only in a kept module's definition (a design's
    // ports reach pads); the tile fit gives its source as a boundary pin.
    if (N.roots.empty() && !N.pins.empty() && nl.nets[size_t(e.first)].dkind != DriverKind::PORT) {
      err("net " + name + ": " + std::to_string(N.pins.size()) + " sinks but no placed source");
      continue;
    }
    RoutedNet rn;
    rn.name = name;
    for (rnode_t r : N.roots)
      rn.add(Node::from(r), -1);
    rn.pins = N.pins;
    if (N.pins.empty() && !N.dedicated.empty()) {
      // Only dedicated connections: nothing to route, keep the pin lines.
      rn.nodes.clear();
      rn.parent.clear();
      rn.locked = true;
    }
    for (const auto &d : N.dedicated)
      rn.pins.push_back(d);
    R.stats.nets++;
    R.stats.roots += N.roots.size();
    R.stats.pins += N.pins.size();
    rf.nets.push_back(std::move(rn));
  }
  for (auto &n : extra_nets) {
    R.stats.nets++;
    R.stats.roots++;
    R.stats.pins++;
    rf.nets.push_back(std::move(n));
  }
  return R;
}

std::string feedback_net_name(const std::string &pll_block) { return "$pllfb:" + pll_block; }
bool is_feedback_net(const std::string &name) { return name.rfind("$pllfb:", 0) == 0; }

std::vector<std::string> place_clock_buffers(const Device &dev, const Netlist &nl, PackedNetlist &pk, PlaceFile &pl,
                                             std::vector<std::string> &errors) {
  std::vector<std::string> moves;
  const CV &cv = dev.cv();
  Periph PH(cv);
  auto placement = [&](const std::string &obj) -> Placement & {
    for (auto &o : pl.objs)
      if (o.obj == obj)
        return o;
    pl.objs.push_back(Placement{obj, false, Site{}, false, ""});
    return pl.objs.back();
  };
  auto driver = [&](int32_t net) -> int32_t {
    if (net < NET_FIRST_REAL || nl.nets[size_t(net)].dkind != DriverKind::CELL)
      return -1;
    return int32_t(nl.pins[size_t(nl.nets[size_t(net)].driver)].cell);
  };
  std::map<std::string, Site> pad_site;
  for (const PackedBlock &B : pk.blocks)
    if (B.type == "GPIO")
      if (const std::string *pc = B.get("pad"))
        if (const Placement *p = pl.find(B.name))
          if (p->placed)
            pad_site[*pc] = p->site;

  // ---- PLLs: on an FPLL their reference pad reaches on a dedicated CLKIN,
  // with a global-clock feedback path. Preferred: the site Quartus chose for
  // the same pin in the reference fits (docs/pll.md 1: V11 -> FPLL(0,14),
  // whose encoding is bit-identical to base.rbf), then CLKIN.0 (the only
  // reference input with a sample), then Mistral's order.
  std::map<std::string, Site> pll_site; // altera_pll cell -> site
  std::set<pos_t> fpll_taken;
  for (PackedBlock &B : pk.blocks) {
    const std::string *pc = B.get("pll");
    if (!pc || B.type != "FPLL")
      continue;
    Placement &P = placement(B.name);
    int32_t cell = nl.find_cell(*pc);
    int32_t ref = cell >= 0 ? nl.pin_net(uint32_t(cell), "refclk") : -1;
    int32_t d = driver(ref);
    if (d >= 0 && nl.cells[size_t(d)].kind == CellKind::CLKBUF)
      d = driver(nl.pin_net(uint32_t(d), "A"));
    if (d < 0 || nl.cells[size_t(d)].kind != CellKind::IB || !pad_site.count(nl.cells[size_t(d)].name)) {
      errors.push_back("PLL " + B.name + ": refclk is not a placed input pad (or a clock buffer of one)");
      continue;
    }
    const Site &ps = pad_site[nl.cells[size_t(d)].name];
    std::vector<std::pair<int, pll::RefInput>> cands;
    for (auto &r : pll::ref_inputs(PH, CV::xy2pos(ps.x, ps.y), ps.z)) {
      if (fpll_taken.count(r.fpll) || pll::feedback_route(cv, PH, r.fpll).nodes.empty())
        continue;
      int rank = (CV::pos2x(r.fpll) == 0 && CV::pos2y(r.fpll) == 14 ? 0 : 2) + (r.clkin == 0 ? 0 : 1);
      cands.push_back({rank, r});
    }
    std::stable_sort(cands.begin(), cands.end(), [](auto &x, auto &y) { return x.first < y.first; });
    if (cands.empty()) {
      errors.push_back("PLL " + B.name + ": pad " + site_name(ps) +
                       " reaches no free FPLL with a feedback path (pll::ref_inputs)");
      continue;
    }
    pos_t f = cands[0].second.fpll;
    fpll_taken.insert(f);
    P.placed = true;
    P.site = Site{CV::FPLL, int(CV::pos2x(f)), int(CV::pos2y(f)), 0};
    pll_site[*pc] = P.site;
    moves.push_back("PLL " + B.name + ": " + site_name(P.site) + " (reference " + site_name(ps) + " on CLKIN." +
                    std::to_string(cands[0].second.clkin) + ")");
  }

  // ---- clock buffers: pads first (fewest choices), then PLL outputs, then
  // clocks from logic (any global mux with a CLKIN input).
  struct Todo {
    PackedBlock *B;
    int kind; // 0 pad, 1 PLL, 2 logic, 3 HPS (h2f_reset)
    int32_t in;
    int32_t src; // driving cell
  };
  std::vector<Todo> todo;
  for (PackedBlock &B : pk.blocks) {
    const std::string *bc = B.get("buf");
    std::string xnet = implicit_buf_net(B);
    if (!bc && xnet.empty())
      continue;
    int32_t in = -1;
    if (bc) {
      int32_t cell = nl.find_cell(*bc);
      in = cell >= 0 ? nl.pin_net(uint32_t(cell), "A") : -1;
    } else
      in = nl.find_net(xnet);
    int32_t d = driver(in);
    int kind = 2;
    if (d >= 0 && nl.cells[size_t(d)].kind == CellKind::IB && pad_site.count(nl.cells[size_t(d)].name))
      kind = 0;
    else if (d >= 0 && pll_site.count(nl.cells[size_t(d)].name))
      kind = 1;
    else if (d >= 0 && nl.cells[size_t(d)].kind == CellKind::BLACKBOX &&
             hps::is_soc_system_type(nl.type_name(nl.cells[size_t(d)])))
      kind = 3;
    else if (!bc) {
      errors.push_back("clock buffer " + B.name + ": a cell-less buffer must carry a PLL output");
      continue;
    }
    todo.push_back({&B, kind, in, d});
  }
  static const int rank[4] = {0, 2, 3, 1}; // pads, HPS, PLL outputs, logic: fewest choices first
  std::stable_sort(todo.begin(), todo.end(), [](const Todo &x, const Todo &y) { return rank[x.kind] < rank[y.kind]; });
  std::set<std::tuple<int, int, int, int>> taken;
  std::map<std::pair<std::string, int>, int> pll_counter_of_output; // (pll cell, outclk) -> counter
  std::map<std::string, std::set<int>> pll_counters_used;
  auto assign = [&](PackedBlock &B, block_type_t bt, pos_t pos, int k, const std::string &how) {
    taken.insert(std::make_tuple(int(bt), int(CV::pos2x(pos)), int(CV::pos2y(pos)), k));
    Placement &P = placement(B.name);
    Site s{bt, int(CV::pos2x(pos)), int(CV::pos2y(pos)), k};
    std::string from = P.placed ? site_name(P.site) : "-";
    P.placed = true;
    P.site = s;
    B.type = CV::block_type_names[bt];
    // Quartus sets TESTSYN_ENOUT_SELECT = PRE_SYNENB on every CMUXHG output
    // it uses (PLL, TCK and HPS clocks alike; docs/pll.md 2). Copied.
    B.roles.erase(std::remove_if(B.roles.begin(), B.roles.end(),
                                 [](auto &r) { return r.first == "x.cm.TESTSYN_ENOUT_SELECT"; }),
                  B.roles.end());
    if (bt == CV::CMUXHG)
      B.roles.push_back({"x.cm.TESTSYN_ENOUT_SELECT", "PRE_SYNENB"});
    moves.push_back("clock buffer " + B.name + ": " + from + " -> " + site_name(s) + " (" + how + ")");
  };
  auto is_taken = [&](block_type_t bt, pos_t pos, int k) {
    return taken.count(std::make_tuple(int(bt), int(CV::pos2x(pos)), int(CV::pos2y(pos)), k)) > 0;
  };
  for (Todo &t : todo) {
    PackedBlock &B = *t.B;
    bool done = false;
    if (t.kind == 0) {
      const Site &ps = pad_site[nl.cells[size_t(t.src)].name];
      for (block_type_t bt : {CV::CMUXHG, CV::CMUXVG})
        for (pos_t pos : dev.tiles(bt))
          for (int n = 0; n < 32 && !done; n++) {
            pnode_t g = PH.p2p_source(CV::pnode(bt, pos, CV::CLKPIN, -1, n));
            if (!g || CV::pn2bt(g) != CV::GPIO || CV::pn2p(g) != CV::xy2pos(ps.x, ps.y) || CV::pn2bi(g) != ps.z)
              continue;
            for (int k = 0; k < Periph::cmux_outputs(bt) && !done; k++)
              if (Periph::cmux_value(bt, k, CV::CMUX_CLKPIN, n) >= 0 && !is_taken(bt, pos, k)) {
                assign(B, bt, pos, k, "CLKPIN." + std::to_string(n) + " from " + site_name(ps));
                done = true;
              }
          }
      if (!done)
        errors.push_back("clock buffer " + B.name + ": pad " + site_name(ps) +
                         " reaches no free global clock mux output through a dedicated clock input");
      continue;
    }
    if (t.kind == 3) {
      // h2f_reset (docs/hps.md 4): only the right-edge muxes whose PLLIN the
      // HPS's S2F_CLK_R.0 reaches; the global one (CMUXHG) first.
      pnode_t src = hps::port_map().h2f_reset_src;
      for (block_type_t bt : {CV::CMUXHG, CV::CMUXHR})
        for (pos_t pos : dev.tiles(bt))
          for (int n = 0; n < 32 && !done; n++) {
            if (PH.p2p_source(CV::pnode(bt, pos, CV::PLLIN, -1, n)) != src)
              continue;
            for (int k = 0; k < Periph::cmux_outputs(bt) && !done; k++)
              if (Periph::cmux_value(bt, k, CV::CMUX_PLLIN, n) >= 0 && !is_taken(bt, pos, k)) {
                assign(B, bt, pos, k, "PLLIN." + std::to_string(n) + " from the HPS (h2f_reset)");
                done = true;
              }
          }
      if (!done)
        errors.push_back("clock buffer " + B.name + ": no free clock mux output reachable from the HPS's h2f_reset");
      continue;
    }
    if (t.kind == 1) {
      // Which outclk bit of the PLL this is; one counter per output.
      const std::string &pc = nl.cells[size_t(t.src)].name;
      int oi = -1;
      for (uint32_t p = nl.cells[size_t(t.src)].pin_begin; p < nl.cells[size_t(t.src)].pin_end; p++)
        if (nl.pins[p].net == t.in && nl.port_names[nl.pins[p].port] == "outclk")
          oi = nl.pins[p].bit;
      const Site &fs = pll_site[pc];
      pos_t fpos = CV::xy2pos(fs.x, fs.y);
      auto fixed = pll_counter_of_output.find({pc, oi});
      // Global muxes first (CMUXVG, then CMUXHG), counters from the highest.
      std::vector<pll::OutPath> paths = pll::out_paths(PH, fpos);
      std::stable_sort(paths.begin(), paths.end(), [](const pll::OutPath &x, const pll::OutPath &y) {
        int a = x.bt == CV::CMUXVG ? 0 : x.bt == CV::CMUXHG ? 1 : 2, b = y.bt == CV::CMUXVG ? 0 : y.bt == CV::CMUXHG ? 1 : 2;
        return a != b ? a < b : x.c > y.c;
      });
      for (const auto &op : paths) {
        if (done || (op.bt != CV::CMUXVG && op.bt != CV::CMUXHG))
          continue;
        if (fixed != pll_counter_of_output.end() ? op.c != fixed->second : pll_counters_used[pc].count(op.c) > 0)
          continue;
        for (int k = 0; k < Periph::cmux_outputs(op.bt) && !done; k++)
          if (Periph::cmux_value(op.bt, k, CV::CMUX_PLLIN, op.pllin) >= 0 && !is_taken(op.bt, op.cmux, k)) {
            assign(B, op.bt, op.cmux, k, "PLLIN." + std::to_string(op.pllin) + " from C" + std::to_string(op.c) + " of " + site_name(fs));
            B.roles.erase(std::remove_if(B.roles.begin(), B.roles.end(), [](auto &r) { return r.first == "x.pllin"; }),
                          B.roles.end());
            B.roles.push_back({"x.pllin", std::to_string(op.pllin)});
            pll_counters_used[pc].insert(op.c);
            pll_counter_of_output[{pc, oi}] = op.c;
            done = true;
          }
      }
      if (!done)
        errors.push_back("clock buffer " + B.name + ": no free global clock mux output reachable from a free counter of " +
                         site_name(fs));
      continue;
    }
    for (block_type_t bt : {CV::CMUXVG, CV::CMUXHG})
      for (pos_t pos : dev.tiles(bt))
        for (int k = 0; k < Periph::cmux_outputs(bt) && !done; k++) {
          if (is_taken(bt, pos, k))
            continue;
          bool ok = false;
          for (int n = 0; n < 32 && !ok; n++)
            ok = Periph::cmux_value(bt, k, CV::CMUX_CLKIN, n) >= 0 && cv.pnode_to_rnode(CV::pnode(bt, pos, CV::CLKIN, -1, n));
          if (ok) {
            assign(B, bt, pos, k, "from logic, CLKIN");
            done = true;
          }
        }
    if (!done)
      errors.push_back("clock buffer " + B.name + ": no free global clock mux output with a CLKIN input");
  }
  return moves;
}

} // namespace qcv::flow
