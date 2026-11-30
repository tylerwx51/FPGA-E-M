#include "flow/physmap.h"

#include "alm/packreq.h"
#include "asm/lab.h"
#include "asm/periph.h"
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
      err("ALM " + PA.name + ": MLAB memory is not supported by the flow yet");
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
  for (const PackedBlock &B : pk.blocks) {
    auto si = site_of.find(B.name);
    if (si == site_of.end())
      continue;
    const Site &s = si->second;
    pos_t pos = CV::xy2pos(s.x, s.y);
    if (s.bt == CV::GPIO) {
      const std::string *pc = B.get("pad");
      int32_t cell = pc ? nl.find_cell(*pc) : -1;
      if (cell < 0) {
        err("pad " + B.name + ": no pad cell");
        continue;
      }
      R.stats.pads++;
      CellKind k = nl.cells[size_t(cell)].kind;
      for (const auto &r : B.roles)
        if (r.first.rfind("ff.", 0) == 0)
          err("pad " + B.name + ": I/O registers (" + r.first + ") are not supported by the flow yet");
      if (k == CellKind::IO) {
        err("pad " + B.name + ": bidirectional/tristate pads are not supported by the flow yet");
        continue;
      }
      if (k == CellKind::IB) {
        int32_t o = nl.pin_net(uint32_t(cell), "O");
        if (o >= NET_FIRST_REAL) {
          pnode_t g = CV::pnode(CV::GPIO, pos, CV::DATAIN, s.z, 0);
          acc.root(o, cv.pnode_to_rnode(PH.fabric_port(g)), "pad " + site_name(s) + " DATAIN.0");
        }
      } else if (k == CellKind::OB) {
        int32_t i = nl.pin_net(uint32_t(cell), "I");
        if (i >= NET_FIRST_REAL) {
          bool inv = false;
          i = ctx.resolve(i, inv);
          if (inv)
            err("pad " + B.name + ": output through an absorbed inverter");
          acc.pin(i, PH.fabric_port(CV::pnode(CV::GPIO, pos, CV::DATAOUT, s.z, 0)));
        } else
          R.warnings.push_back("pad " + B.name + ": constant output (no route; asm leaves DATAOUT unconnected)");
      }
      continue;
    }
    if (Periph::cmux_outputs(s.bt) > 0) {
      const std::string *bc = B.get("buf");
      int32_t cell = bc ? nl.find_cell(*bc) : -1;
      if (cell < 0) {
        err("clock buffer " + B.name + ": no cell");
        continue;
      }
      R.stats.clkbufs++;
      int32_t in = nl.pin_net(uint32_t(cell), "A"), q = nl.pin_net(uint32_t(cell), "Q");
      // Input: a pad through a dedicated clock input.
      int32_t d = in >= 0 ? ctx.driver_cell[size_t(in)] : -1;
      bool done = false;
      if (d >= 0 && nl.cells[size_t(d)].kind == CellKind::IB) {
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
      }
      if (!done && in >= NET_FIRST_REAL && !(d >= 0 && nl.cells[size_t(d)].kind == CellKind::IB)) {
        // A clock from logic (e.g. an inverted clock): routed to a CLKIN input
        // of the clock mux (through its DCMUX node) that output k can select.
        for (int n = 0; n < 32 && !done; n++) {
          pnode_t cp = CV::pnode(s.bt, pos, CV::CLKIN, -1, n);
          if (Periph::cmux_value(s.bt, s.z, CV::CMUX_CLKIN, n) >= 0 && cv.pnode_to_rnode(cp)) {
            acc.pin(in, cp);
            done = true;
          }
        }
      }
      if (!done)
        err("clock buffer " + B.name + " on " + site_name(s) +
            ": its input is neither a pad on a dedicated clock input nor routable to a CLKIN of the mux");
      if (q >= NET_FIRST_REAL)
        acc.root(q, cv.pnode_to_rnode(CV::pnode(s.bt, pos, CV::CLKOUT, s.z, -1)), site_name(s) + " CLKOUT");
      continue;
    }
    err("block " + B.name + ": type " + B.type + " is not supported by the flow yet (LAB-only designs)");
  }

  // ---- nets -----------------------------------------------------------------
  RouteFile &rf = R.endpoints;
  rf.header.kind = "route";
  rf.header.netlist = fmt_hex64(nl.hash);
  rf.header.device = dev.model();
  for (auto &e : acc.nets) {
    const NetEp &N = e.second;
    if (N.pins.empty() && N.dedicated.empty())
      continue; // nothing to reach (internal to its ALM, or no sinks)
    const std::string &name = nl.nets[size_t(e.first)].name;
    if (N.roots.empty() && !N.pins.empty()) {
      err("net " + name + ": " + std::to_string(N.pins.size()) + " sinks but no placed source");
      continue;
    }
    RoutedNet rn;
    rn.name = name;
    for (rnode_t r : N.roots)
      rn.add(Node::from(r), -1);
    rn.pins = N.pins;
    if (N.pins.empty()) {
      // Only dedicated connections: nothing to route, keep the pin lines.
      rn.nodes.clear();
      rn.parent.clear();
      rn.locked = true;
    }
    for (const auto &d : N.dedicated)
      rn.pins.push_back(d);
    if (!N.dedicated.empty() && !N.pins.empty())
      err("net " + name + ": drives a dedicated clock input and routed sinks (not supported yet)");
    R.stats.nets++;
    R.stats.roots += N.roots.size();
    R.stats.pins += N.pins.size();
    rf.nets.push_back(std::move(rn));
  }
  return R;
}

std::vector<std::string> place_clock_buffers(const Device &dev, const Netlist &nl, PackedNetlist &pk, PlaceFile &pl,
                                             std::vector<std::string> &errors) {
  std::vector<std::string> moves;
  const CV &cv = dev.cv();
  Periph PH(cv);
  std::map<std::string, Site> pad_site;
  for (const PackedBlock &B : pk.blocks)
    if (B.type == "GPIO")
      if (const std::string *pc = B.get("pad"))
        if (const Placement *p = pl.find(B.name))
          if (p->placed)
            pad_site[*pc] = p->site;
  // Global clock muxes and the pads on their dedicated clock inputs.
  std::set<std::tuple<int, int, int, int>> taken;
  std::vector<std::pair<PackedBlock *, Placement *>> todo;
  for (PackedBlock &B : pk.blocks) {
    const std::string *bc = B.get("buf");
    if (!bc)
      continue;
    Placement *P = nullptr;
    for (auto &o : pl.objs)
      if (o.obj == B.name)
        P = &o;
    if (!P) {
      pl.objs.push_back(Placement{B.name, false, Site{}, false, ""});
      P = &pl.objs.back();
    }
    todo.push_back({&B, P});
  }
  for (auto &t : todo) {
    PackedBlock &B = *t.first;
    Placement &P = *t.second;
    int32_t cell = nl.find_cell(*B.get("buf"));
    int32_t in = cell >= 0 ? nl.pin_net(uint32_t(cell), "A") : -1;
    const qcv::Net *N = in >= 0 ? &nl.nets[size_t(in)] : nullptr;
    int32_t d = N && N->dkind == DriverKind::CELL ? int32_t(nl.pins[N->driver].cell) : -1;
    if (d < 0 || nl.cells[size_t(d)].kind != CellKind::IB || !pad_site.count(nl.cells[size_t(d)].name)) {
      // A clock from logic: any free global clock mux output with a CLKIN input.
      bool done = false;
      for (block_type_t bt : {CV::CMUXVG, CV::CMUXHG})
        for (pos_t pos : dev.tiles(bt))
          for (int k = 0; k < Periph::cmux_outputs(bt) && !done; k++) {
            auto key = std::make_tuple(int(bt), int(CV::pos2x(pos)), int(CV::pos2y(pos)), k);
            if (taken.count(key))
              continue;
            bool ok = false;
            for (int n = 0; n < 32 && !ok; n++)
              ok = Periph::cmux_value(bt, k, CV::CMUX_CLKIN, n) >= 0 &&
                   cv.pnode_to_rnode(CV::pnode(bt, pos, CV::CLKIN, -1, n));
            if (!ok)
              continue;
            taken.insert(key);
            Site s{bt, int(CV::pos2x(pos)), int(CV::pos2y(pos)), k};
            std::string from = P.placed ? site_name(P.site) : "-";
            P.placed = true;
            P.site = s;
            B.type = CV::block_type_names[bt];
            moves.push_back("clock buffer " + B.name + ": " + from + " -> " + site_name(s) + " (from logic, CLKIN)");
            done = true;
          }
      if (!done)
        errors.push_back("clock buffer " + B.name + ": no free global clock mux output with a CLKIN input");
      continue;
    }
    const Site &ps = pad_site[nl.cells[size_t(d)].name];
    bool done = false;
    for (block_type_t bt : {CV::CMUXHG, CV::CMUXVG}) {
      for (pos_t pos : dev.tiles(bt)) {
        if (done)
          break;
        for (int n = 0; n < 32 && !done; n++) {
          pnode_t g = PH.p2p_source(CV::pnode(bt, pos, CV::CLKPIN, -1, n));
          if (!g || CV::pn2bt(g) != CV::GPIO || CV::pn2p(g) != CV::xy2pos(ps.x, ps.y) || CV::pn2bi(g) != ps.z)
            continue;
          for (int k = 0; k < Periph::cmux_outputs(bt) && !done; k++) {
            if (Periph::cmux_value(bt, k, CV::CMUX_CLKPIN, n) < 0)
              continue;
            auto key = std::make_tuple(int(bt), CV::pos2x(pos), CV::pos2y(pos), k);
            if (taken.count(key))
              continue;
            taken.insert(key);
            Site s{bt, int(CV::pos2x(pos)), int(CV::pos2y(pos)), k};
            std::string from = P.placed ? site_name(P.site) : "-";
            P.placed = true;
            P.site = s;
            B.type = CV::block_type_names[bt];
            moves.push_back("clock buffer " + B.name + ": " + from + " -> " + site_name(s) + " (CLKPIN." +
                            std::to_string(n) + " from " + site_name(ps) + ")");
            done = true;
          }
        }
      }
    }
    if (!done)
      errors.push_back("clock buffer " + B.name + ": pad " + site_name(ps) +
                       " reaches no free global clock mux output through a dedicated clock input");
  }
  return moves;
}

} // namespace qcv::flow
