#include "alm/packreq.h"
#include "blocks/hps/hps_map.h"
#include "blocks/mlab/mlab_legal.h"

#include "util/text.h"

#include <algorithm>
#include <cstdio>
#include <unordered_map>

namespace qcv::alm {

namespace {

const char *out_port(CellKind k) {
  switch (k) {
  case CellKind::ALUT_ARITH: return "SO";
  case CellKind::MLAB: return "B1DATA";
  default: return "Q";
  }
}

std::string hex_mask(uint64_t m, int bits) {
  int digits = std::max(1, bits / 4);
  if (bits < 64)
    m &= (uint64_t(1) << bits) - 1;
  char b[24];
  snprintf(b, sizeof b, "%0*llx", digits, (unsigned long long)m);
  return b;
}

std::vector<Net> support_nets(const std::vector<int32_t> &in, uint64_t mask, const int *idx, int n) {
  std::vector<Net> v;
  uint32_t s = lut_support(mask, n);
  for (int i = 0; i < n; i++) {
    int32_t net = in[idx ? idx[i] : i];
    if (s >> i & 1 && net >= NET_FIRST_REAL) // constants take no pin
      v.push_back(net);
  }
  std::sort(v.begin(), v.end());
  v.erase(std::unique(v.begin(), v.end()), v.end());
  return v;
}

} // namespace

NetCtx::NetCtx(const Netlist &n) : nl(n) {
  size_t nn = n.nets.size();
  not_in.assign(nn, -1);
  global.assign(nn, 0);
  to_port.assign(nn, 0);
  absorbed.assign(n.cells.size(), 0);
  share_net.assign(nn, 0);
  driver_cell.assign(nn, -1);
  for (size_t i = 0; i < nn; i++) {
    const qcv::Net &N = n.nets[i];
    if (N.dkind == DriverKind::PORT) {
      global[i] = 1;
    } else if (N.dkind == DriverKind::CELL) {
      uint32_t c = n.pins[N.driver].cell;
      driver_cell[i] = int32_t(c);
      CellKind k = n.cells[c].kind;
      if (k == CellKind::CLKBUF || k == CellKind::BLACKBOX || k == CellKind::IB)
        global[i] = 1;
      if (k == CellKind::BLACKBOX && hps::is_soc_system_type(n.type_name(n.cells[c])))
        global[i] = 0; // F2c: HPS outputs leave on GIN routing nodes, not the clock network
    }
  }
  for (const TopPort &p : n.ports)
    if (p.dir == PinDir::OUT || p.dir == PinDir::INOUT)
      for (int32_t net : p.nets)
        if (net >= 0)
          to_port[net] = 1;
}

void NetCtx::absorb_not(uint32_t cell) {
  absorbed[cell] = 1;
  int32_t q = nl.pin_net(cell, "Q"), a = nl.pin_net(cell, "A");
  if (q >= 0)
    not_in[q] = a;
}

int32_t NetCtx::resolve(int32_t net, bool &inv) const {
  for (int guard = 0; net >= 0 && not_in[net] >= 0 && guard < 64; guard++) {
    net = not_in[net];
    inv = !inv;
  }
  return net;
}

void NetCtx::phys_sinks(int32_t net, std::vector<uint32_t> &out) const {
  if (net < 0)
    return;
  const qcv::Net &N = nl.nets[net];
  for (uint32_t s = N.sink_begin; s < N.sink_end; s++) {
    uint32_t pin = nl.sinks[s];
    uint32_t c = nl.pins[pin].cell;
    if (absorbed[c])
      phys_sinks(nl.pin_net(c, "Q"), out);
    else
      out.push_back(pin);
  }
}

bool NetCtx::has_phys_sinks(int32_t net, const int32_t *ignore, int n_ignore) const {
  if (net < 0)
    return false;
  if (to_port[net])
    return true;
  const qcv::Net &N = nl.nets[net];
  for (uint32_t s = N.sink_begin; s < N.sink_end; s++) {
    uint32_t pin = nl.sinks[s];
    uint32_t c = nl.pins[pin].cell;
    if (absorbed[c]) {
      if (has_phys_sinks(nl.pin_net(c, "Q"), ignore, n_ignore))
        return true;
      continue;
    }
    bool ign = false;
    for (int i = 0; i < n_ignore; i++)
      ign |= ignore[i] == int32_t(c) && nl.port_names[nl.pins[pin].port] == "DATAIN";
    if (!ign)
      return true;
  }
  return false;
}

Sig NetCtx::ctl(uint32_t ff, const char *port) const {
  Sig s;
  int32_t net = nl.pin_net(ff, port);
  if (net < 0)
    return s;
  bool inv = false;
  net = resolve(net, inv);
  bool active_low = port[0] == 'A'; // ACLR
  if (active_low)
    inv = !inv;
  if (net < NET_FIRST_REAL) {
    // Constant: inactive (or, never seen in practice, always active: kept as a constant net).
    bool val = (net == NET_CONST1) ^ inv;
    if (std::string(port) == "CLK" || !val)
      return s;
    if (std::string(port) == "ENA")
      return s; // always enabled
    s.net = net;
    s.inv = inv;
    return s;
  }
  s.net = net;
  s.inv = inv;
  s.global = global[net] && (port[0] == 'C' || active_low);
  // An async clear reaches the LAB's global ACLR lines only from the clock
  // network (a clock buffer); a reset from a pad or a block uses DATAIN.3/2
  // (docs/flow.md: the flow inserts no clock buffer for it).
  if (active_low && (driver_cell[net] < 0 || nl.cells[size_t(driver_cell[net])].kind != CellKind::CLKBUF))
    s.global = false;
  return s;
}

AlmReq make_req(const NetCtx &ctx, const ProtoAlm &a) {
  const Netlist &nl = ctx.nl;
  AlmReq q;
  q.topo = a.lut6 ? AlmReq::LUT6 : AlmReq::HALVES;
  for (int h = 0; h < 2; h++) {
    const ProtoHalf &H = a.h[h];
    HalfReq &R = q.h[h];
    if (H.empty())
      continue;
    CellKind k = H.cell >= 0 ? nl.cells[H.cell].kind : CellKind::ALUT2;
    if (k == CellKind::ALUT_ARITH) {
      static const int i0[4] = {0, 1, 2, 3}, i1[4] = {0, 1, 2, 4};
      R.kind = HalfKind::ARITH;
      R.in0 = support_nets(H.in, H.mask & 0xffff, i0, 4);
      R.in1 = support_nets(H.in, H.mask >> 16 & 0xffff, i1, 4);
      R.in1.erase(std::remove_if(R.in1.begin(), R.in1.end(), [&](Net n) { return ctx.share_net[n] != 0; }),
                  R.in1.end());
    } else if (k == CellKind::MLAB) {
      R.kind = HalfKind::MLAB;
      q.mlab = true;
      mlab::fill_half_req(nl, uint32_t(H.cell), R.in0, R.in1); // B2: address and write port (docs/mlab.md)
    } else {
      R.kind = HalfKind::LUT;
      R.in0 = support_nets(H.in, H.mask, nullptr, int(H.in.size()));
    }
    int32_t ign[2];
    int ni = 0;
    for (int f = 0; f < 2; f++)
      if (a.ff[h * 2 + f] >= 0 && !a.ffpin[h * 2 + f])
        ign[ni++] = a.ff[h * 2 + f];
    if (H.out >= 0 && ctx.has_phys_sinks(H.out, ign, ni)) {
      R.out = OUT_GLOBAL;
      if (!local_drives_only())
        q.drives.push_back(H.out);
    }
  }
  for (int i = 0; i < 4; i++) {
    int32_t c = a.ff[i];
    if (c < 0)
      continue;
    RegReq &r = q.r[i];
    r.used = true;
    r.pin = a.ffpin[i];
    r.ctl.clk = ctx.ctl(c, "CLK");
    r.ctl.ena = ctx.ctl(c, "ENA");
    r.ctl.aclr = ctx.ctl(c, "ACLR");
    r.ctl.sclr = ctx.ctl(c, "SCLR");
    r.ctl.sload = ctx.ctl(c, "SLOAD");
    auto data = [&](const char *port) -> Net {
      int32_t d = nl.pin_net(c, port);
      if (d == NET_CONST1)
        return PIN_CONST;
      if (d < NET_FIRST_REAL || ctx.not_in[d] >= 0)
        return NO_NET; // a constant 0 or an absorbed inverter cannot travel on the pin path
      return d;
    };
    if (r.pin)
      r.d = data("DATAIN");
    if (!r.ctl.sload.none())
      r.sdata = data("SDATA");
    int32_t qn = nl.pin_net(c, "Q");
    r.q = ctx.has_phys_sinks(qn) ? OUT_GLOBAL : OUT_NONE;
    if (r.q && !local_drives_only())
      q.drives.push_back(qn);
  }
  if (!local_drives_only())
    return q;
  // Nets the LAB gets for free (`drives`, the LAB input count): only an
  // output with a LAB-local copy reaches the LAB's own inputs without a TD
  // wire. That is FFx1 (with FFx1L): register 1, or the LUT/adder output
  // when register 1 does not leave the ALM (flow/physmap.cc assigns the
  // outputs the same way). Register 0 and a LUT on FFx0 need a TD.
  for (int h = 0; h < 2; h++) {
    int lh = a.lut6 ? 0 : h;
    const RegReq &r1 = q.r[h * 2 + 1];
    if (r1.used && r1.q != OUT_NONE)
      q.drives.push_back(nl.pin_net(uint32_t(a.ff[h * 2 + 1]), "Q"));
    else if ((!a.lut6 || h == 0) && q.h[lh].out == OUT_GLOBAL && a.h[lh].out >= 0)
      q.drives.push_back(a.h[lh].out);
  }
  return q;
}

void proto_to_pack(const NetCtx &ctx, const ProtoAlm &a, PackedAlm &o) {
  const Netlist &nl = ctx.nl;
  auto net_name = [&](int32_t n) { return n < 0 ? std::string("-") : nl.nets[n].name; };
  for (int h = 0; h < 2; h++) {
    const ProtoHalf &H = a.h[h];
    if (H.empty())
      continue;
    int bits;
    if (H.cell >= 0) {
      CellKind k = nl.cells[H.cell].kind;
      int slot;
      if (a.lut6)
        slot = SLOT_LUT6;
      else if (k == CellKind::ALUT_ARITH)
        slot = SLOT_T_ARITH + h;
      else if (k == CellKind::MLAB)
        slot = SLOT_T_MLAB + h;
      else
        slot = SLOT_T_LUT + h;
      o.cell[slot] = nl.cells[H.cell].name;
      bits = k == CellKind::ALUT_ARITH ? 32 : (k == CellKind::MLAB ? 0 : 1 << H.in.size());
      if (H.out >= 0 && H.out != nl.pin_net(H.cell, out_port(k)))
        o.ext.emplace_back(h ? "x.bout" : "x.tout", escape_name(nl.nets[H.out].name));
    } else {
      bits = 1 << H.in.size();
    }
    if (bits) {
      o.mask[h] = hex_mask(H.mask, bits);
      for (int32_t n : H.in)
        o.in[h].push_back(net_name(n));
    }
  }
  for (int i = 0; i < 4; i++)
    if (a.ff[i] >= 0)
      o.cell[SLOT_T_FF0 + i] = nl.cells[a.ff[i]].name;
  std::string reg = "----";
  bool any = false;
  for (int i = 0; i < 4; i++)
    if (a.ff[i] >= 0) {
      reg[i] = a.ffpin[i] ? 'P' : 'L';
      any = true;
    }
  if (any)
    o.ext.emplace_back("x.reg", reg);
  for (uint32_t c : a.absorbed)
    o.absorbed.push_back(nl.cells[c].name);
  // Name: the first non-empty member in slot order.
  for (int s = 0; s < SLOT_COUNT && o.name.empty(); s++)
    if (!o.cell[s].empty())
      o.name = o.cell[s] + "$alm";
}

ProtoAlm proto_from_pack(const NetCtx &ctx, const PackedAlm &p) {
  const Netlist &nl = ctx.nl;
  ProtoAlm a;
  auto cell = [&](const std::string &n) {
    int32_t c = nl.find_cell(n);
    if (c < 0)
      throw Error("ALM " + p.name + ": unknown cell " + n);
    return c;
  };
  auto net = [&](const std::string &n) -> int32_t {
    if (n == "-")
      return -1;
    int32_t x = nl.find_net(n);
    if (x < 0)
      throw Error("ALM " + p.name + ": unknown net " + n);
    return x;
  };
  a.lut6 = !p.cell[SLOT_LUT6].empty();
  for (int h = 0; h < 2; h++) {
    ProtoHalf &H = a.h[h];
    const std::string *c = nullptr;
    if (h == 0 && a.lut6)
      c = &p.cell[SLOT_LUT6];
    for (int s : {SLOT_T_LUT + h, SLOT_T_ARITH + h, SLOT_T_MLAB + h})
      if (!p.cell[s].empty())
        c = &p.cell[s];
    if (c)
      H.cell = cell(*c);
    if (!p.mask[h].empty()) {
      H.mask = std::stoull(p.mask[h], nullptr, 16);
      if (H.cell < 0)
        H.rt = true;
    }
    for (const auto &n : p.in[h])
      H.in.push_back(net(n));
    if (H.cell >= 0) {
      CellKind k = nl.cells[H.cell].kind;
      H.out = nl.pin_net(H.cell, out_port(k));
      if (p.mask[h].empty() && k != CellKind::MLAB) {
        // No mask written: the cell's own function over its own pins.
        if (k == CellKind::ALUT_ARITH) {
          H.mask = (nl.param_bits(H.cell, "LUT0") & 0xffff) | (nl.param_bits(H.cell, "LUT1") & 0xffff) << 16;
          for (const char *pn : {"A", "B", "C", "D0", "D1"})
            H.in.push_back(nl.pin_net(H.cell, pn));
        } else if (k == CellKind::NOT) {
          H.mask = 1;
          H.in.push_back(nl.pin_net(H.cell, "A"));
        } else {
          H.mask = nl.lut_mask(H.cell);
          static const char *pn[6] = {"A", "B", "C", "D", "E", "F"};
          int n = int(k) - int(CellKind::ALUT2) + 2;
          for (int i = 0; i < n; i++)
            H.in.push_back(nl.pin_net(H.cell, pn[i]));
        }
      }
    }
    if (const std::string *o = p.get_ext(h ? "x.bout" : "x.tout"))
      H.out = net(unescape_name(*o));
  }
  for (int i = 0; i < 4; i++)
    if (!p.cell[SLOT_T_FF0 + i].empty())
      a.ff[i] = cell(p.cell[SLOT_T_FF0 + i]);
  if (const std::string *r = p.get_ext("x.reg")) {
    for (int i = 0; i < 4 && i < int(r->size()); i++)
      a.ffpin[i] = (*r)[i] == 'P';
  } else {
    // No x.reg (prepack always writes it when there are registers; unfit does
    // not): a register whose D is not its half's own output takes the pin path.
    for (int i = 0; i < 4; i++) {
      if (a.ff[i] < 0)
        continue;
      int h = i / 2;
      int32_t out = a.lut6 ? a.h[0].out : a.h[h].out;
      int32_t d = nl.pin_net(uint32_t(a.ff[i]), "DATAIN");
      a.ffpin[i] = d < NET_FIRST_REAL || d != out;
    }
  }
  for (const auto &n : p.absorbed)
    a.absorbed.push_back(uint32_t(cell(n)));
  return a;
}

void absorb_from_pack(NetCtx &ctx, const PackedNetlist &p) {
  // An inverter folded on the output side (its output is a half's x.tout /
  // x.bout) keeps its output as a real net: absorbed, but not resolved through.
  std::unordered_map<std::string, int> outside;
  for (const PackedAlm &a : p.alms)
    for (const char *k : {"x.tout", "x.bout"})
      if (const std::string *o = a.get_ext(k))
        outside[unescape_name(*o)] = 1;
  for (const PackedAlm &a : p.alms)
    for (const auto &n : a.absorbed) {
      int32_t c = ctx.nl.find_cell(n);
      if (c >= 0 && ctx.nl.cells[c].kind != CellKind::NOT) {
        // Only unfit absorbs other cells: the share-out LUT of a shared adder half.
        for (uint32_t k = ctx.nl.cells[c].pin_begin; k < ctx.nl.cells[c].pin_end; k++)
          if (ctx.nl.pins[k].dir == PinDir::OUT && ctx.nl.pins[k].net >= NET_FIRST_REAL)
            ctx.share_net[ctx.nl.pins[k].net] = 1;
        continue;
      }
      if (c < 0)
        continue;
      int32_t q = ctx.nl.pin_net(uint32_t(c), "Q");
      if (q >= 0 && outside.count(ctx.nl.nets[q].name))
        ctx.absorbed[c] = 1;
      else
        ctx.absorb_not(uint32_t(c));
    }
}

PackReqs load_pack_reqs(const Netlist &nl, const PackedNetlist &p, bool trust_decoded) {
  NetCtx ctx(nl);
  absorb_from_pack(ctx, p);
  std::unordered_map<std::string, int32_t> group;
  for (size_t i = 0; i < p.labs.size(); i++)
    for (const auto &a : p.labs[i].alms)
      group[a] = int32_t(i);
  PackReqs r;
  r.req.reserve(p.alms.size());
  r.sum.reserve(p.alms.size());
  for (const PackedAlm &a : p.alms) {
    r.req.push_back(make_req(ctx, proto_from_pack(ctx, a)));
    AlmResult res;
    if (!check_alm(r.req.back(), res)) {
      if (trust_decoded && trusted_summary(r.req.back(), res.sum))
        r.trusted.push_back(a.name);
      else
        r.bad.push_back(a.name + ": " + res.why);
    }
    auto it = group.find(a.name);
    if (it != group.end())
      res.sum.group = it->second;
    res.sum.mlab = r.req.back().mlab;
    r.sum.push_back(res.sum);
  }
  return r;
}

} // namespace qcv::alm
