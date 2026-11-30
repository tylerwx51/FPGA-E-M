// B3: a packed DSP block (multiplier cells, absorbed registers and
// inverters) to its hardware plan and settings (docs/dsp.md section 4).
#include "blocks/dsp/dsp.h"

#include <algorithm>
#include <map>
#include <set>
#include <tuple>

namespace qcv {
namespace dsp {

namespace {

// A clock slot's needs: clock net and inversion, enable (-1 always on, -2 never) and inversion.
struct Ctl {
  int32_t clk = -1;
  bool clk_inv = false;
  int32_t ena = -1;
  bool ena_inv = false;
  bool operator==(const Ctl &o) const {
    return clk == o.clk && clk_inv == o.clk_inv && ena == o.ena && ena_inv == o.ena_inv;
  }
};

struct Bit {
  int32_t net = NET_CONST0; // source net (or NET_CONST0/1)
  bool inv = false;
  int32_t ff = -1;          // absorbed register on the way, if any
};

int width_of(CellKind k, int op_or_y) {
  int w = k == CellKind::MUL9X9 ? 9 : k == CellKind::MUL18X18 ? 18 : 27;
  return op_or_y == 2 ? 2 * w : w;
}

} // namespace

Plan plan_block(const Netlist &nl, const PackedBlock &b) {
  Plan P;
  auto err = [&](const std::string &s) { P.errors.push_back(s); };
  int32_t mul[2] = {-1, -1};
  bool m27 = false;
  std::set<uint32_t> absorbed;
  for (auto &r : b.roles) {
    if (r.first.rfind("x.", 0) == 0)
      continue;
    int32_t c = nl.find_cell(r.second);
    if (c < 0) {
      err("role " + r.first + ": no cell " + r.second);
      continue;
    }
    CellKind k = nl.cells[size_t(c)].kind;
    if (r.first == "m0" || r.first == "m1") {
      if (k != CellKind::MUL18X18 && k != CellKind::MUL9X9)
        err("role " + r.first + " is not an 18x18 or 9x9 multiplier");
      mul[r.first == "m1"] = c;
    } else if (r.first == "m27") {
      if (k != CellKind::MUL27X27)
        err("role m27 is not a 27x27 multiplier");
      mul[0] = c;
      m27 = true;
    } else if (k == CellKind::FF || k == CellKind::NOT)
      absorbed.insert(uint32_t(c));
    else
      err("role " + r.first + ": cell " + r.second + " cannot be absorbed by a DSP block");
  }
  if (m27 && mul[1] >= 0)
    err("a 27x27 multiplier takes the whole block");
  if (mul[0] < 0 && mul[1] < 0)
    err("no multiplier");
  if (!P.errors.empty())
    return P;
  Config &c = P.cfg;
  c.mode = m27 ? ONE27 : TWO;

  auto driver = [&](int32_t net) -> int32_t {
    if (net < NET_FIRST_REAL)
      return -1;
    const Net &N = nl.nets[size_t(net)];
    return N.dkind == DriverKind::CELL ? int32_t(nl.pins[size_t(N.driver)].cell) : -1;
  };
  auto norm = [](int32_t n) { return n == NET_CONSTX || n == NET_CONSTZ || n < 0 ? int32_t(NET_CONST0) : n; };
  // Through an absorbed NOT.
  auto through_not = [&](int32_t net, bool &inv) {
    int32_t d = driver(net);
    if (d >= 0 && nl.cells[size_t(d)].kind == CellKind::NOT && absorbed.count(uint32_t(d))) {
      inv = !inv;
      return norm(nl.pin_net(uint32_t(d), "A"));
    }
    return net;
  };
  auto ctl_of = [&](uint32_t ff, Ctl &k) {
    if (norm(nl.pin_net(ff, "ACLR")) != NET_CONST1 || norm(nl.pin_net(ff, "SCLR")) != NET_CONST0 ||
        norm(nl.pin_net(ff, "SLOAD")) != NET_CONST0) {
      err("register " + nl.cells[ff].name + " has a clear or load (DSP registers have none modelled)");
      return false;
    }
    k.clk = through_not(norm(nl.pin_net(ff, "CLK")), k.clk_inv);
    if (k.clk < NET_FIRST_REAL) {
      err("register " + nl.cells[ff].name + " has a constant clock");
      return false;
    }
    int32_t e = through_not(norm(nl.pin_net(ff, "ENA")), k.ena_inv);
    if (e == NET_CONST1 || e == NET_CONST0) {
      k.ena = (e == NET_CONST1) != k.ena_inv ? -1 : -2;
      k.ena_inv = false;
    } else
      k.ena = e;
    return true;
  };
  std::map<int32_t, uint32_t> ff_by_q;
  std::map<int32_t, std::vector<uint32_t>> ff_by_d;
  for (uint32_t a : absorbed)
    if (nl.cells[a].kind == CellKind::FF) {
      ff_by_q[nl.pin_net(a, "Q")] = a;
      ff_by_d[nl.pin_net(a, "DATAIN")].push_back(a);
    }
  std::set<uint32_t> ff_used;

  // ---- operands ----
  std::vector<Ctl> want_ctl; // order: out, m0.x, m0.y, m1.x, m1.y
  struct RegUse {
    bool on = false;
    Ctl ctl;
  };
  RegUse in_reg[2][2];
  Bit bits[2][2][27];
  for (int m = 0; m < 2; m++) {
    if (mul[m] < 0)
      continue;
    uint32_t cell = uint32_t(mul[m]);
    CellKind kind = nl.cells[cell].kind;
    Mul &u = c.m[m];
    u.used = true;
    u.xs = nl.param_bits(cell, "A_SIGNED", 1) & 1;
    u.ys = nl.param_bits(cell, "B_SIGNED", 1) & 1;
    for (int op = 0; op < 2; op++) {
      int w = width_of(kind, op), hw = operand_width(c.mode, op);
      bool sgn = op ? u.ys : u.xs;
      bool any_reg = false, any_unreg = false;
      Ctl rc;
      for (int i = 0; i < hw; i++) {
        Bit &B = bits[m][op][i];
        if (i >= w && !sgn) {
          B = Bit{};
          continue;
        }
        int32_t net = norm(nl.pin_net(cell, op ? "B" : "A", std::min(i, w - 1)));
        auto fi = ff_by_q.find(net);
        if (fi != ff_by_q.end()) {
          B.ff = int32_t(fi->second);
          ff_used.insert(fi->second);
          net = norm(nl.pin_net(fi->second, "DATAIN"));
          Ctl k;
          if (!ctl_of(fi->second, k))
            return P;
          if (any_reg && !(k == rc))
            err(nl.cells[cell].name + (op ? " B" : " A") + ": registers of one operand on different clocks/enables");
          rc = k;
          any_reg = true;
        }
        B.net = through_not(net, B.inv);
        if (B.ff < 0 && B.net != NET_CONST0)
          any_unreg = true;
      }
      if (any_reg && any_unreg)
        err(nl.cells[cell].name + (op ? " B" : " A") +
            ": some bits through absorbed registers, some not (one input register per operand)");
      in_reg[m][op].on = any_reg;
      in_reg[m][op].ctl = rc;
    }
  }

  // ---- products ----
  bool out_any = false;
  bool out_ctl_set = false;
  Ctl out_ctl;
  for (int m = 0; m < 2; m++) {
    if (mul[m] < 0)
      continue;
    uint32_t cell = uint32_t(mul[m]);
    int pw = width_of(nl.cells[cell].kind, 2);
    for (int k = 0; k < pw; k++) {
      int32_t y = nl.pin_net(cell, "Y", k);
      if (y < NET_FIRST_REAL)
        continue;
      int r = result_index(c.mode, m, k);
      auto fi = ff_by_d.find(y);
      const Net &N = nl.nets[size_t(y)];
      size_t nsinks = N.sink_end - N.sink_begin;
      bool to_port = false;
      for (auto &tp : nl.ports)
        if (tp.dir != PinDir::IN)
          to_port |= std::find(tp.nets.begin(), tp.nets.end(), y) != tp.nets.end();
      if (fi != ff_by_d.end()) {
        if (fi->second.size() > 1)
          err(nl.cells[cell].name + " Y[" + std::to_string(k) + "]: two absorbed registers");
        uint32_t f = fi->second[0];
        if (nsinks != 1 || to_port)
          err(nl.cells[cell].name + " Y[" + std::to_string(k) + "]: registered in the block but also used unregistered");
        Ctl kk;
        if (!ctl_of(f, kk))
          return P;
        if (out_ctl_set && !(kk == out_ctl))
          err("output registers on different clocks/enables");
        out_ctl = kk;
        out_ctl_set = true;
        out_any = true;
        ff_used.insert(f);
        P.result.push_back({r, nl.pin_net(f, "Q")});
      } else {
        if (nsinks || to_port)
          P.result.push_back({r, y});
      }
    }
  }
  if (out_any) // every product bit in use must then be registered
    for (auto &rr : P.result) {
      int32_t d = driver(rr.second);
      if (d < 0 || !absorbed.count(uint32_t(d)))
        err("RESULT." + std::to_string(rr.first) + ": the block's output register is on, but this bit is not registered");
    }
  for (uint32_t a : absorbed)
    if (nl.cells[a].kind == CellKind::FF && !ff_used.count(a))
      err("absorbed register " + nl.cells[a].name + " is neither an operand nor a product register of the block");

  // ---- clock slots ----
  std::vector<Ctl> slots;
  auto slot_for = [&](const Ctl &k) {
    for (size_t i = 0; i < slots.size(); i++)
      if (slots[i] == k)
        return int(i);
    slots.push_back(k);
    return int(slots.size()) - 1;
  };
  if (out_any) {
    c.out.on = true;
    c.out.slot = slot_for(out_ctl);
  }
  for (int m = 0; m < 2; m++)
    for (int op = 0; op < 2; op++)
      if (mul[m] >= 0 && in_reg[m][op].on) {
        Reg &r = op ? c.m[m].y : c.m[m].x;
        r.on = true;
        r.slot = slot_for(in_reg[m][op].ctl);
      }
  if (slots.size() > 3) {
    err(std::to_string(slots.size()) + " clock/enable combinations (a DSP block has 3)");
    return P;
  }
  for (size_t k = 0; k < slots.size(); k++) {
    P.clk[k] = slots[k].clk;
    c.slot[k].clk_inv = slots[k].clk_inv;
    if (slots[k].ena == -2) { // never enabled: unrouted (1), inverted
      c.slot[k].en_inv = true;
      P.ena[k] = -1;
    } else {
      P.ena[k] = slots[k].ena;
      c.slot[k].en_inv = slots[k].ena_inv;
    }
  }

  // ---- data pins and DATA_INV ----
  for (int p = 0; p < DATA_PINS; p++)
    c.data_inv[p] = true;
  for (int m = 0; m < 2; m++) {
    if (mul[m] < 0)
      continue;
    for (int op = 0; op < 2; op++)
      for (int i = 0; i < operand_width(c.mode, op); i++) {
        const Bit &B = bits[m][op][i];
        int pin = operand_pin(c.mode, m, op, i);
        if (B.net == NET_CONST0 || B.net == NET_CONST1)
          c.data_inv[pin] = (B.net == NET_CONST1) == B.inv; // unrouted reads 1
        else {
          c.data_inv[pin] = B.inv;
          P.data.push_back({pin, B.net});
        }
      }
  }
  return P;
}

void assemble_block(CV &cv, const Netlist &nl, const PackedBlock &b, const Site &site,
                    const std::unordered_map<pnode_t, int32_t> &pin_net, std::vector<std::string> &errors) {
  std::string where = "DSP block " + b.name;
  auto err = [&](const std::string &s) { errors.push_back(where + ": " + s); };
  if (site.bt != CV::DSP) {
    err("placed on " + site_name(site));
    return;
  }
  Plan P = plan_block(nl, b);
  for (auto &e : P.errors)
    err(e);
  if (!P.errors.empty())
    return;
  pos_t pos = CV::xy2pos(uint32_t(site.x), uint32_t(site.y));
  auto net_at = [&](pnode_t p) -> int32_t {
    auto it = pin_net.find(p);
    return it == pin_net.end() ? -1 : it->second;
  };
  auto nname = [&](int32_t n) { return n >= 0 ? nl.nets[size_t(n)].name : std::string("-"); };
  Config &c = P.cfg;
  std::set<pnode_t> expected;
  for (int k = 0; k < 3; k++) {
    if (!c.slot_used(k))
      continue;
    pnode_t g = CV::pnode(CV::DSP, pos, CV::CLKIN, -1, int16_t(k)), r = CV::pnode(CV::DSP, pos, CV::CLKIN, -1, int16_t(k + 3));
    if (net_at(g) == P.clk[k])
      expected.insert(g);
    else if (net_at(r) == P.clk[k]) {
      c.slot[k].gout = true;
      expected.insert(r);
    } else
      err("clock " + nname(P.clk[k]) + " of slot " + std::to_string(k) + " reaches neither CLKIN." + std::to_string(k) +
          " nor CLKIN." + std::to_string(k + 3));
    if (P.ena[k] >= 0) {
      pnode_t e = CV::pnode(CV::DSP, pos, CV::ENABLE, -1, int16_t(k));
      expected.insert(e);
      if (net_at(e) != P.ena[k])
        err("enable " + nname(P.ena[k]) + " of slot " + std::to_string(k) + " is not on ENABLE." + std::to_string(k));
    }
  }
  for (auto &d : P.data) {
    pnode_t p = data_pnode(pos, d.first);
    expected.insert(p);
    if (net_at(p) != d.second)
      err("DATAIN." + std::to_string(d.first / 9) + "." + std::to_string(d.first % 9) + " should carry " +
          nname(d.second) + ", the route has " + nname(net_at(p)));
  }
  // Nothing else may reach the block's inputs (an unrouted input is a constant 1).
  for (auto &e : pin_net) {
    pnode_t p = e.first;
    if (CV::pn2bt(p) != CV::DSP || CV::pn2p(p) != pos || CV::pn2pt(p) == CV::RESULT || expected.count(p))
      continue;
    err("input " + CV::pn2s(p) + " carries " + nname(e.second) + ", which the block does not use");
  }
  std::set<Key> free;
  Settings s = encode_config(c, &free);
  for (auto &r : b.roles) {
    if (r.first.rfind("x.h.", 0) != 0) {
      if (r.first.rfind("x.", 0) == 0)
        err("unknown key " + r.first);
      continue;
    }
    Key k;
    uint64_t v;
    if (!parse_key(r.first.substr(4), k) || !parse_value(k, r.second, v)) {
      err("bad hint " + r.first + "=" + r.second);
      continue;
    }
    if (!free.count(k)) {
      err("hint " + r.first + " on a setting the logic fixes (ignored)");
      continue;
    }
    s[k] = v;
  }
  write_settings(cv, pos, s, errors);
}

} // namespace dsp
} // namespace qcv
