// B3: multipliers -> DSP blocks in prepack (docs/dsp.md section 5).
//
// Pairing: two MUL18X18/MUL9X9 share a block when their product registers
// agree (both absorbed with the same clock and enable, or both left in
// ALMs), preferring pairs that share an operand; a MUL27X27 takes a block.
// Absorption (when enabled): a product register is taken when it is the
// only sink of its product bit and has no clear or load; an operand's
// registers are taken when every non-zero bit comes straight from such a
// register (same clock and enable) whose only sinks are operand pins of the
// same block; a MISTRAL_NOT between a net and operand pins of one block
// becomes the pin's DATA_INV bit. Each block is checked with plan_block.
#include "blocks/dsp/dsp.h"
#include "util/text.h"

#include <algorithm>
#include <cstdio>
#include <map>
#include <set>

namespace qcv {
namespace dsp {

std::string PrepackStats::text() const {
  char b[512];
  snprintf(b, sizeof b,
           "dsp: %zu MUL18X18, %zu MUL9X9, %zu MUL27X27 -> %zu blocks (%zu pairs, %zu sharing an operand, %zu single)\n"
           "     absorbed: %zu operand registers, %zu product registers, %zu inverters; operands registered %zu "
           "(refused %zu), products registered %zu (refused %zu)\n",
           mul18, mul9, mul27, blocks, pairs, pairs_shared, singles, in_regs, out_regs, nots, ops_registered,
           ops_reg_refused, outs_registered, outs_reg_refused);
  std::string s = b;
  for (auto &r : refused)
    s += "     not absorbed: " + r.first + ": " + std::to_string(r.second) + "\n";
  return s;
}

namespace {

struct Ctx {
  const Netlist &nl;
  std::vector<uint8_t> to_port;
  explicit Ctx(const Netlist &n) : nl(n), to_port(n.nets.size(), 0) {
    for (auto &p : nl.ports)
      if (p.dir != PinDir::IN)
        for (int32_t x : p.nets)
          if (x >= 0)
            to_port[size_t(x)] = 1;
  }
  int32_t driver(int32_t net) const {
    if (net < NET_FIRST_REAL)
      return -1;
    const Net &N = nl.nets[size_t(net)];
    return N.dkind == DriverKind::CELL ? int32_t(nl.pins[size_t(N.driver)].cell) : -1;
  }
  int32_t pin(uint32_t c, const char *p, int bit = 0) const {
    int32_t n = nl.pin_net(c, p, bit);
    return n == NET_CONSTX || n == NET_CONSTZ || n < 0 ? int32_t(NET_CONST0) : n;
  }
  // A register a DSP block can hold: no clear, no load.
  bool clean_ff(uint32_t f) const {
    return nl.cells[f].kind == CellKind::FF && pin(f, "ACLR") == NET_CONST1 && pin(f, "SCLR") == NET_CONST0 &&
           pin(f, "SLOAD") == NET_CONST0;
  }
  std::pair<int32_t, int32_t> ctl(uint32_t f) const { return {pin(f, "CLK"), pin(f, "ENA")}; }
  size_t nsinks(int32_t net) const {
    const Net &N = nl.nets[size_t(net)];
    return N.sink_end - N.sink_begin;
  }
};

int mul_width(CellKind k) { return k == CellKind::MUL9X9 ? 9 : k == CellKind::MUL18X18 ? 18 : 27; }

} // namespace

PrepackResult prepack_blocks(const Netlist &nl, bool absorb_regs) {
  PrepackResult R;
  PrepackStats &st = R.st;
  Ctx X(nl);
  std::vector<uint32_t> m18, m27;
  for (uint32_t c = 0; c < nl.cells.size(); c++) {
    CellKind k = nl.cells[c].kind;
    if (k == CellKind::MUL18X18 || k == CellKind::MUL9X9) {
      m18.push_back(c);
      (k == CellKind::MUL9X9 ? st.mul9 : st.mul18)++;
    } else if (k == CellKind::MUL27X27) {
      m27.push_back(c);
      st.mul27++;
    }
  }
  std::vector<uint8_t> taken(nl.cells.size(), 0);

  // Product registers per multiplier: all FFs, or none (with the reason).
  struct OutRegs {
    bool ok = false;
    std::pair<int32_t, int32_t> ctl{-1, -1};
    std::vector<std::pair<int, uint32_t>> ffs; // product bit -> FF
  };
  std::map<uint32_t, OutRegs> outr;
  auto refuse = [&](const std::string &why) { st.refused[why]++; };
  std::vector<uint32_t> all = m18;
  all.insert(all.end(), m27.begin(), m27.end());
  for (uint32_t c : all) {
    OutRegs &o = outr[c];
    if (!absorb_regs)
      continue;
    int pw = 2 * mul_width(nl.cells[c].kind);
    bool ok = true, any = false;
    std::string why;
    for (int k = 0; k < pw && ok; k++) {
      int32_t y = nl.pin_net(c, "Y", k);
      if (y < NET_FIRST_REAL || (X.nsinks(y) == 0 && !X.to_port[size_t(y)]))
        continue;
      const Net &N = nl.nets[size_t(y)];
      uint32_t s = nl.sinks[N.sink_begin];
      uint32_t f = nl.pins[s].cell;
      if (X.nsinks(y) != 1 || X.to_port[size_t(y)] || nl.cells[f].kind != CellKind::FF ||
          nl.port_names[nl.pins[s].port] != "DATAIN") {
        ok = false;
        why = "product bit used other than by one register";
        break;
      }
      if (!X.clean_ff(f)) {
        ok = false;
        why = "product register with clear or load";
        break;
      }
      if (any && X.ctl(f) != o.ctl) {
        ok = false;
        why = "product registers on different clocks/enables";
        break;
      }
      o.ctl = X.ctl(f);
      o.ffs.push_back({k, f});
      any = true;
    }
    o.ok = ok && any;
    if (!o.ok) {
      o.ffs.clear();
      if (!ok) {
        refuse(why);
        st.outs_reg_refused++;
      }
    }
  }

  // ---- pairing ----
  auto out_key = [&](uint32_t c) { return outr[c].ok ? outr[c].ctl : std::make_pair(int32_t(-1), int32_t(-1)); };
  auto op_nets = [&](uint32_t c, const char *p) {
    std::vector<int32_t> v;
    for (int i = 0; i < mul_width(nl.cells[c].kind); i++)
      v.push_back(X.pin(c, p, i));
    return v;
  };
  std::vector<std::vector<uint32_t>> groups; // block members, slot order
  {
    std::map<std::pair<int32_t, int32_t>, std::vector<uint32_t>> by_key;
    for (uint32_t c : m18)
      by_key[out_key(c)].push_back(c);
    std::vector<std::vector<uint32_t>> found;
    for (auto &g : by_key) {
      auto &v = g.second;
      std::vector<uint8_t> done(v.size(), 0);
      std::map<std::vector<int32_t>, std::vector<size_t>> by_op;
      for (size_t i = 0; i < v.size(); i++)
        for (const char *p : {"A", "B"})
          by_op[op_nets(v[i], p)].push_back(i);
      for (size_t i = 0; i < v.size(); i++) {
        if (done[i])
          continue;
        size_t mate = SIZE_MAX;
        for (const char *p : {"A", "B"}) {
          for (size_t j : by_op[op_nets(v[i], p)])
            if (j != i && !done[j]) {
              mate = j;
              break;
            }
          if (mate != SIZE_MAX)
            break;
        }
        if (mate != SIZE_MAX) {
          done[i] = done[mate] = 1;
          found.push_back({v[i], v[mate]});
          st.pairs_shared++;
        }
      }
      std::vector<uint32_t> rest;
      for (size_t i = 0; i < v.size(); i++)
        if (!done[i])
          rest.push_back(v[i]);
      for (size_t i = 0; i < rest.size(); i += 2) {
        if (i + 1 < rest.size())
          found.push_back({rest[i], rest[i + 1]});
        else
          found.push_back({rest[i]});
      }
    }
    // Deterministic order: by the first member's netlist index.
    std::sort(found.begin(), found.end(), [](const auto &a, const auto &b) { return a[0] < b[0]; });
    groups = found;
    for (uint32_t c : m27)
      groups.push_back({c});
  }

  // ---- one block ----
  auto build = [&](const std::vector<uint32_t> &mem, bool regs) {
    PackedBlock b;
    b.name = nl.cells[mem[0]].name;
    b.type = "DSP";
    bool is27 = nl.cells[mem[0]].kind == CellKind::MUL27X27;
    std::set<uint32_t> in_block(mem.begin(), mem.end());
    std::vector<uint32_t> blk_taken;
    std::set<uint32_t> used;
    auto role = [&](const std::string &r, uint32_t cell) {
      if (used.insert(cell).second) {
        b.roles.push_back({r, nl.cells[cell].name});
        blk_taken.push_back(cell);
      }
    };
    for (size_t i = 0; i < mem.size(); i++)
      b.roles.push_back({is27 ? "m27" : i ? "m1" : "m0", nl.cells[mem[i]].name});
    // Operand pin sinks of this block's multipliers.
    auto all_sinks_operand = [&](int32_t net) {
      if (net < NET_FIRST_REAL || X.to_port[size_t(net)])
        return false;
      const Net &N = nl.nets[size_t(net)];
      for (uint32_t s = N.sink_begin; s < N.sink_end; s++) {
        const Pin &P = nl.pins[nl.sinks[s]];
        const std::string &pn = nl.port_names[P.port];
        if (!in_block.count(P.cell) || (pn != "A" && pn != "B"))
          return false;
      }
      return N.sink_end > N.sink_begin;
    };
    // Inverters.
    size_t ninv = 0;
    for (uint32_t c : mem)
      for (const char *p : {"A", "B"})
        for (int i = 0; i < mul_width(nl.cells[c].kind); i++) {
          int32_t net = X.pin(c, p, i);
          int32_t d = X.driver(net);
          if (d >= 0 && nl.cells[size_t(d)].kind == CellKind::NOT && !taken[size_t(d)] && all_sinks_operand(net) &&
              !used.count(uint32_t(d)))
            role("inv." + std::to_string(ninv++), uint32_t(d));
        }
    if (regs) {
      // Product registers, when every member agrees (pairing ensures it).
      bool out_ok = true;
      for (uint32_t c : mem)
        out_ok &= outr[c].ok && outr[c].ctl == outr[mem[0]].ctl;
      if (out_ok)
        for (size_t i = 0; i < mem.size(); i++)
          for (auto &kf : outr[mem[i]].ffs)
            if (!taken[kf.second])
              role(std::string(is27 ? "m27" : i ? "m1" : "m0") + ".y." + std::to_string(kf.first), kf.second);
      // Operand registers: candidates, then drop those whose registers feed
      // operands that are not taken.
      struct Op {
        size_t m;
        const char *p;
        bool cand = true;
        std::pair<int32_t, int32_t> ctl{-1, -1};
        std::vector<std::pair<int, uint32_t>> ffs;
      };
      std::vector<Op> ops;
      for (size_t i = 0; i < mem.size(); i++)
        for (const char *p : {"A", "B"}) {
          Op o;
          o.m = i;
          o.p = p;
          bool any = false;
          std::string why;
          for (int k = 0; k < mul_width(nl.cells[mem[i]].kind) && o.cand; k++) {
            int32_t net = X.pin(mem[i], p, k);
            if (net == NET_CONST0)
              continue;
            int32_t d = X.driver(net);
            if (net == NET_CONST1)
              why = "constant 1 operand bit";
            else if (d < 0 || nl.cells[size_t(d)].kind != CellKind::FF)
              why = d >= 0 && nl.cells[size_t(d)].kind == CellKind::NOT
                        ? "operand bit through an inverter (power-up value would change)"
                        : "operand bit not from a register";
            else if (!X.clean_ff(uint32_t(d)))
              why = "operand register with clear or load";
            else if (taken[size_t(d)])
              why = "operand register already in another block";
            else if (!all_sinks_operand(net))
              why = "operand register also used outside the block";
            else if (any && X.ctl(uint32_t(d)) != o.ctl)
              why = "operand registers on different clocks/enables";
            if (!why.empty()) {
              o.cand = false;
              refuse(why);
              break;
            }
            o.ctl = X.ctl(uint32_t(d));
            o.ffs.push_back({k, uint32_t(d)});
            any = true;
          }
          o.cand &= any;
          ops.push_back(o);
        }
      // Registers shared between operands: all their operands must be taken.
      for (bool changed = true; changed;) {
        changed = false;
        std::set<uint32_t> ok_ffs, bad_ffs;
        for (auto &o : ops)
          for (auto &f : o.ffs)
            (o.cand ? ok_ffs : bad_ffs).insert(f.second);
        for (auto &o : ops) {
          if (!o.cand)
            continue;
          for (auto &f : o.ffs)
            if (bad_ffs.count(f.second)) {
              o.cand = false;
              changed = true;
              refuse("operand register shared with an operand that cannot be registered");
              break;
            }
        }
        // A register feeding a pin of an operand not in this list (other port) is caught by all_sinks_operand.
      }
      // Three clock slots.
      std::vector<std::pair<int32_t, int32_t>> slots;
      if (out_ok && outr[mem[0]].ok)
        slots.push_back(outr[mem[0]].ctl);
      for (auto &o : ops) {
        if (!o.cand)
          continue;
        if (std::find(slots.begin(), slots.end(), o.ctl) == slots.end()) {
          if (slots.size() >= 3) {
            o.cand = false;
            refuse("more than three clock/enable combinations in the block");
            continue;
          }
          slots.push_back(o.ctl);
        }
      }
      for (auto &o : ops) {
        if (o.cand) {
          st.ops_registered++;
          std::string pre = std::string(is27 ? "m27" : o.m ? "m1" : "m0") + (o.p[0] == 'A' ? ".a." : ".b.");
          for (auto &f : o.ffs)
            role(pre + std::to_string(f.first), f.second);
        } else if (!o.ffs.empty())
          st.ops_reg_refused++;
      }
    }
    return std::make_pair(b, blk_taken);
  };

  for (auto &mem : groups) {
    auto bt = build(mem, absorb_regs);
    Plan P = plan_block(nl, bt.first);
    if (!P.errors.empty() && absorb_regs) {
      refuse("block check failed with registers: " + P.errors[0]);
      bt = build(mem, false);
      P = plan_block(nl, bt.first);
    }
    if (!P.errors.empty())
      fail("internal: DSP block " + bt.first.name + ": " + P.errors[0]);
    for (uint32_t c : bt.second) {
      taken[c] = 1;
      R.taken.push_back(c);
      CellKind k = nl.cells[c].kind;
      if (k == CellKind::NOT)
        st.nots++;
    }
    for (auto &r : bt.first.roles)
      if (r.first.find(".y.") != std::string::npos)
        st.out_regs++;
      else if (r.first.find(".a.") != std::string::npos || r.first.find(".b.") != std::string::npos)
        st.in_regs++;
    if (P.cfg.out.on)
      st.outs_registered += mem.size();
    R.blocks.push_back(bt.first);
    st.blocks++;
    if (mem.size() == 2)
      st.pairs++;
    else if (nl.cells[mem[0]].kind != CellKind::MUL27X27)
      st.singles++;
  }
  std::sort(R.taken.begin(), R.taken.end());
  return R;
}

} // namespace dsp
} // namespace qcv
