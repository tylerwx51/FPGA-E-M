// B3: a configured DSP block back to cells (docs/dsp.md section 4).
#include "asm/lnetlist.h"
#include "asm/unfit.h"
#include "blocks/dsp/dsp.h"

#include <algorithm>
#include <map>

namespace qcv {
namespace dsp {

namespace {

struct Src {
  int32_t net = LNetlist::C0; // LNetlist net, C0/C1 for constants
  bool inv = false;
  bool operator==(const Src &o) const { return net == o.net && inv == o.inv; }
  bool operator<(const Src &o) const { return net != o.net ? net < o.net : inv < o.inv; }
  bool is_const() const { return net == LNetlist::C0 || net == LNetlist::C1; }
};

} // namespace

bool unfit_block(const CV &cv, pos_t pos, const OpaqueBits &bits, const std::vector<std::pair<pnode_t, int32_t>> &ins,
                 const std::vector<std::pair<pnode_t, int32_t>> &outs, LNetlist &NL, UnfitOut &out, std::string &why) {
  const int X = CV::pos2x(pos), Y = CV::pos2y(pos);
  const std::string base = "DSP_" + std::to_string(X) + "_" + std::to_string(Y);
  if (!bits.invs.empty()) {
    why = "routing inverters on its inputs";
    return false;
  }
  // ---- ports ----
  int32_t din[DATA_PINS], clkin[6], ena[3], res[74];
  std::fill(din, din + DATA_PINS, -1);
  std::fill(clkin, clkin + 6, -1);
  std::fill(ena, ena + 3, -1);
  std::fill(res, res + 74, -1);
  for (auto &p : ins) {
    port_type_t pt = CV::pn2pt(p.first);
    int bi = CV::pn2bi(p.first), pi = CV::pn2pi(p.first);
    if (pt == CV::DATAIN && bi >= 0 && bi < 12 && pi >= 0 && pi < 9)
      din[bi * 9 + pi] = p.second;
    else if (pt == CV::CLKIN && pi >= 0 && pi < 6)
      clkin[pi] = p.second;
    else if (pt == CV::ENABLE && pi >= 0 && pi < 3)
      ena[pi] = p.second;
    else {
      why = "input " + CV::pn2s(p.first) + " in use";
      return false;
    }
  }
  for (auto &p : outs) {
    int pi = CV::pn2pi(p.first);
    if (CV::pn2pt(p.first) != CV::RESULT || pi < 0 || pi >= 74) {
      why = "output " + CV::pn2s(p.first) + " in use";
      return false;
    }
    res[pi] = p.second;
  }

  // ---- configuration ----
  Settings S = read_settings(cv, pos);
  Config c;
  if (!parse_config(S, c, why))
    return false;
  const int nslots = c.mode == TWO ? 2 : 1;
  for (int m = 0; m < nslots; m++) {
    bool u = false;
    for (int op = 0; op < 2; op++)
      for (int i = 0; i < operand_width(c.mode, op); i++)
        u |= din[operand_pin(c.mode, m, op, i)] >= 0;
    for (int k = 0; k < 74; k++)
      u |= result_index(c.mode, m, k) >= 0 && res[result_index(c.mode, m, k)] >= 0;
    c.m[m].used = u;
  }
  // Every routed pin must be one the model reads.
  {
    bool want[DATA_PINS] = {};
    for (int m = 0; m < nslots; m++)
      if (c.m[m].used)
        for (int op = 0; op < 2; op++)
          for (int i = 0; i < operand_width(c.mode, op); i++)
            want[operand_pin(c.mode, m, op, i)] = true;
    for (int p = 0; p < DATA_PINS; p++)
      if (din[p] >= 0 && !want[p]) {
        why = "DATAIN." + std::to_string(p / 9) + "." + std::to_string(p % 9) + " routed but not an operand bit";
        return false;
      }
    const int pw = cell_product_width(c.mode);
    for (int r = 0; r < 74; r++) {
      if (res[r] < 0)
        continue;
      bool ok = false;
      for (int m = 0; m < nslots; m++)
        for (int k = 0; k < pw; k++)
          ok |= result_index(c.mode, m, k) == r;
      if (!ok) {
        why = "RESULT." + std::to_string(r) + " routed beyond the cell's product width";
        return false;
      }
    }
    for (int k = 0; k < 3; k++) {
      bool u = c.slot_used(k);
      if ((clkin[k] >= 0 || clkin[k + 3] >= 0 || ena[k] >= 0) && !u) {
        why = "clock slot " + std::to_string(k) + " routed but used by no register";
        return false;
      }
      if (u && (c.slot[k].gout ? clkin[k + 3] : clkin[k]) < 0) {
        why = "clock slot " + std::to_string(k) + " used without a clock";
        return false;
      }
      if (u && (c.slot[k].gout ? clkin[k] : clkin[k + 3]) >= 0) {
        why = "clock slot " + std::to_string(k) + ": both clock inputs routed";
        return false;
      }
    }
  }
  std::set<Key> free;
  Settings canon = encode_config(c, &free);
  std::vector<std::pair<Key, uint64_t>> hints;
  for (auto &e : S) {
    uint64_t want = canon.count(e.first) ? canon[e.first] : e.second;
    if (e.second == want)
      continue;
    if (free.count(e.first)) {
      hints.push_back(e);
      continue;
    }
    why = key_text(e.first) + " = " + value_text(e.first, e.second) + " (model: " + value_text(e.first, want) + ")";
    return false;
  }

  // ---- operand sources ----
  auto src = [&](int pin) {
    Src s;
    if (din[pin] >= 0) {
      s.net = din[pin];
      s.inv = c.data_inv[pin];
    } else
      s.net = c.data_inv[pin] ? LNetlist::C0 : LNetlist::C1; // unrouted reads 1
    return s;
  };
  if (c.mode == TWO)
    for (int m = 0; m < 2; m++) {
      if (!c.m[m].used)
        continue;
      Src y18 = src(operand_pin(c.mode, m, 1, 18)), y17 = src(operand_pin(c.mode, m, 1, 17));
      Src want = c.m[m].ys ? y17 : Src{LNetlist::C0, false};
      if (!(y18 == want)) {
        why = "slot " + std::to_string(m) + ": Y[18] is neither the sign of an 18-bit Y nor 0";
        return false;
      }
    }

  // ---- cells ----
  PackedBlock &B = out.block;
  B.name = base;
  B.type = "DSP";
  std::map<int32_t, int32_t> notq; // net -> NOT output (one per block and net)
  auto inverted = [&](int32_t net, const std::string &role) -> int32_t {
    if (net == LNetlist::C0 || net == LNetlist::C1)
      return net ^ 1;
    auto it = notq.find(net);
    if (it != notq.end())
      return it->second;
    std::string nm = base + "." + role;
    int32_t q = NL.add_net(nm);
    auto &cell = NL.add_cell(nm + ".not", "MISTRAL_NOT");
    cell.conn("A", net);
    cell.conn("Q", q, true);
    B.roles.push_back({role, nm + ".not"});
    notq[net] = q;
    return q;
  };
  auto value = [&](const Src &s, const std::string &role) { return s.inv ? inverted(s.net, role) : s.net; };
  int32_t clk_net[3] = {-1, -1, -1}, ena_net[3] = {-1, -1, -1};
  for (int k = 0; k < 3; k++) {
    if (!c.slot_used(k))
      continue;
    const Slot &sl = c.slot[k];
    int32_t cn = sl.gout ? clkin[k + 3] : clkin[k];
    clk_net[k] = sl.clk_inv ? inverted(cn, "clk" + std::to_string(k) + ".inv") : cn;
    int32_t en = sl.en_force ? LNetlist::C1 : ena[k] >= 0 ? ena[k] : LNetlist::C1; // unrouted reads 1
    ena_net[k] = sl.en_inv && !sl.en_force ? inverted(en, "ena" + std::to_string(k) + ".inv") : en;
  }
  auto ff = [&](const std::string &role, int32_t d, int32_t q, int slot) {
    auto &f = NL.add_cell(base + "." + role, "MISTRAL_FF");
    f.conn("DATAIN", d);
    f.conn("CLK", clk_net[slot]);
    f.conn("ENA", ena_net[slot]);
    f.conn("ACLR", LNetlist::C1);
    f.conn("SCLR", LNetlist::C0);
    f.conn("SLOAD", LNetlist::C0);
    f.conn("SDATA", LNetlist::C0);
    f.conn("Q", q, true);
    B.roles.push_back({role, base + "." + role});
  };
  static const char *const slot_role[2] = {"m0", "m1"};
  for (int m = 0; m < nslots; m++) {
    const Mul &u = c.m[m];
    if (!u.used)
      continue;
    std::string sr = c.mode == ONE27 ? "m27" : slot_role[m];
    std::string mn = base + "." + sr;
    const int w = c.mode == TWO ? 18 : 27;
    // Operand nets as the cell sees them.
    std::vector<int32_t> opnet[2];
    for (int op = 0; op < 2; op++) {
      const Reg &r = op ? u.y : u.x;
      std::map<Src, int32_t> regd; // source -> register output
      int ninv = 0;
      for (int i = 0; i < w; i++) {
        Src s = src(operand_pin(c.mode, m, op, i));
        std::string pr = sr + (op ? ".b." : ".a.") + std::to_string(i);
        if (!r.on || s.net == LNetlist::C0) { // a register on a constant 0 stays 0 (registers power up 0)
          opnet[op].push_back(value(s, sr + (op ? ".bi" : ".ai") + std::to_string(ninv++)));
          continue;
        }
        auto it = regd.find(s);
        if (it == regd.end()) {
          int32_t d = value(s, sr + (op ? ".bi" : ".ai") + std::to_string(ninv++));
          int32_t q = NL.add_net(base + "." + pr + ".q");
          ff(pr, d, q, r.slot);
          it = regd.emplace(s, q).first;
        }
        opnet[op].push_back(it->second);
      }
    }
    // Product nets.
    const int pw = cell_product_width(c.mode);
    std::vector<int32_t> pnet(size_t(pw), -1);
    for (int k = 0; k < pw; k++) {
      int32_t rn = res[result_index(c.mode, m, k)];
      if (c.out.on || rn < 0)
        pnet[size_t(k)] = NL.add_net(mn + ".p" + std::to_string(k));
      else
        pnet[size_t(k)] = rn;
      if (c.out.on && rn >= 0)
        ff(sr + ".y." + std::to_string(k), pnet[size_t(k)], rn, c.out.slot);
    }
    auto &cell = NL.add_cell(mn, c.mode == TWO ? "MISTRAL_MUL18X18" : "MISTRAL_MUL27X27");
    cell.param_bits("A_SIGNED", u.xs, 32);
    cell.param_bits("B_SIGNED", u.ys, 32);
    for (int i = 0; i < w; i++)
      cell.conn("A", opnet[0][size_t(i)], false, i);
    for (int i = 0; i < w; i++)
      cell.conn("B", opnet[1][size_t(i)], false, i);
    for (int k = 0; k < pw; k++)
      cell.conn("Y", pnet[size_t(k)], true, k);
    B.roles.insert(B.roles.begin(), {sr, mn});
  }
  // Mults first, in slot order.
  std::stable_sort(B.roles.begin(), B.roles.end(), [](const auto &a, const auto &b) {
    auto rank = [](const std::string &r) { return r == "m0" ? 0 : r == "m1" ? 1 : r == "m27" ? 0 : 2; };
    return rank(a.first) < rank(b.first);
  });
  for (auto &h : hints) {
    B.roles.push_back({"x.h." + key_text(h.first), value_text(h.first, h.second)});
    out.hints.push_back("x.h." + key_text(h.first));
  }
  out.place.obj = base;
  out.place.placed = true;
  out.place.site = Site{CV::DSP, X, Y, 0};
  return true;
}

} // namespace dsp
} // namespace qcv
