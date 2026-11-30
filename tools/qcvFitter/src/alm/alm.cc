// ALM and LAB legality. Rules and sources: docs/alm.md.
#include "alm/alm.h"
#include "blocks/mlab/mlab_legal.h"

#include <algorithm>

namespace qcv::alm {

const char *const pin_names[NPIN] = {"A", "B", "C", "D", "E0", "F0", "E1", "F1"};

namespace {
int g_ext_inputs = 46;
}
int default_ext_inputs() { return g_ext_inputs; }
void set_default_ext_inputs(int n) { g_ext_inputs = n; }
namespace {
bool g_local_drives = false;
}
bool local_drives_only() { return g_local_drives; }
void set_local_drives_only(bool on) { g_local_drives = on; }

uint32_t lut_support(uint64_t mask, int n) {
  uint32_t s = 0;
  int size = 1 << n;
  for (int i = 0; i < n; i++)
    for (int v = 0; v < size; v++)
      if (!(v >> i & 1) && ((mask >> v) & 1) != ((mask >> (v | 1 << i)) & 1)) {
        s |= 1u << i;
        break;
      }
  return s;
}

namespace {

// Pin bit masks; bits 8 and 9 are the virtual feedback inputs of the halves.
constexpr uint16_t bit(int p) { return uint16_t(1u << p); }
constexpr uint16_t FB_BIT[2] = {1u << 8, 1u << 9};
constexpr int P_PIN[2] = {PC, PD}, E_PIN[2] = {PE0, PE1}, F_PIN[2] = {PF0, PF1};

uint16_t ta_bits(int h, HalfMode m) {
  switch (m) {
  case HalfMode::FB: return FB_BIT[h];
  case HalfMode::PE:
  case HalfMode::PFB: return bit(P_PIN[1 - h]);
  default: return bit(E_PIN[h]);
  }
}

// Pins a LUT half's function may read in mode m (the other half in mode mo).
uint16_t lut_bits(int h, HalfMode m, HalfMode mo) {
  uint16_t b = bit(PA) | bit(PB) | bit(P_PIN[h]) | bit(F_PIN[h]);
  switch (m) {
  case HalfMode::FB: return b | FB_BIT[h];
  case HalfMode::PE: return b | bit(P_PIN[1 - h]) | bit(E_PIN[h]) | ta_bits(1 - h, mo);
  case HalfMode::PFB: return b | bit(P_PIN[1 - h]) | FB_BIT[h] | ta_bits(1 - h, mo);
  default: return b | bit(E_PIN[h]);
  }
}

struct Use {
  Net net;
  uint16_t allowed;
};

struct PinSolver {
  std::vector<Use> uses;
  std::array<Net, NPIN> pin;
  bool link = false; // LUT6 driving both halves: E0 = E1, F0 = F1

  bool place(int p, Net n, int &undo) {
    if (pin[p] == n)
      return true;
    if (pin[p] != NO_NET)
      return false;
    pin[p] = n;
    undo |= 1 << p;
    return true;
  }
  bool dfs(size_t i) {
    if (i == uses.size())
      return true;
    const Use &u = uses[i];
    // Reuse a pin that already carries the net first.
    for (int pass = 0; pass < 2; pass++)
      for (int p = 0; p < NPIN; p++) {
        if (!(u.allowed >> p & 1))
          continue;
        if ((pass == 0) != (pin[p] == u.net))
          continue;
        int undo = 0;
        bool ok = place(p, u.net, undo);
        if (ok && link && (p == PE0 || p == PF0))
          ok = place(p == PE0 ? PE1 : PF1, u.net, undo);
        if (ok && dfs(i + 1))
          return true;
        for (int q = 0; q < NPIN; q++)
          if (undo >> q & 1)
            pin[q] = NO_NET;
      }
    return false;
  }
  bool solve() {
    pin.fill(NO_NET);
    std::sort(uses.begin(), uses.end(), [](const Use &a, const Use &b) {
      int ca = __builtin_popcount(a.allowed), cb = __builtin_popcount(b.allowed);
      return ca != cb ? ca < cb : a.net < b.net;
    });
    uses.erase(std::unique(uses.begin(), uses.end(),
                           [](const Use &a, const Use &b) { return a.net == b.net && a.allowed == b.allowed; }),
               uses.end());
    return dfs(0);
  }
};

// Adds the uses of one function: each net of `in` on a pin of `allowed`.
// FEEDBACK needs the half's feedback bit and no pin. Returns false if impossible.
bool add_uses(std::vector<Use> &uses, const std::vector<Net> &in, uint16_t allowed, int h) {
  for (Net n : in) {
    if (n == FEEDBACK) {
      if (!(allowed & FB_BIT[h]))
        return false;
      continue;
    }
    if (n == NO_NET)
      continue;
    uses.push_back({n, uint16_t(allowed & 0xff)});
  }
  return true;
}

struct SyncChoice {
  bool se = false, so = false;
  bool clr = false;
  Sig sclr;
  uint8_t sl = SLOAD_ANY;
  Sig sload;
};

// Chooses xSLOAD_EN / !xSCLR_DIS for one half. Semantics (qfit decode.cc,
// calibrated): a register is cleared when !xSCLR_DIS && (xSLOAD_EN || packed);
// a register not fed from the pin loads the pin data when xSLOAD_EN and the
// LAB's SLOAD line is active.
bool choose_sync(const AlmReq &req, int h, SyncChoice &out, std::string &why) {
  bool found = false;
  for (int k = 0; k < 4; k++) {
    SyncChoice c;
    c.se = k >> 1;
    c.so = k & 1;
    bool ok = true;
    for (int f = 0; f < 2 && ok; f++) {
      const RegReq &r = req.r[h * 2 + f];
      if (!r.used)
        continue;
      bool cleared = c.so && (c.se || r.pin);
      if (cleared != !r.ctl.sclr.none()) {
        ok = false;
        break;
      }
      if (cleared) {
        if (c.clr && c.sclr != r.ctl.sclr)
          ok = false;
        c.clr = true;
        c.sclr = r.ctl.sclr;
      }
      if (!r.ctl.sload.none()) {
        if (r.pin) {
          if (r.d != r.sdata)
            ok = false; // a packed register always takes the pin; loading other data is impossible
        } else if (!c.se) {
          ok = false;
        } else {
          if (c.sl == SLOAD_MUST_NONE || (c.sl == SLOAD_SIG && c.sload != r.ctl.sload))
            ok = false;
          c.sl = SLOAD_SIG;
          c.sload = r.ctl.sload;
        }
      } else if (!r.pin && c.se) {
        if (c.sl == SLOAD_SIG)
          ok = false;
        c.sl = SLOAD_MUST_NONE;
      }
    }
    if (!ok)
      continue;
    // Prefer choices that constrain the LAB least.
    auto rank = [](const SyncChoice &s) { return s.sl == SLOAD_MUST_NONE ? 2 : s.sl == SLOAD_SIG ? 1 : 0; };
    if (!found || rank(c) < rank(out)) {
      out = c;
      found = true;
    }
  }
  if (!found)
    why = std::string("sync clear/load of the ") + (h ? "bottom" : "top") +
          " half's registers cannot be set (xSCLR_DIS/xSLOAD_EN are per half)";
  return found;
}

template <class T> void add_unique(std::vector<T> &v, const T &x) {
  if (std::find(v.begin(), v.end(), x) == v.end())
    v.push_back(x);
}

} // namespace

bool check_alm(const AlmReq &req, AlmResult &res) {
  res = AlmResult();
  res.pin.fill(NO_NET);
  auto fail = [&](const std::string &w) {
    res.ok = false;
    res.why = w;
    return false;
  };
  bool lut6 = req.topo == AlmReq::LUT6;

  // Registers: data sources, outputs, shared controls.
  Net pind[2] = {NO_NET, NO_NET};
  for (int h = 0; h < 2; h++) {
    bool has_fn = lut6 ? (h == 0 || req.lut6_bottom)
                       : (req.h[h].kind == HalfKind::LUT || req.h[h].kind == HalfKind::ARITH ||
                          req.h[h].kind == HalfKind::MLAB);
    bool pd_set = false;
    for (int f = 0; f < 2; f++) {
      const RegReq &r = req.r[h * 2 + f];
      if (!r.used)
        continue;
      if (!r.pin && !has_fn)
        return fail("register fed from an empty half");
      Net d[2] = {r.pin ? r.d : NO_NET, r.ctl.sload.none() ? NO_NET : r.sdata};
      for (int k = 0; k < 2; k++) {
        if (k == 0 && !r.pin)
          continue;
        if (k == 1 && r.ctl.sload.none())
          continue;
        if (d[k] == NO_NET)
          return fail("pin-path register data missing");
        if (pd_set && pind[h] != d[k])
          return fail(std::string("two different pin-path data nets in the ") + (h ? "bottom" : "top") +
                      " half (one xEF_SEL per half)");
        pind[h] = d[k];
        pd_set = true;
      }
    }
    const RegReq &r0 = req.r[h * 2], &r1 = req.r[h * 2 + 1];
    uint8_t comb = lut6 ? (h == 0 ? req.h[0].out : (req.lut6_bottom ? req.h[1].out : OUT_NONE)) : req.h[h].out;
    if (r0.used && r0.q != OUT_NONE && r1.used && r1.q != OUT_NONE && comb == OUT_GLOBAL)
      return fail("half needs three outputs to general routing (FFx0, FFx1 and the LUT)");
    if (r0.used && r1.used && r0.ctl.aclr != r1.ctl.aclr)
      return fail("registers of one half need different async clears (xCLR_SEL is per half)");
  }
  // xCLR_SEL pairs registers per half (Mistral, nextpnr) or like xCLK_SEL
  // (K6's assumption); neither is calibrated, so all registers of an ALM
  // share their async clear, which is right under both (docs/flow.md).
  for (int i = 0; i < 4 && req.aclr_shared; i++)
    for (int j = i + 1; j < 4; j++)
      if (req.r[i].used && req.r[j].used && req.r[i].ctl.aclr != req.r[j].ctl.aclr)
        return fail("registers of one ALM need different async clears (xCLR_SEL pairing not calibrated)");
  // xCLK_SEL: TCLK_SEL drives t.ff0 and b.ff1, BCLK_SEL t.ff1 and b.ff0.
  static const int group[2][2] = {{0, 3}, {1, 2}};
  for (auto &g : group) {
    const RegReq &a = req.r[g[0]], &b = req.r[g[1]];
    if (a.used && b.used && (a.ctl.clk != b.ctl.clk || a.ctl.ena != b.ctl.ena))
      return fail("t.ff" + std::to_string(g[0]) + "/b.ff" + std::to_string(g[1] - 2) +
                  " share a clock line but need different clock/enable");
  }
  SyncChoice sc[2];
  for (int h = 0; h < 2; h++)
    if (!choose_sync(req, h, sc[h], res.why))
      return false;
  if (sc[0].clr && sc[1].clr && sc[0].sclr != sc[1].sclr)
    return fail("two different synchronous clears (one SCLR line per LAB)");
  if ((sc[0].sl == SLOAD_SIG && sc[1].sl == SLOAD_MUST_NONE) || (sc[1].sl == SLOAD_SIG && sc[0].sl == SLOAD_MUST_NONE) ||
      (sc[0].sl == SLOAD_SIG && sc[1].sl == SLOAD_SIG && sc[0].sload != sc[1].sload))
    return fail("conflicting synchronous loads (one SLOAD line per LAB)");

  // Functions and pins.
  bool found = false;
  if (req.mlab) {
    if (!mlab::check_alm(req, pind, res)) // B2: docs/mlab.md section 5
      return false;
    found = true;
  } else if (lut6) {
    if (req.h[0].kind != HalfKind::LUT)
      return fail("LUT6 topology without a LUT");
    if (req.h[1].kind != HalfKind::EMPTY)
      return fail("LUT6 uses both halves' LUT masks");
    PinSolver ps;
    ps.link = req.lut6_bottom;
    uint16_t a = bit(PA) | bit(PB) | bit(PC) | bit(PD) | bit(PE0) | bit(PF0);
    add_uses(ps.uses, req.h[0].in0, a, 0);
    for (int h = 0; h < 2; h++)
      if (pind[h] != NO_NET)
        ps.uses.push_back({pind[h], uint16_t(h ? bit(PE1) | bit(PF0) : bit(PE0) | bit(PF1))});
    if (ps.solve()) {
      found = true;
      res.mode[0] = res.mode[1] = HalfMode::PE;
      res.pin = ps.pin;
    }
    if (!found)
      return fail("6-LUT inputs and register pin data do not fit the 8 pins");
  } else {
    HalfKind k0 = req.h[0].kind, k1 = req.h[1].kind;
    bool arith = k0 == HalfKind::ARITH || k1 == HalfKind::ARITH;
    if (arith && (k0 == HalfKind::LUT || k1 == HalfKind::LUT))
      return fail("adder and LUT halves in one ALM (ARITH_SEL is per ALM)");
    if (req.share && !arith)
      return fail("shared arithmetic without adders");
    std::vector<HalfMode> cand[2];
    for (int h = 0; h < 2; h++) {
      const HalfReq &H = req.h[h];
      if (H.mode != HalfMode::ANY)
        cand[h] = {H.mode};
      else if (H.kind == HalfKind::ARITH)
        cand[h] = {HalfMode::E, HalfMode::PE};
      else
        cand[h] = {HalfMode::E};
    }
    for (HalfMode m0 : cand[0]) {
      for (HalfMode m1 : cand[1]) {
        HalfMode m[2] = {m0, m1};
        PinSolver ps;
        bool ok = true;
        for (int h = 0; h < 2 && ok; h++) {
          const HalfReq &H = req.h[h];
          if (H.kind == HalfKind::LUT) {
            ok = add_uses(ps.uses, H.in0, lut_bits(h, m[h], m[1 - h]), h);
          } else if (H.kind == HalfKind::ARITH) {
            uint16_t base = bit(PA) | bit(PB) | bit(P_PIN[h]);
            uint16_t a0 = base | ta_bits(h, m[h]);
            uint16_t a1 = req.share ? a0 : uint16_t(base | bit(F_PIN[h]));
            ok = add_uses(ps.uses, H.in0, a0, h) && add_uses(ps.uses, H.in1, a1, h);
          }
        }
        if (!ok)
          continue;
        for (int h = 0; h < 2; h++)
          if (pind[h] != NO_NET)
            ps.uses.push_back({pind[h], uint16_t(h ? bit(PE1) | bit(PF0) : bit(PE0) | bit(PF1))});
        if (ps.solve()) {
          found = true;
          res.mode[0] = m0;
          res.mode[1] = m1;
          res.pin = ps.pin;
          break;
        }
      }
      if (found)
        break;
    }
    if (!found)
      return fail("LUT inputs and register pin data do not fit the 8 pins (A, B shared; C/E0/F0 top, D/E1/F1 bottom)");
  }

  // LAB-facing summary.
  AlmSummary &s = res.sum;
  std::vector<Line> lines;
  for (auto &g : group)
    for (int i : g)
      if (req.r[i].used) {
        add_unique(lines, Line{req.r[i].ctl.clk, req.r[i].ctl.ena});
        break;
      }
  s.nlines = uint8_t(lines.size());
  for (size_t i = 0; i < lines.size(); i++)
    s.line[i] = lines[i];
  std::vector<Sig> aclr;
  for (int h = 0; h < 2; h++)
    for (int f = 0; f < 2; f++)
      if (req.r[h * 2 + f].used) {
        add_unique(aclr, req.r[h * 2 + f].ctl.aclr);
        break;
      }
  s.naclr = uint8_t(aclr.size());
  for (size_t i = 0; i < aclr.size(); i++)
    s.aclr[i] = aclr[i];
  for (int h = 0; h < 2; h++) {
    res.sload_en[h] = sc[h].se;
    res.sclr_on[h] = sc[h].so;
    if (sc[h].clr) {
      s.has_sclr = true;
      s.sclr = sc[h].sclr;
    }
    if (sc[h].sl == SLOAD_SIG) {
      s.sload_req = SLOAD_SIG; // a MUST_NONE in the other half was rejected above
      s.sload = sc[h].sload;
    } else if (sc[h].sl == SLOAD_MUST_NONE && s.sload_req == SLOAD_ANY) {
      s.sload_req = SLOAD_MUST_NONE;
    }
  }
  s.mlab = req.mlab;
  for (int p = 0; p < NPIN; p++)
    if (res.pin[p] >= 0)
      s.in.push_back(res.pin[p]);
  for (int i = 0; i < 4; i++) {
    const RegCtl &c = req.r[i].ctl;
    if (!req.r[i].used)
      continue;
    for (const Sig *g : {&c.clk, &c.ena, &c.aclr, &c.sclr, &c.sload})
      if (!g->none() && !g->global)
        s.in.push_back(g->net);
  }
  std::sort(s.in.begin(), s.in.end());
  s.in.erase(std::unique(s.in.begin(), s.in.end()), s.in.end());
  if (req.mlab)
    mlab::summarize(req, s); // B2: the write port's clock line and inputs
  s.out = req.drives;
  std::sort(s.out.begin(), s.out.end());
  s.out.erase(std::unique(s.out.begin(), s.out.end()), s.out.end());
  res.ok = true;
  return true;
}

bool trusted_summary(const AlmReq &req, AlmSummary &sum) {
  AlmReq r = req;
  if (r.topo == AlmReq::LUT6)
    r.lut6_bottom = true; // a bottom register may take the 6-LUT's output
  std::vector<Net> in;
  for (int h = 0; h < 2; h++) {
    r.h[h].out = OUT_NONE; // which output port carries what is the decoded mode's business
    for (auto *v : {&r.h[h].in0, &r.h[h].in1}) {
      for (Net n : *v)
        if (n >= 0)
          in.push_back(n);
      v->clear();
    }
  }
  for (int i = 0; i < 4; i++)
    if (r.r[i].used)
      for (Net n : {r.r[i].d, r.r[i].sdata})
        if (n >= 0)
          in.push_back(n);
  AlmResult res;
  if (!check_alm(r, res))
    return false;
  sum = res.sum;
  sum.in.insert(sum.in.end(), in.begin(), in.end());
  std::sort(sum.in.begin(), sum.in.end());
  sum.in.erase(std::unique(sum.in.begin(), sum.in.end()), sum.in.end());
  return true;
}

// ---------------------------------------------------------------- LAB control lines

std::string control_feasible(const std::vector<Line> &lines, const std::vector<Sig> &aclr, const Sig *sclr,
                             const Sig *sload, int *datain_used) {
  if (lines.size() > 3)
    return "more than 3 distinct clock/enable pairs (CLK0..2 with EN0..2)";
  std::vector<Sig> clks; // distinct clock nets (inversion is per line)
  for (const Line &l : lines)
    if (!l.clk.none()) {
      bool seen = false;
      for (const Sig &c : clks)
        seen |= c.net == l.clk.net;
      if (!seen)
        clks.push_back(l.clk);
    }
  if (clks.size() > 2)
    return "more than 2 distinct clocks (CLKA, CLKB)";
  if (aclr.size() > 2)
    return "more than 2 distinct async clears (ACLR0, ACLR1; 'none' takes one)";
  static const int en_din[3] = {2, 3, 0};
  Net din[4];
  auto put = [&](int i, Net n, int &undo) {
    if (din[i] == n)
      return true;
    if (din[i] != NO_NET)
      return false;
    din[i] = n;
    undo |= 1 << i;
    return true;
  };
  auto unput = [&](int undo) {
    for (int i = 0; i < 4; i++)
      if (undo >> i & 1)
        din[i] = NO_NET;
  };
  int perm[3] = {0, 1, 2};
  for (int cab = 0; cab < 2; cab++) {
    if (cab == 1 && clks.empty())
      break;
    for (int i = 0; i < 4; i++)
      din[i] = NO_NET;
    int u0 = 0;
    bool ok = true;
    for (size_t i = 0; i < clks.size(); i++) {
      int ab = int(i) ^ cab; // CLKA <- CLKIN0 or DATAIN0, CLKB <- CLKIN1 or DATAIN1
      if (!clks[i].global && !put(ab, clks[i].net, u0))
        ok = false;
    }
    if (!ok)
      continue;
    std::sort(perm, perm + 3);
    do {
      int u1 = 0;
      bool ok1 = true;
      for (size_t i = 0; i < lines.size() && ok1; i++)
        if (!lines[i].ena.none())
          ok1 = put(en_din[perm[i]], lines[i].ena.net, u1);
      if (ok1) {
        for (int ap = 0; ap < 2; ap++) {
          int u2 = 0;
          bool ok2 = true;
          for (size_t i = 0; i < aclr.size() && ok2; i++) {
            int line = int(i) ^ ap;
            if (!aclr[i].none() && !aclr[i].global)
              ok2 = put(line == 0 ? 3 : 2, aclr[i].net, u2);
          }
          if (ok2) {
            for (int sp = 0; sp < 2; sp++) {
              int u3 = 0;
              bool ok3 = !sclr || sclr->none() || put(sp ? 1 : 3, sclr->net, u3);
              if (ok3) {
                for (int lp = 0; lp < 2; lp++) {
                  int u4 = 0;
                  bool ok4 = !sload || sload->none() || put(lp ? 1 : 2, sload->net, u4);
                  if (ok4) {
                    if (datain_used) {
                      *datain_used = 0;
                      for (int i = 0; i < 4; i++)
                        *datain_used += din[i] != NO_NET;
                    }
                    return "";
                  }
                  unput(u4);
                }
              }
              unput(u3);
            }
          }
          unput(u2);
        }
      }
      unput(u1);
    } while (std::next_permutation(perm, perm + 3));
    unput(u0);
  }
  return "control signals do not fit the 4 DATAIN lines (clock, enable, clear and load sources)";
}

// ---------------------------------------------------------------- LabState

template <class T> bool LabState::inc(Counted<T> &v, const T &x) {
  for (auto &p : v)
    if (p.first == x) {
      p.second++;
      return false;
    }
  v.emplace_back(x, 1);
  return true;
}

template <class T> bool LabState::dec(Counted<T> &v, const T &x) {
  for (size_t i = 0; i < v.size(); i++)
    if (v[i].first == x) {
      if (--v[i].second == 0) {
        v[i] = v.back();
        v.pop_back();
        return true;
      }
      return false;
    }
  return false;
}

namespace {
template <class T> int count_of(const std::vector<std::pair<T, int>> &v, const T &x) {
  for (auto &p : v)
    if (p.first == x)
      return p.second;
  return 0;
}
} // namespace

void LabState::add(const AlmSummary &s) {
  n_alms_++;
  if (s.mlab) {
    n_mlab_++;
    inc(groups_, s.group);
  }
  for (int i = 0; i < s.nlines; i++)
    ctl_dirty_ |= inc(lines_, s.line[i]);
  for (int i = 0; i < s.naclr; i++)
    ctl_dirty_ |= inc(aclr_, s.aclr[i]);
  if (s.has_sclr)
    ctl_dirty_ |= inc(sclr_, s.sclr);
  if (s.sload_req == SLOAD_SIG)
    ctl_dirty_ |= inc(sload_, s.sload);
  else if (s.sload_req == SLOAD_MUST_NONE)
    sload_none_++;
  for (Net n : s.in)
    if (inc(in_, n) && !count_of(out_, n))
      n_ext_++;
  for (Net n : s.out)
    if (inc(out_, n) && count_of(in_, n))
      n_ext_--;
}

void LabState::remove(const AlmSummary &s) {
  n_alms_--;
  if (s.mlab) {
    n_mlab_--;
    dec(groups_, s.group);
  }
  for (int i = 0; i < s.nlines; i++)
    ctl_dirty_ |= dec(lines_, s.line[i]);
  for (int i = 0; i < s.naclr; i++)
    ctl_dirty_ |= dec(aclr_, s.aclr[i]);
  if (s.has_sclr)
    ctl_dirty_ |= dec(sclr_, s.sclr);
  if (s.sload_req == SLOAD_SIG)
    ctl_dirty_ |= dec(sload_, s.sload);
  else if (s.sload_req == SLOAD_MUST_NONE)
    sload_none_--;
  for (Net n : s.out)
    if (dec(out_, n) && count_of(in_, n))
      n_ext_++;
  for (Net n : s.in)
    if (dec(in_, n) && !count_of(out_, n))
      n_ext_--;
}

bool LabState::try_add(const AlmSummary &s) {
  add(s);
  if (legal())
    return true;
  remove(s);
  return false;
}

std::string LabState::why() const {
  if (n_alms_ > lim_.alms)
    return "more than " + std::to_string(lim_.alms) + " ALMs";
  if (n_mlab_) {
    if (!mlab_tile_)
      return "MLAB memory in a LAB that is not MLAB-capable";
    if (n_mlab_ != n_alms_)
      return "MLAB memory LAB also holds logic ALMs";
    if (groups_.size() > 1)
      return "two MLAB memories in one LAB";
  }
  if (n_ext_ > lim_.ext_inputs)
    return std::to_string(n_ext_) + " external inputs, more than the " + std::to_string(lim_.ext_inputs) +
           " TD lines of a LAB";
  if (ctl_dirty_) {
    ctl_dirty_ = false;
    ctl_din_ = 0;
    if (sclr_.size() > 1)
      ctl_why_ = "more than one synchronous clear";
    else if (sload_.size() > 1)
      ctl_why_ = "more than one synchronous load";
    else {
      std::vector<Line> lines;
      for (auto &p : lines_)
        lines.push_back(p.first);
      std::vector<Sig> aclr;
      for (auto &p : aclr_)
        aclr.push_back(p.first);
      const Sig *sc = sclr_.empty() ? nullptr : &sclr_[0].first;
      const Sig *sl = sload_.empty() ? nullptr : &sload_[0].first;
      ctl_why_ = control_feasible(lines, aclr, sc, sl, &ctl_din_);
    }
  }
  if (!ctl_why_.empty())
    return ctl_why_;
  if (sload_none_ && !sload_.empty())
    return "a synchronous load in a LAB whose comb-fed registers use xSLOAD_EN only to enable their clear";
  return "";
}

int LabState::datain_used() const {
  why();
  return ctl_din_;
}

int LabState::n_clk_nets() const {
  std::vector<Net> v;
  for (auto &p : lines_)
    if (!p.first.clk.none())
      add_unique(v, p.first.clk.net);
  return int(v.size());
}

int LabState::n_enables() const {
  std::vector<Sig> v;
  for (auto &p : lines_)
    if (!p.first.ena.none())
      add_unique(v, p.first.ena);
  return int(v.size());
}

int LabState::n_aclr() const {
  int n = 0;
  for (auto &p : aclr_)
    n += !p.first.none();
  return n;
}

} // namespace qcv::alm
