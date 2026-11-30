#include "blocks/pll/pll.h"
#include "asm/asm.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <tuple>

namespace qcv {
namespace pll {

const int AUX_X = 0, AUX_Y = 73;

namespace {

const double TWO32 = 4294967296.0;

std::string fmt(const char *f, double v) {
  char b[64];
  snprintf(b, sizeof b, f, v);
  return b;
}

bool is_bits(const std::string &v) {
  if (v.empty())
    return false;
  for (char c : v)
    if (c != '0' && c != '1' && c != 'x' && c != 'z')
      return false;
  return true;
}

// A text parameter: Yosys writes some strings as bit strings of their ASCII
// (MSB first, 8 bits per character).
std::string text_of(const std::string &v) {
  if (!is_bits(v) || v.size() % 8)
    return v;
  std::string s;
  for (size_t i = 0; i < v.size(); i += 8) {
    int c = 0;
    for (size_t j = 0; j < 8; j++)
      c = c * 2 + (v[i + j] == '1');
    if (c)
      s += char(c);
  }
  return s;
}

bool int_of(const std::string &v, long &out) {
  if (is_bits(v)) {
    out = 0;
    for (char c : v)
      out = out * 2 + (c == '1');
    return true;
  }
  char *e = nullptr;
  out = strtol(v.c_str(), &e, 10);
  return e && e != v.c_str() && *e == 0;
}

// "<number> <unit>" -> value in `unit_scale` units (MHz or ps).
bool quantity(const std::string &txt, bool freq, double &out) {
  const char *s = txt.c_str();
  char *e = nullptr;
  double v = strtod(s, &e);
  if (!e || e == s)
    return false;
  std::string unit(e);
  unit.erase(0, unit.find_first_not_of(' '));
  unit.erase(unit.find_last_not_of(' ') + 1);
  if (freq) {
    if (unit == "MHz" || unit.empty())
      out = v;
    else if (unit == "GHz")
      out = v * 1e3;
    else if (unit == "kHz" || unit == "KHz")
      out = v * 1e-3;
    else if (unit == "Hz")
      out = v * 1e-6;
    else
      return false;
  } else {
    if (unit == "ps" || unit.empty())
      out = v;
    else if (unit == "ns")
      out = v * 1e3;
    else
      return false;
  }
  return true;
}

// Counter for division d with a duty cycle (percent). False if not realisable.
bool make_counter(int d, double duty, Counter &c) {
  c = Counter();
  if (d < 1 || d > 512)
    return false;
  if (d == 1) {
    // Bypassed: the VCO's own duty cycle. hi/lo written as 256 (0), as Quartus
    // does for a bypassed N counter.
    if (std::fabs(duty - 50) > 1e-9)
      return false;
    c.bypass = true;
    c.hi = c.lo = 256;
    return true;
  }
  double h = duty * d / 100.0;
  double hr = std::round(h);
  if (std::fabs(h - hr) < 1e-9) {
    c.hi = int(hr);
    c.lo = d - c.hi;
    c.odd = false;
  } else if (std::fabs(h - (std::floor(h) + 0.5)) < 1e-9) {
    // Half a VCO cycle more: the odd-division duty correction.
    c.hi = int(std::floor(h)) + 1;
    c.lo = d - c.hi;
    c.odd = true;
  } else
    return false;
  return c.hi >= 1 && c.lo >= 1 && c.hi <= 256 && c.lo <= 256;
}

// N or M counter for a division: 50 % duty, odd divisions with the odd flag.
Counter div_counter(int d) {
  Counter c;
  if (d == 1) {
    c.bypass = true;
    c.hi = c.lo = 256;
    return c;
  }
  c.hi = (d + 1) / 2;
  c.lo = d / 2;
  c.odd = d % 2;
  return c;
}

// Quartus's fractional value for this frequency plan (docs/pll.md): the VCO
// target one 1e-6 MHz below the exact value, K rounded down. Fitted to the
// one fractional sample (fdtd2d: K = 0xe8f5c239 for 50 MHz -> 445.5 MHz).
void frac_mk(double vco, double fref, int n, int &m, uint32_t &k) {
  double t = (vco - 1e-6) * n / fref;
  m = int(std::floor(t));
  double f = (t - m) * TWO32;
  double fk = std::floor(f);
  if (fk >= TWO32)
    fk = TWO32 - 1;
  k = uint32_t(fk);
}

double period_ps(double mhz) { return 1e6 / mhz; }

// Phase (ps) in VCO eighths, normalised into one output period.
bool phase_steps(double phase, double vco, int c, int &prst, int &phmux, double &achieved) {
  double tout = period_ps(vco) * c;
  double p = std::fmod(phase, tout);
  if (p < 0)
    p += tout;
  double tv = period_ps(vco);
  long steps = std::lround(p / tv * 8.0);
  prst = int(1 + steps / 8);
  phmux = int(steps % 8);
  achieved = (steps / 8.0) * tv;
  if (prst > 256)
    return false;
  double err = std::fabs(achieved - p);
  err = std::min(err, std::fabs(tout - err));
  return err <= PHASE_TOL;
}

std::string get(const std::map<std::string, std::string> &m, const std::string &k) {
  auto it = m.find(k);
  return it == m.end() ? std::string() : it->second;
}

} // namespace

double Config::vco() const {
  double mt = m.div() + (fractional ? double(k) / TWO32 : 0.0);
  return fref * mt / n.div();
}

std::string parse_request(const std::map<std::string, std::string> &p, Request &rq) {
  rq = Request();
  std::string ref = text_of(get(p, "reference_clock_frequency"));
  if (!quantity(ref, true, rq.fref) || rq.fref <= 0)
    return "reference_clock_frequency '" + ref + "' is not a frequency";
  std::string fr = text_of(get(p, "fractional_vco_multiplier"));
  if (fr != "true" && fr != "false")
    return "fractional_vco_multiplier '" + fr + "' is not true/false";
  rq.fractional = fr == "true";
  std::string om = text_of(get(p, "operation_mode"));
  if (!om.empty())
    rq.mode = om;
  if (rq.mode != "direct" && rq.mode != "normal")
    return "operation_mode '" + rq.mode + "' not supported (direct or normal)";
  long nclk = 1;
  if (p.count("number_of_clocks") && !int_of(p.at("number_of_clocks"), nclk))
    return "number_of_clocks is not a number";
  if (nclk < 1 || nclk > NCOUNT)
    return "number_of_clocks " + std::to_string(nclk) + " out of range 1..9";
  for (long i = 0; i < nclk; i++) {
    OutReq o;
    std::string fk = "output_clock_frequency" + std::to_string(i), pk = "phase_shift" + std::to_string(i),
                dk = "duty_cycle" + std::to_string(i);
    std::string f = text_of(get(p, fk));
    if (!quantity(f, true, o.freq) || o.freq <= 0)
      return fk + " '" + f + "' is not a frequency (a value cut to 32 bits by the synthesis flow? docs/pll.md)";
    std::string ph = p.count(pk) ? text_of(p.at(pk)) : "0 ps";
    if (!quantity(ph, false, o.phase))
      return pk + " '" + ph + "' is not a phase in ps";
    long d = 50;
    if (p.count(dk) && !int_of(p.at(dk), d))
      return dk + " is not a number";
    if (d <= 0 || d >= 100)
      return dk + " " + std::to_string(d) + " out of range";
    o.duty = int(d);
    rq.out.push_back(o);
  }
  // The stub's other parameters (pll_type, pll_subtype) are "General" in every
  // design here; anything else is refused rather than ignored.
  for (const char *k : {"pll_type", "pll_subtype"}) {
    std::string v = text_of(get(p, k));
    if (!v.empty() && v != "General")
      return std::string(k) + " '" + v + "' not supported (General only)";
  }
  return "";
}

std::map<std::string, std::string> request_params(const Request &rq) {
  std::map<std::string, std::string> p;
  double r = rq.fref;
  p["reference_clock_frequency"] = std::fabs(r - std::round(r * 10) / 10) < 1e-9 ? fmt("%.1f MHz", r) : fmt("%.6f MHz", r);
  p["fractional_vco_multiplier"] = rq.fractional ? "true" : "false";
  p["operation_mode"] = rq.mode;
  p["number_of_clocks"] = std::to_string(rq.out.size());
  for (size_t i = 0; i < rq.out.size(); i++) {
    p["output_clock_frequency" + std::to_string(i)] = fmt("%.6f MHz", rq.out[i].freq);
    p["phase_shift" + std::to_string(i)] = std::to_string(std::lround(rq.out[i].phase)) + " ps";
    p["duty_cycle" + std::to_string(i)] = std::to_string(rq.out[i].duty);
  }
  p["pll_type"] = "General";
  p["pll_subtype"] = "General";
  return p;
}

void compute_outputs(Config &cfg) {
  double vco = cfg.vco();
  for (auto &o : cfg.out) {
    int d = o.cnt.div();
    o.freq = vco / d;
    o.phase = ((o.prst - 1) + o.phmux / 8.0) * period_ps(vco);
    o.duty = o.cnt.bypass ? 50.0 : (o.cnt.hi - (o.cnt.odd ? 0.5 : 0.0)) * 100.0 / d;
  }
}

namespace {

// Applies hints to a solved config; checks the request still holds.
std::string apply_hints(const Request &rq, Config &c, const Hints &h) {
  auto num = [&](const std::string &k, long &v) {
    auto it = h.kv.find(k);
    if (it == h.kv.end())
      return false;
    v = strtol(it->second.c_str(), nullptr, 0);
    return true;
  };
  long v;
  if (num("n", v))
    c.n = div_counter(int(v));
  if (num("m", v))
    c.m = div_counter(int(v));
  if (num("k", v)) {
    c.k = uint32_t(strtoull(h.kv.at("k").c_str(), nullptr, 0));
  }
  if (num("cp", v))
    c.cp_current = int(v);
  if (num("bw", v))
    c.bwctrl = int(v);
  for (size_t i = 0; i < c.out.size(); i++) {
    std::string p = "o" + std::to_string(i) + ".";
    if (num(p + "hi", v))
      c.out[i].cnt.hi = int(v);
    if (num(p + "lo", v))
      c.out[i].cnt.lo = int(v);
    if (num(p + "odd", v))
      c.out[i].cnt.odd = v != 0;
    if (num(p + "prst", v))
      c.out[i].prst = int(v);
    if (num(p + "phmux", v))
      c.out[i].phmux = int(v);
  }
  compute_outputs(c);
  double vco = c.vco();
  if (vco < VCO_MIN - 1e-9 || vco > VCO_MAX + 1e-9)
    return "hints put the VCO at " + fmt("%.6f", vco) + " MHz, outside the legal range";
  for (size_t i = 0; i < c.out.size(); i++) {
    const auto &o = c.out[i];
    if (std::fabs(o.freq - rq.out[i].freq) > FREQ_TOL)
      return "hints change output " + std::to_string(i) + " to " + fmt("%.6f", o.freq) + " MHz";
    double tout = period_ps(o.freq);
    double want = std::fmod(rq.out[i].phase, tout);
    if (want < 0)
      want += tout;
    double e = std::fabs(o.phase - want);
    e = std::min(e, std::fabs(tout - e));
    if (e > PHASE_TOL)
      return "hints change the phase of output " + std::to_string(i);
    if (std::fabs(o.duty - rq.out[i].duty) > 1e-6)
      return "hints change the duty cycle of output " + std::to_string(i);
  }
  return "";
}

} // namespace

std::string solve(const Request &rq, const std::vector<int> &counters, Config &cfg, const Hints *hints) {
  if (rq.out.empty())
    return "no output clocks";
  if (rq.out.size() > size_t(NCOUNT))
    return "more than 9 output clocks";
  // Counters: given ones first, then the lowest free.
  std::vector<int> cs(rq.out.size(), -1);
  bool used[NCOUNT] = {};
  for (size_t i = 0; i < rq.out.size() && i < counters.size(); i++)
    if (counters[i] >= 0) {
      if (counters[i] >= NCOUNT || used[counters[i]])
        return "counter C" + std::to_string(counters[i]) + " given twice or out of range";
      cs[i] = counters[i];
      used[counters[i]] = true;
    }
  for (auto &c : cs)
    if (c < 0)
      for (int k = 0; k < NCOUNT; k++)
        if (!used[k]) {
          c = k;
          used[k] = true;
          break;
        }

  // Search: the VCO is a common multiple of the outputs; then N (and M, K).
  bool found = false;
  std::tuple<int, double, int> best_key;
  Config best;
  std::string why = "no VCO frequency in " + fmt("%.0f", VCO_MIN) + ".." + fmt("%.0f", VCO_MAX) +
                    " MHz is a multiple of every output";
  const OutReq &o0 = rq.out[0];
  for (int c0 = 1; c0 <= 512; c0++) {
    double vco = o0.freq * c0;
    if (vco < VCO_MIN - 1e-9)
      continue;
    if (vco > VCO_MAX + 1e-9)
      break;
    std::vector<int> div(rq.out.size());
    bool ok = true;
    for (size_t i = 0; i < rq.out.size() && ok; i++) {
      int d = int(std::lround(vco / rq.out[i].freq));
      div[i] = d;
      ok = d >= 1 && d <= 512 && std::fabs(vco / d - rq.out[i].freq) <= FREQ_TOL;
    }
    if (!ok)
      continue;
    // Duty and phase at this VCO.
    Config c;
    c.fref = rq.fref;
    c.out.resize(rq.out.size());
    for (size_t i = 0; i < rq.out.size() && ok; i++) {
      OutCfg &oc = c.out[i];
      oc.c = cs[i];
      if (!make_counter(div[i], rq.out[i].duty, oc.cnt)) {
        why = "duty cycle " + std::to_string(rq.out[i].duty) + "% of output " + std::to_string(i) +
              " is not realisable at any legal division";
        ok = false;
        break;
      }
      double ach;
      if (!phase_steps(rq.out[i].phase, vco, div[i], oc.prst, oc.phmux, ach)) {
        why = "phase " + fmt("%.1f", rq.out[i].phase) + " ps of output " + std::to_string(i) +
              " is not a multiple of an eighth VCO period at any legal VCO frequency";
        ok = false;
      }
    }
    if (!ok)
      continue;
    // N, M (K).
    for (int n = 1; n <= 512; n++) {
      double pfd = rq.fref / n;
      double mt = vco / pfd;
      int m;
      uint32_t k = 1;
      bool frac = false;
      if (std::fabs(mt - std::round(mt)) < 1e-9) {
        // An exact integer ratio uses the integer loop, also when fractional
        // multiplication is allowed (Quartus calls such a PLL "Integer PLL").
        if (pfd < PFD_MIN_INT - 1e-9 || pfd > PFD_MAX_INT + 1e-9)
          continue;
        m = int(std::lround(mt));
      } else {
        if (!rq.fractional)
          continue;
        if (pfd < PFD_MIN_FRAC - 1e-9 || pfd > PFD_MAX_FRAC + 1e-9)
          continue;
        frac_mk(vco, rq.fref, n, m, k);
        frac = true;
      }
      if (m < 1 || m > 512)
        continue;
      Config t = c;
      t.n = div_counter(n);
      t.m = div_counter(m);
      t.k = frac ? k : 1;
      t.fractional = frac;
      compute_outputs(t);
      bool okf = true;
      for (size_t i = 0; i < t.out.size(); i++)
        okf &= std::fabs(t.out[i].freq - rq.out[i].freq) <= FREQ_TOL;
      if (!okf)
        continue;
      // Quartus's preference, fitted to the two samples (docs/pll.md):
      // M of at least 8, then the lowest VCO, then the lowest N.
      auto key = std::make_tuple(m < 8 ? 1 : 0, vco, n);
      if (!found || key < best_key) {
        found = true;
        best_key = key;
        best = t;
      }
    }
  }
  if (!found) {
    if (!rq.fractional)
      why += " (integer mode; fractional_vco_multiplier \"true\" may meet it)";
    return why;
  }
  // Loop filter: Quartus's values in the two samples (fractional 20 uA,
  // integer 10 uA; 4 kohm in both). The rule behind them is unknown.
  best.cp_current = best.fractional ? 2 : 1;
  best.bwctrl = 7;
  cfg = best;
  if (hints && !hints->kv.empty()) {
    std::string e = apply_hints(rq, cfg, *hints);
    if (!e.empty())
      return e;
  }
  return "";
}

std::string describe(const Config &c) {
  std::string s = "N=" + std::to_string(c.n.div()) + " M=" + std::to_string(c.m.div());
  if (c.fractional) {
    char b[40];
    snprintf(b, sizeof b, " K=0x%08x (%.9f)", c.k, c.k / TWO32);
    s += b;
  }
  s += " VCO=" + fmt("%.6f", c.vco()) + " MHz (" + fmt("%.6f", 2 * c.vco()) + " physical)";
  static const int cp[5] = {5, 10, 20, 30, 40};
  static const int bw[11] = {18000, 16000, 14000, 12000, 10000, 8000, 6000, 4000, 2000, 1000, 500};
  s += " Icp=" + std::to_string(c.cp_current >= 0 && c.cp_current < 5 ? cp[c.cp_current] : -1) + "uA";
  s += " R=" + std::to_string(c.bwctrl >= 0 && c.bwctrl < 11 ? bw[c.bwctrl] : -1) + "ohm";
  for (size_t i = 0; i < c.out.size(); i++) {
    const auto &o = c.out[i];
    s += "\n  out" + std::to_string(i) + ": C" + std::to_string(o.c) + " div " + std::to_string(o.cnt.div()) + " (hi " +
         std::to_string(o.cnt.hi) + " lo " + std::to_string(o.cnt.lo) + (o.cnt.odd ? " odd" : "") +
         (o.cnt.bypass ? " bypass" : "") + ") prst " + std::to_string(o.prst) + " phmux " + std::to_string(o.phmux) +
         " -> " + fmt("%.6f", o.freq) + " MHz, " + fmt("%.3f", o.phase) + " ps, duty " + fmt("%.1f", o.duty) + "%";
  }
  return s;
}

// ---- bits ---------------------------------------------------------------------

namespace {

std::string hex(uint64_t v) {
  char b[24];
  snprintf(b, sizeof b, "0x%llx", (unsigned long long)v);
  return b;
}
int enc8(int v) { return v == 256 ? 0 : v; }
int dec8(uint64_t v) { return v == 0 ? 256 : int(v); }

// Settings Quartus writes the same way in both reference PLLs, independent of
// the frequency plan (docs/pll.md, "copied").
struct Fixed {
  const char *mux;
  uint64_t value;
};
const Fixed FIXED[] = {
    {"CTRL_OVERRIDE_SETTING", 0}, {"FPLL_ENABLE", 1},      {"LOCK_FILTER_CFG_SETTING", 0x19},
    {"UNLOCK_FILTER_CFG_SETTING", 2}, {"NREVERT_INVERT", 1}, {"TCLK_SEL", 0},
    {"VCO_DIV", 0},               {"VCO0PH_EN", 1},        {"VCO_PH0_EN", 1},
    {"VCO_PH1_EN", 1},            {"VCO_PH2_EN", 1},       {"VCO_PH3_EN", 1},
    {"VCO_PH4_EN", 1},            {"VCO_PH5_EN", 1},       {"VCO_PH6_EN", 1},
    {"VCO_PH7_EN", 1},
};

// Mistral's default of each FPLL mux the codec touches (data/fpll-mux.txt).
struct Def {
  const char *mux;
  bool indexed;
  uint64_t def;
};
const Def DEFS[] = {
    {"BWCTRL", false, 4},
    {"CP_CURRENT", false, 2},
    {"CLKIN_0_SRC", false, 2},
    {"CTRL_OVERRIDE_SETTING", false, 1},
    {"FPLL_ENABLE", false, 0},
    {"LOCK_FILTER_CFG_SETTING", false, 1},
    {"UNLOCK_FILTER_CFG_SETTING", false, 0},
    {"NREVERT_INVERT", false, 0},
    {"TCLK_SEL", false, 1},
    {"VCO_DIV", false, 1},
    {"VCO0PH_EN", false, 0},
    {"VCO_PH0_EN", false, 0},
    {"VCO_PH1_EN", false, 0},
    {"VCO_PH2_EN", false, 0},
    {"VCO_PH3_EN", false, 0},
    {"VCO_PH4_EN", false, 0},
    {"VCO_PH5_EN", false, 0},
    {"VCO_PH6_EN", false, 0},
    {"VCO_PH7_EN", false, 0},
    {"DSM_OUT_SEL", false, 0},
    {"FRACTIONAL_DIVISION_SETTING", false, 0},
    {"N_CNT_HI_DIV_SETTING", false, 1},
    {"N_CNT_LO_DIV_SETTING", false, 1},
    {"N_CNT_BYPASS_EN", false, 0},
    {"N_CNT_ODD_DIV_DUTY_EN", false, 0},
    {"M_CNT_HI_DIV_SETTING", false, 1},
    {"M_CNT_LO_DIV_SETTING", false, 1},
    {"M_CNT_BYPASS_EN", false, 0},
    {"M_CNT_ODD_DIV_DUTY_EN", false, 0},
    {"DPRIO0_CNT_HI_DIV", true, 1},
    {"DPRIO0_CNT_LO_DIV", true, 1},
    {"BYPASS_EN", true, 0},
    {"DPRIO0_CNT_ODD_DIV_EVEN_DUTY_EN", true, 0},
    {"CNT_IN_SRC", true, 2},
    {"CNT_PRESET", true, 1},
    {"CNT_PH_MUX_PRESET", true, 0},
};

uint64_t default_of(const std::string &mux, int midx) {
  if (mux.size() > 8 && mux.compare(mux.size() - 8, 8, "_COUT_EN") == 0 && mux[0] == 'C')
    return 0;
  for (const auto &d : DEFS)
    if (mux == d.mux && d.indexed == (midx >= 0))
      return d.def;
  return ~uint64_t(0);
}

bool set_value(CV &cv, block_type_t bt, pos_t pos, const std::string &name, int midx, uint64_t v) {
  CV::bmux_type_t mux;
  if (!bmux_from_name(name, mux))
    return false;
  CV::bmux_setting_t cur;
  int i = midx < 0 ? 0 : midx;
  if (!cv.bmux_get(bt, pos, mux, i, cur))
    return false;
  switch (cur.type) {
  case CV::MT_MUX: return cv.bmux_m_set(bt, pos, mux, i, CV::bmux_type_t(v));
  case CV::MT_NUM: return cv.bmux_n_set(bt, pos, mux, i, uint32_t(v));
  case CV::MT_BOOL: return cv.bmux_b_set(bt, pos, mux, i, v != 0);
  default: return cv.bmux_r_set(bt, pos, mux, i, v);
  }
}

} // namespace

const char *provenance(const std::string &mux) {
  static const char *const computed[] = {"CLKIN_0_SRC",       "DSM_OUT_SEL",          "N_CNT_HI_DIV_SETTING",
                                         "N_CNT_LO_DIV_SETTING", "N_CNT_BYPASS_EN",   "N_CNT_ODD_DIV_DUTY_EN",
                                         "M_CNT_HI_DIV_SETTING", "M_CNT_LO_DIV_SETTING", "M_CNT_BYPASS_EN",
                                         "M_CNT_ODD_DIV_DUTY_EN", "DPRIO0_CNT_HI_DIV", "DPRIO0_CNT_LO_DIV",
                                         "BYPASS_EN",         "DPRIO0_CNT_ODD_DIV_EVEN_DUTY_EN", "CNT_IN_SRC",
                                         "CNT_PRESET",        "CNT_PH_MUX_PRESET",    nullptr};
  for (int i = 0; computed[i]; i++)
    if (mux == computed[i])
      return "computed";
  if (mux.size() > 8 && mux[0] == 'C' && mux.compare(mux.size() - 8, 8, "_COUT_EN") == 0)
    return "computed";
  if (mux == "FRACTIONAL_DIVISION_SETTING" || mux == "CP_CURRENT")
    return "fitted";
  return "copied";
}

std::vector<Setting> settings(const Config &c) {
  std::vector<Setting> s;
  auto add = [&](const std::string &mux, int midx, uint64_t v) {
    if (v != default_of(mux, midx))
      s.push_back({mux, midx, hex(v)});
  };
  for (const auto &f : FIXED)
    add(f.mux, -1, f.value);
  add("BWCTRL", -1, uint64_t(c.bwctrl));
  add("CP_CURRENT", -1, uint64_t(c.cp_current));
  add("CLKIN_0_SRC", -1, uint64_t(4 + c.clkin)); // clk_0..clk_3 (cyclonev_pll_refclk_select's list)
  add("DSM_OUT_SEL", -1, c.fractional ? 1 : 0);
  add("FRACTIONAL_DIVISION_SETTING", -1, c.k);
  add("N_CNT_HI_DIV_SETTING", -1, uint64_t(enc8(c.n.hi)));
  add("N_CNT_LO_DIV_SETTING", -1, uint64_t(enc8(c.n.lo)));
  add("N_CNT_BYPASS_EN", -1, c.n.bypass);
  add("N_CNT_ODD_DIV_DUTY_EN", -1, c.n.odd);
  add("M_CNT_HI_DIV_SETTING", -1, uint64_t(enc8(c.m.hi)));
  add("M_CNT_LO_DIV_SETTING", -1, uint64_t(enc8(c.m.lo)));
  add("M_CNT_BYPASS_EN", -1, c.m.bypass);
  add("M_CNT_ODD_DIV_DUTY_EN", -1, c.m.odd);
  for (const auto &o : c.out) {
    add("C" + std::to_string(o.c) + "_COUT_EN", -1, 1);
    add("CNT_IN_SRC", o.c, 0); // ph_mux_clk
    add("DPRIO0_CNT_HI_DIV", o.c, uint64_t(enc8(o.cnt.hi)));
    add("DPRIO0_CNT_LO_DIV", o.c, uint64_t(enc8(o.cnt.lo)));
    add("BYPASS_EN", o.c, o.cnt.bypass);
    add("DPRIO0_CNT_ODD_DIV_EVEN_DUTY_EN", o.c, o.cnt.odd);
    add("CNT_PRESET", o.c, uint64_t(enc8(o.prst)));
    add("CNT_PH_MUX_PRESET", o.c, uint64_t(o.phmux));
  }
  std::sort(s.begin(), s.end(), [](const Setting &a, const Setting &b) {
    return std::tie(a.mux, a.midx) < std::tie(b.mux, b.midx);
  });
  return s;
}

std::vector<std::string> encode(CV &cv, pos_t pos, const Config &cfg) {
  std::vector<std::string> err;
  for (const auto &s : settings(cfg))
    if (!set_value(cv, CV::FPLL, pos, s.mux, s.midx, strtoull(s.value.c_str(), nullptr, 0)))
      err.push_back("FPLL(" + std::to_string(CV::pos2x(pos)) + "," + std::to_string(CV::pos2y(pos)) +
                    "): cannot set " + s.mux + (s.midx >= 0 ? "[" + std::to_string(s.midx) + "]" : "") + " = " +
                    s.value);
  // NRESET0 (active low) through its inverter: rst is active high, and an
  // unrouted rst reads 0, so the PLL runs.
  pnode_t nr = CV::pnode(CV::FPLL, pos, CV::NRESET0, -1, -1);
  rnode_t rn = cv.pnode_to_rnode(nr);
  if (!rn || !cv.inv_set(rn, true))
    err.push_back("FPLL: no inverter on NRESET0");
  // The aux bandgap bit (docs/pll.md).
  if (!set_value(cv, CV::FPLL, CV::xy2pos(AUX_X, AUX_Y), "PL_AUX_BG_POWERDOWN", -1, 1))
    err.push_back("FPLL(0,73): cannot set PL_AUX_BG_POWERDOWN");
  return err;
}

bool decode_settings(const std::vector<std::tuple<std::string, int, uint64_t>> &nondef, double fref, Config &c,
                     std::string &why) {
  c = Config();
  c.fref = fref;
  std::map<std::pair<std::string, int>, uint64_t> v;
  for (const auto &t : nondef)
    v[{std::get<0>(t), std::get<1>(t)}] = std::get<2>(t);
  auto val = [&](const std::string &mux, int midx) {
    auto it = v.find({mux, midx});
    return it == v.end() ? default_of(mux, midx) : it->second;
  };
  for (const auto &t : nondef)
    if (default_of(std::get<0>(t), std::get<1>(t)) == ~uint64_t(0)) {
      why = "setting " + std::get<0>(t) + " not understood";
      return false;
    }
  c.bwctrl = int(val("BWCTRL", -1));
  c.cp_current = int(val("CP_CURRENT", -1));
  int src = int(val("CLKIN_0_SRC", -1));
  if (src < 4 || src > 7) {
    why = "CLKIN_0_SRC = " + std::to_string(src) + " (not a clock pin input)";
    return false;
  }
  c.clkin = src - 4;
  c.fractional = val("DSM_OUT_SEL", -1) != 0;
  c.k = uint32_t(val("FRACTIONAL_DIVISION_SETTING", -1));
  c.n.hi = dec8(val("N_CNT_HI_DIV_SETTING", -1));
  c.n.lo = dec8(val("N_CNT_LO_DIV_SETTING", -1));
  c.n.bypass = val("N_CNT_BYPASS_EN", -1);
  c.n.odd = val("N_CNT_ODD_DIV_DUTY_EN", -1);
  c.m.hi = dec8(val("M_CNT_HI_DIV_SETTING", -1));
  c.m.lo = dec8(val("M_CNT_LO_DIV_SETTING", -1));
  c.m.bypass = val("M_CNT_BYPASS_EN", -1);
  c.m.odd = val("M_CNT_ODD_DIV_DUTY_EN", -1);
  // Outputs: enabled counters, highest index first (docs/pll.md: outclk order).
  for (int k = NCOUNT - 1; k >= 0; k--) {
    if (!val("C" + std::to_string(k) + "_COUT_EN", -1))
      continue;
    OutCfg o;
    o.c = k;
    o.cnt.hi = dec8(val("DPRIO0_CNT_HI_DIV", k));
    o.cnt.lo = dec8(val("DPRIO0_CNT_LO_DIV", k));
    o.cnt.bypass = val("BYPASS_EN", k);
    o.cnt.odd = val("DPRIO0_CNT_ODD_DIV_EVEN_DUTY_EN", k);
    o.prst = dec8(val("CNT_PRESET", k));
    o.phmux = int(val("CNT_PH_MUX_PRESET", k));
    c.out.push_back(o);
  }
  if (c.out.empty()) {
    why = "no output counter enabled";
    return false;
  }
  compute_outputs(c);
  // Accept only what encodes back to exactly these settings.
  std::vector<Setting> back = settings(c);
  std::map<std::pair<std::string, int>, uint64_t> bv;
  for (const auto &s : back)
    bv[{s.mux, s.midx}] = strtoull(s.value.c_str(), nullptr, 0);
  if (bv != v) {
    for (const auto &e : v)
      if (!bv.count(e.first) || bv[e.first] != e.second) {
        why = "setting " + e.first.first + (e.first.second >= 0 ? "[" + std::to_string(e.first.second) + "]" : "") +
              " = " + hex(e.second) + " not reproduced by the encoder";
        return false;
      }
    for (const auto &e : bv)
      if (!v.count(e.first)) {
        why = "the encoder would set " + e.first.first + " = " + hex(e.second) + ", the source does not";
        return false;
      }
  }
  return true;
}

bool decode(const CV &cv, pos_t pos, double fref, Config &cfg, std::string &why) {
  std::vector<std::tuple<std::string, int, uint64_t>> nondef;
  for (const auto &s : cv.bmux_get()) {
    if (s.btype != CV::FPLL || s.pos != pos || s.def)
      continue;
    uint64_t v = 0;
    if (s.type == CV::MT_RAM)
      for (size_t i = 0; i < s.r.size() && i < 8; i++)
        v |= uint64_t(s.r[i]) << (8 * i);
    else
      v = s.s;
    nondef.emplace_back(CV::bmux_type_names[s.mux], s.midx, v);
  }
  return decode_settings(nondef, fref, cfg, why);
}

Request to_request(const Config &c) {
  Request rq;
  rq.fref = c.fref;
  rq.fractional = c.fractional;
  rq.mode = "direct";
  for (const auto &o : c.out) {
    OutReq r;
    r.freq = std::round(o.freq * 1e6) / 1e6;
    r.phase = double(std::lround(o.phase));
    r.duty = int(std::lround(o.duty));
    rq.out.push_back(r);
  }
  return rq;
}

Hints hints_for(const Config &c) {
  Hints h;
  Request rq = to_request(c);
  std::vector<int> cs;
  for (const auto &o : c.out)
    cs.push_back(o.c);
  Config s;
  if (!solve(rq, cs, s).empty()) {
    // The solver cannot reproduce this plan: carry every free choice.
    s = c;
    h.kv["n"] = std::to_string(c.n.div());
    h.kv["m"] = std::to_string(c.m.div());
  }
  if (s.n.div() != c.n.div())
    h.kv["n"] = std::to_string(c.n.div());
  if (s.m.div() != c.m.div())
    h.kv["m"] = std::to_string(c.m.div());
  if (s.k != c.k)
    h.kv["k"] = hex(c.k);
  if (s.cp_current != c.cp_current)
    h.kv["cp"] = std::to_string(c.cp_current);
  if (s.bwctrl != c.bwctrl)
    h.kv["bw"] = std::to_string(c.bwctrl);
  for (size_t i = 0; i < c.out.size() && i < s.out.size(); i++) {
    std::string p = "o" + std::to_string(i) + ".";
    const auto &a = c.out[i], &b = s.out[i];
    if (a.cnt.hi != b.cnt.hi)
      h.kv[p + "hi"] = std::to_string(a.cnt.hi);
    if (a.cnt.lo != b.cnt.lo)
      h.kv[p + "lo"] = std::to_string(a.cnt.lo);
    if (a.cnt.odd != b.cnt.odd)
      h.kv[p + "odd"] = a.cnt.odd ? "1" : "0";
    if (a.prst != b.prst)
      h.kv[p + "prst"] = std::to_string(a.prst);
    if (a.phmux != b.phmux)
      h.kv[p + "phmux"] = std::to_string(a.phmux);
  }
  return h;
}

} // namespace pll
} // namespace qcv
