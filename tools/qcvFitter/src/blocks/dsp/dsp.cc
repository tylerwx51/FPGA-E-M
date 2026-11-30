// B3: DSP geometry, settings and the configuration model (docs/dsp.md).
#include "blocks/dsp/dsp.h"
#include "asm/asm.h"
#include "util/text.h"

#include <mutex>

namespace qcv {
namespace dsp {

// ---- ports -------------------------------------------------------------------

pnode_t rnode_to_pnode(const CV &cv, rnode_t rn) {
  pnode_t p = cv.rnode_to_pnode(rn);
  if (p || !rn)
    return p;
  // Built once per model: every DSP port whose node does not map back.
  static std::mutex mu;
  static std::map<const void *, std::unordered_map<rnode_t, pnode_t>> fixes;
  std::lock_guard<std::mutex> lock(mu);
  auto it = fixes.find(cv.current_model());
  if (it == fixes.end()) {
    std::unordered_map<rnode_t, pnode_t> f;
    auto add = [&](pnode_t q) {
      rnode_t r = cv.pnode_to_rnode(q);
      if (r && !cv.rnode_to_pnode(r))
        f.emplace(r, q); // first wins: named ports are listed before UNK_IN, whose indices alias them
    };
    for (pos_t pos : cv.dsp_get_pos()) {
      for (int b = 0; b < 12; b++)
        for (int i = 0; i < 9; i++)
          add(CV::pnode(CV::DSP, pos, CV::DATAIN, int8_t(b), int16_t(i)));
      for (int i = 0; i < 74; i++)
        add(CV::pnode(CV::DSP, pos, CV::RESULT, -1, int16_t(i)));
      for (int i = 0; i < 6; i++)
        add(CV::pnode(CV::DSP, pos, CV::CLKIN, -1, int16_t(i)));
      for (int i = 0; i < 3; i++)
        add(CV::pnode(CV::DSP, pos, CV::ENABLE, -1, int16_t(i)));
      for (int i = 0; i < 4; i++)
        add(CV::pnode(CV::DSP, pos, CV::ACLR, -1, int16_t(i)));
      for (auto pt : {CV::NEGATE, CV::LOADCONST, CV::ACCUMULATE, CV::SUB})
        add(CV::pnode(CV::DSP, pos, pt, -1, -1));
      for (int i = 0; i < 128; i++) // inputs Mistral names UNK_IN (index = GOUT z, + 64 on the upper tile)
        add(CV::pnode(CV::DSP, pos, CV::UNK_IN, -1, int16_t(i)));
    }
    it = fixes.emplace(cv.current_model(), std::move(f)).first;
  }
  auto j = it->second.find(rn);
  return j == it->second.end() ? 0 : j->second;
}

// ---- geometry ------------------------------------------------------------------

int operand_width(Mode mode, int op) { return mode == TWO ? (op ? 19 : 18) : 27; }

int operand_pin(Mode mode, int m, int op, int i) {
  if (i < 0 || i >= operand_width(mode, op))
    return -1;
  if (mode == TWO) {
    if (m < 0 || m > 1)
      return -1;
    int base = m ? 6 : 0;
    if (op == 1 && i == 18)
      return (base + 5) * 9 + 8;             // Y[18]: last bit of the Z block
    return (base + op * 2 + i / 9) * 9 + i % 9;
  }
  if (m != 0)
    return -1;
  static const int xb[3] = {0, 6, 7}, yb[3] = {2, 8, 9};
  return (op ? yb : xb)[i / 9] * 9 + i % 9;
}

int result_index(Mode mode, int m, int k) {
  if (mode == TWO)
    return m >= 0 && m <= 1 && k >= 0 && k < 37 ? m * 37 + k : -1;
  return m == 0 && k >= 0 && k < 74 ? k : -1;
}

int cell_product_width(Mode mode) { return mode == TWO ? 36 : 54; }

bool Config::slot_used(int k) const {
  if (out.on && out.slot == k)
    return true;
  for (int i = 0; i < 2; i++)
    if (m[i].used && ((m[i].x.on && m[i].x.slot == k) || (m[i].y.on && m[i].y.slot == k)))
      return true;
  return false;
}

// ---- settings --------------------------------------------------------------------

namespace {

struct MuxDef {
  const char *name;
  int span;
  uint64_t def; // Mistral's default (bmux_type_t for MT_MUX)
};

CV::bmux_type_t M(const char *n) {
  CV::bmux_type_t t;
  if (!bmux_from_name(n, t))
    fail(std::string("internal: no Mistral mux ") + n);
  return t;
}

// All DSP muxes (Mistral data/dsp-mux.txt). DATA_INV is expanded per pin.
const std::vector<MuxDef> &mux_defs() {
  static const std::vector<MuxDef> d = [] {
    std::vector<MuxDef> v = {
        {"MODE", 1, M("M18X19")}, {"SYSTOLIC_REG_EN", 1, 0}, {"COEF_INPUT_EN", 1, 0}, {"DOUBLE_ACC_EN", 1, 0},
        {"CASCADE_EN", 1, 0}, {"DELAY_CASCADE_BY_EN", 1, 0}, {"DELAY_CASCADE_AY_EN", 1, 0},
        {"CHAIN_OUTPUT_EN", 1, 0}, {"AX_SIGNED", 1, 0}, {"AY_SIGNED", 1, 0}, {"BX_SIGNED", 1, 0},
        {"BY_SIGNED", 1, 0}, {"COEF_B", 8, 0}, {"COEF_A", 8, 0}, {"LOAD_VALUE", 1, 0}, {"DATA_INV", 12, 0},
        {"INREG_CTRL_AX", 1, M("BYPASS")}, {"INREG_CTRL_AY", 1, M("BYPASS")}, {"INREG_CTRL_AZ", 1, M("BYPASS")},
        {"INREG_CTRL_BX", 1, M("BYPASS")}, {"INREG_CTRL_BY", 1, M("BYPASS")}, {"INREG_CTRL_BZ", 1, M("BYPASS")},
        {"IDIREG_DEC_CTRL", 1, M("BYPASS")}, {"IDIREG_PRELOAD_CTRL", 1, M("BYPASS")},
        {"IDIREG_ACC_CTRL", 1, M("BYPASS")}, {"IDIREG_SUB", 1, M("BYPASS")}, {"OREG_CTRL", 1, M("BYPASS")},
        {"CASCADE_1ST_EN", 1, 0}, {"PREADDER_EN", 1, 0}, {"PREADDER_SUB", 1, 0}, {"DFT_CLK_DIS", 1, 1},
        {"DFT_TDF_EN", 1, 0}, {"DFT_ITG_EN", 1, 0}, {"CLK0_SEL", 1, 0}, {"CLK0_INV", 1, 0}, {"CLK1_SEL", 1, 1},
        {"CLK1_INV", 1, 0}, {"CLK2_SEL", 1, 2}, {"CLK2_INV", 1, 0}, {"ENABLE0_INV", 1, 0},
        {"ENABLE0_FORCE", 1, 0}, {"ENABLE1_INV", 1, 0}, {"ENABLE1_FORCE", 1, 0}, {"ENABLE2_INV", 1, 0},
        {"ENABLE2_FORCE", 1, 0}, {"ACLR0_SEL", 1, 0}, {"ACLR0_INV", 1, 0}, {"ACLR1_SEL", 1, 1},
        {"ACLR1_INV", 1, 0}, {"CLK_AX17_SEL", 1, 0}, {"CLK_AYZ17_SEL", 1, 0}, {"CLK_BX17_SEL", 1, 0},
        {"CLK_BYZ17_SEL", 1, 0}, {"CLK_DYN_CTRL_SEL", 1, 0}, {"CLK_OPREG_SEL", 1, 0}, {"DEC_INV", 1, 0},
        {"PRELOAD_INV", 1, 0}, {"ACC_INV", 1, 0}, {"SUB_INV", 1, 0}, {"PARTIAL_RECONFIG_EN", 1, 0},
    };
    return v;
  }();
  return d;
}

int DATA_INV_M() {
  static int m = M("DATA_INV");
  return m;
}

Key K(const char *name, int idx = 0) { return Key{int(M(name)), idx}; }

} // namespace

Settings read_settings(const CV &cv, pos_t pos) {
  Settings s;
  for (const MuxDef &d : mux_defs()) {
    CV::bmux_type_t mux = M(d.name);
    for (int i = 0; i < d.span; i++) {
      CV::bmux_setting_t v;
      if (!cv.bmux_get(CV::DSP, pos, mux, i, v))
        fail(std::string("internal: DSP mux ") + d.name + " unreadable");
      uint64_t x = v.s;
      if (v.type == CV::MT_RAM) {
        x = 0;
        for (size_t b = 0; b < v.r.size(); b++)
          x |= uint64_t(v.r[b]) << (8 * b);
      }
      if (int(mux) == DATA_INV_M()) {
        for (int b = 0; b < 9; b++)
          s[Key{int(mux), i * 9 + b}] = (x >> b) & 1;
      } else
        s[Key{int(mux), i}] = x;
    }
  }
  return s;
}

void write_settings(CV &cv, pos_t pos, const Settings &s, std::vector<std::string> &err) {
  uint64_t dinv[12] = {};
  bool have_dinv = false;
  for (const auto &e : s) {
    CV::bmux_type_t mux = CV::bmux_type_t(e.first.first);
    if (e.first.first == DATA_INV_M()) {
      have_dinv = true;
      if (e.second)
        dinv[e.first.second / 9] |= uint64_t(1) << (e.first.second % 9);
      continue;
    }
    CV::bmux_setting_t cur;
    if (!cv.bmux_get(CV::DSP, pos, mux, e.first.second, cur)) {
      err.push_back("DSP mux " + key_text(e.first) + " not found");
      continue;
    }
    bool ok;
    switch (cur.type) {
    case CV::MT_MUX: ok = cv.bmux_m_set(CV::DSP, pos, mux, e.first.second, CV::bmux_type_t(e.second)); break;
    case CV::MT_NUM: ok = cv.bmux_n_set(CV::DSP, pos, mux, e.first.second, uint32_t(e.second)); break;
    case CV::MT_BOOL: ok = cv.bmux_b_set(CV::DSP, pos, mux, e.first.second, e.second != 0); break;
    default: ok = cv.bmux_r_set(CV::DSP, pos, mux, e.first.second, e.second); break;
    }
    if (!ok)
      err.push_back("cannot set DSP mux " + key_text(e.first) + " = " + value_text(e.first, e.second));
  }
  if (have_dinv)
    for (int b = 0; b < 12; b++)
      if (!cv.bmux_r_set(CV::DSP, pos, CV::bmux_type_t(DATA_INV_M()), b, dinv[b]))
        err.push_back("cannot set DSP DATA_INV " + std::to_string(b));
}

std::string key_text(const Key &k) {
  std::string n = CV::bmux_type_names[k.first];
  bool multi = k.first == DATA_INV_M();
  for (const MuxDef &d : mux_defs())
    if (n == d.name && d.span > 1)
      multi = true;
  return multi ? n + "." + std::to_string(k.second) : n;
}

bool parse_key(const std::string &t, Key &k) {
  std::string n = t;
  int idx = 0;
  auto dot = t.find('.');
  if (dot != std::string::npos) {
    int64_t v;
    if (!parse_int(t.substr(dot + 1), v))
      return false;
    n = t.substr(0, dot);
    idx = int(v);
  }
  for (const MuxDef &d : mux_defs())
    if (n == d.name) {
      int lim = n == "DATA_INV" ? DATA_PINS : d.span;
      if (idx < 0 || idx >= lim)
        return false;
      k = Key{int(M(d.name)), idx};
      return true;
    }
  return false;
}

namespace {
bool is_mux_valued(const Key &k) {
  static const std::set<std::string> m = {"MODE", "INREG_CTRL_AX", "INREG_CTRL_AY", "INREG_CTRL_AZ",
                                          "INREG_CTRL_BX", "INREG_CTRL_BY", "INREG_CTRL_BZ", "IDIREG_DEC_CTRL",
                                          "IDIREG_PRELOAD_CTRL", "IDIREG_ACC_CTRL", "IDIREG_SUB", "OREG_CTRL"};
  return m.count(CV::bmux_type_names[k.first]) > 0;
}
} // namespace

std::string value_text(const Key &k, uint64_t v) {
  if (is_mux_valued(k))
    return CV::bmux_type_names[v];
  return std::to_string(v);
}

bool parse_value(const Key &k, const std::string &t, uint64_t &v) {
  if (is_mux_valued(k)) {
    CV::bmux_type_t m;
    if (!bmux_from_name(t, m))
      return false;
    v = uint64_t(m);
    return true;
  }
  int64_t n;
  if (!parse_int(t, n) || n < 0)
    return false;
  v = uint64_t(n);
  return true;
}

// ---- configuration ------------------------------------------------------------

Settings encode_config(const Config &c, std::set<Key> *free) {
  Settings s;
  for (const MuxDef &d : mux_defs()) {
    int mux = int(M(d.name));
    if (mux == DATA_INV_M())
      continue;
    for (int i = 0; i < d.span; i++)
      s[Key{mux, i}] = d.def;
  }
  std::set<Key> fr;
  auto set = [&](const Key &k, uint64_t v, bool is_free = false) {
    s[k] = v;
    if (is_free)
      fr.insert(k);
  };
  const uint64_t REG = M("REG"), BYPASS = M("BYPASS");
  // Fixed values, as in every Quartus block seen (docs/dsp.md section 3): the
  // unrouted dynamic-control inputs (read 1) inverted to 0; async clears from
  // unrouted general-routing inputs; dynamic-control clock = slot 2.
  set(K("ACC_INV"), 1);
  set(K("DEC_INV"), 1);
  set(K("PRELOAD_INV"), 1);
  set(K("SUB_INV"), 1);
  set(K("ACLR0_SEL"), 2);
  set(K("ACLR1_SEL"), 3);
  set(K("CLK_DYN_CTRL_SEL"), 2);
  set(K("MODE"), c.mode == TWO ? M("M18X19") : M("M27X27"));

  auto reg = [&](const char *ctrl, const char *clk, const Reg &r, bool used) {
    set(K(ctrl), used && r.on ? REG : BYPASS, !used);
    set(K(clk), used && r.on ? uint64_t(r.slot) : 2, !(used && r.on));
  };
  if (c.mode == TWO) {
    for (int m = 0; m < 2; m++) {
      const Mul &u = c.m[m];
      const char *L = m == 0 ? "B" : "A"; // Mistral's letter for slot m
      std::string xs = std::string(L) + "X_SIGNED", ys = std::string(L) + "Y_SIGNED";
      set(K(xs.c_str()), u.used && u.xs, !u.used);
      set(K(ys.c_str()), u.used && u.ys, !u.used);
      std::string ix = std::string("INREG_CTRL_") + L + "X", iy = std::string("INREG_CTRL_") + L + "Y",
                  iz = std::string("INREG_CTRL_") + L + "Z";
      std::string cx = std::string("CLK_") + L + "X17_SEL", cy = std::string("CLK_") + L + "YZ17_SEL";
      reg(ix.c_str(), cx.c_str(), u.x, u.used);
      reg(iy.c_str(), cy.c_str(), u.y, u.used);
      set(K(iz.c_str()), u.used && u.y.on ? REG : BYPASS, true); // the Z register follows Y (unused: preadder off)
    }
  } else {
    const Mul &u = c.m[0];
    for (const char *L : {"A", "B"}) {
      std::string xs = std::string(L) + "X_SIGNED", ys = std::string(L) + "Y_SIGNED";
      set(K(xs.c_str()), u.xs);
      set(K(ys.c_str()), u.ys);
      std::string ix = std::string("INREG_CTRL_") + L + "X", iy = std::string("INREG_CTRL_") + L + "Y",
                  iz = std::string("INREG_CTRL_") + L + "Z";
      std::string cx = std::string("CLK_") + L + "X17_SEL", cy = std::string("CLK_") + L + "YZ17_SEL";
      reg(ix.c_str(), cx.c_str(), u.x, true);
      reg(iy.c_str(), cy.c_str(), u.y, true);
      set(K(iz.c_str()), u.y.on ? REG : BYPASS, true);
    }
  }
  set(K("OREG_CTRL"), c.out.on ? REG : BYPASS);
  set(K("CLK_OPREG_SEL"), c.out.on ? uint64_t(c.out.slot) : 0, !c.out.on);
  for (int k = 0; k < 3; k++) {
    std::string n = std::to_string(k);
    bool u = c.slot_used(k);
    const Slot &sl = c.slot[k];
    set(K(("CLK" + n + "_SEL").c_str()), u ? (sl.gout ? k + 3 : k) : (k ? k + 3 : 0), !u);
    set(K(("CLK" + n + "_INV").c_str()), u && sl.clk_inv, !u);
    set(K(("ENABLE" + n + "_FORCE").c_str()), u && sl.en_force, !u);
    set(K(("ENABLE" + n + "_INV").c_str()), u && sl.en_inv, !u);
  }
  // DATA_INV: operand pins of used slots are logic; every other pin is a
  // constant input of an unused part (Z, the other slot), canonically 0
  // (inverted from the unrouted 1).
  bool operand[DATA_PINS] = {};
  for (int m = 0; m < 2; m++)
    if (c.m[m].used)
      for (int op = 0; op < 2; op++)
        for (int i = 0; i < operand_width(c.mode, op); i++) {
          int p = operand_pin(c.mode, m, op, i);
          if (p >= 0)
            operand[p] = true;
        }
  for (int p = 0; p < DATA_PINS; p++)
    set(Key{DATA_INV_M(), p}, operand[p] ? c.data_inv[p] : 1, !operand[p]);
  if (free)
    *free = fr;
  return s;
}

bool parse_config(const Settings &s, Config &c, std::string &why) {
  auto get = [&](const char *n, int i = 0) -> uint64_t {
    auto it = s.find(K(n, i));
    return it == s.end() ? 0 : it->second;
  };
  const uint64_t REG = M("REG");
  uint64_t mode = get("MODE");
  if (mode == M("M18X19"))
    c.mode = TWO;
  else if (mode == M("M27X27"))
    c.mode = ONE27;
  else {
    why = std::string("mode ") + CV::bmux_type_names[mode] + " not modelled";
    return false;
  }
  auto slot_of = [&](uint64_t v, Reg &r) {
    if (v > 2) {
      why = "register clock select " + std::to_string(v);
      return false;
    }
    r.slot = int(v);
    return true;
  };
  for (int m = 0; m < 2; m++) {
    const char *L = c.mode == TWO ? (m == 0 ? "B" : "A") : "A";
    if (c.mode == ONE27 && m == 1)
      break;
    Mul &u = c.m[m];
    u.xs = get((std::string(L) + "X_SIGNED").c_str());
    u.ys = get((std::string(L) + "Y_SIGNED").c_str());
    u.x.on = get((std::string("INREG_CTRL_") + L + "X").c_str()) == REG;
    u.y.on = get((std::string("INREG_CTRL_") + L + "Y").c_str()) == REG;
    if (!slot_of(get((std::string("CLK_") + L + "X17_SEL").c_str()), u.x) ||
        !slot_of(get((std::string("CLK_") + L + "YZ17_SEL").c_str()), u.y))
      return false;
  }
  c.out.on = get("OREG_CTRL") == REG;
  if (!slot_of(get("CLK_OPREG_SEL"), c.out))
    return false;
  for (int k = 0; k < 3; k++) {
    std::string n = std::to_string(k);
    uint64_t sel = get(("CLK" + n + "_SEL").c_str());
    if (sel != uint64_t(k) && sel != uint64_t(k + 3)) {
      why = "CLK" + n + "_SEL = " + std::to_string(sel);
      return false;
    }
    c.slot[k].gout = sel == uint64_t(k + 3);
    c.slot[k].clk_inv = get(("CLK" + n + "_INV").c_str());
    c.slot[k].en_force = get(("ENABLE" + n + "_FORCE").c_str());
    c.slot[k].en_inv = get(("ENABLE" + n + "_INV").c_str());
  }
  for (int p = 0; p < DATA_PINS; p++)
    c.data_inv[p] = get("DATA_INV", p);
  return true;
}

} // namespace dsp
} // namespace qcv
