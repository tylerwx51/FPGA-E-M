#include "asm/mistral_private.h" // first: raw cram/pram access (see that header)

#include "blocks/hps/shell.h"
#include "asm/asm.h"
#include "asm/bitclass.h"
#include "asm/lnetlist.h"
#include "asm/periph.h"
#include "blocks/hps/hps_map.h"
#include "blocks/hps/sha256.h"
#include "util/text.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <functional>
#include <memory>
#include <unordered_map>

namespace qcv {
namespace hps {

namespace {

const char *const kBuiltinPins[][2] = {
#include "blocks/hps/ddr_pins.inc"
};

std::string trim(std::string_view s) {
  while (!s.empty() && (s.front() == ' ' || s.front() == '\t'))
    s.remove_prefix(1);
  while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r'))
    s.remove_suffix(1);
  return std::string(s);
}

std::string xyname(block_type_t bt, pos_t p) {
  return std::string(CV::block_type_names[bt]) + " " + std::to_string(CV::pos2x(p)) + " " + std::to_string(CV::pos2y(p));
}

// Every shell-owned configuration bit position (CRAM rows 32 and up, all
// peripheral RAM), from the device's bit ownership.
void scan_owned(const CV &cv, const Membership &M, const std::function<void(bool pram, uint32_t a, uint32_t b)> &f) {
  const BitOwnership &O = bit_ownership(cv);
  std::unordered_map<int32_t, bool> memo;
  auto owned = [&](int32_t o) {
    if (o < 0)
      return false;
    BitClass c = O.cls(o);
    if (c != BC_IO && c != BC_PERIPH && c != BC_ROUTE)
      return false;
    auto it = memo.find(o);
    if (it != memo.end())
      return it->second;
    const BitOwner &w = O.owner(o);
    bool r = false;
    if (w.kind == BitOwner::BMUX)
      r = M.bmux(w.bt, w.pos, w.midx);
    else if (w.kind == BitOwner::INV || w.kind == BitOwner::RMUX)
      r = M.node(w.rn);
    memo[o] = r;
    return r;
  };
  const auto &di = cv.di;
  for (uint32_t y = 32; y < di.cram_sy; y++)
    for (uint32_t x = 0; x < di.cram_sx; x++)
      if (owned(O.cram_owner(y * di.cram_sx + x)))
        f(false, x, y);
  for (int s = 0; s < 32; s++)
    for (uint32_t i = 0; i < cv.pram[s].size(); i++)
      if (owned(O.pram_owner(s, i)))
        f(true, uint32_t(s), i);
}

bool get_bit(const CV &cv, bool pram, uint32_t a, uint32_t b) {
  if (pram)
    return cv.pram[a][b];
  uint32_t p = b * cv.di.cram_sx + a;
  return (cv.cram[p >> 3] >> (p & 7)) & 1;
}

std::string fmt_oram(uint64_t v) {
  char b[32];
  snprintf(b, sizeof b, "%010llx", (unsigned long long)v);
  return b;
}

} // namespace

// ---- names -----------------------------------------------------------------------

std::string memory_port_of(const std::string &n) {
  if (n.rfind("HPS_DDR3_", 0) != 0)
    return "";
  auto [base, bit] = split_bit_name(n.substr(9));
  static const std::map<std::string, std::string> m = {
      {"ADDR", "memory_mem_a"},       {"BA", "memory_mem_ba"},       {"CK_P", "memory_mem_ck"},
      {"CK_N", "memory_mem_ck_n"},    {"CKE", "memory_mem_cke"},     {"CS_N", "memory_mem_cs_n"},
      {"RAS_N", "memory_mem_ras_n"},  {"CAS_N", "memory_mem_cas_n"}, {"WE_N", "memory_mem_we_n"},
      {"RESET_N", "memory_mem_reset_n"}, {"DQ", "memory_mem_dq"},    {"DQS_P", "memory_mem_dqs"},
      {"DQS_N", "memory_mem_dqs_n"},  {"ODT", "memory_mem_odt"},     {"DM", "memory_mem_dm"},
      {"RZQ", "memory_oct_rzqin"},
  };
  auto it = m.find(base);
  if (it == m.end())
    return "";
  const StubPort *sp = find_stub_port(it->second);
  int b = bit < 0 ? 0 : bit;
  if (!sp || b >= sp->width)
    return "";
  return it->second + "[" + std::to_string(b) + "]";
}

std::vector<ShellPin> shell_pins(const CV &cv, const std::string &pin_text, std::vector<std::string> &errors) {
  std::vector<std::pair<std::string, std::string>> named; // ball, name
  if (pin_text.empty()) {
    for (auto &e : kBuiltinPins)
      named.push_back({e[0], e[1]});
  } else {
    for (auto line : split(pin_text, '\n')) {
      auto f = split(line, ':');
      if (f.size() < 3)
        continue;
      std::string name = trim(f[0]), ball = trim(f[1]);
      if (ball.empty() || name.empty())
        continue;
      bool ddr = name.rfind("HPS_DDR3_", 0) == 0 || (name.size() > 4 && name.compare(name.size() - 4, 4, "_HPS") == 0);
      if (ddr)
        named.push_back({ball, name});
    }
  }
  std::map<std::string, std::string> name_of(named.begin(), named.end());
  std::vector<ShellPin> r;
  for (uint32_t i = 0; i < cv.di.ioblocks_count; i++) {
    const auto &io = cv.di.ioblocks[i];
    if (io.btype != CV::GPIO)
      continue;
    for (int k = 0; k < 4; k++) {
      const CV::pin_info_t *pi = cv.pin_find_pos(io.pos, k);
      if (!pi || !pi->name)
        continue;
      auto it = name_of.find(pi->name);
      if (it == name_of.end())
        continue;
      std::string nm = it->second;
      name_of.erase(it); // one entry per ball (ioblocks may list a block twice)
      ShellPin p;
      p.ball = pi->name;
      p.x = CV::pos2x(io.pos), p.y = CV::pos2y(io.pos), p.z = k;
      p.name = nm;
      p.port = memory_port_of(p.name);
      if (p.port.empty()) {
        if (p.name.rfind("HPS_DDR3_", 0) == 0) {
          errors.push_back("pin " + p.name + " (" + p.ball + "): no soc_system memory port of that name");
          continue;
        }
        p.port = "-";
      }
      r.push_back(p);
    }
  }
  std::sort(r.begin(), r.end(), [](const ShellPin &a, const ShellPin &b) {
    return std::tie(a.x, a.y, a.z) < std::tie(b.x, b.y, b.z);
  });
  // Every memory port bit exactly once.
  std::map<std::string, int> seen;
  for (auto &p : r)
    if (p.port != "-")
      seen[p.port]++;
  for (auto &sp : stub_ports())
    if (sp.name.rfind("memory_", 0) == 0)
      for (int b = 0; b < sp.width; b++) {
        std::string k = sp.name + "[" + std::to_string(b) + "]";
        if (seen[k] != 1)
          errors.push_back("soc_system port " + k + " has " + std::to_string(seen[k]) + " DDR pins");
      }
  return r;
}

// ---- membership --------------------------------------------------------------------

namespace {
struct PeriphCache {
  const CV *cv = nullptr;
  std::unique_ptr<Periph> ph;
};
const Periph &periph_for(const CV &cv) {
  static PeriphCache c;
  if (c.cv != &cv) {
    c.ph = std::make_unique<Periph>(cv);
    c.cv = &cv;
  }
  return *c.ph;
}
} // namespace

Membership::Membership(const CV &cv, const Shell &s) : cv_(cv) {
  for (auto &p : s.pins)
    pins_.insert({CV::xy2pos(p.x, p.y), p.z});
  gpio_.insert(s.gpio.begin(), s.gpio.end());
  for (auto &w : s.whole)
    whole_.insert({int(w.first), w.second});
}

bool Membership::bmux(block_type_t bt, pos_t pos, int midx) const {
  if (bt == CV::GPIO)
    return midx >= 0 ? pins_.count({pos, midx}) > 0 : gpio_.count(pos) > 0;
  return whole_.count({int(bt), pos}) > 0;
}

bool Membership::input(pnode_t p) const {
  block_type_t bt = CV::pn2bt(p);
  if (bt == CV::HPS_BOOT || bt == CV::HPS_DBG_APB)
    return true;
  if (bt == CV::HPS_FPGA2SDRAM && std::strncmp(CV::port_type_names[CV::pn2pt(p)], "CFG_", 4) == 0)
    return true;
  if (whole_.count({int(bt), CV::pn2p(p)}))
    return true;
  pnode_t g = bt == CV::GPIO ? p : periph_for(cv_).gpio_of(p);
  if (g && CV::pn2bt(g) == CV::GPIO && CV::pn2bi(g) >= 0)
    return pins_.count({CV::pn2p(g), CV::pn2bi(g)}) > 0;
  return false;
}

bool Membership::raw(const RawBit &r) const {
  const BitOwnership &O = bit_ownership(cv_);
  int32_t o = r.pram ? O.pram_owner(int(r.a), r.b) : O.cram_owner(r.b * cv_.di.cram_sx + r.a);
  if (o < 0)
    return false;
  const BitOwner &w = O.owner(o);
  if (w.kind == BitOwner::BMUX)
    return bmux(w.bt, w.pos, w.midx);
  return (w.kind == BitOwner::INV || w.kind == BitOwner::RMUX) && node(w.rn);
}

bool Membership::node(rnode_t rn) const {
  pnode_t p = cv_.rnode_to_pnode(rn);
  return p && input(p);
}

// ---- text form -------------------------------------------------------------------------

static std::string config_text(const Shell &s, bool with_names) {
  std::string o;
  char b[256];
  for (auto &p : s.pins) {
    snprintf(b, sizeof b, "pin %s %d %d %d %s", p.ball.c_str(), p.x, p.y, p.z, p.port.c_str());
    o += b;
    if (with_names)
      o += " " + escape_name(p.name);
    o += "\n";
  }
  for (pos_t g : s.gpio)
    o += "gpio " + std::to_string(CV::pos2x(g)) + " " + std::to_string(CV::pos2y(g)) + "\n";
  for (auto &w : s.whole)
    o += "block " + xyname(w.first, w.second) + "\n";
  if (s.has_oram)
    for (int i = 0; i < 32; i++)
      o += "oram " + std::to_string(i) + " " + fmt_oram(s.oram[i]) + "\n";
  for (auto &m : s.muxes)
    o += "set " + xyname(m.bt, m.pos) + " " + CV::bmux_type_names[m.mux] + " " +
         (m.midx < 0 ? std::string("-") : std::to_string(m.midx)) + " " + m.value + "\n";
  for (auto &i : s.invs)
    o += "inv " + rnode_name(i.first) + " " + (i.second ? "1" : "0") + "\n";
  for (auto &r : s.raw) {
    snprintf(b, sizeof b, "%s %u %u %d\n", r.pram ? "pbit" : "cbit", r.a, r.b, r.value ? 1 : 0);
    o += b;
  }
  return o;
}

std::string Shell::key() const { return sha256_hex(config_text(*this, false)).substr(0, 16); }

std::string Shell::prov_value(const std::string &kind) const {
  for (auto &p : prov)
    if (p.first == kind) {
      auto t = split(p.second, ' ');
      return t.empty() ? "" : std::string(t[0]);
    }
  return "";
}

std::string Shell::prov_sha(const std::string &kind) const {
  for (auto &p : prov)
    if (p.first == kind) {
      auto t = split(p.second, ' ');
      for (size_t i = 0; i + 1 < t.size(); i++)
        if (t[i] == "sha256")
          return std::string(t[i + 1]);
    }
  return "";
}

std::string write_shell(const Shell &s) {
  std::string o = "qcv-shell 1\ndevice " + std::string(DEFAULT_MODEL) + "\nkey " + s.key() + "\n";
  for (auto &p : s.prov)
    o += p.first + " " + p.second + "\n";
  o += config_text(s, true);
  return o;
}

Shell parse_shell(const std::string &text, const std::string &file) {
  Shell s;
  LineReader lr(text, file);
  bool header = false;
  std::string key;
  static std::unordered_map<std::string, block_type_t> bt_by_name;
  if (bt_by_name.empty())
    for (int i = 0; CV::block_type_names[i]; i++)
      bt_by_name[CV::block_type_names[i]] = block_type_t(i);
  auto bt_of = [&](std::string_view n) {
    auto it = bt_by_name.find(std::string(n));
    if (it == bt_by_name.end())
      lr.error("unknown block type " + std::string(n));
    return it->second;
  };
  auto num = [&](std::string_view t) { return int(to_int(lr, t)); };
  while (lr.next()) {
    const auto &t = lr.tok();
    if (!header) {
      if (t.size() != 2 || t[0] != "qcv-shell" || t[1] != "1")
        lr.error("not a qcv-shell 1 file");
      header = true;
      continue;
    }
    const std::string_view k = t[0];
    auto need = [&](size_t n) {
      if (t.size() != n)
        lr.error(std::string(k) + ": expected " + std::to_string(n - 1) + " fields");
    };
    if (k == "device") {
      need(2);
      if (t[1] != DEFAULT_MODEL)
        lr.error("shell is for device " + std::string(t[1]));
    } else if (k == "key") {
      need(2);
      key = std::string(t[1]);
    } else if (k == "source" || k == "qsys" || k == "pins" || k == "note" || k == "handoff") {
      std::string rest;
      for (size_t i = 1; i < t.size(); i++)
        rest += (i > 1 ? " " : "") + std::string(t[i]);
      s.prov.push_back({std::string(k), rest});
    } else if (k == "pin") {
      need(7);
      ShellPin p;
      p.ball = std::string(t[1]);
      p.x = num(t[2]), p.y = num(t[3]), p.z = num(t[4]);
      p.port = std::string(t[5]);
      p.name = unescape_name(t[6]);
      s.pins.push_back(p);
    } else if (k == "gpio") {
      need(3);
      s.gpio.push_back(CV::xy2pos(num(t[1]), num(t[2])));
    } else if (k == "block") {
      need(4);
      s.whole.push_back({bt_of(t[1]), CV::xy2pos(num(t[2]), num(t[3]))});
    } else if (k == "oram") {
      need(3);
      int i = num(t[1]);
      if (i < 0 || i >= 32)
        lr.error("oram strip out of range");
      s.oram[i] = std::stoull(std::string(t[2]), nullptr, 16);
      s.has_oram = true;
    } else if (k == "set") {
      need(7);
      ShellMux m;
      m.bt = bt_of(t[1]);
      m.pos = CV::xy2pos(num(t[2]), num(t[3]));
      if (!bmux_from_name(std::string(t[4]), m.mux))
        lr.error("unknown mux " + std::string(t[4]));
      m.midx = t[5] == "-" ? -1 : num(t[5]);
      m.value = std::string(t[6]);
      s.muxes.push_back(m);
    } else if (k == "inv") {
      need(3);
      rnode_t rn;
      if (!parse_rnode(t[1], rn))
        lr.error("bad routing node " + std::string(t[1]));
      s.invs.push_back({rn, t[2] == "1"});
    } else if (k == "pbit" || k == "cbit") {
      need(4);
      s.raw.push_back(RawBit{k == "pbit", uint32_t(num(t[1])), uint32_t(num(t[2])), t[3] == "1"});
    } else
      lr.error("unknown line " + std::string(k));
  }
  if (!header)
    fail(file + ": empty shell file");
  if (!key.empty() && key != s.key())
    fail(file + ": key " + key + " does not match its contents (" + s.key() + "): the file was edited");
  return s;
}

Shell read_shell(const std::string &path) { return parse_shell(read_file(path), path); }

// ---- extract / apply -----------------------------------------------------------------------

void apply_shell_oram(CV &cv, const Shell &s) {
  if (s.has_oram)
    for (int i = 0; i < 32; i++)
      set_oram_strip(cv, i, s.oram[i]);
}

void apply_shell(CV &cv, const Shell &s, std::vector<std::string> &errors) {
  for (auto &m : s.muxes)
    if (!set_bmux_text(cv, m.bt, m.pos, m.mux, m.midx, m.value))
      errors.push_back("shell: cannot set " + xyname(m.bt, m.pos) + " " + CV::bmux_type_names[m.mux] + "=" + m.value);
  for (auto &i : s.invs)
    if (!cv.inv_set(i.first, i.second))
      errors.push_back("shell: no inverter on " + rnode_name(i.first));
  for (auto &r : s.raw)
    set_raw_bit(cv, r);
}

std::vector<std::string> shell_touched(const CV &cv, const Shell &s) {
  Membership M(cv, s);
  std::vector<std::string> r;
  for (auto &b : cv.bmux_get())
    if (!b.def && M.bmux(b.btype, b.pos, b.midx))
      r.push_back(xyname(b.btype, b.pos) + " " + CV::bmux_type_names[b.mux] + "[" + std::to_string(b.midx) +
                  "] = " + bmux_value_text(b));
  for (auto &i : cv.inv_get())
    if (!i.def && M.node(i.node))
      r.push_back("inverter " + rnode_name(i.node) + " = " + std::to_string(i.value));
  for (auto &l : cv.route_all_active_links())
    if (M.node(l.second))
      r.push_back("routing into " + rnode_name(l.second) + " from " + rnode_name(l.first));
  return r;
}

std::vector<std::string> shell_diff(const CV &cv, const Shell &s, size_t max, size_t &count) {
  Membership M(cv, s);
  std::vector<std::string> r;
  count = 0;
  auto add = [&](const std::string &x) {
    if (r.size() < max)
      r.push_back(x);
    count++;
  };
  std::map<std::tuple<int, pos_t, int, int>, std::string> want;
  for (auto &m : s.muxes)
    want[{int(m.bt), m.pos, int(m.mux), m.midx}] = m.value;
  for (auto &b : cv.bmux_get()) {
    if (!M.bmux(b.btype, b.pos, b.midx))
      continue;
    auto it = want.find({int(b.btype), b.pos, int(b.mux), b.midx});
    std::string have = bmux_value_text(b);
    if (it == want.end()) {
      if (!b.def)
        add("set " + xyname(b.btype, b.pos) + " " + CV::bmux_type_names[b.mux] + "[" + std::to_string(b.midx) +
            "]: shell default, bitstream " + have);
    } else if (it->second != have)
      add("set " + xyname(b.btype, b.pos) + " " + CV::bmux_type_names[b.mux] + "[" + std::to_string(b.midx) +
          "]: shell " + it->second + ", bitstream " + have);
  }
  std::map<rnode_t, bool> winv(s.invs.begin(), s.invs.end());
  for (auto &i : cv.inv_get()) {
    if (!M.node(i.node))
      continue;
    auto it = winv.find(i.node);
    if (it == winv.end() ? !i.def : it->second != i.value)
      add("inverter " + rnode_name(i.node) + ": bitstream " + std::to_string(i.value));
  }
  for (auto &rb : s.raw)
    if (get_bit(cv, rb.pram, rb.a, rb.b) != rb.value)
      add(std::string(rb.pram ? "pbit " : "cbit ") + std::to_string(rb.a) + " " + std::to_string(rb.b));
  for (auto &l : cv.route_all_active_links())
    if (M.node(l.second))
      add("routing into " + rnode_name(l.second));
  return r;
}

Shell extract_shell(const CV &cv, const std::vector<ShellPin> &pins, std::vector<std::string> &errors) {
  Shell s;
  s.pins = pins;
  std::set<pos_t> gpio;
  for (auto &p : pins)
    gpio.insert(CV::xy2pos(p.x, p.y));
  s.gpio.assign(gpio.begin(), gpio.end());
  // Whole blocks (G3 section 6): DQS16 groups serving a shell GPIO block
  // (a DQS16 at (x, y) on the right edge serves GPIO y-2..y+1), the DLL, OCT
  // calibration (TERM), SERPAR and LVL blocks of the HPS DDR3 interface.
  for (uint32_t i = 0; i < cv.di.dqs16_count; i++) {
    pos_t d = cv.di.dqs16s[i].pos;
    int x = CV::pos2x(d), y = CV::pos2y(d);
    bool serves = false;
    for (int dy = -2; dy <= 1; dy++)
      serves |= gpio.count(CV::xy2pos(x, y + dy)) > 0;
    if (serves)
      s.whole.push_back({CV::DQS16, d});
  }
  struct Fixed {
    block_type_t bt;
    int x, y;
  };
  static const Fixed fixed[] = {{CV::DLL, 89, 81},    {CV::TERM, 89, 34}, {CV::SERPAR, 89, 42},
                                {CV::SERPAR, 89, 69}, {CV::LVL, 17, 0},   {CV::LVL, 17, 81}};
  for (auto &f : fixed)
    s.whole.push_back({f.bt, CV::xy2pos(f.x, f.y)});
  std::sort(s.whole.begin(), s.whole.end());
  Membership M(cv, s);

  // Settings.
  std::set<std::pair<pos_t, int>> pinset;
  for (auto &p : pins)
    pinset.insert({CV::xy2pos(p.x, p.y), p.z});
  for (auto &b : cv.bmux_get()) {
    if (b.def)
      continue;
    if (b.btype == CV::GPIO && b.midx >= 0 && gpio.count(b.pos) && !pinset.count({b.pos, b.midx}))
      errors.push_back("GPIO(" + std::to_string(CV::pos2x(b.pos)) + "," + std::to_string(CV::pos2y(b.pos)) + ") pad " +
                       std::to_string(b.midx) + " is not a shell pin but is configured (" +
                       CV::bmux_type_names[b.mux] + "): the shell's block-wide settings would be shared with it");
    if (!M.bmux(b.btype, b.pos, b.midx))
      continue;
    s.muxes.push_back(ShellMux{b.btype, b.pos, b.mux, b.midx, bmux_value_text(b)});
  }
  for (auto &i : cv.inv_get())
    if (!i.def && M.node(i.node))
      s.invs.push_back({i.node, i.value});
  for (auto &l : cv.route_all_active_links())
    if (M.node(l.second))
      errors.push_back("routing into shell input " + rnode_name(l.second) + " (from " + rnode_name(l.first) +
                       "): the shell expects these inputs undriven");
  // The constant ties of the generated HDL that the shell records must be
  // what the bitstream holds (a different .qsys shows up here).
  std::unordered_map<rnode_t, bool> invv;
  for (auto &i : cv.inv_get())
    invv[i.node] = i.value;
  for (auto &t : port_map().ties)
    if (t.shell) {
      rnode_t rn = cv.pnode_to_rnode(t.pn);
      auto it = invv.find(rn);
      if (it == invv.end())
        errors.push_back("tie " + pn_text(t.pn) + ": no inverter on " + (rn ? rnode_name(rn) : std::string("-")));
      else if (it->second == t.value)
        errors.push_back("tie " + pn_text(t.pn) + ": the generated HDL says " + std::to_string(t.value) +
                         ", the bitstream's inverter " + std::to_string(it->second) + " says " +
                         std::to_string(!it->second));
    }

  // Option RAM, JTAG_ID (the design's USERCODE) reset to the device default.
  Device scratch;
  CV &sc = scratch.cv();
  sc.clear();
  apply_quartus_constants(sc);
  const BitOwnership &O = bit_ownership(cv);
  s.has_oram = true;
  for (int i = 0; i < 32; i++) {
    uint64_t v = oram_strip(cv, i), d = oram_strip(sc, i);
    for (int b = 0; b < 40; b++) {
      int32_t o = O.oram_owner(i, b);
      if (o >= 0 && O.owner(o).kind == BitOwner::OPT && O.owner(o).mux == CV::JTAG_ID)
        v = (v & ~(uint64_t(1) << b)) | (d & (uint64_t(1) << b));
    }
    s.oram[i] = v;
  }

  // Raw bits where the mux settings do not give the source's bits, then the
  // bit-level check over every shell-owned position.
  std::vector<std::string> e2;
  apply_shell(sc, s, e2);
  for (auto &e : e2)
    errors.push_back(e);
  scan_owned(cv, M, [&](bool pram, uint32_t a, uint32_t b) {
    bool want = get_bit(cv, pram, a, b);
    if (get_bit(sc, pram, a, b) != want)
      s.raw.push_back(RawBit{pram, a, b, want});
  });
  for (auto &r : s.raw)
    set_raw_bit(sc, r);
  size_t bad = 0, total = 0;
  scan_owned(cv, M, [&](bool pram, uint32_t a, uint32_t b) {
    total++;
    bad += get_bit(cv, pram, a, b) != get_bit(sc, pram, a, b);
  });
  if (bad)
    errors.push_back("internal: " + std::to_string(bad) + " shell bits still differ after raw fix-ups");
  if (total == 0)
    errors.push_back("no shell-owned bits found");
  return s;
}

} // namespace hps
} // namespace qcv
