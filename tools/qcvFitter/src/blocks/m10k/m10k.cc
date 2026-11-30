// M10K codec: settings, contents layout, configuration table, pin map,
// encode and decode. Evidence for every rule: docs/m10k.md.
#include "asm/mistral_private.h" // must come first (Mistral's private mux tables)
#include "blocks/m10k/m10k.h"

#include <algorithm>
#include <cstdio>
#include <set>

namespace qcv {
namespace m10k {

// ---- settings -------------------------------------------------------------------

const std::vector<MuxInfo> &mux_table() {
  static std::vector<MuxInfo> t;
  if (!t.empty())
    return t;
  std::set<int> seen;
  for (const CV::bmux *m = CV::bm_m10k; m->mux != CV::BMNONE; m++) {
    if (m->mux == CV::RAM || !seen.insert(int(m->mux)).second)
      continue; // contents handled apart; B_DMY_DELAY is listed twice, the second is unreachable by name
    MuxInfo i;
    i.mux = m->mux;
    i.type = m->stype;
    switch (m->stype) {
    case CV::MT_MUX: i.def = uint64_t(CV::bmux_sel_entries[m->entries_offset + m->def].sel); break;
    case CV::MT_NUM: i.def = CV::bmux_num_entries[m->entries_offset + m->def].num; break;
    default: i.def = uint64_t(m->def); break;
    }
    t.push_back(i);
  }
  return t;
}

static const MuxInfo *info_of(CV::bmux_type_t m) {
  for (const auto &i : mux_table())
    if (i.mux == m)
      return &i;
  return nullptr;
}

static uint64_t ram_value(const std::vector<uint8_t> &r) {
  uint64_t v = 0;
  for (size_t i = 0; i < r.size() && i < 8; i++)
    v |= uint64_t(r[i]) << (8 * i);
  return v;
}

Settings read_settings(const CV &cv, pos_t pos) {
  Settings S;
  for (const auto &i : mux_table()) {
    CV::bmux_setting_t s;
    if (!cv.bmux_get(CV::M10K, pos, i.mux, 0, s) || s.def)
      continue;
    S.mux[i.mux] = s.type == CV::MT_RAM ? ram_value(s.r) : uint64_t(s.s);
  }
  for (int r = 0; r < 256; r++) {
    CV::bmux_setting_t s;
    if (cv.bmux_get(CV::M10K, pos, CV::RAM, r, s))
      S.ram[size_t(r)] = ram_value(s.r);
  }
  return S;
}

bool write_settings(CV &cv, pos_t pos, const Settings &S, std::string *err) {
  bool ok = true;
  for (const auto &i : mux_table()) {
    auto it = S.mux.find(i.mux);
    uint64_t v = it == S.mux.end() ? i.def : it->second;
    bool r;
    switch (i.type) {
    case CV::MT_MUX: r = cv.bmux_m_set(CV::M10K, pos, i.mux, 0, CV::bmux_type_t(v)); break;
    case CV::MT_NUM: r = cv.bmux_n_set(CV::M10K, pos, i.mux, 0, uint32_t(v)); break;
    case CV::MT_BOOL: r = cv.bmux_b_set(CV::M10K, pos, i.mux, 0, v != 0); break;
    default: r = cv.bmux_r_set(CV::M10K, pos, i.mux, 0, v); break;
    }
    if (!r) {
      ok = false;
      if (err)
        *err += "cannot set " + mux_text(i.mux, v) + "; ";
    }
  }
  for (int r = 0; r < 256; r++)
    if (!cv.bmux_r_set(CV::M10K, pos, CV::RAM, r, S.ram[size_t(r)])) {
      ok = false;
      if (err)
        *err += "cannot set RAM row " + std::to_string(r) + "; ";
    }
  for (const Port &p : S.inv) {
    rnode_t rn = cv.pnode_to_rnode(CV::pnode(CV::M10K, pos, p.pt, -1, p.pi));
    if (!rn || !cv.inv_set(rn, true)) {
      ok = false;
      if (err)
        *err += "no inverter on " + port_text(p) + "; ";
    }
  }
  for (auto &e : S.mux)
    if (!info_of(e.first)) {
      ok = false;
      if (err)
        *err += std::string("not an M10K mux: ") + CV::bmux_type_names[e.first] + "; ";
    }
  return ok;
}

std::string mux_text(CV::bmux_type_t m, uint64_t v) {
  const MuxInfo *i = info_of(m);
  std::string s = std::string(CV::bmux_type_names[m]) + "=";
  if (i && i->type == CV::MT_MUX)
    return s + CV::bmux_type_names[v];
  if (i && i->type == CV::MT_RAM) {
    char b[32];
    snprintf(b, sizeof b, "0x%llx", (unsigned long long)v);
    return s + b;
  }
  return s + std::to_string(v);
}

std::vector<std::string> diff(const Settings &a, const Settings &b) {
  std::vector<std::string> d;
  std::set<int> keys;
  for (auto &e : a.mux)
    keys.insert(int(e.first));
  for (auto &e : b.mux)
    keys.insert(int(e.first));
  for (int k : keys) {
    auto m = CV::bmux_type_t(k);
    const MuxInfo *i = info_of(m);
    uint64_t def = i ? i->def : 0;
    auto ia = a.mux.find(m), ib = b.mux.find(m);
    uint64_t va = ia == a.mux.end() ? def : ia->second, vb = ib == b.mux.end() ? def : ib->second;
    if (va != vb)
      d.push_back(mux_text(m, va) + " / " + mux_text(m, vb).substr(std::string(CV::bmux_type_names[m]).size() + 1));
  }
  for (const Port &p : a.inv)
    if (!b.inv.count(p))
      d.push_back("inverter " + port_text(p) + " 1 / 0");
  for (const Port &p : b.inv)
    if (!a.inv.count(p))
      d.push_back("inverter " + port_text(p) + " 0 / 1");
  int rows = 0;
  for (int r = 0; r < 256; r++)
    if (a.ram[size_t(r)] != b.ram[size_t(r)]) {
      if (rows++ < 4)
        d.push_back("RAM[" + std::to_string(r) + "]");
    }
  if (rows > 4)
    d.push_back(std::to_string(rows - 4) + " more RAM rows");
  return d;
}

// ---- contents ---------------------------------------------------------------------

int abits_of(int dbits) {
  switch (dbits) {
  case 40: return 8;
  case 20: return 9;
  case 10: return 10;
  case 5: return 11;
  case 2: return 12;
  default: return -1;
  }
}
bool width_supported(int dbits) { return abits_of(dbits) > 0; }

// A stored row holds flat bits 40r .. 40r+39 (the 512 x 20 view: row r of 20
// lanes is flat 20r .. 20r+19), bit k of the row being flat bit PERM[k]
// (nextpnr's table, confirmed on Quartus's ROMs), inverted.
static const int PERM[40] = {0, 20, 10, 30, 1, 21, 11, 31, 2, 22, 12, 32, 3, 23, 13, 33, 4, 24, 14, 34,
                             5, 25, 15, 35, 6, 26, 16, 36, 7, 27, 17, 37, 8, 28, 18, 38, 9, 29, 19, 39};

static int flat_index(int dbits, int a, int i) {
  if (dbits >= 5)
    return a * dbits + i;
  // 4096 x 2: eight words per 20-lane row, two per group of five lanes (lane 4 of a group unused).
  int r = a >> 3, s = a & 7;
  return 20 * r + 5 * (s >> 1) + 2 * (s & 1) + i;
}

std::array<uint64_t, 256> contents_to_rows(int dbits, const std::vector<uint8_t> &init) {
  static int inv[40];
  static bool once = false;
  if (!once) {
    for (int k = 0; k < 40; k++)
      inv[PERM[k]] = k;
    once = true;
  }
  std::array<uint64_t, 256> rows;
  rows.fill((uint64_t(1) << 40) - 1); // logical 0 everywhere (stored inverted)
  int words = 1 << abits_of(dbits);
  for (int a = 0; a < words; a++)
    for (int i = 0; i < dbits; i++) {
      size_t b = size_t(a) * size_t(dbits) + size_t(i);
      if (b >= init.size() || !init[b])
        continue;
      int f = flat_index(dbits, a, i);
      rows[size_t(f / 40)] &= ~(uint64_t(1) << inv[f % 40]);
    }
  return rows;
}

std::vector<uint8_t> rows_to_contents(int dbits, const std::array<uint64_t, 256> &rows, bool *canonical) {
  std::vector<uint8_t> flat(10240);
  for (int r = 0; r < 256; r++)
    for (int k = 0; k < 40; k++)
      flat[size_t(r * 40 + PERM[k])] = !((rows[size_t(r)] >> k) & 1);
  int words = 1 << abits_of(dbits);
  std::vector<uint8_t> init(size_t(words) * size_t(dbits));
  std::vector<uint8_t> covered(10240, 0);
  for (int a = 0; a < words; a++)
    for (int i = 0; i < dbits; i++) {
      int f = flat_index(dbits, a, i);
      init[size_t(a) * size_t(dbits) + size_t(i)] = flat[size_t(f)];
      covered[size_t(f)] = 1;
    }
  if (canonical) {
    *canonical = true;
    for (int f = 0; f < 10240; f++)
      if (!covered[size_t(f)] && flat[size_t(f)])
        *canonical = false;
  }
  return init;
}

// ---- cell, pins ---------------------------------------------------------------------------

void Cell::resize() {
  int ab = abits(), db = dbits;
  waddr.assign(size_t(ab), NOPIN);
  raddr.assign(size_t(ab), NOPIN);
  wdata.assign(size_t(db), NOPIN);
  rdata.assign(size_t(db), NOPIN);
  init.assign(size_t(1 << ab) * size_t(db), 0);
}

std::string port_text(const Port &p) {
  return std::string(CV::port_type_names[p.pt]) + (p.pi >= 0 ? "." + std::to_string(p.pi) : "");
}

static bool is_net(int32_t n) { return n != NOPIN && n != K0 && n != K1; }
// A ROM reads on the block's port A in true dual port mode (Quartus's choice),
// except in the 40-bit mode and when it has a read enable: then on port B, as
// a simple dual port block that never writes.
static bool rom_reads_a(const Cell &c) { return c.rom && c.dbits != 40 && !is_net(c.re); }

static int addr_offset(int dbits) { return 12 - abits_of(dbits); }

static std::vector<Port> write_lanes(int dbits, int i) {
  std::vector<Port> v;
  switch (dbits) {
  case 40: v.push_back(i < 20 ? Port{CV::DATAAIN, i} : Port{CV::DATABIN, i - 20}); break;
  case 20: v.push_back({CV::DATAAIN, i}); break;
  case 10: v = {{CV::DATAAIN, i}, {CV::DATAAIN, 10 + i}}; break;
  case 5:
    for (int g = 0; g < 4; g++)
      v.push_back({CV::DATAAIN, 5 * g + i});
    break;
  case 2:
    for (int g = 0; g < 4; g++)
      for (int h = 0; h < 2; h++)
        v.push_back({CV::DATAAIN, 5 * g + 2 * h + i});
    break;
  }
  return v;
}

static Port read_lane(const Cell &c, int i) {
  if (c.dbits == 40)
    return i < 20 ? Port{CV::DATAAOUT, i} : Port{CV::DATABOUT, i - 20};
  return rom_reads_a(c) ? Port{CV::DATAAOUT, i} : Port{CV::DATABOUT, i};
}

std::vector<PinUse> pin_uses(const Cell &c) {
  std::vector<PinUse> u;
  int off = addr_offset(c.dbits), ab = c.abits();
  u.push_back({"CLK0", 0, false, false, {{CV::CLKIN, 0}}});
  if (c.rdclk == 1)
    u.push_back({"CLK1", 0, false, false, {{CV::CLKIN, 1}}});
  if (!c.rom) {
    for (int i = 0; i < ab; i++)
      u.push_back({"A_ADDR", i, false, false, {{CV::ADDRA, off + i}}});
    for (int i = 0; i < c.dbits; i++)
      u.push_back({"A_DATA", i, false, false, write_lanes(c.dbits, i)});
    u.push_back({"A_WE", 0, false, true, {{CV::WREN, 0}, {CV::WREN, 1}}});
  }
  port_type_t rap = rom_reads_a(c) ? CV::ADDRA : CV::ADDRB;
  for (int i = 0; i < ab; i++)
    u.push_back({"B_ADDR", i, false, false, {{rap, off + i}}});
  for (int i = 0; i < c.dbits; i++)
    u.push_back({"B_DATA", i, true, false, {read_lane(c, i)}});
  u.push_back({"B_RE", 0, false, true, {{CV::RDEN, 0}, {CV::RDEN, 1}}});
  u.push_back({"CE", 0, false, true, {{CV::ENABLE, 0}, {CV::ENABLE, 1}}});
  return u;
}

int32_t pin_value(const Cell &c, const std::string &pin, int bit) {
  if (pin == "CLK0") return c.clk0;
  if (pin == "CLK1") return c.clk1;
  if (pin == "A_ADDR") return c.waddr[size_t(bit)];
  if (pin == "A_DATA") return c.wdata[size_t(bit)];
  if (pin == "A_WE") return c.we;
  if (pin == "B_ADDR") return c.raddr[size_t(bit)];
  if (pin == "B_DATA") return c.rdata[size_t(bit)];
  if (pin == "B_RE") return c.re;
  if (pin == "CE") return c.ce;
  return NOPIN;
}
static void set_pin(Cell &c, const std::string &pin, int bit, int32_t n) {
  if (pin == "CLK0") c.clk0 = n;
  else if (pin == "CLK1") c.clk1 = n;
  else if (pin == "A_ADDR") c.waddr[size_t(bit)] = n;
  else if (pin == "A_DATA") c.wdata[size_t(bit)] = n;
  else if (pin == "A_WE") c.we = n;
  else if (pin == "B_ADDR") c.raddr[size_t(bit)] = n;
  else if (pin == "B_DATA") c.rdata[size_t(bit)] = n;
  else if (pin == "B_RE") c.re = n;
  else if (pin == "CE") c.ce = n;
}
void block_pins(const Cell &c, const PinChoice &pc, std::map<Port, int32_t> &in, std::map<Port, int32_t> &out) {
  for (const auto &u : pin_uses(c)) {
    int32_t n = pin_value(c, u.pin, u.bit);
    if (!is_net(n))
      continue;
    if (u.output)
      out[u.ports[0]] = n;
    else if (u.choice) {
      int w = u.pin == "A_WE" ? pc.we : u.pin == "B_RE" ? pc.re : pc.ce;
      for (const auto &p : u.ports)
        if (p.pi == w)
          in[p] = n;
    } else
      for (const auto &p : u.ports)
        in[p] = n;
  }
}

// ---- configuration table -----------------------------------------------------------------
// The clock-network selects are not understood one by one: each supported
// configuration carries the values Quartus wrote for it (docs/m10k.md 4.3).
namespace {
struct Config {
  const char *name;
  bool rom;
  int w40;      // dbits == 40: 1, < 40: 0
  int outreg;   // -1: either
  int rdclk;
  int ce;       // CE is a net
  int re;       // RE is a net (-1: either)
  bool observed;
  std::vector<std::pair<CV::bmux_type_t, uint64_t>> fixed;
};
const std::vector<Config> &configs() {
  static const std::vector<Config> t = {
      {"sdp-ce-outreg", false, 0, 1, 0, 1, -1, true, {{CV::TOP_CLK_SEL, 1}, {CV::TOP_OUTCLK_SEL, 1}}},
      {"sdp", false, 0, 0, 0, 0, -1, false, {{CV::TOP_CLK_SEL, 1}}},
      {"sdp40-outreg", false, 1, 1, 0, 0, -1, true, {{CV::TOP_CLK_SEL, 1}}},
      {"sdp40", false, 1, 0, 0, 0, -1, false, {{CV::TOP_CLK_SEL, 1}}},
      {"sdp-rdclk1-ce-outreg", false, 0, 1, 1, 1, -1, true,
       {{CV::TOP_CLK_SEL, 1}, {CV::BOT_CLK_SEL, 1}, {CV::TOP_CORECLK_SEL, 1}, {CV::BOT_1_CORECLK_SEL, 1},
        {CV::BOT_1_INCLK_SEL, 1}, {CV::BOT_1_OUTCLK_SEL, 1}}},
      {"sdp40-rdclk1-ce", false, 1, 0, 1, 1, -1, true,
       {{CV::TOP_CLK_SEL, 1}, {CV::BOT_CLK_SEL, 1}, {CV::TOP_CORECLK_SEL, 1}, {CV::BOT_1_CORECLK_SEL, 1},
        {CV::BOT_1_OUTCLK_SEL, 1}}},
      {"rom", true, 0, -1, 0, 0, 0, true,
       {{CV::TOP_CLK_SEL, 1}, {CV::BOT_1_CORECLK_SEL, 1}, {CV::BOT_1_INCLK_SEL, 1}, {CV::BOT_1_OUTCLK_SEL, 1},
        {CV::TRUE_DUAL_PORT, 1}}},
      {"rom-re", true, 0, -1, 0, 0, 1, false, {{CV::TOP_CLK_SEL, 1}}},
      {"rom40-outreg", true, 1, 1, 0, 0, 0, true, {{CV::TOP_CLK_SEL, 1}, {CV::BOT_1_INCLK_SEL, 1}, {CV::BOT_R_SEL, 1}}},
      {"rom40", true, 1, 0, 0, 0, 0, false, {{CV::TOP_CLK_SEL, 1}, {CV::BOT_1_INCLK_SEL, 1}, {CV::BOT_R_SEL, 1}}},
  };
  return t;
}
} // namespace

bool encode(const Cell &c, const PinChoice &pc, Settings &S, std::string &err, bool *extrapolated) {
  S = Settings();
  if (!width_supported(c.dbits)) {
    err = "data width " + std::to_string(c.dbits) + " not supported (2, 5, 10, 20, 40)";
    return false;
  }
  bool hasce = is_net(c.ce);
  if (c.ce == K0 || c.re == K0) {
    err = "clock or read enable tied to 0";
    return false;
  }
  const Config *cf = nullptr;
  for (const auto &k : configs())
    if (k.rom == c.rom && k.w40 == (c.dbits == 40) && (k.outreg < 0 || k.outreg == int(c.outreg)) &&
        k.rdclk == c.rdclk && k.ce == int(hasce) && (k.re < 0 || k.re == int(is_net(c.re))))
      cf = &k;
  if (!cf) {
    err = std::string(c.rom ? "ROM" : "SDP") + " width " + std::to_string(c.dbits) + " outreg " +
          std::to_string(c.outreg) + " rdclk " + std::to_string(c.rdclk) + (hasce ? " with CE" : " without CE") +
          ": configuration not in the table";
    return false;
  }
  if ((pc.we >= 0) != (!c.rom && is_net(c.we)) || (pc.re >= 0) != is_net(c.re) || (pc.ce >= 0) != hasce) {
    err = "pin choices do not match the cell's enables";
    return false;
  }
  if (extrapolated)
    *extrapolated = !cf->observed;
  auto put = [&](CV::bmux_type_t m, uint64_t v) {
    const MuxInfo *i = info_of(m);
    if (i && i->def == v)
      S.mux.erase(m);
    else
      S.mux[m] = v;
  };
  for (auto &f : cf->fixed)
    put(f.first, f.second);
  put(CV::DISABLE_UNUSED, 0);
  for (auto m : {CV::A_SAEN_DELAY, CV::B_SAEN_DELAY, CV::A_WL_DELAY, CV::B_WL_DELAY})
    put(m, 2);
  put(CV::A_SA_WREN_DELAY, 1);
  put(CV::B_SA_WREN_DELAY, 1);
  put(CV::A_WR_TIMER_PULSE, 0x0b);
  put(CV::B_WR_TIMER_PULSE, 0x0b);
  bool used_a = true, used_b = !rom_reads_a(c);
  uint64_t wr = c.rom ? CV::FAST : c.rdw_old ? CV::SLOW : CV::FAST;
  if (used_a) {
    put(CV::A_DATA_WIDTH, uint64_t(c.dbits));
    put(CV::A_DATA_FLOW_THRU, c.dbits != 40);
    put(CV::A_FAST_WRITE, wr);
  }
  if (used_b) {
    put(CV::B_DATA_WIDTH, uint64_t(c.dbits));
    put(CV::B_DATA_FLOW_THRU, c.dbits != 40);
    put(CV::B_FAST_WRITE, wr);
  }
  if (c.outreg) {
    if (c.dbits == 40 || rom_reads_a(c))
      put(CV::A_OUTPUT_SEL, CV::REG);
    if (!rom_reads_a(c))
      put(CV::B_OUTPUT_SEL, CV::REG);
  }
  // Write enable: WREN.n through W_SEL = n, then W_INV; active high after
  // W_INV, and an unrouted WREN reads 1, so a ROM sets W_INV (never writes).
  if (c.rom) {
    put(CV::TOP_W_INV, 1);
    put(CV::BOT_W_INV, 1);
  } else {
    if (pc.we >= 0) {
      put(CV::TOP_W_SEL, uint64_t(pc.we));
      put(CV::BOT_W_SEL, uint64_t(pc.we));
    }
    put(CV::TOP_W_INV, c.we_inv);
    put(CV::BOT_W_INV, c.we_inv);
  }
  // Read enable: RDEN.0 is R_SEL = 1, RDEN.1 is R_SEL = 0.
  if (pc.re >= 0) {
    put(CV::TOP_R_SEL, pc.re == 0 ? 1 : 0);
    put(CV::BOT_R_SEL, pc.re == 0 ? 1 : 0);
  }
  if (pc.ce >= 0)
    put(CV::TOP_CE0_SEL, uint64_t(pc.ce));
  // A fixed input tied to 0: its pins stay unrouted (1) with the input inverter set.
  for (const auto &u : pin_uses(c))
    if (!u.output && !u.choice && pin_value(c, u.pin, u.bit) == K0) {
      for (const auto &p : u.ports)
        S.inv.insert(p);
      if (extrapolated)
        *extrapolated = true; // not seen in a Quartus bitstream (docs/m10k.md 4.4)
    }
  S.ram = contents_to_rows(c.dbits, c.init);
  return true;
}

bool decode(const Settings &s, const std::map<Port, int32_t> &in, const std::map<Port, int32_t> &out, Cell &c,
            PinChoice &pc, std::string &why) {
  auto get = [&](CV::bmux_type_t m) {
    auto it = s.mux.find(m);
    if (it != s.mux.end())
      return it->second;
    const MuxInfo *i = info_of(m);
    return i ? i->def : uint64_t(0);
  };
  c = Cell();
  pc = PinChoice();
  bool tdp = get(CV::TRUE_DUAL_PORT);
  int aw = int(get(CV::A_DATA_WIDTH)), bw = int(get(CV::B_DATA_WIDTH));
  bool any_wren = in.count({CV::WREN, 0}) || in.count({CV::WREN, 1});
  if (tdp) {
    if (any_wren || bw != 1) {
      why = "true dual port with a write port or a port B: not supported";
      return false;
    }
    c.rom = true;
    c.dbits = aw;
  } else {
    if (aw != bw) {
      why = "mixed widths " + std::to_string(aw) + "/" + std::to_string(bw) + ": not supported";
      return false;
    }
    c.dbits = aw;
    c.rom = !any_wren && get(CV::TOP_W_INV);
  }
  if (!width_supported(c.dbits)) {
    why = "width " + std::to_string(c.dbits) + " not supported";
    return false;
  }
  if (in.count({CV::RDEN, 0}) || in.count({CV::RDEN, 1}))
    c.re = 1 << 30; // a net (placeholder until the pins are read): selects the read port
  c.outreg = get(c.dbits == 40 || rom_reads_a(c) ? CV::A_OUTPUT_SEL : CV::B_OUTPUT_SEL) == CV::REG;
  c.rdclk = get(CV::BOT_CLK_SEL) == 1 ? 1 : 0;
  c.rdw_old = !c.rom && get(CV::A_FAST_WRITE) == CV::SLOW;
  c.we_inv = !c.rom && get(CV::TOP_W_INV);
  c.resize();
  std::set<Port> used;
  for (const auto &u : pin_uses(c)) {
    const auto &m = u.output ? out : in;
    if (u.output) {
      auto it = m.find(u.ports[0]);
      if (it != m.end()) {
        set_pin(c, u.pin, u.bit, it->second);
        used.insert(u.ports[0]);
      }
      continue;
    }
    int32_t net = NOPIN;
    int which = -1;
    bool bad = false;
    for (size_t k = 0; k < u.ports.size(); k++) {
      auto it = m.find(u.ports[k]);
      int32_t n = it == m.end() ? NOPIN : it->second;
      if (u.choice) {
        if (n != NOPIN) {
          if (which >= 0)
            bad = true;
          which = u.ports[k].pi;
          net = n;
          used.insert(u.ports[k]);
        }
      } else {
        if (n == NOPIN && s.inv.count(u.ports[k]))
          n = K0; // unrouted, inverted: reads 0
        if (k == 0)
          net = n;
        else if (n != net)
          bad = true;
        if (n != NOPIN)
          used.insert(u.ports[k]);
      }
    }
    if (bad) {
      why = u.pin + "[" + std::to_string(u.bit) + "]: its ports carry different nets";
      return false;
    }
    set_pin(c, u.pin, u.bit, net);
    if (u.choice) {
      if (u.pin == "A_WE") pc.we = which;
      if (u.pin == "B_RE") pc.re = which;
      if (u.pin == "CE") pc.ce = which;
    }
  }
  for (const Port &p : s.inv)
    if (!used.count(p) || in.count(p)) {
      why = "inverter on " + port_text(p) + " not modelled";
      return false;
    }
  for (const auto *m : {&in, &out})
    for (auto &e : *m)
      if (!used.count(e.first)) {
        why = "port " + port_text(e.first) + " in use, no meaning in a " + (c.rom ? "ROM" : "SDP") + " of width " +
              std::to_string(c.dbits);
        return false;
      }
  bool canon = true;
  c.init = rows_to_contents(c.dbits, s.ram, &canon);
  if (!canon) {
    why = "contents outside the words of the width";
    return false;
  }
  Settings back;
  std::string err;
  if (!encode(c, pc, back, err)) {
    why = err;
    return false;
  }
  auto d = diff(s, back);
  if (!d.empty()) {
    why = "settings differ from the encoding of the cell found:";
    for (auto &x : d)
      why += " " + x;
    return false;
  }
  return true;
}

std::vector<std::string> compare(const Cell &a, const Cell &b) {
  std::vector<std::string> d;
  auto chk = [&](bool same, const std::string &what) {
    if (!same)
      d.push_back(what);
  };
  chk(a.rom == b.rom, "mode");
  chk(a.dbits == b.dbits, "width");
  if (!d.empty())
    return d;
  chk(a.outreg == b.outreg, "outreg");
  chk(a.rdclk == b.rdclk, "rdclk");
  auto in = [](int32_t n) { return n == K1 ? NOPIN : n; };
  chk(in(a.clk0) == in(b.clk0), "CLK0");
  if (a.rdclk)
    chk(in(a.clk1) == in(b.clk1), "CLK1");
  chk(in(a.ce) == in(b.ce), "CE");
  chk(in(a.re) == in(b.re), "B_RE");
  if (!a.rom) {
    chk(a.rdw_old == b.rdw_old, "RDW");
    chk(a.we_inv == b.we_inv, "WE_INV");
    chk(in(a.we) == in(b.we), "A_WE");
    for (size_t i = 0; i < a.waddr.size(); i++)
      chk(in(a.waddr[i]) == in(b.waddr[i]), "A_ADDR[" + std::to_string(i) + "]");
    for (size_t i = 0; i < a.wdata.size(); i++)
      chk(in(a.wdata[i]) == in(b.wdata[i]), "A_DATA[" + std::to_string(i) + "]");
  }
  for (size_t i = 0; i < a.raddr.size(); i++)
    chk(in(a.raddr[i]) == in(b.raddr[i]), "B_ADDR[" + std::to_string(i) + "]");
  for (size_t i = 0; i < a.rdata.size(); i++)
    chk(a.rdata[i] == b.rdata[i], "B_DATA[" + std::to_string(i) + "]");
  chk(a.init == b.init, "INIT");
  return d;
}

} // namespace m10k
} // namespace qcv
