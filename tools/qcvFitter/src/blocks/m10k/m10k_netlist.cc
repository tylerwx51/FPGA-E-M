// M10K netlist cells: MISTRAL_M10K (Yosys) and QCV_M10K (docs/m10k.md
// section 3) to and from m10k::Cell.
#include "asm/lnetlist.h"
#include "blocks/m10k/m10k.h"
#include "netlist/netlist.h"

#include <set>

namespace qcv {
namespace m10k {

bool is_m10k_type(const std::string &t) { return t == "MISTRAL_M10K" || t == "QCV_M10K"; }

static std::vector<uint8_t> parse_bits_param(const std::string &s, size_t n) {
  std::vector<uint8_t> v(n, 0);
  size_t len = s.size();
  while (len && s[len - 1] == ' ')
    len--; // Yosys marks a string that looks like bits with a trailing space
  for (size_t i = 0; i < n && i < len; i++)
    v[i] = s[len - 1 - i] == '1';
  return v;
}

static std::string text_param(const Netlist &nl, uint32_t cell, const char *k, const char *dflt) {
  const Param *p = nl.param(cell, k);
  if (!p)
    return dflt;
  std::string s = p->value;
  while (!s.empty() && s.back() == ' ')
    s.pop_back();
  return s;
}

bool cell_from_netlist(const Netlist &nl, uint32_t ci, Cell &c, std::string &err) {
  const qcv::Cell &C = nl.cells[ci];
  const std::string &type = nl.type_name(C);
  bool yosys = type == "MISTRAL_M10K";
  if (!yosys && type != "QCV_M10K") {
    err = "not an M10K cell: " + type;
    return false;
  }
  c = Cell();
  int abits;
  if (yosys) {
    c.dbits = int(nl.param_bits(ci, "CFG_DBITS", 10));
    abits = int(nl.param_bits(ci, "CFG_ABITS", 10));
    c.we_inv = c.dbits != 40; // bram_m10k_map.v: A1EN = !we except in the 40-bit mode
    c.rdw_old = true;         // the cell's model reads old data (it is not transparent)
  } else {
    std::string mode = text_param(nl, ci, "MODE", "SDP");
    if (mode != "SDP" && mode != "ROM" && mode != "TDP") {
      err = "MODE " + mode + " not supported";
      return false;
    }
    c.rom = mode == "ROM";
    c.tdp = mode == "TDP";
    c.ce_inv = nl.param_bits(ci, "CE_INV", 0) != 0;
    c.dbits = int(nl.param_bits(ci, "DBITS", 20));
    abits = abits_of(c.dbits);
    c.outreg = nl.param_bits(ci, "OUTREG", 0) != 0;
    c.rdclk = int(nl.param_bits(ci, "RDCLK", 0));
    c.we_inv = nl.param_bits(ci, "WE_INV", 0) != 0;
    std::string rdw = text_param(nl, ci, "RDW", "OLD");
    if (rdw != "OLD" && rdw != "DONTCARE") {
      err = "RDW " + rdw + " not supported";
      return false;
    }
    c.rdw_old = rdw == "OLD";
  }
  if (!width_supported(c.dbits)) {
    err = "data width " + std::to_string(c.dbits) + " not supported (1, 2, 5, 10, 20, 40)";
    return false;
  }
  int hw = abits_of(c.dbits);
  if (abits < 1 || abits > hw) {
    err = "address width " + std::to_string(abits) + " for data width " + std::to_string(c.dbits);
    return false;
  }
  c.resize();
  // Contents: logical words of the cell; missing high address bits read as 0.
  {
    const Param *p = nl.param(ci, "INIT");
    std::vector<uint8_t> v = p ? parse_bits_param(p->value, size_t(1 << abits) * size_t(c.dbits)) : std::vector<uint8_t>();
    for (size_t i = 0; i < v.size(); i++)
      c.init[i] = v[i];
  }
  std::set<int32_t> port_net;
  for (const auto &tp : nl.ports)
    port_net.insert(tp.nets.begin(), tp.nets.end());
  auto net = [&](const char *port, int bit, bool output) -> int32_t {
    int32_t n = nl.pin_net(ci, port, bit);
    if (n < 0)
      return NOPIN;
    if (n == NET_CONST0)
      return output ? NOPIN : K0;
    if (n == NET_CONST1)
      return output ? NOPIN : K1;
    if (n == NET_CONSTX || n == NET_CONSTZ)
      return NOPIN;
    return n;
  };
  const char *p_clk = yosys ? "CLK1" : "CLK0";
  const char *p_wa = yosys ? "A1ADDR" : "A_ADDR", *p_wd = yosys ? "A1DATA" : "A_DATA", *p_we = yosys ? "A1EN" : "A_WE";
  const char *p_ra = yosys ? "B1ADDR" : "B_ADDR", *p_rd = yosys ? "B1DATA" : "B_DATA", *p_re = yosys ? "B1EN" : "B_RE";
  c.clk0 = net(p_clk, 0, false);
  if (!yosys) {
    c.clk1 = net("CLK1", 0, false);
    c.ce = net("CE", 0, false);
  }
  for (int i = 0; i < hw; i++) {
    c.waddr[size_t(i)] = i < abits ? net(p_wa, i, false) : K0;
    c.raddr[size_t(i)] = i < abits ? net(p_ra, i, false) : K0;
  }
  for (int i = 0; i < c.dbits; i++) {
    c.wdata[size_t(i)] = net(p_wd, i, false);
    c.rdata[size_t(i)] = net(p_rd, i, true);
  }
  c.we = net(p_we, 0, false);
  c.re = net(p_re, 0, false);
  if (c.rom)
    c.we = NOPIN;
  if (c.tdp) {
    c.a_re = net("A_RE", 0, false);
    c.b_we = net("B_WE", 0, false);
    for (int i = 0; i < c.dbits; i++) {
      c.a_rdata[size_t(i)] = net("A_RDATA", i, true);
      c.b_wdata[size_t(i)] = net("B_WDATA", i, false);
    }
    if (c.a_re == K1)
      c.a_re = NOPIN;
    if (c.a_re == K0) {
      err = "port A read enable tied to 0";
      return false;
    }
    // Port B's write enable after WE_INV: a constant that never writes is K0.
    if (c.b_we == K0 || c.b_we == K1 || c.b_we == NOPIN) {
      bool level = c.b_we != K0;
      c.b_we = level != c.we_inv ? NOPIN : K0;
    }
    if (c.b_we == K0) // never written: the data has no meaning, constants need no pin
      for (auto &d : c.b_wdata)
        if (d == K0 || d == K1)
          d = NOPIN;
  }

  // ---- fold constants ----
  if (!c.rom && (c.we == NOPIN || c.we == K0 || c.we == K1)) {
    bool level = c.we != K0; // unconnected reads 1
    if (level != c.we_inv) {
      c.we = NOPIN; // writes every cycle
      if (!c.tdp)
        c.we_inv = false;
    } else if (c.tdp) {
      err = "true dual port whose port A never writes: not supported";
      return false;
    } else
      c.rom = true; // never writes
  }
  if (c.rom) {
    std::fill(c.waddr.begin(), c.waddr.end(), NOPIN);
    std::fill(c.wdata.begin(), c.wdata.end(), NOPIN);
    c.we = NOPIN;
    c.we_inv = false;
    c.rdw_old = false;
  }
  for (int32_t *p : {&c.re, &c.ce, &c.clk1})
    if (*p == K1)
      *p = NOPIN;
  if (c.re == K0 || c.ce == K0) {
    err = "read or clock enable tied to 0";
    return false;
  }
  if (c.ce_inv && c.ce == NOPIN) {
    err = "inverted CE that is constant (never or always enabled)";
    return false;
  }
  if (c.clk0 == NOPIN || c.clk0 == K0 || c.clk0 == K1) {
    err = "no clock";
    return false;
  }
  if (c.rdclk == 1 && (c.clk1 == NOPIN || c.clk1 == K0)) {
    err = "RDCLK 1 without CLK1";
    return false;
  }
  if (c.rdclk == 0)
    c.clk1 = NOPIN;
  // Address bits tied to 0: the pin is left unrouted (it reads 1) and the
  // contents move to match (word a goes to a ^ mask).
  uint32_t mask = 0;
  for (int i = 0; i < hw; i++) {
    int32_t r = c.raddr[size_t(i)], w = c.rom ? K0 : c.waddr[size_t(i)];
    if (r == K1 || r == NOPIN)
      r = NOPIN;
    if (w == K1 || w == NOPIN)
      w = c.rom ? K0 : NOPIN;
    if (r == K0 && w == K0)
      mask |= 1u << i;
    else if (r == K0 || (!c.rom && w == K0)) {
      err = "address bit " + std::to_string(i) + " tied to 0 on one port only";
      return false;
    }
  }
  for (int i = 0; i < hw; i++) {
    for (auto *v : {&c.raddr, &c.waddr})
      if ((*v)[size_t(i)] == K0 || (*v)[size_t(i)] == K1)
        (*v)[size_t(i)] = NOPIN;
  }
  if (mask) {
    std::vector<uint8_t> n(c.init.size());
    size_t words = size_t(1) << hw;
    for (size_t a = 0; a < words; a++)
      for (int i = 0; i < c.dbits; i++)
        n[a * size_t(c.dbits) + size_t(i)] = c.init[(a ^ mask) * size_t(c.dbits) + size_t(i)];
    c.init = n;
  }
  // Write data tied to a constant: 1 is an unrouted pin; 0 too where the
  // bit is never read (Yosys leaves unread bits on dangling wires).
  auto read = [&](int32_t n) {
    return n != NOPIN && (nl.nets[size_t(n)].sink_begin != nl.nets[size_t(n)].sink_end || port_net.count(n));
  };
  for (int i = 0; i < c.dbits; i++) {
    int32_t &d = c.wdata[size_t(i)];
    if (d == K1)
      d = NOPIN;
    else if (d == K0 && !read(c.rdata[size_t(i)]) && !(c.tdp && read(c.a_rdata[size_t(i)])))
      d = NOPIN; // never read: no need for a 0 (else the encoder inverts the unrouted pin)
  }
  return true;
}

bool is_mistral(const Cell &c) {
  if (c.tdp || c.ce_inv || c.dbits == 1 || c.outreg || c.rdclk != 0 || (c.ce != NOPIN && c.ce != K1))
    return false;
  if (c.rom)
    return true;
  return c.rdw_old && c.we_inv == (c.dbits != 40);
}

static void bits32(LNetlist::Cell &x, const char *k, uint64_t v) { x.param_bits(k, v, 32); }

void add_to_lnetlist(const Cell &c, const std::string &name, LNetlist &nl) {
  bool y = is_mistral(c);
  auto &x = nl.add_cell(name, y ? "MISTRAL_M10K" : "QCV_M10K");
  auto in = [](int32_t n) { return n == NOPIN ? int32_t(LNetlist::C1) : n; };
  auto out = [](int32_t n) { return n == NOPIN ? int32_t(LNetlist::CX) : n; };
  int ab = c.abits();
  std::string init(c.init.size(), '0');
  for (size_t i = 0; i < c.init.size(); i++)
    init[c.init.size() - 1 - i] = c.init[i] ? '1' : '0';
  if (y) {
    bits32(x, "CFG_ABITS", uint64_t(ab));
    bits32(x, "CFG_DBITS", uint64_t(c.dbits));
    x.params.push_back({"INIT", init});
    x.conn("CLK1", in(c.clk0));
    for (int i = 0; i < ab; i++) {
      x.conn("A1ADDR", c.rom ? int32_t(LNetlist::C0) : in(c.waddr[size_t(i)]), false, i);
      x.conn("B1ADDR", in(c.raddr[size_t(i)]), false, i);
    }
    for (int i = 0; i < c.dbits; i++) {
      x.conn("A1DATA", c.rom ? int32_t(LNetlist::C0) : in(c.wdata[size_t(i)]), false, i);
      x.conn("B1DATA", out(c.rdata[size_t(i)]), true, i);
    }
    // A ROM never writes: A1EN = 1 (0 in the 40-bit mode), as Yosys ties it.
    x.conn("A1EN", c.rom ? int32_t(c.dbits != 40 ? LNetlist::C1 : LNetlist::C0) : in(c.we));
    x.conn("B1EN", in(c.re));
    return;
  }
  x.params.push_back({"MODE", c.tdp ? "TDP" : c.rom ? "ROM" : "SDP"});
  bits32(x, "DBITS", uint64_t(c.dbits));
  bits32(x, "OUTREG", c.outreg);
  bits32(x, "RDCLK", uint64_t(c.rdclk));
  x.params.push_back({"RDW", c.rdw_old ? "OLD" : "DONTCARE"});
  bits32(x, "WE_INV", c.we_inv);
  if (c.ce_inv)
    bits32(x, "CE_INV", 1);
  x.params.push_back({"INIT", init});
  x.conn("CLK0", in(c.clk0));
  if (c.rdclk)
    x.conn("CLK1", in(c.clk1));
  x.conn("CE", in(c.ce));
  if (!c.rom) {
    for (int i = 0; i < ab; i++)
      x.conn("A_ADDR", in(c.waddr[size_t(i)]), false, i);
    for (int i = 0; i < c.dbits; i++)
      x.conn("A_DATA", in(c.wdata[size_t(i)]), false, i);
    x.conn("A_WE", in(c.we));
  }
  if (c.tdp) {
    x.conn("A_RE", in(c.a_re));
    for (int i = 0; i < c.dbits; i++) {
      x.conn("A_RDATA", out(c.a_rdata[size_t(i)]), true, i);
      x.conn("B_WDATA", in(c.b_wdata[size_t(i)]), false, i);
    }
    x.conn("B_WE", c.b_we == K0 ? int32_t(c.we_inv ? LNetlist::C1 : LNetlist::C0) : in(c.b_we));
  }
  for (int i = 0; i < ab; i++)
    x.conn("B_ADDR", in(c.raddr[size_t(i)]), false, i);
  for (int i = 0; i < c.dbits; i++)
    x.conn("B_DATA", out(c.rdata[size_t(i)]), true, i);
  x.conn("B_RE", in(c.re));
}

} // namespace m10k
} // namespace qcv
