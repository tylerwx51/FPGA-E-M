// B2: MLAB memory, netlist/.pack side and the unfit / asm hooks (docs/mlab.md).
#include "asm/devextra.h"
#include "asm/lnetlist.h"
#include "asm/unfit.h"
#include "blocks/mlab/mlab.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "netlist/netlist.h"

namespace qcv {
namespace mlab {

using lab::NONE;

namespace {
std::string xy(pos_t pos) { return std::to_string(CV::pos2x(pos)) + "_" + std::to_string(CV::pos2y(pos)); }
} // namespace

// ---- netlist -> MemLab ---------------------------------------------------------------

bool from_pack(const Netlist &nl, const std::vector<std::pair<int, const PackedAlm *>> &alms, MemLab &m,
               std::string &err) {
  m = MemLab();
  auto fail = [&](const std::string &s) {
    err = s;
    return false;
  };
  // Input pin: unconnected / x / z as 0 (Yosys), constants 0 and 1, else the net.
  auto inp = [&](uint32_t c, const char *port, int bit = 0) -> int32_t {
    int32_t n = nl.pin_net(c, port, bit);
    if (n < 0 || n == NET_CONSTX || n == NET_CONSTZ)
      return K0;
    return n;
  };
  bool have_port = false;
  for (auto &e : alms) {
    int a = e.first;
    const PackedAlm &PA = *e.second;
    if (a < 0 || a >= ALMS_PER_LAB)
      return fail("ALM " + PA.name + ": bad index");
    for (int s : {SLOT_LUT6, SLOT_T_LUT, SLOT_B_LUT, SLOT_T_ARITH, SLOT_B_ARITH})
      if (!PA.cell[size_t(s)].empty())
        return fail("ALM " + PA.name + ": logic in a memory LAB (" + alm_slot_names[s] + ")");
    for (int s : {SLOT_T_FF1, SLOT_B_FF0})
      if (!PA.cell[size_t(s)].empty())
        return fail("ALM " + PA.name + ": " + alm_slot_names[s] + " holds the memory's write data");
    int32_t ra[ABITS];
    bool ra_set = false;
    for (int h = 0; h < 2; h++) {
      const std::string &cn = PA.cell[size_t(SLOT_T_MLAB + h)];
      const std::string &fn = PA.cell[size_t(h ? SLOT_B_FF1 : SLOT_T_FF0)];
      if (cn.empty()) {
        if (!fn.empty())
          return fail("ALM " + PA.name + ": read register without a memory bit in its half");
        continue;
      }
      int32_t c = nl.find_cell(cn);
      if (c < 0 || nl.cells[size_t(c)].kind != CellKind::MLAB)
        return fail("ALM " + PA.name + ": " + cn + " is not a MISTRAL_MLAB");
      uint32_t cu = uint32_t(c);
      int32_t clk = inp(cu, "CLK1"), we = inp(cu, "A1EN"), wa[ABITS];
      for (int i = 0; i < ABITS; i++)
        wa[i] = inp(cu, "A1ADDR", i);
      if (!have_port) {
        m.clk = clk;
        m.we = we;
        for (int i = 0; i < ABITS; i++)
          m.waddr[i] = wa[i];
        have_port = true;
      } else {
        bool same = m.clk == clk && m.we == we;
        for (int i = 0; i < ABITS; i++)
          same &= m.waddr[i] == wa[i];
        if (!same)
          return fail(cn + ": write port (address, enable, clock) differs from the LAB's other cells");
      }
      int32_t r[ABITS];
      for (int i = 0; i < ABITS; i++)
        r[i] = inp(cu, "B1ADDR", i);
      if (ra_set) {
        for (int i = 0; i < ABITS; i++)
          if (r[i] != ra[i])
            return fail(cn + ": read address differs from the other half of its ALM");
      } else {
        for (int i = 0; i < ABITS; i++)
          ra[i] = r[i];
        ra_set = true;
      }
      Bit &B = m.bit[a][h];
      B.used = true;
      B.wdata = inp(cu, "A1DATA");
      int32_t rd = nl.pin_net(cu, "B1DATA");
      B.rdata = rd >= NET_FIRST_REAL ? rd : NOPIN;
      B.init = uint32_t(nl.param_bits(cu, "INIT", 0));
      if (!fn.empty()) {
        int32_t f = nl.find_cell(fn);
        if (f < 0 || nl.cells[size_t(f)].kind != CellKind::FF)
          return fail("ALM " + PA.name + ": " + fn + " is not a MISTRAL_FF");
        uint32_t fu = uint32_t(f);
        auto pinv = [&](const char *p, int32_t dflt) {
          int32_t n = nl.pin_net(fu, p);
          return n < 0 ? dflt : n;
        };
        if (B.rdata == NOPIN || nl.pin_net(fu, "DATAIN") != B.rdata)
          return fail(fn + ": read register's D is not the memory bit's read data");
        if (pinv("CLK", -1) != clk)
          return fail(fn + ": read register on another clock than the write clock");
        if (pinv("ENA", NET_CONST1) != NET_CONST1 || pinv("ACLR", NET_CONST1) != NET_CONST1 ||
            pinv("SCLR", NET_CONST0) != NET_CONST0 || pinv("SLOAD", NET_CONST0) != NET_CONST0)
          return fail(fn + ": read register with an enable, clear or load");
        int32_t q = nl.pin_net(fu, "Q");
        B.rreg = q >= NET_FIRST_REAL ? q : NOPIN;
        if (B.rreg == NOPIN)
          return fail(fn + ": read register output unconnected");
      }
    }
    if (ra_set)
      for (int i = 0; i < ABITS; i++)
        m.raddr[a][i] = ra[i];
  }
  if (!have_port)
    return fail("no MISTRAL_MLAB cell");
  // Constant address bits: tied to 0 on every port -> unrouted (1), contents
  // moved; tied to 1 -> unrouted.
  for (int i = 0; i < ABITS; i++) {
    bool w0 = m.waddr[i] == K0, all0 = w0, any0 = w0, w1 = m.waddr[i] == K1;
    for (int a = 0; a < ALMS_PER_LAB; a++)
      if (m.alm_used(a)) {
        all0 &= m.raddr[a][i] == K0;
        any0 |= m.raddr[a][i] == K0;
        if (w1 && m.raddr[a][i] != K1 && m.raddr[a][i] != K0)
          ; // read address bit a net with the write bit 1: words the write never reaches; allowed
      }
    if (!any0)
      continue;
    if (!all0)
      return fail("address bit " + std::to_string(i) +
                  " is tied to 0 on some ports but not all (an unrouted pin reads 1; no inverter on ALM inputs)");
    m.waddr[i] = K1;
    for (int a = 0; a < ALMS_PER_LAB; a++)
      if (m.alm_used(a)) {
        m.raddr[a][i] = K1;
        for (int h = 0; h < 2; h++) {
          uint32_t o = m.bit[a][h].init, n = 0;
          for (int w = 0; w < WORDS; w++)
            if (o >> w & 1)
              n |= 1u << (w ^ (1 << i));
          m.bit[a][h].init = n;
        }
      }
  }
  // Data tied to 0: fine when nothing reads the bit.
  for (int a = 0; a < ALMS_PER_LAB; a++)
    for (int h = 0; h < 2; h++) {
      Bit &B = m.bit[a][h];
      if (B.used && B.wdata == K0) {
        if (B.rdata == NOPIN && B.rreg == NOPIN)
          B.wdata = K1;
        else
          return fail("ALM " + std::to_string(a) + (h ? " bottom" : " top") +
                      ": write data tied to 0 (an unrouted pin reads 1; no inverter on ALM inputs)");
      }
    }
  return true;
}

// ---- MemLab -> unfit netlist ----------------------------------------------------------

void add_to_lnetlist(const MemLab &m, int a, int h, const std::string &base, LNetlist &nl) {
  const Bit &B = m.bit[a][h];
  auto in = [](int32_t n) { return n == NOPIN ? int32_t(LNetlist::C1) : n; };
  std::string hb = base + (h ? ".b" : ".t");
  auto &c = nl.add_cell(hb + ".mlab", "MISTRAL_MLAB");
  for (int i = 0; i < ABITS; i++)
    c.conn("A1ADDR", in(m.waddr[i]), false, i);
  c.conn("A1DATA", in(B.wdata));
  c.conn("A1EN", in(m.we));
  c.conn("CLK1", in(m.clk));
  for (int i = 0; i < ABITS; i++)
    c.conn("B1ADDR", in(m.raddr[a][i]), false, i);
  c.conn("B1DATA", B.rdata == NOPIN ? int32_t(LNetlist::CX) : B.rdata, true);
  if (B.init)
    c.param_bits("INIT", B.init, 32);
  if (B.rreg != NOPIN) {
    auto &f = nl.add_cell(hb + (h ? ".ff1" : ".ff0"), "MISTRAL_FF");
    f.conn("DATAIN", B.rdata);
    f.conn("CLK", m.clk);
    f.conn("ENA", LNetlist::C1);
    f.conn("ACLR", LNetlist::C1);
    f.conn("SCLR", LNetlist::C0);
    f.conn("SLOAD", LNetlist::C0);
    f.conn("SDATA", LNetlist::C0);
    f.conn("Q", B.rreg, true);
  }
}

// ---- router ------------------------------------------------------------------------------

std::vector<PinUse> pin_uses(pos_t pos, int a, int h, bool read_reg) {
  std::vector<PinUse> r;
  auto alm_port = [&](int alm, int pin) { return CV::pnode(CV::MLAB, pos, lab::pin_ports[pin], alm, -1); };
  for (int i = 0; i < ABITS; i++)
    r.push_back({"A1ADDR", i, false, false, {alm_port(waddr_alm[i], lab::P_F1)}});
  r.push_back({"A1DATA", 0, false, false, {alm_port(a, h ? lab::P_E1 : lab::P_E0)}});
  r.push_back({"A1EN", 0, false, false, {CV::pnode(CV::MLAB, pos, CV::DATAIN, -1, 2)}});
  r.push_back({"CLK1", 0, false, true, {CV::pnode(CV::MLAB, pos, CV::CLKIN, -1, 0), CV::pnode(CV::MLAB, pos, CV::CLKIN, -1, 1)}});
  for (int i = 0; i < ABITS; i++)
    r.push_back({"B1ADDR", i, false, false, {alm_port(a, raddr_pin[i])}});
  // Read data: any of the half's three outputs (xDFFk = nlut); the read
  // register: FFT0 (top) or FFB1 / FFB1L (bottom).
  PinUse rd{"B1DATA", 0, true, true, {}};
  for (int k = 0; k < 3; k++)
    rd.ports.push_back(CV::pnode(CV::MLAB, pos, lab::out_ports[h * 3 + k], a, -1));
  r.push_back(rd);
  if (read_reg) {
    PinUse q{"Q", 0, true, true, {}};
    if (h == 0)
      q.ports.push_back(CV::pnode(CV::MLAB, pos, CV::FFT0, a, -1));
    else
      q.ports = {CV::pnode(CV::MLAB, pos, CV::FFB1, a, -1), CV::pnode(CV::MLAB, pos, CV::FFB1L, a, -1)};
    r.push_back(q);
  }
  return r;
}

// ---- unfit --------------------------------------------------------------------------------

bool unfit_lab(const CV &cv, pos_t pos, const lab::LabPins &P, const std::vector<std::pair<pnode_t, int32_t>> &extra,
               const std::function<int32_t(int, int, int)> &src, LNetlist &nl, PackedNetlist &pk, PlaceFile &pl,
               UnfitStats &st, std::string &why) {
  if (!extra.empty()) {
    why = "port " + CV::pn2s(extra[0].first) + " in use";
    return false;
  }
  if (!mlab_ram_bit(cv, pos)) {
    why = "memory-mode bit (G3 class e) clear";
    return false;
  }
  Settings act = read_settings(cv, pos);
  MemLab m;
  if (!decode(act, P, src, m, why))
    return false;
  PackedLab L;
  L.mlab = true;
  L.name = "l" + xy(pos) + ".mem";
  for (int a = 0; a < ALMS_PER_LAB; a++) {
    if (!m.alm_used(a))
      continue;
    PackedAlm PA;
    PA.name = "a" + xy(pos) + "_" + std::to_string(a);
    for (int h = 0; h < 2; h++) {
      const Bit &B = m.bit[a][h];
      if (!B.used)
        continue;
      add_to_lnetlist(m, a, h, PA.name, nl);
      std::string hb = PA.name + (h ? ".b" : ".t");
      PA.cell[size_t(SLOT_T_MLAB + h)] = hb + ".mlab";
      if (B.rreg != NOPIN) {
        PA.cell[size_t(h ? SLOT_B_FF1 : SLOT_T_FF0)] = hb + (h ? ".ff1" : ".ff0");
        st.ffs++;
      }
    }
    L.alms.push_back(PA.name);
    Placement p;
    p.obj = PA.name;
    p.placed = true;
    p.site = Site{CV::MLAB, int(CV::pos2x(pos)), int(CV::pos2y(pos)), a};
    pl.objs.push_back(p);
    pk.alms.push_back(std::move(PA));
    st.alms++;
  }
  pk.labs.push_back(L);
  st.decoded_kinds["MLAB"]++;
  return true;
}

void pins_as_ports(pos_t pos, const lab::LabPins &P, std::vector<std::pair<pnode_t, int32_t>> &in,
                   std::vector<std::pair<pnode_t, int32_t>> &out) {
  for (int a = 0; a < ALMS_PER_LAB; a++) {
    for (int k = 0; k < lab::P_COUNT; k++)
      if (P.pin[a][k] != NONE)
        in.push_back({CV::pnode(CV::MLAB, pos, lab::pin_ports[k], a, -1), P.pin[a][k]});
    for (int k = 0; k < lab::O_COUNT; k++)
      if (P.out[a][k] != NONE)
        out.push_back({CV::pnode(CV::MLAB, pos, lab::out_ports[k], a, -1), P.out[a][k]});
  }
  for (int i = 0; i < 4; i++)
    if (P.din[i] != NONE)
      in.push_back({CV::pnode(CV::MLAB, pos, CV::DATAIN, -1, i), P.din[i]});
  for (int i = 0; i < 2; i++) {
    if (P.cin[i] != NONE)
      in.push_back({CV::pnode(CV::MLAB, pos, CV::CLKIN, -1, i), P.cin[i]});
    if (P.aclr[i] != NONE)
      in.push_back({CV::pnode(CV::MLAB, pos, CV::ACLR, -1, i), P.aclr[i]});
  }
}

// ---- asm -------------------------------------------------------------------------------------

bool asm_lab(CV &cv, const Netlist &nl, block_type_t bt, pos_t pos,
             const std::vector<std::pair<int, const PackedAlm *>> &alms,
             const std::unordered_map<pnode_t, int32_t> &pin_net, const std::unordered_map<pnode_t, int32_t> &root_net,
             std::vector<std::string> &errors, std::vector<std::string> &warnings) {
  bool any = false;
  for (auto &e : alms)
    any |= !e.second->cell[SLOT_T_MLAB].empty() || !e.second->cell[SLOT_B_MLAB].empty();
  if (!any)
    return false;
  std::string where = std::string(CV::block_type_names[bt]) + "." + std::to_string(CV::pos2x(pos)) + "." +
                      std::to_string(CV::pos2y(pos)) + " (MLAB memory)";
  if (bt != CV::MLAB) {
    errors.push_back(where + ": MLAB memory in a LAB that is not MLAB-capable");
    return true;
  }
  MemLab m;
  std::string err;
  if (!from_pack(nl, alms, m, err)) {
    errors.push_back(where + ": " + err);
    return true;
  }
  lab::LabPins P;
  for (int a = 0; a < ALMS_PER_LAB; a++) {
    for (int k = 0; k < lab::P_COUNT; k++) {
      auto it = pin_net.find(CV::pnode(bt, pos, lab::pin_ports[k], a, -1));
      if (it != pin_net.end())
        P.pin[a][k] = it->second;
    }
    for (int k = 0; k < lab::O_COUNT; k++) {
      auto it = root_net.find(CV::pnode(bt, pos, lab::out_ports[k], a, -1));
      if (it != root_net.end())
        P.out[a][k] = it->second;
    }
  }
  for (int i = 0; i < 4; i++) {
    auto it = pin_net.find(CV::pnode(bt, pos, CV::DATAIN, -1, i));
    if (it != pin_net.end())
      P.din[i] = it->second;
  }
  for (int i = 0; i < 2; i++) {
    auto it = pin_net.find(CV::pnode(bt, pos, CV::CLKIN, -1, i));
    if (it != pin_net.end())
      P.cin[i] = it->second;
    it = pin_net.find(CV::pnode(bt, pos, CV::ACLR, -1, i));
    if (it != pin_net.end())
      P.aclr[i] = it->second;
  }
  Settings S;
  std::vector<std::string> ex;
  if (!encode(m, P, S, err, &ex)) {
    errors.push_back(where + ": " + err);
    return true;
  }
  for (auto &x : ex)
    warnings.push_back(where + ": not seen in a Quartus bitstream: " + x);
  if (!write_settings(cv, pos, S, &err)) {
    errors.push_back(where + ": " + err);
    return true;
  }
  set_mlab_ram_bit(cv, pos, true);
  // Self-check: decode what was written and compare with the cells.
  int32_t fresh = -1000;
  std::map<std::tuple<int, int, int>, int32_t> extra;
  auto src = [&](int a, int h, int w) -> int32_t {
    const Bit &B = m.bit[a][h];
    int32_t n = w == 0 ? B.rdata : B.rreg;
    if (n != NOPIN)
      return n;
    auto key = std::make_tuple(a, h, w);
    auto it = extra.find(key);
    return it != extra.end() ? it->second : (extra[key] = fresh--);
  };
  MemLab d;
  std::string why;
  if (!decode(read_settings(cv, pos), P, src, d, why)) {
    errors.push_back(where + ": self-check decode: " + why);
    return true;
  }
  // A half nothing reads or writes is invisible to the decoder.
  for (int a = 0; a < ALMS_PER_LAB; a++)
    for (int h = 0; h < 2; h++) {
      Bit &B = m.bit[a][h];
      if (B.used && !d.bit[a][h].used && B.wdata == K1 && B.rreg == NOPIN) {
        bool out = false;
        for (int k = 0; k < 3; k++)
          out |= P.out[a][h * 3 + k] != NONE;
        if (!out) {
          warnings.push_back(where + ": ALM " + std::to_string(a) + (h ? " bottom" : " top") +
                             ": memory bit with no routed pin dropped");
          B = Bit();
        }
      }
    }
  for (auto &x : compare(m, d))
    errors.push_back(where + ": self-check: " + x);
  return true;
}

} // namespace mlab
} // namespace qcv
