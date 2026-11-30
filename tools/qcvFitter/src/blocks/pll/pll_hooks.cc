#include "blocks/pll/pll_hooks.h"
#include "asm/asm.h"
#include "asm/periph.h"
#include "blocks/pll/pll.h"
#include "blocks/pll/pll_place.h"

#include <algorithm>
#include <cstdlib>
#include <set>

namespace qcv {
namespace pll {

namespace {

std::string where(pos_t pos) {
  return "FPLL(" + std::to_string(CV::pos2x(pos)) + "," + std::to_string(CV::pos2y(pos)) + ")";
}

std::map<std::string, std::string> cell_params(const Netlist &nl, uint32_t cell) {
  std::map<std::string, std::string> p;
  const Cell &c = nl.cells[cell];
  for (uint32_t i = c.param_begin; i < c.param_end; i++)
    p[nl.param_names[nl.params[i].key]] = nl.params[i].value;
  return p;
}

// Site of the pad that drives `net` (a MISTRAL_IB/IO output, or the top-level
// port a pad cell's PAD pin is on).
bool pad_site_of(const Netlist &nl, const PackedNetlist &pk, const std::map<std::string, Site> &site_of, int32_t net,
                 Site &out) {
  if (net < NET_FIRST_REAL)
    return false;
  const Net &N = nl.nets[size_t(net)];
  std::string padcell;
  if (N.dkind == DriverKind::CELL) {
    const Cell &c = nl.cells[nl.pins[size_t(N.driver)].cell];
    if (c.kind == CellKind::IB || c.kind == CellKind::IO)
      padcell = c.name;
    else if (c.kind == CellKind::CLKBUF) // F2a: the pad's clock buffer, which also feeds logic
      return pad_site_of(nl, pk, site_of, nl.pin_net(nl.pins[size_t(N.driver)].cell, "A"), out);
  } else if (N.dkind == DriverKind::PORT) {
    for (uint32_t s = N.sink_begin; s < N.sink_end; s++) {
      const Pin &p = nl.pins[nl.sinks[s]];
      const Cell &c = nl.cells[p.cell];
      if ((c.kind == CellKind::IB || c.kind == CellKind::IO) && nl.port_names[p.port] == "PAD")
        padcell = c.name;
    }
  }
  if (padcell.empty())
    return false;
  for (const auto &b : pk.blocks) {
    const std::string *r = b.get("pad");
    if (r && *r == padcell) {
      auto it = site_of.find(b.name);
      if (it == site_of.end())
        return false;
      out = it->second;
      return true;
    }
  }
  return false;
}

} // namespace

void asm_block(CV &cv, const Netlist &nl, const PackedNetlist &pk, const PackedBlock &B, const Site &s,
               const std::map<std::string, Site> &site_of, const std::unordered_map<pnode_t, int32_t> &pin_net,
               std::vector<std::string> &errors) {
  pos_t pos = CV::xy2pos(s.x, s.y);
  std::string w = "PLL " + B.name + " on " + where(pos);
  auto err = [&](const std::string &m) { errors.push_back(w + ": " + m); };
  const std::string *pc = B.get("pll");
  int32_t cell = pc ? nl.find_cell(*pc) : -1;
  if (cell < 0) {
    err("no altera_pll cell (role pll)");
    return;
  }
  Request rq;
  std::string e = parse_request(cell_params(nl, uint32_t(cell)), rq);
  if (!e.empty()) {
    err(e);
    return;
  }
  Periph ph(cv);
  // Reference input.
  int32_t refnet = nl.pin_net(uint32_t(cell), "refclk");
  Site ps;
  if (!pad_site_of(nl, pk, site_of, refnet, ps)) {
    err("refclk is not driven by a placed input pad");
    return;
  }
  int clkin = -1;
  for (auto &r : ref_inputs(ph, CV::xy2pos(ps.x, ps.y), ps.z))
    if (r.fpll == pos)
      clkin = r.clkin;
  if (clkin < 0) {
    err("the reference pad " + site_name(ps) + " has no dedicated path to this FPLL (legal sites: see pll::ref_inputs)");
    return;
  }
  // Counters.
  std::vector<int> counters(rq.out.size(), -1);
  for (size_t i = 0; i < rq.out.size(); i++) {
    const std::string *k = B.get("x.pll.c" + std::to_string(i));
    int from_key = k ? atoi(k->c_str()) : -1;
    int from_route = -1;
    int32_t net = nl.pin_net(uint32_t(cell), "outclk", int(i));
    if (net >= NET_FIRST_REAL)
      for (auto &pn : pin_net)
        if (pn.second == net && CV::pn2pt(pn.first) == CV::PLLIN) {
          int c = counter_of(ph, pos, pn.first);
          if (c < 0)
            err("outclk[" + std::to_string(i) + "] reaches " + CV::pn2s(pn.first) + ", which this FPLL does not drive");
          else if (from_route >= 0 && from_route != c)
            err("outclk[" + std::to_string(i) + "] reaches clock muxes driven by two different counters");
          else
            from_route = c;
        }
    if (from_key >= 0 && from_route >= 0 && from_key != from_route)
      err("outclk[" + std::to_string(i) + "]: x.pll.c" + std::to_string(i) + "=" + std::to_string(from_key) +
          " but its clock mux input is driven by C" + std::to_string(from_route));
    counters[i] = from_key >= 0 ? from_key : from_route;
  }
  Hints h;
  for (auto &r : B.roles)
    if (r.first.rfind("x.pll.", 0) == 0 && !(r.first.size() > 7 && r.first[6] == 'c' && isdigit(r.first[7])))
      h.kv[r.first.substr(6)] = r.second;
  Config cfg;
  e = solve(rq, counters, cfg, &h);
  if (!e.empty()) {
    err(e);
    return;
  }
  cfg.clkin = clkin;
  for (auto &m : encode(cv, pos, cfg))
    err(m);
  // Reset: tied low, or routed to NRESET0.
  int32_t rst = nl.pin_net(uint32_t(cell), "rst");
  if (rst >= NET_FIRST_REAL) {
    auto it = pin_net.find(CV::pnode(CV::FPLL, pos, CV::NRESET0, -1, -1));
    if (it == pin_net.end() || it->second != rst)
      err("rst is a signal but is not routed to NRESET0");
  } else if (rst == NET_CONST1)
    err("rst tied high: the PLL would never run");
  // Feedback enable on the global clock mux.
  Feedback fb;
  if (!feedback_mux(ph, pos, fb))
    err("no global clock mux takes this FPLL's M counter (feedback)");
  else if (!set_bmux_text(cv, fb.bt, fb.cmux, [&] {
             CV::bmux_type_t m;
             bmux_from_name(fb.mux, m);
             return m;
           }(), -1, "PLL_MCNT0"))
    err("cannot set " + fb.mux + " on the feedback clock mux");
}

void unfit_hook(const CV &cv, LNetlist &NL, PackedNetlist &PK, PlaceFile &PL, BitsFile &BF, UnfitStats &st) {
  std::vector<std::string> &notes = st.notes;
  double fref = 50.0;
  if (const char *e = getenv("QCV_PLL_REF_MHZ"))
    fref = atof(e);
  Periph ph(cv);
  std::map<std::string, Site> site_of;
  for (auto &p : PL.objs)
    if (p.placed)
      site_of[p.obj] = p.site;
  std::set<std::string> drop_blocks;
  std::vector<PackedBlock> new_blocks;
  for (size_t bix = 0; bix < PK.blocks.size(); bix++) {
    PackedBlock &B = PK.blocks[bix];
    if (B.type != "FPLL" || !B.get("x.opaque"))
      continue;
    auto si = site_of.find(B.name);
    if (si == site_of.end())
      continue;
    pos_t pos = CV::xy2pos(si->second.x, si->second.y);
    auto bi = BF.blocks.find(B.name);
    if (bi == BF.blocks.end())
      continue;
    OpaqueBits &ob = bi->second;
    auto keep = [&](const std::string &why) { notes.push_back(where(pos) + " kept opaque: " + why); };
    // Settings only an aux bit (FPLL(0,73)) or nothing to decode.
    bool any_cout = false;
    std::vector<std::tuple<std::string, int, uint64_t>> nd;
    for (auto &m : ob.muxes) {
      uint64_t v = 0;
      if (!m.ram.empty())
        for (size_t i = 0; i < m.ram.size() && i < 8; i++)
          v |= uint64_t(m.ram[i]) << (8 * i);
      else
        v = m.value;
      std::string name = CV::bmux_type_names[m.mux];
      any_cout |= name.size() > 8 && name.compare(name.size() - 8, 8, "_COUT_EN") == 0;
      nd.emplace_back(name, m.midx, v);
    }
    if (!any_cout)
      continue;
    if (!ob.raw.empty() || ob.mlab_ram >= 0) {
      keep("raw bits");
      continue;
    }
    Config cfg;
    std::string why;
    if (!decode_settings(nd, fref, cfg, why)) {
      keep(why);
      continue;
    }
    rnode_t nres = cv.pnode_to_rnode(CV::pnode(CV::FPLL, pos, CV::NRESET0, -1, -1));
    if (ob.invs.size() != 1 || ob.invs[0].first != nres || !ob.invs[0].second) {
      keep("inverters other than NRESET0 = 1");
      continue;
    }
    // The netlist cell and its ports.
    LNetlist::Cell *cell = nullptr;
    for (auto &c : NL.cells)
      if (c.name == B.name)
        cell = &c;
    int32_t fbnet = LNetlist::CX, locknet = LNetlist::CX;
    std::map<int, int32_t> cout;
    bool odd_port = false;
    if (cell)
      for (auto &p : cell->ports) {
        if (p.name == "FBCLK_IN_L0" || p.name == "FBCLK_IN_R0")
          fbnet = p.bits.empty() ? LNetlist::CX : p.bits[0];
        else if (p.name == "LOCK0")
          locknet = p.bits.empty() ? LNetlist::CX : p.bits[0];
        else if (p.name == "PLLCOUT") {
          for (size_t i = 0; i < p.bits.size(); i++)
            if (p.bits[i] != LNetlist::CX)
              cout[int(i)] = p.bits[i];
        } else
          odd_port = true;
      }
    if (odd_port) {
      keep("ports other than FBCLK_IN, LOCK0 and PLLCOUT in use (reset, reconfiguration, cascade)");
      continue;
    }
    std::set<int> enabled;
    for (auto &o : cfg.out)
      enabled.insert(o.c);
    bool stray = false;
    for (auto &c : cout)
      stray |= !enabled.count(c.first);
    if (stray) {
      keep("a PLLCOUT in use from a counter that is not enabled");
      continue;
    }
    // Feedback enable and aux bit, carried by the PLL from now on.
    Feedback fb;
    std::string fbname;
    OpaqueBits *fbbits = nullptr;
    if (feedback_mux(ph, pos, fb)) {
      fbname = std::string(CV::block_type_names[fb.bt]) + "_" + std::to_string(CV::pos2x(fb.cmux)) + "_" +
               std::to_string(CV::pos2y(fb.cmux));
      auto it = BF.blocks.find(fbname);
      if (it != BF.blocks.end())
        fbbits = &it->second;
    }
    auto find_mux = [](OpaqueBits *b, const std::string &name) -> int {
      if (!b)
        return -1;
      for (size_t i = 0; i < b->muxes.size(); i++)
        if (CV::bmux_type_names[b->muxes[i].mux] == name)
          return int(i);
      return -1;
    };
    int fbi = find_mux(fbbits, fb.mux);
    CV::bmux_type_t mcnt;
    if (fbi < 0 || !bmux_from_name("PLL_MCNT0", mcnt) || fbbits->muxes[size_t(fbi)].value != uint32_t(mcnt)) {
      keep("the feedback enable " + fb.mux + " is not set on its clock mux");
      continue;
    }
    std::string auxname = "FPLL_" + std::to_string(AUX_X) + "_" + std::to_string(AUX_Y);
    auto ai = BF.blocks.find(auxname);
    OpaqueBits *aux = ai == BF.blocks.end() ? nullptr : &ai->second;
    int auxi = find_mux(aux, "PL_AUX_BG_POWERDOWN");
    if (auxi < 0 && pos != CV::xy2pos(AUX_X, AUX_Y)) {
      keep("FPLL(0,73).PL_AUX_BG_POWERDOWN is not set");
      continue;
    }
    if (pos == CV::xy2pos(AUX_X, AUX_Y)) {
      // The PLL at the aux site itself: its own settings carry the bit.
      keep("PLL on FPLL(0,73) (aux bit shares the block; not handled)");
      continue;
    }
    // Reference pad.
    pos_t gp;
    int gz;
    if (!ref_pad(ph, pos, cfg.clkin, gp, gz)) {
      keep("no pad on CLKIN." + std::to_string(cfg.clkin));
      continue;
    }
    Site want{CV::GPIO, int(CV::pos2x(gp)), int(CV::pos2y(gp)), gz};
    std::string padblk;
    for (auto &e : site_of)
      if (e.second == want)
        padblk = e.first;
    int32_t refnet = -1;
    LNetlist::Cell *padcell = nullptr;
    if (!padblk.empty())
      for (auto &b : PK.blocks)
        if (b.name == padblk)
          if (const std::string *r = b.get("pad"))
            for (auto &c : NL.cells)
              if (c.name == *r)
                padcell = &c;
    if (padcell && padcell->type == "MISTRAL_OB") {
      keep("the reference pad is an output");
      continue;
    }
    // Commit: from here on the FPLL is a cell.
    fbbits->muxes.erase(fbbits->muxes.begin() + fbi);
    if (aux) {
      aux->muxes.erase(aux->muxes.begin() + auxi);
      if (aux->muxes.empty() && aux->invs.empty() && aux->raw.empty()) {
        bool has_cell = false;
        for (auto &c : NL.cells)
          has_cell |= c.name == auxname;
        if (!has_cell) {
          BF.blocks.erase(auxname);
          drop_blocks.insert(auxname);
          st.opaque--;
          if (--st.opaque_kinds["FPLL"] == 0)
            st.opaque_kinds.erase("FPLL");
        }
      }
    }
    if (!padcell) {
      // The pad feeds only the PLL and has no settings of its own: make it.
      const CV::pin_info_t *pi = cv.pin_find_pos(gp, gz);
      std::string port = std::string("PIN_") + (pi ? pi->name : "X");
      int32_t pn = NL.add_net(port + "$padnet");
      NL.port_bit(port, 0, 0, pn);
      auto &c = NL.add_cell(port + "$pad", "MISTRAL_IB");
      c.conn("PAD", pn);
      PackedBlock pb;
      pb.name = port + "$pad";
      pb.type = "GPIO";
      pb.roles.push_back({"pad", c.name});
      new_blocks.push_back(pb);
      Placement pl;
      pl.obj = pb.name;
      pl.placed = true;
      pl.site = want;
      PL.objs.push_back(pl);
      padcell = &NL.cells.back();
      // Re-find the cell pointer later: add_cell may have moved the vector.
      cell = nullptr;
      for (auto &cc : NL.cells)
        if (cc.name == B.name)
          cell = &cc;
      padcell = &NL.cells.back();
    }
    for (auto &p : padcell->ports)
      if (p.name == "O" && !p.bits.empty())
        refnet = p.bits[0];
    if (refnet < 0) {
      refnet = NL.add_net(padcell->name + ".O");
      padcell->conn("O", refnet, true);
      // A pad created as neither input nor output had a direction-less
      // option list; as an input its defaults are the input ones.
    }
    // The altera_pll cell.
    Request rq = to_request(cfg);
    auto params = request_params(rq);
    LNetlist::Cell nc;
    nc.name = B.name;
    nc.type = "altera_pll";
    for (auto &kv : params) {
      if (kv.first == "number_of_clocks" || kv.first.rfind("duty_cycle", 0) == 0)
        nc.param_bits(kv.first, uint64_t(atol(kv.second.c_str())), 32);
      else
        nc.params.push_back(kv);
    }
    nc.conn("refclk", refnet);
    nc.conn("rst", LNetlist::C0);
    nc.conn("fbclk", fbnet);
    for (size_t i = 0; i < cfg.out.size(); i++) {
      auto it = cout.find(cfg.out[i].c);
      int32_t n = it != cout.end() ? it->second
                                   : NL.add_net(B.name + ".outclk." + std::to_string(i));
      nc.conn("outclk", n, true, int(i));
    }
    nc.conn("locked", locknet == LNetlist::CX ? NL.add_net(B.name + ".locked") : locknet, true);
    if (cell)
      *cell = nc;
    else
      NL.cells.push_back(nc);
    // The block.
    PackedBlock nb;
    nb.name = B.name;
    nb.type = "FPLL";
    nb.roles.push_back({"pll", B.name});
    for (size_t i = 0; i < cfg.out.size(); i++)
      nb.roles.push_back({"x.pll.c" + std::to_string(i), std::to_string(cfg.out[i].c)});
    for (auto &kv : hints_for(cfg).kv)
      nb.roles.push_back({"x.pll." + kv.first, kv.second});
    B = nb;
    BF.blocks.erase(bi);
    st.opaque--;
    if (--st.opaque_kinds["FPLL"] == 0)
      st.opaque_kinds.erase("FPLL");
    notes.push_back(where(pos) + ": altera_pll, " + describe(cfg));
  }
  for (auto &b : new_blocks)
    PK.blocks.push_back(b);
  if (!drop_blocks.empty()) {
    PK.blocks.erase(std::remove_if(PK.blocks.begin(), PK.blocks.end(),
                                   [&](const PackedBlock &b) { return drop_blocks.count(b.name) > 0; }),
                    PK.blocks.end());
    PL.objs.erase(std::remove_if(PL.objs.begin(), PL.objs.end(),
                                 [&](const Placement &p) { return drop_blocks.count(p.obj) > 0; }),
                  PL.objs.end());
  }
}

} // namespace pll
} // namespace qcv
