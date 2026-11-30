// drc rules for the HPS (work package F2c, docs/flow.md 4 and 9, docs/hps.md):
// D15 the shell, D16 the soc_system ports, D17 nothing routed into what the
// shell owns. They are the gate before a bitstream is loaded on a board whose
// HPS runs Linux with DDR3 live, so they read the bitstream itself (the
// routing trees, the inverters, the HPS clock select, unfit's shell) and
// compare with the recorded shell and the netlist, independently of what asm
// was given.
#include "flow/drc_gate.h"

#include "asm/periph.h"
#include "asm/unfit.h"
#include "blocks/dsp/dsp.h"
#include "blocks/hps/hps_map.h"
#include "blocks/hps/hps_netlist.h"
#include "blocks/hps/shell.h"
#include "device/device.h"
#include "netlist/netlist.h"
#include "physnet.h"
#include "util/text.h"

#include <map>
#include <set>
#include <unordered_map>

namespace qcv::flow {

namespace {

bool is_global_cmux_out(pnode_t p) {
  if (!p || CV::pn2pt(p) != CV::CLKOUT)
    return false;
  block_type_t bt = CV::pn2bt(p);
  return bt == CV::CMUXHG || bt == CV::CMUXVG || bt == CV::CMUXCR || bt == CV::CMUXHR || bt == CV::CMUXVR;
}

// Value of a RAM-type block mux (RIGHT_CLOCK_SEL), -1 if absent.
long bmux_value(const CV &cv, block_type_t bt, pos_t pos, CV::bmux_type_t mux, int midx) {
  CV::bmux_setting_t st;
  if (!cv.bmux_get(bt, pos, mux, midx, st))
    return -1;
  if (st.type != CV::MT_RAM)
    return long(st.s);
  uint64_t v = 0;
  for (size_t i = 0; i < st.r.size() && i < 8; i++)
    v |= uint64_t(st.r[i]) << (8 * i);
  return long(v);
}

} // namespace

void drc_hps(Device &dev, const DrcInput &in, std::vector<DrcRule> &R) {
  auto rule = [&](const char *id, const char *title) -> DrcRule & {
    DrcRule r;
    r.id = id;
    r.title = title;
    R.push_back(r);
    return R.back();
  };
  CV &cv = dev.cv();
  DrcRule &d15 = rule("D15", "HPS/DDR shell: every shell-owned bit equals the recorded image and the shell decoded "
                             "from the bitstream has its key; without soc_system, no HPS setting away from its default");
  DrcRule &d16 = rule("D16", "soc_system ports: each input bit routed (a netlist net) or tied by its inverter (a "
                             "constant) exactly as the netlist says, generated tie-offs and RIGHT_CLOCK_SEL as the "
                             "netlist requires, outputs read with the right polarity, port clocks from a global clock");
  DrcRule &d17 = rule("D17", "no routing into a shell-owned input (CFG_*, HPS_BOOT, HPS_DBG_APB), a DDR3 or other "
                             "shell pad or a shell block, none out of a DDR3 pad");

  const Netlist *nl = in.netlist;
  int32_t soc = -1;
  if (nl) {
    std::string e;
    soc = hps::find_soc_cell(*nl, &e);
    if (!e.empty()) {
      d15.ran = d16.ran = d17.ran = true;
      d15.errors.push_back(e);
      return;
    }
  }
  bool hps_design = soc >= 0 || (!nl && !in.shell_path.empty());
  hps::Shell S;
  bool have_shell = false;
  if (!in.shell_path.empty()) {
    try {
      S = hps::read_shell(in.shell_path);
      have_shell = true;
    } catch (const std::exception &e) {
      d15.ran = true;
      d15.errors.push_back(std::string("the shell cannot be read: ") + e.what());
    }
  }
  const hps::PortMap &PM = hps::port_map();
  const pos_t clocks_pos = CV::xy2pos(hps::CLOCKS_X, hps::CLOCKS_Y);

  // ---- no soc_system: the blank state ---------------------------------------
  if (!hps_design) {
    d15.ran = true;
    if (have_shell)
      d15.errors.push_back("a shell is given, but the netlist has no soc_system (a design without the HPS gets the "
                           "blank state)");
    for (const auto &b : cv.bmux_get())
      if (hps::is_hps_block(b.btype)) {
        d15.checked++;
        if (!b.def)
          d15.errors.push_back(std::string(CV::block_type_names[b.btype]) + "(" + std::to_string(CV::pos2x(b.pos)) +
                               "," + std::to_string(CV::pos2y(b.pos)) + ") " + CV::bmux_type_names[b.mux] + "[" +
                               std::to_string(b.midx) + "] is not at its default in a design without the HPS");
      }
    for (const auto &i : cv.inv_get()) {
      pnode_t p = dsp::rnode_to_pnode(cv, i.node);
      if (!p || !hps::is_hps_block(CV::pn2bt(p)))
        continue;
      d15.checked++;
      if (!i.def)
        d15.errors.push_back("HPS inverter " + hps::pn_text(p) + " is set in a design without the HPS");
    }
    // The shell's periphery (DDR3 pads, DQS, DLL, OCT) by the recorded shell's
    // membership, when one is at hand.
    std::string dir = hps::default_shell_dir();
    std::string any = dir.empty() ? "" : hps::first_shell_in(dir);
    if (!any.empty()) {
      hps::Shell B = hps::read_shell(any);
      auto t = hps::shell_touched(cv, B);
      d15.checked += B.muxes.size() + B.invs.size();
      for (size_t i = 0; i < t.size() && i < 50; i++)
        d15.errors.push_back("shell-owned setting in a design without the HPS: " + t[i]);
    } else
      d15.notes.push_back("no recorded shell found: the HPS periphery (DDR3 pads, DQS, DLL) not checked");
    d16.ran = d17.ran = true;
    d16.notes.push_back("no soc_system in the design");
    d17.notes.push_back("no soc_system in the design");
    return;
  }

  // ---- D15: the shell --------------------------------------------------------
  if (!have_shell) {
    if (!d15.ran)
      d15.not_run = "the design has soc_system: give the recorded shell (--shell)";
    d17.not_run = "no shell (--shell)";
  } else {
    d15.ran = true;
    size_t cnt = 0;
    auto diffs = hps::shell_diff(cv, S, 50, cnt);
    d15.checked += S.muxes.size() + S.invs.size() + S.raw.size();
    for (auto &d : diffs)
      d15.errors.push_back("differs from the recorded shell: " + d);
    if (cnt > diffs.size())
      d15.errors.push_back(std::to_string(cnt - diffs.size()) + " more shell differences");
    // The shell as unfit reads it back from this bitstream.
    UnfitOptions uo;
    uo.verify = false;
    UnfitResult u;
    try {
      u = unfit(cv, uo);
    } catch (const std::exception &e) {
      d15.errors.push_back(std::string("unfit failed: ") + e.what());
    }
    if (u.shell.empty()) {
      std::string why;
      for (const auto &n : u.stats.notes)
        if (n.find("soc_system") != std::string::npos || n.find("HPS") != std::string::npos)
          why = n;
      d15.errors.push_back("unfit could not explain the HPS settings by the port map and a shell" +
                           (why.empty() ? std::string() : ": " + why));
    } else {
      hps::Shell back = hps::parse_shell(u.shell, "unfit");
      d15.checked++;
      if (back.key() != S.key())
        d15.errors.push_back("the shell decoded from the bitstream has key " + back.key() + ", the recorded one " +
                             S.key());
      else
        d15.notes.push_back("shell decoded from the bitstream: key " + back.key() + " (the recorded image)");
    }
    if (nl && !S.prov_sha("qsys").empty())
      d15.notes.push_back("recorded from .qsys sha256 " + S.prov_sha("qsys"));
  }

  // ---- D16: the soc_system ports --------------------------------------------
  qfit::PhysNetlist pn;
  pn.extract(cv);
  std::unordered_map<rnode_t, std::pair<bool, bool>> invs; // value, default
  for (const auto &i : cv.inv_get())
    invs[i.node] = {i.value, i.def};
  auto inv_of = [&](rnode_t rn) {
    auto it = invs.find(rn);
    return it == invs.end() ? false : it->second.first;
  };
  // The .route's view: which net a pin line / root of an HPS port belongs to.
  std::unordered_map<pnode_t, std::string> route_pin, route_root;
  std::unordered_map<std::string, std::set<rnode_t>> route_roots; // net -> its root nodes
  if (in.route)
    for (const auto &n : in.route->nets) {
      for (const auto &p : n.pins)
        route_pin[p.pnode()] = n.name;
      for (size_t i = 0; i < n.nodes.size(); i++)
        if (n.parent[i] < 0) {
          route_roots[n.name].insert(n.nodes[i].rnode());
          if (pnode_t p = dsp::rnode_to_pnode(cv, n.nodes[i].rnode()))
            route_root[p] = n.name;
        }
    }
  if (!nl)
    d16.not_run = "no netlist (--netlist)";
  else {
    d16.ran = true;
    uint32_t sc = uint32_t(soc);
    auto bit = [](const std::string &p, int b) { return p + "[" + std::to_string(b) + "]"; };
    for (const auto &c : PM.in) {
      d16.checked++;
      int32_t n = nl->pin_net(sc, c.port, c.bit);
      rnode_t rn = cv.pnode_to_rnode(c.pn);
      auto wn = pn.wire_net.find(rn);
      bool routed = wn != pn.wire_net.end() && pn.nets[wn->second].driver != rn;
      bool inv = inv_of(rn);
      std::string w = "soc_system " + bit(c.port, c.bit) + " (" + hps::pn_text(c.pn) + ")";
      if (n == NET_CONST0 || n == NET_CONST1) {
        if (routed)
          d16.errors.push_back(w + ": a constant in the netlist, but routed");
        if (inv != (n == NET_CONST0))
          d16.errors.push_back(w + ": the netlist ties it to " + std::to_string(n == NET_CONST1) + ", the inverter is " +
                               std::to_string(inv) + " (an unrouted input reads 1, the inverter makes it 0)");
        continue;
      }
      if (n < NET_FIRST_REAL) {
        d16.errors.push_back(w + ": unconnected or x in the netlist");
        continue;
      }
      if (!routed) {
        d16.errors.push_back(w + ": netlist net " + nl->nets[size_t(n)].name + ", but not routed in the bitstream");
        continue;
      }
      if (inv)
        d16.errors.push_back(w + ": routed, but its inverter is set");
      const qfit::PhysNet &T = pn.nets[wn->second];
      if (c.port == "clk_clk") {
        pnode_t drv = T.driver_port ? T.driver_port : dsp::rnode_to_pnode(cv, T.driver);
        if (!is_global_cmux_out(drv))
          d16.errors.push_back(w + ": the port clock comes from " + (drv ? CV::pn2s(drv) : rnode_name(T.driver)) +
                               ", not a clock mux output");
      }
      if (!T.driver_port && !is_global_cmux_out(dsp::rnode_to_pnode(cv, T.driver)))
        d16.errors.push_back(w + ": its tree starts at " + rnode_name(T.driver) + ", which no block output drives");
      if (in.route) {
        auto rr = route_roots.find(nl->nets[size_t(n)].name);
        if (rr == route_roots.end() || !rr->second.count(T.driver))
          d16.errors.push_back(w + ": its tree in the bitstream starts at " + rnode_name(T.driver) +
                               ", not at a root of " + nl->nets[size_t(n)].name + " in the .route");
        auto rp = route_pin.find(c.pn);
        if (rp == route_pin.end() || rp->second != nl->nets[size_t(n)].name)
          d16.errors.push_back(w + ": the .route has " +
                               (rp == route_pin.end() ? std::string("no pin line on it") : "net " + rp->second) +
                               ", the netlist " + nl->nets[size_t(n)].name);
      }
    }
    for (const auto &t : PM.ties) {
      if (t.shell)
        continue; // the shell's (D15)
      d16.checked++;
      rnode_t rn = cv.pnode_to_rnode(t.pn);
      auto wn = pn.wire_net.find(rn);
      bool routed = wn != pn.wire_net.end() && pn.nets[wn->second].driver != rn;
      if (routed)
        d16.errors.push_back(hps::pn_text(t.pn) + ": tied to " + std::to_string(t.value) +
                             " by the generated HDL, but routed");
      if (inv_of(rn) != !t.value)
        d16.errors.push_back(hps::pn_text(t.pn) + ": tied to " + std::to_string(t.value) +
                             " by the generated HDL, inverter " + std::to_string(inv_of(rn)));
    }
    // Outputs: the routed tree of each HPS output carries the netlist's net,
    // waitrequest's the port inverter's output (cmd_ready).
    for (const auto &c : PM.out) {
      int32_t n = nl->pin_net(sc, c.port, c.bit);
      rnode_t rn = cv.pnode_to_rnode(c.pn);
      auto wn = pn.wire_net.find(rn);
      bool used = wn != pn.wire_net.end() && pn.nets[wn->second].wires.size() > 1;
      std::string want;
      if (n >= NET_FIRST_REAL) {
        const Net &N = nl->nets[size_t(n)];
        bool read = N.sink_end > N.sink_begin;
        if (c.inv && read) {
          int k = c.port == "f2h_sdram0_waitrequest" ? 0 : 1;
          int32_t pi = hps::port_inverter(*nl, sc, k);
          int32_t q = pi >= 0 ? nl->pin_net(uint32_t(pi), "Q") : -1;
          if (q < NET_FIRST_REAL)
            d16.errors.push_back("soc_system " + c.port + " is read without its port inverter");
          else if (nl->nets[size_t(q)].sink_end > nl->nets[size_t(q)].sink_begin)
            want = nl->nets[size_t(q)].name;
        } else if (!c.inv && read)
          want = N.name;
      }
      d16.checked++;
      if (want.empty()) {
        if (used && in.route && route_root.count(c.pn))
          d16.errors.push_back("soc_system " + bit(c.port, c.bit) + ": routed, but nothing in the netlist reads it");
        continue;
      }
      if (!used) {
        d16.errors.push_back("soc_system " + bit(c.port, c.bit) + ": read by " + want + ", but " +
                             hps::pn_text(c.pn) + " drives no routing");
        continue;
      }
      if (in.route) {
        auto rr = route_root.find(c.pn);
        if (rr == route_root.end() || rr->second != want)
          d16.errors.push_back("soc_system " + bit(c.port, c.bit) + ": the .route roots " +
                               (rr == route_root.end() ? std::string("nothing") : rr->second) + " at " +
                               hps::pn_text(c.pn) + ", the netlist wants " + want +
                               (c.inv ? " (cmd_ready = NOT waitrequest)" : ""));
      }
    }
    // h2f_reset and the clock select.
    int32_t h = nl->pin_net(sc, "h2f_reset_reset_n");
    bool h_used = h >= NET_FIRST_REAL && nl->nets[size_t(h)].sink_end > nl->nets[size_t(h)].sink_begin;
    bool h_routed = false;
    for (pnode_t d : cv.p2p_from(PM.h2f_reset_src)) {
      block_type_t bt = CV::pn2bt(d);
      for (int k = 0; k < 16; k++) {
        CV::bmux_setting_t st;
        if (!cv.bmux_get(bt, CV::pn2p(d), CV::INPUT_SEL, k, st))
          continue;
        rnode_t out = cv.pnode_to_rnode(CV::pnode(bt, CV::pn2p(d), CV::CLKOUT, int8_t(k), -1));
        if (!out || !pn.wire_net.count(out))
          continue;
        long v = bmux_value(cv, bt, CV::pn2p(d), CV::INPUT_SEL, k);
        int kind = 0, nn = 0;
        if (Periph::cmux_entry(bt, k, int(v), kind, nn) && kind == CV::CMUX_PLLIN && nn == CV::pn2pi(d))
          h_routed = true;
      }
    }
    for (int k = 0; k < 9; k++) {
      d16.checked++;
      long v = bmux_value(cv, CV::HPS_CLOCKS, clocks_pos, CV::RIGHT_CLOCK_SEL, k);
      long want = k == PM.h2f_reset_sel_idx && h_used ? PM.h2f_reset_sel : PM.clock_sel_default;
      if (v >= 0 && v != want)
        d16.errors.push_back("HPS_CLOCKS RIGHT_CLOCK_SEL[" + std::to_string(k) + "] = " + std::to_string(v) +
                             ", the netlist requires " + std::to_string(want) +
                             (k == PM.h2f_reset_sel_idx ? (h_used ? " (h2f_reset is used)" : " (h2f_reset is not used)")
                                                        : ""));
    }
    for (const auto &b : cv.bmux_get())
      if (b.btype == CV::HPS_CLOCKS && b.mux == CV::TOP_CLOCK_SEL && !b.def)
        d16.errors.push_back("HPS_CLOCKS TOP_CLOCK_SEL[" + std::to_string(b.midx) + "] is not at its default");
    if (h_used && !h_routed)
      d16.errors.push_back("h2f_reset_reset_n is read, but no clock mux output takes it (S2F_CLK_R.0 on PLLIN.0)");
    if (!h_used && h_routed)
      d16.errors.push_back("a clock mux output takes h2f_reset_reset_n, which the netlist does not read");
  }

  // ---- D17: nothing into what the shell owns ---------------------------------
  if (have_shell) {
    d17.ran = true;
    hps::Membership M(cv, S);
    std::set<pnode_t> shell_ties;
    for (const auto &t : PM.ties)
      if (t.shell)
        shell_ties.insert(t.pn);
    std::set<pos_t> shell_gpio(S.gpio.begin(), S.gpio.end());
    for (const auto &p : S.pins)
      shell_gpio.insert(CV::xy2pos(p.x, p.y));
    for (const auto &T : pn.nets) {
      if (T.wires.size() < 2)
        continue; // an unused output
      pnode_t drv = T.driver_port ? T.driver_port : dsp::rnode_to_pnode(cv, T.driver);
      if (drv && CV::pn2bt(drv) == CV::GPIO && shell_gpio.count(CV::pn2p(drv)))
        d17.errors.push_back("routing out of shell pad block " + CV::pn2s(drv));
      for (rnode_t w : T.wires) {
        d17.checked++;
        if (M.node(w))
          d17.errors.push_back("wire " + rnode_name(w) + " is shell-owned but carries routing");
      }
      for (size_t i = 0; i < T.sinks.size(); i++) {
        pnode_t sp = i < T.sink_ports.size() && T.sink_ports[i] ? T.sink_ports[i] : dsp::rnode_to_pnode(cv, T.sinks[i]);
        if (!sp)
          continue;
        if (shell_ties.count(sp))
          d17.errors.push_back("routing into " + hps::pn_text(sp) + ", an input the shell ties");
        else if (M.input(sp))
          d17.errors.push_back("routing into shell-owned input " + CV::pn2s(sp));
        else if (CV::pn2bt(sp) == CV::GPIO && shell_gpio.count(CV::pn2p(sp)))
          d17.errors.push_back("routing into shell pad block " + CV::pn2s(sp));
      }
    }
  }
}

} // namespace qcv::flow
