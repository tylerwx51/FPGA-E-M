// Work package F2c tests (docs/flow.md 9, docs/hps.md 5).
//
//   test_f2c                                  unit checks: the soc_system netlist rewrite
//   test_f2c drc-negative <root> <shell>      passing builds of f2c_hps and f2c_mlab
//                                             (<root>/<design>/out/<design>.*, syn/<design>.json, from
//                                             tests/f2c/e2e_*.sh) corrupted on purpose, once or more per new
//                                             rule (D15-D17, the MLAB part of D12/D13): each corruption must
//                                             make its rule fail, and the clean files pass every rule
#include "check.h"
#include "asm/asm.h"
#include "asm/devextra.h"
#include "asm/periph.h"
#include "blocks/hps/hps_map.h"
#include "blocks/hps/hps_netlist.h"
#include "blocks/hps/shell.h"
#include "blocks/mlab/mlab.h"
#include "device/device.h"
#include "flow/drc_gate.h"
#include "formats/route.h"
#include "netlist/netlist.h"
#include "physnet.h"
#include "util/text.h"

#include <cstdio>
#include <cstring>
#include <map>

using namespace qcv;

namespace {

std::string failed_rules(const std::vector<flow::DrcRule> &r) {
  std::string s;
  for (auto &x : r)
    if (!x.ran || !x.errors.empty())
      s += (s.empty() ? "" : ",") + x.id;
  return s.empty() ? "none" : s;
}

bool rule_failed(const std::vector<flow::DrcRule> &r, const std::string &id) {
  for (auto &x : r)
    if (x.id == id)
      return x.ran && !x.errors.empty();
  return false;
}

struct Build {
  std::string name;
  std::vector<uint8_t> rbf;
  Qsf qsf;
  Netlist nl;
  RouteFile rt;
  std::string sta;
};

Build load(const std::string &root, const std::string &name) {
  Build b;
  b.name = name;
  std::string P = root + "/" + name + "/out/" + name;
  std::string data = read_file(P + ".rbf");
  b.rbf.assign(data.begin(), data.end());
  b.nl = read_yosys_json(root + "/" + name + "/syn/" + name + ".json");
  b.rt = read_route(P + ".route");
  b.sta = read_file(P + ".sta");
  std::string rep = read_file(root + "/" + name + "/out/report.txt");
  for (auto &l : split(rep, '\n'))
    if (l.rfind("qsf ", 0) == 0)
      b.qsf = read_qsf(std::string(l.substr(4)));
  return b;
}

// A soc_system netlist in Yosys JSON: waitrequest read by a LUT, h2f_reset by a register.
const char *kSocJson = R"({"modules": {
 "soc_system": {"attributes": {"blackbox": "00000000000000000000000000000001"},
   "ports": {"f2h_sdram0_waitrequest": {"direction": "output", "bits": [2]},
             "h2f_reset_reset_n": {"direction": "output", "bits": [3]}}, "cells": {}, "netnames": {}},
 "top": {"attributes": {"top": "00000000000000000000000000000001"},
   "ports": {"clk": {"direction": "input", "bits": [2]}, "o": {"direction": "output", "bits": [5]},
             "p": {"direction": "output", "bits": [6]}},
   "cells": {
     "u_soc": {"type": "soc_system", "port_directions": {"f2h_sdram0_waitrequest": "output", "h2f_reset_reset_n": "output"},
               "connections": {"f2h_sdram0_waitrequest": [3], "h2f_reset_reset_n": [4]}},
     "lut": {"type": "MISTRAL_ALUT2", "parameters": {"LUT": "0110"}, "port_directions": {"A": "input", "B": "input", "Q": "output"},
             "connections": {"A": [3], "B": [2], "Q": [5]}},
     "ff": {"type": "MISTRAL_FF", "port_directions": {"DATAIN": "input", "CLK": "input", "Q": "output"},
            "connections": {"DATAIN": [4], "CLK": [2], "Q": [6]}}},
   "netnames": {"clk": {"bits": [2]}, "w": {"bits": [3]}, "h": {"bits": [4]}, "o": {"bits": [5]}, "p": {"bits": [6]}}}}})";

} // namespace

static int unit() {
  std::string j = kSocJson;
  Netlist nl = read_yosys_json_buffer(j.data(), j.size(), "soc.json");
  int32_t soc = hps::find_soc_cell(nl);
  CHECK(soc >= 0);
  // waitrequest: the port inverter is its only reader; the LUT reads NOT of its output.
  int32_t pi = soc >= 0 ? hps::port_inverter(nl, uint32_t(soc), 0) : -1;
  CHECK(pi >= 0);
  int32_t lut = nl.find_cell("lut");
  CHECK(lut >= 0);
  if (pi >= 0 && lut >= 0) {
    int32_t r = nl.pin_net(uint32_t(pi), "Q");
    int32_t a = nl.pin_net(uint32_t(lut), "A");
    const Net &A = nl.nets[size_t(a)];
    CHECK(A.dkind == DriverKind::CELL);
    uint32_t inv = nl.pins[A.driver].cell;
    CHECK(nl.cells[inv].kind == CellKind::NOT && nl.pin_net(inv, "A") == r); // A = NOT(cmd_ready) = waitrequest
    CHECK(nl.pin_net(uint32_t(pi), "A") == nl.pin_net(uint32_t(soc), "f2h_sdram0_waitrequest"));
  }
  // h2f_reset: a clock buffer between the soc_system and the register.
  int32_t ff = nl.find_cell("ff");
  int32_t d = ff >= 0 ? nl.pin_net(uint32_t(ff), "DATAIN") : -1;
  CHECK(d >= 0 && nl.nets[size_t(d)].dkind == DriverKind::CELL &&
        nl.cells[nl.pins[nl.nets[size_t(d)].driver].cell].kind == CellKind::CLKBUF);
  // Idempotent: unfit's netlists (already in this form) and a second read keep the hash.
  Netlist again = read_yosys_json_buffer(j.data(), j.size(), "soc.json");
  CHECK_EQ(again.hash, nl.hash);
  CHECK_EQ(again.cells.size(), nl.cells.size());
  // DDR pads: none here.
  CHECK(soc < 0 || hps::ddr_pads(nl, uint32_t(soc)).empty());
  return check_result("test_f2c");
}

static int drc_negative(const std::string &root, const std::string &shell_path) {
  Device dev;
  hps::Shell S = hps::read_shell(shell_path);
  auto run = [&](const Build &b, const std::vector<uint8_t> &rbf, bool hps, const RouteFile *rt = nullptr,
                 const std::string &shell = "") {
    flow::DrcInput in;
    in.rbf = rbf;
    in.qsf = &b.qsf;
    in.netlist = &b.nl;
    in.route = rt ? rt : &b.rt;
    in.sta_text = b.sta;
    if (hps)
      in.shell_path = shell.empty() ? shell_path : shell;
    return flow::run_drc(dev, in);
  };
  int ncase = 0, caught = 0;
  auto expect = [&](const char *what, const char *rule, const std::vector<flow::DrcRule> &r) {
    ncase++;
    bool ok = rule_failed(r, rule);
    caught += ok;
    printf("%-72s rule %-3s %s (failed: %s)\n", what, rule, ok ? "caught" : "MISSED", failed_rules(r).c_str());
    CHECK(ok);
  };
  Build H = load(root, "f2c_hps"), M = load(root, "f2c_mlab");
  {
    auto r = run(H, H.rbf, true);
    printf("clean f2c_hps : failed rules %s\n", failed_rules(r).c_str());
    CHECK(failed_rules(r) == "none");
    r = run(M, M.rbf, false);
    printf("clean f2c_mlab: failed rules %s\n", failed_rules(r).c_str());
    CHECK(failed_rules(r) == "none");
    // An HPS design checked without its shell: D15 does not run, so drc fails.
    r = run(H, H.rbf, false);
    ncase++;
    bool ok = failed_rules(r).find("D15") != std::string::npos;
    caught += ok;
    printf("%-72s rule %-3s %s (failed: %s)\n", "D15 a soc_system design checked without --shell", "D15",
           ok ? "caught" : "MISSED", failed_rules(r).c_str());
    CHECK(ok);
  }
  Device work;
  CV &cv = work.cv();
  auto loaded = [&](const Build &b) { cv.rbf_load(b.rbf.data(), uint32_t(b.rbf.size())); };
  const hps::PortMap &PM = hps::port_map();
  int32_t soc = hps::find_soc_cell(H.nl);
  CHECK(soc >= 0);

  // ---- D15: the shell ----------------------------------------------------------
  {
    loaded(H);
    // A DQS16 setting of the shell back to its default.
    Device clean;
    clean.cv().clear();
    bool done = false;
    for (const auto &m : S.muxes) {
      if (done || m.bt != CV::DQS16)
        continue;
      CV::bmux_setting_t d;
      if (clean.cv().bmux_get(m.bt, m.pos, m.mux, m.midx, d) && !d.def)
        continue;
      if (clean.cv().bmux_get(m.bt, m.pos, m.mux, m.midx, d)) {
        done = d.type == CV::MT_MUX    ? cv.bmux_m_set(m.bt, m.pos, m.mux, m.midx, CV::bmux_type_t(d.s))
               : d.type == CV::MT_NUM  ? cv.bmux_n_set(m.bt, m.pos, m.mux, m.midx, d.s)
               : d.type == CV::MT_BOOL ? cv.bmux_b_set(m.bt, m.pos, m.mux, m.midx, d.s != 0)
                                       : cv.bmux_r_set(m.bt, m.pos, m.mux, m.midx, d.r);
        if (done)
          printf("  (DQS16 %s back to its default)\n", CV::bmux_type_names[m.mux]);
      }
    }
    CHECK(done);
    expect("D15 a DQS16 setting of the shell changed (DDR3 timing)", "D15", run(H, save_rbf(cv), true));
    // A shell-owned inverter (an f2sdram CFG_* input) flipped.
    loaded(H);
    CHECK(!S.invs.empty() && cv.inv_set(S.invs[0].first, !S.invs[0].second));
    expect("D15 an f2sdram configuration inverter of the shell flipped", "D15", run(H, save_rbf(cv), true));
    // The clean bitstream against another shell (one setting dropped: another key).
    hps::Shell other = S;
    other.muxes.pop_back();
    std::string op = root + "/other.shell";
    write_file(op, hps::write_shell(other));
    expect("D15 the bitstream against a shell with another key", "D15", run(H, H.rbf, true, nullptr, op));
    // A design without the HPS with one HPS inverter set.
    loaded(M);
    bool set = false;
    for (const auto &t : PM.ties)
      if (!set && !t.shell)
        set = cv.inv_set(cv.pnode_to_rnode(t.pn), true);
    CHECK(set);
    expect("D15 a design without the HPS with an HPS tie-off inverter set", "D15", run(M, save_rbf(cv), false));
    // ... and with the shell's DDR3 periphery configured.
    loaded(M);
    std::vector<std::string> errs;
    hps::apply_shell(cv, S, errs);
    CHECK(errs.empty());
    expect("D15 a design without the HPS with the DDR3 shell applied", "D15", run(M, save_rbf(cv), false));
  }

  // ---- D16: the soc_system ports -------------------------------------------------
  {
    // A constant input (address bit 26 = 0: inverter 1) whose inverter is cleared.
    loaded(H);
    bool done = false;
    for (const auto &c : PM.in)
      if (!done && c.port == "f2h_sdram1_address" && c.bit == 26 &&
          H.nl.pin_net(uint32_t(soc), c.port, c.bit) == NET_CONST0)
        done = cv.inv_set(cv.pnode_to_rnode(c.pn), false);
    CHECK(done);
    expect("D16 f2h_sdram1_address[26] (0 in the netlist) reads 1: inverter cleared", "D16", run(H, save_rbf(cv), true));
    // A generated tie (WR_DATA bit 64..79 = 0) whose inverter is cleared.
    loaded(H);
    done = false;
    for (const auto &t : PM.ties)
      if (!done && !t.shell && !t.value)
        done = cv.inv_set(cv.pnode_to_rnode(t.pn), false);
    CHECK(done);
    expect("D16 a tie-off of the generated HDL (value 0) reads 1", "D16", run(H, save_rbf(cv), true));
    // RIGHT_CLOCK_SEL[0] back to 3 although h2f_reset is used.
    loaded(H);
    CHECK(cv.bmux_r_set(CV::HPS_CLOCKS, CV::xy2pos(hps::CLOCKS_X, hps::CLOCKS_Y), CV::RIGHT_CLOCK_SEL, 0, uint64_t(3)));
    expect("D16 RIGHT_CLOCK_SEL[0] = 3 (h2f_reset not selected) though the design reads it", "D16",
           run(H, save_rbf(cv), true));
    // A routed input (write data bit 0) cut off from its tree: the input reads 1.
    loaded(H);
    done = false;
    for (const auto &c : PM.in) {
      int32_t n = H.nl.pin_net(uint32_t(soc), c.port, c.bit);
      if (done || n < NET_FIRST_REAL || c.port != "f2h_sdram1_writedata")
        continue;
      rnode_t rn = cv.pnode_to_rnode(c.pn);
      for (rnode_t s : rnode_sources_of(cv, rn)) {
        qfit::PhysNetlist pn;
        pn.extract(cv);
        auto it = pn.wire_net.find(rn);
        if (it == pn.wire_net.end())
          break;
        // Route the input from an unused wire instead (its tree is cut).
        if (!pn.wire_net.count(s) && try_link(cv, s, rn)) {
          done = true;
          break;
        }
      }
    }
    CHECK(done);
    expect("D16 an f2h_sdram1_writedata bit re-pointed at an unused wire", "D16", run(H, save_rbf(cv), true));
    // The read polarity: a .route that roots the waitrequest net (not cmd_ready) at CMD_READY.
    RouteFile rt = H.rt;
    int32_t pi = hps::port_inverter(H.nl, uint32_t(soc), 1);
    CHECK(pi >= 0);
    done = false;
    if (pi >= 0) {
      std::string q = H.nl.nets[size_t(H.nl.pin_net(uint32_t(pi), "Q"))].name;
      std::string w = H.nl.nets[size_t(H.nl.pin_net(uint32_t(soc), "f2h_sdram1_waitrequest"))].name;
      for (auto &n : rt.nets)
        if (n.name == q) {
          n.name = w;
          done = true;
        }
    }
    CHECK(done);
    expect("D16 waitrequest routed as is from CMD_READY (no inversion)", "D16", run(H, H.rbf, true, &rt));
  }

  // ---- D17: nothing into what the shell owns -------------------------------------
  {
    qfit::PhysNetlist pn;
    auto into = [&](pnode_t target, bool from_used) {
      rnode_t rn = cv.pnode_to_rnode(target);
      if (!rn)
        return false;
      pn.extract(cv);
      auto active = [&](rnode_t s) {
        for (auto &l : cv.route_all_active_links())
          if (l.first == s && l.second == rn)
            return true;
        return false;
      };
      std::vector<rnode_t> src = rnode_sources_of(cv, rn);
      for (auto it = src.rbegin(); it != src.rend(); ++it) // the last source: not the mux's default
        if (rnode_t s = *it; (!from_used || pn.wire_net.count(s)) && try_link(cv, s, rn) && active(s)) {
          printf("  (%s: %s driven from %s)\n", CV::pn2s(target).c_str(), rnode_name(rn).c_str(), rnode_name(s).c_str());
          return true;
        }
      return false;
    };
    // An input the shell ties (HPS_BOOT / CFG_*), driven from a used wire.
    loaded(H);
    bool done = false;
    for (const auto &t : PM.ties)
      if (!done && t.shell)
        done = into(t.pn, true);
    CHECK(done);
    expect("D17 a shell-tied HPS input (CFG_/BOOT/DBG_APB) reached by routing", "D17", run(H, save_rbf(cv), true));
    // An input of a DDR3 pad or of a shell block (DQS16, DLL, ...) with a
    // routing mux, linked to one of its sources (the DDR3 pads' DATAOUT has no
    // fabric source at all, and no used wire reaches any of these inputs).
    loaded(H);
    done = false;
    hps::Membership M(cv, S);
    std::vector<std::pair<block_type_t, pos_t>> blocks(S.whole.begin(), S.whole.end());
    for (const auto &p : S.pins)
      blocks.push_back({CV::GPIO, CV::xy2pos(p.x, p.y)});
    int npt = 0;
    while (CV::port_type_names[npt]) // null-terminated, as device.cc's name tables read it
      npt++;
    for (const auto &b : blocks)
      for (int pt = 0; pt < npt && !done; pt++)
        for (int bi = -1; bi < 4 && !done; bi++)
          for (int pi = -1; pi < 8 && !done; pi++) {
            pnode_t p = CV::pnode(b.first, b.second, CV::port_type_t(pt), int8_t(bi), int16_t(pi));
            if (M.input(p) && cv.pnode_to_rnode(p) && !rnode_sources_of(cv, cv.pnode_to_rnode(p)).empty())
              done = into(p, false);
          }
    CHECK(done);
    expect("D17 an input of a DDR3 pad or shell block reached by routing", "D17", run(H, save_rbf(cv), true));
  }

  // ---- D12/D13 for memory LABs (f2c_mlab) ---------------------------------------
  {
    pos_t mlab = 0;
    for (const auto &n : M.rt.nets)
      for (const auto &p : n.pins)
        if (p.bt == CV::MLAB && p.port.pt == CV::DATAIN && !mlab)
          mlab = CV::xy2pos(p.x, p.y);
    CHECK(mlab != 0);
    loaded(M);
    mlab::Settings ms = mlab::read_settings(cv, mlab, false);
    auto we = ms.find({int(CV::WRITE_EN), -1});
    bool set = we != ms.end();
    if (set) {
      we->second ^= 1;
      set = mlab::write_settings(cv, mlab, ms);
    }
    CHECK(set);
    expect("D12 a memory LAB with WRITE_EN flipped (settings outside the model)", "D12", run(M, save_rbf(cv), false));
    loaded(M);
    qfit::PhysNetlist pn;
    pn.extract(cv);
    bool done = false;
    for (int k = 0; k < 2 && !done; k++) {
      rnode_t r = cv.pnode_to_rnode(CV::pnode(CV::MLAB, mlab, CV::CLKIN, -1, k));
      if (!r || !pn.wire_net.count(r))
        continue;
      for (rnode_t s : rnode_sources_of(cv, r))
        if (!pn.wire_net.count(s) && try_link(cv, s, r)) {
          done = true;
          break;
        }
    }
    CHECK(done);
    expect("D13 a memory LAB's write clock re-pointed off the clock network", "D13", run(M, save_rbf(cv), false));
  }
  printf("drc negative tests (F2c rules): %d of %d corruptions caught by their rule\n", caught, ncase);
  return check_result("test_f2c drc-negative");
}

int main(int argc, char **argv) {
  if (argc == 4 && !strcmp(argv[1], "drc-negative"))
    return drc_negative(argv[2], argv[3]);
  return unit();
}
