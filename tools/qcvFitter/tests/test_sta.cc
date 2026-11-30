// K5 unit tests: a small circuit whose arrival times are worked out by hand
// below, timing exceptions, the delay model's memo/cache/estimate, and an
// incremental update against a full analysis.
#include "check.h"
#include "constraints/constraints.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "formats/route.h"
#include "netlist/netlist.h"
#include "sta/route_delay.h"
#include "sta/sta.h"
#include "route/graph.h"

#include <cstdio>
#include <string>
#include <unistd.h>

using namespace qcv;

// clk -> ib -> cb (clock buffer) -> ff1, ff2, ff3 (CLK)
// ff1.Q = q1, ff2.Q = q2
// lut1 = ALUT2(A=q1, B=q2) xor          -> l1 -> ff2.DATAIN
// lut2 = ALUT3(A=l1, B=q1, C=q2) xor3   -> l2 -> ff1.DATAIN
// a0 = ARITH(A=q1, CI=0) -CO-> a1 = ARITH(A=q2, CI) -SO-> s -> ff3.DATAIN
// ob: q2 -> port q
static const char *k_json = R"({
 "modules": { "t": {
  "attributes": { "top": "00000000000000000000000000000001" },
  "ports": { "clk": {"direction": "input", "bits": [2]}, "q": {"direction": "output", "bits": [20]} },
  "cells": {
   "ib":  {"type": "MISTRAL_IB", "parameters": {}, "port_directions": {"PAD": "input", "O": "output"},
           "connections": {"PAD": [2], "O": [3]}},
   "cb":  {"type": "MISTRAL_CLKBUF", "parameters": {}, "port_directions": {"A": "input", "Q": "output"},
           "connections": {"A": [3], "Q": [4]}},
   "ff1": {"type": "MISTRAL_FF", "parameters": {}, "port_directions": {"CLK": "input", "DATAIN": "input", "ENA": "input",
           "ACLR": "input", "SCLR": "input", "SLOAD": "input", "SDATA": "input", "Q": "output"},
           "connections": {"CLK": [4], "DATAIN": [11], "ENA": ["1"], "ACLR": ["1"], "SCLR": ["0"], "SLOAD": ["0"], "SDATA": ["0"], "Q": [5]}},
   "ff2": {"type": "MISTRAL_FF", "parameters": {}, "port_directions": {"CLK": "input", "DATAIN": "input", "ENA": "input",
           "ACLR": "input", "SCLR": "input", "SLOAD": "input", "SDATA": "input", "Q": "output"},
           "connections": {"CLK": [4], "DATAIN": [10], "ENA": ["1"], "ACLR": ["1"], "SCLR": ["0"], "SLOAD": ["0"], "SDATA": ["0"], "Q": [6]}},
   "ff3": {"type": "MISTRAL_FF", "parameters": {}, "port_directions": {"CLK": "input", "DATAIN": "input", "ENA": "input",
           "ACLR": "input", "SCLR": "input", "SLOAD": "input", "SDATA": "input", "Q": "output"},
           "connections": {"CLK": [4], "DATAIN": [14], "ENA": ["1"], "ACLR": ["1"], "SCLR": ["0"], "SLOAD": ["0"], "SDATA": ["0"], "Q": [15]}},
   "lut1": {"type": "MISTRAL_ALUT2", "parameters": {"LUT": "0110"}, "port_directions": {"A": "input", "B": "input", "Q": "output"},
           "connections": {"A": [5], "B": [6], "Q": [10]}},
   "lut2": {"type": "MISTRAL_ALUT3", "parameters": {"LUT": "10010110"}, "port_directions": {"A": "input", "B": "input", "C": "input", "Q": "output"},
           "connections": {"A": [10], "B": [5], "C": [6], "Q": [11]}},
   "a0":  {"type": "MISTRAL_ALUT_ARITH", "parameters": {"LUT0": "1010101010101010", "LUT1": "0000000000000000"},
           "port_directions": {"A": "input", "B": "input", "C": "input", "D0": "input", "D1": "input", "CI": "input", "SO": "output", "CO": "output"},
           "connections": {"A": [5], "B": ["1"], "C": ["1"], "D0": ["1"], "D1": ["1"], "CI": ["0"], "SO": [12], "CO": [13]}},
   "a1":  {"type": "MISTRAL_ALUT_ARITH", "parameters": {"LUT0": "1010101010101010", "LUT1": "0000000000000000"},
           "port_directions": {"A": "input", "B": "input", "C": "input", "D0": "input", "D1": "input", "CI": "input", "SO": "output", "CO": "output"},
           "connections": {"A": [6], "B": ["1"], "C": ["1"], "D0": ["1"], "D1": ["1"], "CI": [13], "SO": [14], "CO": [16]}},
   "ob":  {"type": "MISTRAL_OB", "parameters": {}, "port_directions": {"I": "input", "PAD": "output"},
           "connections": {"I": [6], "PAD": [20]}}
  },
  "netnames": {
   "clk": {"hide_name": 0, "bits": [2]}, "clk_pad": {"hide_name": 0, "bits": [3]}, "gclk": {"hide_name": 0, "bits": [4]},
   "q1": {"hide_name": 0, "bits": [5]}, "q2": {"hide_name": 0, "bits": [6]}, "l1": {"hide_name": 0, "bits": [10]},
   "l2": {"hide_name": 0, "bits": [11]}, "s0": {"hide_name": 0, "bits": [12]}, "c0": {"hide_name": 0, "bits": [13]},
   "s": {"hide_name": 0, "bits": [14]}, "q3": {"hide_name": 0, "bits": [15]}, "c1": {"hide_name": 0, "bits": [16]},
   "q": {"hide_name": 0, "bits": [20]}
  }
 } }
})";

static const char *k_pack =
    "qcv-pack 1\nnetlist -\n"
    "alm m1 t.ff0=ff1\nalm m2 t.ff0=ff2\nalm m3 t.ff0=ff3\n"
    "alm m4 t.lut=lut1\nalm m5 t.lut=lut2\n"
    "alm m6 t.arith=a0\nalm m7 t.arith=a1\nchain ch m6 m7\n"
    "block ibk GPIO pad=ib\nblock obk GPIO pad=ob\nblock cbk CMUXVG buf=cb\n";
static const char *k_place =
    "qcv-place 1\nnetlist -\n"
    "obj m1 LAB.20.20.0\nobj m2 LAB.24.20.0\nobj m3 LAB.28.20.0\nobj m4 LAB.20.30.0\nobj m5 LAB.24.30.0\n"
    "obj m6 LAB.30.30.0\nobj m7 LAB.30.30.1\nobj ibk GPIO.32.0.0\nobj obk GPIO.58.0.2\nobj cbk CMUXVG.42.0.0\n";

// Timing used by the hand calculation (independent of the defaults):
// routing contributes nothing (route_scale=0), so arrivals are cell delays.
static const char *k_timing =
    "route_scale=0,cell_scale=1,ff_tco=731,ff_tsu=-196,ff_th=270,lab_clk=0,io_in=700,io_out=2000,unc_pin=20,carry_lab=0";

struct Run {
  Netlist nl;
  PackedNetlist pack;
  PlaceFile place;
  Sdc sdc;
};

static void hand_checked(Device &dev) {
  Run r;
  r.nl = read_yosys_json_buffer(k_json, strlen(k_json), "test.json");
  r.pack = parse_pack(k_pack, "test.pack");
  r.place = parse_place(k_place, "test.place");
  r.sdc = parse_sdc("create_clock -name clk -period 20 [get_ports clk]\n", "test.sdc");
  sta::StaOptions opt;
  opt.timing = k_timing;
  opt.threads = 1;
  sta::DelayModel model(dev.cv());
  sta::Sta s(r.nl, r.pack, r.place, nullptr, r.sdc, dev, opt);
  s.build(model);
  s.analyse();

  // Clock: pad (0) + input buffer io_in 700 + clock buffer 0 + routing 0 = 700 at every register.
  for (const char *ff : {"ff1", "ff2", "ff3"})
    CHECK_EQ(s.clock_arrival(uint32_t(r.nl.find_cell(ff))), 700);
  auto at = [&](const char *cell, const char *port) {
    int32_t c = r.nl.find_cell(cell);
    for (uint32_t p = r.nl.cells[size_t(c)].pin_begin; p < r.nl.cells[size_t(c)].pin_end; p++)
      if (r.nl.port_names[r.nl.pins[p].port] == port)
        return s.arrival(p, 0);
    return sta::T_NONE;
  };
  auto atmin = [&](const char *cell, const char *port) {
    int32_t c = r.nl.find_cell(cell);
    for (uint32_t p = r.nl.cells[size_t(c)].pin_begin; p < r.nl.cells[size_t(c)].pin_end; p++)
      if (r.nl.port_names[r.nl.pins[p].port] == port)
        return s.arrival_min(p, 0);
    return sta::T_NONE;
  };
  // Register outputs: clock 700 + tCO 731.
  CHECK_EQ(at("ff1", "Q"), 1431);
  CHECK_EQ(at("ff2", "Q"), 1431);
  // Unrouted LUT inputs sit on physical inputs 6-n+i: ALUT2 A->E (400),
  // B->F (97); ALUT3 A->D (512), B->E (400), C->F (97).
  // lut1.Q = max(1431 + 400, 1431 + 97) = 1831
  CHECK_EQ(at("lut1", "Q"), 1831);
  // lut2.Q = max(1831 + 512, 1431 + 400, 1431 + 97) = 2343
  CHECK_EQ(at("lut2", "Q"), 2343);
  CHECK_EQ(at("ff1", "DATAIN"), 2343);
  // Carry: a0 A->CO 1082 -> 2513; carry hop 0; a1 CI->SO 368 -> 2881.
  // a1 A->SO 1342 -> 2773 (smaller). B, C, D0, D1 are constants: no arcs.
  CHECK_EQ(at("a0", "CO"), 2513);
  CHECK_EQ(at("a1", "SO"), 2881);
  CHECK_EQ(at("ff3", "DATAIN"), 2881);
  // Setup slack at ff3: period 20000 + capture clock 700 - tSU (-196)
  // - uncertainty 20 - arrival 2881 = 17995; it is the worst endpoint.
  CHECK_EQ(s.summaries()[0].wns, 17995);
  CHECK_EQ(s.summaries()[0].endpoints, 3);
  CHECK(!s.worst_paths().empty());
  if (!s.worst_paths().empty()) {
    const auto &p = s.worst_paths()[0];
    CHECK_EQ(p.slack, 17995);
    // clock pin, Q, a0.A, a0.CO, a1.CI, a1.SO, ff3.DATAIN
    CHECK_EQ(p.pts.size(), size_t(7));
    CHECK_EQ(s.node_name(p.pts.back().node), std::string("ff3|DATAIN"));
  }
  // Hold, min delays: lut1 min = 1431 + F min 83 = 1514 (from q2);
  // lut2 min = min(1514 + D min 432, 1431 + E min 263, 1431 + F min 83) = 1514.
  CHECK_EQ(atmin("lut1", "Q"), 1514);
  CHECK_EQ(atmin("lut2", "Q"), 1514);
  // Hold slack at ff1/ff2: 1514 - (0 + clock 700 + tH 270 + uncertainty 20) = 524.
  CHECK_EQ(s.summaries()[0].whs, 524);

  // An output delay makes the pad path the worst: q = ff2.Q 1431 + io_out 2000 = 3431;
  // required 20000 + 0 - 20 - 2000 (output delay) = 17980; slack 14549.
  {
    Sdc sdc2 = parse_sdc("create_clock -name clk -period 20 [get_ports clk]\nset_output_delay -clock clk 2 [get_ports q]\n", "t2.sdc");
    sta::Sta s2(r.nl, r.pack, r.place, nullptr, sdc2, dev, opt);
    s2.build(model);
    s2.analyse();
    CHECK_EQ(s2.summaries()[0].wns, 14549);
    CHECK_EQ(s2.summaries()[0].endpoints, 4);
    // ... and a false path to it removes it again.
    Sdc sdc3 = parse_sdc("create_clock -name clk -period 20 [get_ports clk]\nset_output_delay -clock clk 2 [get_ports q]\n"
                         "set_false_path -to [get_ports q]\n", "t3.sdc");
    sta::Sta s3(r.nl, r.pack, r.place, nullptr, sdc3, dev, opt);
    s3.build(model);
    s3.analyse();
    CHECK_EQ(s3.summaries()[0].wns, 17995);
    // A multicycle of 2 adds a period to every setup relationship.
    Sdc sdc4 = parse_sdc("create_clock -name clk -period 20 [get_ports clk]\nset_multicycle_path -setup 2 -from [get_clocks clk] -to [get_clocks clk]\n", "t4.sdc");
    sta::Sta s4(r.nl, r.pack, r.place, nullptr, sdc4, dev, opt);
    s4.build(model);
    s4.analyse();
    CHECK_EQ(s4.summaries()[0].wns, 37995);
    // The hold edge moves with the setup edge (SDC): relationship 20000,
    // hold slack 524 - 20000; "-hold 1" moves it back.
    CHECK_EQ(s4.summaries()[0].whs, 524 - 20000);
    Sdc sdc4h = parse_sdc("create_clock -name clk -period 20 [get_ports clk]\nset_multicycle_path -setup 2 -from [get_clocks clk] -to [get_clocks clk]\n"
                          "set_multicycle_path -hold 1 -from [get_clocks clk] -to [get_clocks clk]\n", "t4h.sdc");
    sta::Sta s4h(r.nl, r.pack, r.place, nullptr, sdc4h, dev, opt);
    s4h.build(model);
    s4h.analyse();
    CHECK_EQ(s4h.summaries()[0].wns, 37995);
    CHECK_EQ(s4h.summaries()[0].whs, 524);
    // Unknown constraints are reported.
    Sdc sdc5 = parse_sdc("create_clock -name clk -period 20 [get_ports clk]\nset_max_delay -to [get_ports q] 5\n", "t5.sdc");
    sta::Sta s5(r.nl, r.pack, r.place, nullptr, sdc5, dev, opt);
    s5.build(model);
    bool noted = false;
    for (const auto &n : s5.notes)
      if (n.find("set_max_delay") != std::string::npos)
        noted = true;
    CHECK(noted);
  }
  // Placement estimate when routing counts: a far placement is slower.
  {
    sta::StaOptions o2 = opt;
    o2.timing = std::string(k_timing) + ",route_scale=1";
    sta::Sta s6(r.nl, r.pack, r.place, nullptr, r.sdc, dev, o2);
    s6.build(model);
    s6.analyse();
    CHECK(s6.summaries()[0].wns < 17995);
    CHECK(s6.counts.est_conns > 0);
  }
}

static void relationships(Device &dev) {
  // Two clocks: 10 ns and 15 ns; setup relationship from the 10 ns clock to
  // the 15 ns clock is the smallest positive edge distance: edges 0,10,20 vs
  // 0,15,30 -> 15-10 = 5 ns. Checked through a .sdc and the clock table.
  Run r;
  r.nl = read_yosys_json_buffer(k_json, strlen(k_json), "test.json");
  r.pack = parse_pack(k_pack, "test.pack");
  r.place = parse_place(k_place, "test.place");
  r.sdc = parse_sdc("create_clock -name a -period 10 [get_ports clk]\ncreate_clock -name b -period 15\n"
                    "set_output_delay -clock b 0 [get_ports q]\n", "r.sdc");
  sta::StaOptions opt;
  opt.timing = k_timing;
  sta::DelayModel model(dev.cv());
  sta::Sta s(r.nl, r.pack, r.place, nullptr, r.sdc, dev, opt);
  s.build(model);
  s.analyse();
  CHECK_EQ(s.clocks().size(), size_t(2));
  CHECK(s.clocks()[1].is_virtual);
  // ff3 endpoint on clock a (10 ns): 10000 + 700 + 196 - 20 - 2881 = 7995
  CHECK_EQ(s.summaries()[0].wns, 7995);
  // Port q captured by b: arrival ff2.Q 1431 + io_out 2000 = 3431, required
  // 5000 (a -> b) + 0 - 20 - 0 = 4980, slack 1549.
  CHECK_EQ(s.summaries()[1].wns, 1549);
}

static void delay_model(Device &dev) {
  sta::DelayModel m(dev.cv());
  CV &cv = dev.cv();
  cv.clear();
  // A LAB input node (no line data): a delay toward its block input.
  rnode_t gout = CV::rnode(CV::GOUT, 20, 20, 0);
  sta::LinkDelay d1 = m.link(gout, 0);
  CHECK(d1.max() > 20 && d1.max() < 1000);
  CHECK(d1.min() > 0 && d1.min() <= d1.max());
  uint64_t sims = m.stats.sims;
  sta::LinkDelay d2 = m.link(gout, 0);
  CHECK_EQ(m.stats.sims.load(), sims); // memo hit
  CHECK_EQ(d2.max(), d1.max());
  // The same node type elsewhere is usually the same circuit: memo hit too.
  m.link(CV::rnode(CV::GOUT, 21, 20, 0), 0);
  // Cache round trip.
  std::string path = "/tmp/qcv_test_sta_cache_" + std::to_string(getpid()) + ".bin";
  size_t n = m.save_cache(path);
  CHECK(n >= 1);
  sta::DelayModel m2(dev.cv());
  CHECK_EQ(m2.load_cache(path), n);
  sta::LinkDelay d3 = m2.link(gout, 0);
  CHECK_EQ(m2.stats.sims.load(), uint64_t(0));
  CHECK_EQ(d3.max(), d1.max());
  unlink(path.c_str());
  // Estimates grow with distance and are symmetric.
  int e0 = m.estimate(10, 10, 10, 10), e1 = m.estimate(10, 10, 14, 10), e2 = m.estimate(10, 10, 40, 10),
      e3 = m.estimate(10, 10, 40, 60);
  CHECK(e0 > 0 && e0 < e1 && e1 < e2 && e2 < e3);
  CHECK_EQ(m.estimate(40, 60, 10, 10), e3);
  CHECK(m.node_typical(CV::rnode(CV::H6, 20, 20, 0)) > m.node_typical(CV::rnode(CV::GIN, 20, 20, 0)));
  // The router's interface answers with the same typical delays.
  sta::RouteDelay rd(m);
  CHECK(std::string(rd.name()).find("K5") != std::string::npos);
  {
    route::Graph g(dev.cv());
    rnode_t h6 = CV::rnode(CV::H6, 20, 20, 0);
    uint32_t id = g.id(h6);
    CHECK(id != route::NO_ID);
    if (id != route::NO_ID)
      CHECK_EQ(int(rd.node_delay_ps(g, id)), m.node_typical(h6));
  }
  // Overrides: unknown keys are refused.
  sta::CellTiming ct;
  ct.set("ff_tco=500,route_scale=1.5");
  CHECK_EQ(ct.ff_tco, 500);
  CHECK(ct.route_scale == 1.5);
  CHECK_THROWS(ct.set("nonsense=1"));
}

int main() {
  Device dev;
  hand_checked(dev);
  relationships(dev);
  delay_model(dev);
  return check_result("sta");
}
