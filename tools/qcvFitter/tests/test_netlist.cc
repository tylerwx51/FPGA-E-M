// Netlist reader: a real Yosys netlist (data/small.json) and a synthetic one
// with invariant violations, hierarchy, black boxes and naming corner cases.
#include "check.h"
#include "netlist/netlist.h"
#include "util/text.h"

#include <cstring>
#include <set>

using namespace qcv;

static size_t count(const Netlist &nl, CellKind k) {
  size_t n = 0;
  for (const Cell &c : nl.cells)
    n += c.kind == k;
  return n;
}

static void test_small() {
  ReadOptions raw;
  raw.fitter_rewrites = false; // Yosys's netlist as written
  Netlist nl = read_yosys_json(QCV_TEST_DIR "/data/small.json", raw);
  {
    // F2c: the stages' read adds one constant-0 driver for the M10K's 12
    // write data bits tied to 0 (m10k::tie_constant_data), nothing else.
    Netlist fit = read_yosys_json(QCV_TEST_DIR "/data/small.json");
    CHECK_EQ(fit.cells.size(), nl.cells.size() + 1);
    CHECK_EQ(count(fit, CellKind::NOT), count(nl, CellKind::NOT) + 1);
  }
  CHECK_EQ(nl.top, std::string("small"));
  CHECK_EQ(count(nl, CellKind::FF), size_t(24));
  CHECK_EQ(count(nl, CellKind::ALUT_ARITH), size_t(8));
  CHECK_EQ(count(nl, CellKind::ALUT2), size_t(9));
  CHECK_EQ(count(nl, CellKind::NOT), size_t(2));
  CHECK_EQ(count(nl, CellKind::M10K), size_t(1));
  CHECK_EQ(count(nl, CellKind::MUL9X9), size_t(1));
  CHECK_EQ(count(nl, CellKind::IB), size_t(11));
  CHECK_EQ(count(nl, CellKind::OB), size_t(24));
  CHECK_EQ(count(nl, CellKind::IO), size_t(1));
  CHECK_EQ(count(nl, CellKind::CLKBUF), size_t(1));
  CHECK_EQ(count(nl, CellKind::OTHER), size_t(1)); // $_TBUF_
  CHECK_EQ(nl.cells.size(), size_t(83));
  CHECK_EQ(nl.n_multi_driven, size_t(0));
  CHECK_EQ(nl.n_undriven, size_t(0));
  // Ports: clk, rst, en, din[8], q[8], prod[16], sda.
  CHECK_EQ(nl.ports.size(), size_t(7));
  // Every cell input is on a driven net.
  for (const Pin &p : nl.pins)
    if (p.dir == PinDir::IN && p.net >= NET_FIRST_REAL)
      CHECK(nl.nets[p.net].dkind != DriverKind::NONE || nl.nets[p.net].inout);
  // Names are unique and the lookup finds them.
  std::set<std::string> names;
  for (const Net &n : nl.nets)
    CHECK(names.insert(n.name).second);
  for (int32_t i = 0; i < int32_t(nl.nets.size()); i += 7)
    CHECK_EQ(nl.find_net(nl.nets[i].name), i);
  // Every adder bit has LUT0/LUT1 masks; every FF has a CLK on the clock buffer output.
  for (uint32_t i = 0; i < nl.cells.size(); i++) {
    const Cell &c = nl.cells[i];
    if (c.kind == CellKind::ALUT_ARITH)
      CHECK(nl.param(i, "LUT0") && nl.param(i, "LUT1"));
    if (c.kind == CellKind::ALUT2)
      CHECK(nl.lut_mask(i) < 16);
    if (c.kind == CellKind::FF) {
      int32_t clk = nl.pin_net(i, "CLK");
      CHECK(clk >= NET_FIRST_REAL);
      CHECK(nl.nets[clk].dkind == DriverKind::CELL);
      CHECK(nl.cells[nl.pins[nl.nets[clk].driver].cell].kind == CellKind::CLKBUF);
    }
  }
  // Same file, same names and hash.
  Netlist again = read_yosys_json(QCV_TEST_DIR "/data/small.json", raw);
  CHECK_EQ(again.hash, nl.hash);
  CHECK_EQ(read_yosys_json(QCV_TEST_DIR "/data/small.json").hash, read_yosys_json(QCV_TEST_DIR "/data/small.json").hash);
  CHECK(nl.hash != 0);
}

// Hand-written netlist: blackbox module after the top (as soc_system is in
// fdtd2d), hdlname hierarchy, a doubly driven net, an undriven input, an
// input tied to x, a cell type nothing knows, offset/upto netnames, escapes.
static const char *synthetic = R"({
  "creator": "test",
  "modules": {
    "MISTRAL_FF": { "attributes": { "blackbox": "00000000000000000000000000000001" }, "ports": {}, "cells": {} },
    "top": {
      "attributes": { "top": "00000000000000000000000000000001" },
      "ports": {
        "a": { "direction": "input", "bits": [ 2 ] },
        "y": { "direction": "output", "bits": [ 3, 4 ] },
        "io": { "direction": "inout", "bits": [ 9 ] }
      },
      "cells": {
        "u_core.u_sub.lut_MISTRAL_ALUT2_Q": {
          "hide_name": 0, "type": "MISTRAL_ALUT2", "parameters": { "LUT": "0110" },
          "attributes": { "hdlname": "u_core u_sub lut" },
          "port_directions": { "A": "input", "B": "input", "Q": "output" },
          "connections": { "A": [ 2 ], "B": [ 5 ], "Q": [ 3 ] }
        },
        "drv2": {
          "hide_name": 0, "type": "MISTRAL_NOT", "parameters": {}, "attributes": {},
          "connections": { "Q": [ 3 ], "A": [ 2 ] },
          "port_directions": { "A": "input", "Q": "output" }
        },
        "u_core.mem.0.0.0": {
          "hide_name": 0, "type": "MISTRAL_FF", "parameters": {}, "attributes": {},
          "port_directions": { "DATAIN": "input", "CLK": "input", "Q": "output", "ENA": "input" },
          "connections": { "DATAIN": [ "x" ], "CLK": [ 2 ], "ENA": [ "1" ], "Q": [ 4 ] }
        },
        "u_bb": {
          "hide_name": 0, "type": "vendor_ip", "parameters": { "WIDTH": 8, "NAME": "hello world" },
          "attributes": { "hdlname": "u_bb" },
          "port_directions": { "pad": "inout", "o": "output" },
          "connections": { "pad": [ 9 ], "o": [ 6, 7 ] }
        },
        "$auto$tbuf.cc:1$5": {
          "hide_name": 1, "type": "$_TBUF_", "parameters": {}, "attributes": {},
          "port_directions": { "A": "input", "E": "input", "Y": "output" },
          "connections": { "A": [ 6 ], "E": [ 7 ], "Y": [ 8 ] }
        }
      },
      "netnames": {
        "a": { "hide_name": 0, "bits": [ 2 ], "attributes": {} },
        "$auto$x": { "hide_name": 1, "bits": [ 2 ], "attributes": {} },
        "y": { "hide_name": 0, "bits": [ 3, 4 ], "attributes": {} },
        "bus": { "hide_name": 0, "bits": [ 6, 7 ], "offset": 4, "upto": 1, "attributes": {} },
        "quote\"d": { "hide_name": 0, "bits": [ 5 ], "attributes": {} },
        "io": { "hide_name": 0, "bits": [ 9 ], "attributes": {} }
      }
    },
    "vendor_ip": { "attributes": { "blackbox": "00000000000000000000000000000001" }, "ports": {}, "cells": {} }
  }
})";

static void test_synthetic() {
  Netlist nl = read_yosys_json_buffer(synthetic, strlen(synthetic), "synthetic.json");
  CHECK_EQ(nl.top, std::string("top"));
  CHECK_EQ(nl.cells.size(), size_t(5));
  int32_t lut = nl.find_cell("u_core.u_sub.lut_MISTRAL_ALUT2_Q");
  CHECK(lut >= 0);
  CHECK(nl.cells[lut].kind == CellKind::ALUT2);
  CHECK_EQ(nl.lut_mask(uint32_t(lut)), uint64_t(6));
  CHECK_EQ(nl.instances[nl.cells[lut].inst].path, std::string("u_core.u_sub"));
  CHECK_EQ(nl.instance_prefix(nl.cells[lut].inst, 1), std::string("u_core"));
  int32_t mem = nl.find_cell("u_core.mem.0.0.0");
  CHECK_EQ(nl.instances[nl.cells[mem].inst].path, std::string("u_core"));
  int32_t bb = nl.find_cell("u_bb");
  CHECK(nl.cells[bb].kind == CellKind::BLACKBOX);   // blackbox module listed after the top
  CHECK_EQ(nl.param(uint32_t(bb), "WIDTH")->value, std::string("8"));
  CHECK_EQ(nl.param(uint32_t(bb), "NAME")->value, std::string("hello world"));
  CHECK_EQ(nl.instances[nl.cells[bb].inst].path, std::string(""));
  CHECK(nl.cells[nl.find_cell("$auto$tbuf.cc:1$5")].kind == CellKind::OTHER);
  // Port directions given after the connections still apply.
  CHECK(nl.pins[nl.cells[nl.find_cell("drv2")].pin_begin].dir == PinDir::OUT);

  // Names: visible beats hidden; offset/upto; escapes; unnamed bits.
  CHECK(nl.find_net("a") >= 0);
  CHECK(nl.find_net("$auto$x") < 0);
  CHECK(nl.find_net("y[0]") >= 0 && nl.find_net("y[1]") >= 0);
  CHECK(nl.find_net("bus[5]") == nl.pin_net(uint32_t(bb), "o", 0)); // upto: bit 0 is bus[5]
  CHECK(nl.find_net("bus[4]") == nl.pin_net(uint32_t(bb), "o", 1));
  CHECK(nl.find_net("quote\"d") >= 0);
  CHECK(nl.find_net("$bit8") >= 0);

  // Invariants: y[0] has two drivers; quote"d (B of the LUT) is undriven; one
  // input is tied to x. Reported, not fatal.
  CHECK_EQ(nl.n_multi_driven, size_t(1));
  CHECK_EQ(nl.n_undriven, size_t(1));
  CHECK_EQ(nl.n_x_sinks, size_t(1));
  bool saw_multi = false, saw_undriven = false;
  for (const auto &s : nl.issues) {
    saw_multi |= s.find("y[0]") != std::string::npos && s.find("more than one driver") != std::string::npos;
    saw_undriven |= s.find("quote\"d") != std::string::npos && s.find("undriven") != std::string::npos;
  }
  CHECK(saw_multi && saw_undriven);
  // The inout net is not reported undriven.
  CHECK(nl.nets[nl.find_net("io")].inout);
  CHECK(nl.nets[nl.find_net("a")].dkind == DriverKind::PORT);

  // The hash ignores attributes and order, but sees parameter changes.
  std::string s = synthetic;
  std::string t = s;
  const char *from = "\"type\": \"MISTRAL_NOT\", \"parameters\": {}, \"attributes\": {}";
  size_t at = t.find(from);
  CHECK(at != std::string::npos);
  t.replace(at, strlen(from), "\"type\": \"MISTRAL_NOT\", \"parameters\": {}, \"attributes\": { \"src\": \"x.v:1\" }");
  Netlist n2 = read_yosys_json_buffer(t.data(), t.size(), "t");
  CHECK_EQ(n2.hash, nl.hash);
  std::string u = s;
  u.replace(u.find("\"0110\""), 6, "\"1001\"");
  Netlist n3 = read_yosys_json_buffer(u.data(), u.size(), "u");
  CHECK(n3.hash != nl.hash);

  // Malformed input throws qcv::Error with a location.
  std::string bad = s.substr(0, s.size() / 2);
  CHECK_THROWS(read_yosys_json_buffer(bad.data(), bad.size(), "bad"));
  ReadOptions ro;
  ro.top = "nope";
  CHECK_THROWS(read_yosys_json_buffer(synthetic, strlen(synthetic), "x", ro));
}

static void test_hierarchy_rules() {
  CHECK_EQ(instance_path_from_name("u_core.g_eng[0].u_eng.e10_p[0]_MISTRAL_FF_Q_1_DATAIN_MISTRAL_MUL18X18_Y"),
           std::string("u_core.g_eng[0].u_eng"));
  CHECK_EQ(instance_path_from_name("u_core.g_eng[0].u_eng.u_hb.mem.0.0.0"), std::string("u_core.g_eng[0].u_eng.u_hb"));
  CHECK_EQ(instance_path_from_name("amp_MISTRAL_FF_Q_10_DATAIN_MISTRAL_ALUT3_Q"), std::string(""));
  CHECK_EQ(instance_path_from_name("$auto$rtlil.cc:1:foo$2"), std::string(""));
  CHECK_EQ(instance_path_from_name("scl_lo_$_TBUF__E"), std::string(""));
  CHECK_EQ(instance_path_from_name("u_core.a_MISTRAL_ALUT2_Q_B_u_other.x.y"), std::string("u_core"));
  CHECK_EQ(instance_path_from_name("u_core.x[3].y"), std::string("u_core.x[3]"));
  CHECK_EQ(instance_path_from_name("u_core.$auto$x"), std::string("u_core"));
  CHECK_EQ(instance_path_from_hdlname("u_core g_eng[3] u_eng q"), std::string("u_core.g_eng[3].u_eng"));
  CHECK_EQ(instance_path_from_hdlname("u_pll"), std::string(""));
}

int main() {
  test_small();
  test_synthetic();
  test_hierarchy_rules();
  return check_result("netlist");
}
