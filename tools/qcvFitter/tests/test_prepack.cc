// Prepack checks (K2).
//   test_prepack                      tests/data/small.json, packed in memory
//   test_prepack <netlist.json> <pack> a pack written by `qcvfitter prepack`
// For each: PackedNetlist::validate(), every netlist cell in exactly one
// object, every ALM legal under the model, a byte-identical rerun, and the
// functional check: each half's mask over its t.in nets, evaluated
// exhaustively, equals the netlist function of the net the half drives
// (through the cell and the inverters folded into it), adders per sub-LUT.
#include "alm/packreq.h"
#include "check.h"
#include "formats/pack.h"
#include "netlist/netlist.h"
#include "prepack/prepack.h"
#include "util/text.h"

#include <cstdio>
#include <cstring>
#include <functional>
#include <unordered_map>
#include <unordered_set>

using namespace qcv;

namespace {

int failures_shown = 0;
void report(const std::string &s) {
  if (failures_shown++ < 20)
    fprintf(stderr, "%s\n", s.c_str());
  check_failures++;
}

const char *const lut_pins[6] = {"A", "B", "C", "D", "E", "F"};

// Evaluates netlist net `net` given values of the frontier nets; may pass
// through absorbed NOTs and through `own` (the half's cell). Returns -1 if
// the net cannot be reached that way.
struct Evaluator {
  const Netlist &nl;
  const std::unordered_set<uint32_t> &absorbed;
  std::unordered_map<int32_t, int> frontier;
  int32_t own = -1;

  int pinval(uint32_t c, const char *p) {
    int32_t n = nl.pin_net(c, p);
    if (n < 0)
      return 0;
    return net(n);
  }
  int net(int32_t n) {
    auto it = frontier.find(n);
    if (it != frontier.end())
      return it->second;
    if (n == NET_CONST0 || n == NET_CONSTX || n == NET_CONSTZ)
      return 0;
    if (n == NET_CONST1)
      return 1;
    const qcv::Net &N = nl.nets[n];
    if (N.dkind != DriverKind::CELL)
      return -1;
    uint32_t c = nl.pins[N.driver].cell;
    const Cell &C = nl.cells[c];
    if (C.kind == CellKind::NOT && absorbed.count(c)) {
      int v = pinval(c, "A");
      return v < 0 ? -1 : !v;
    }
    if (int32_t(c) != own)
      return -1;
    if (C.kind == CellKind::NOT) {
      int v = pinval(c, "A");
      return v < 0 ? -1 : !v;
    }
    int n_in = int(C.kind) - int(CellKind::ALUT2) + 2;
    uint64_t m = nl.lut_mask(c);
    int idx = 0, unknown = 0;
    for (int i = 0; i < n_in; i++) {
      int v = pinval(c, lut_pins[i]);
      if (v < 0)
        unknown |= 1 << i; // an input the packed function does not list: must not matter
      else
        idx |= v << i;
    }
    int r = -2;
    for (int u = 0; u < (1 << n_in); u++) {
      if (u & ~unknown)
        continue;
      int x = int(m >> (idx | u) & 1);
      if (r == -2)
        r = x;
      else if (r != x)
        return -1;
    }
    return r;
  }
};

void check_pack(const Netlist &nl, const PackedNetlist &p, const std::string &what) {
  auto errs = p.validate();
  for (auto &e : errs)
    report(what + ": validate: " + e);
  // Every cell exactly once.
  std::vector<int> seen(nl.cells.size(), 0);
  std::unordered_set<uint32_t> absorbed;
  auto mark = [&](const std::string &n) {
    int32_t c = nl.find_cell(n);
    if (c < 0)
      report(what + ": unknown cell " + n);
    else
      seen[c]++;
  };
  for (const auto &a : p.alms) {
    for (int s = 0; s < SLOT_COUNT; s++)
      if (!a.cell[s].empty())
        mark(a.cell[s]);
    for (const auto &c : a.absorbed) {
      mark(c);
      absorbed.insert(uint32_t(nl.find_cell(c)));
    }
  }
  for (const auto &b : p.blocks)
    for (const auto &r : b.roles)
      if (r.first.compare(0, 2, "x.") != 0) // x.* values are keys (pad options), not cells
        mark(r.second);
  size_t missing = 0, twice = 0;
  for (size_t c = 0; c < nl.cells.size(); c++) {
    missing += seen[c] == 0;
    twice += seen[c] > 1;
  }
  if (missing || twice)
    report(what + ": " + std::to_string(missing) + " cells missing, " + std::to_string(twice) + " cells twice");

  alm::NetCtx ctx(nl);
  alm::absorb_from_pack(ctx, p);
  size_t illegal = 0, funcs = 0, evals = 0;
  for (const auto &pa : p.alms) {
    alm::ProtoAlm a = alm::proto_from_pack(ctx, pa);
    alm::AlmReq q = alm::make_req(ctx, a);
    alm::AlmResult r;
    if (!alm::check_alm(q, r)) {
      illegal++;
      report(what + ": ALM " + pa.name + " illegal: " + r.why);
    }
    for (int h = 0; h < 2; h++) {
      const alm::ProtoHalf &H = a.h[h];
      if (H.empty() || (H.cell >= 0 && nl.cells[H.cell].kind == CellKind::MLAB))
        continue;
      // Registers fed by this half must read its output net.
      for (int f = 0; f < 2; f++) {
        int32_t ff = a.ff[h * 2 + f];
        if (ff < 0)
          continue;
        int32_t d = nl.pin_net(ff, "DATAIN");
        if (a.ffpin[h * 2 + f]) {
          if (d >= 0 && ctx.not_in[d] >= 0)
            report(what + ": ALM " + pa.name + ": pin-path register reads a folded inverter's output");
        } else if (!H.rt && d != H.out) {
          report(what + ": ALM " + pa.name + ": register D is not the half's output net");
        }
      }
      Evaluator ev{nl, absorbed, {}, H.cell};
      bool arith = H.cell >= 0 && nl.cells[H.cell].kind == CellKind::ALUT_ARITH;
      funcs++;
      if (arith) {
        // Sub-LUT k: netlist LUTk over (A,B,C,Dk) vs mask bits 16k.. over t.in (A,B,C,Dk).
        static const char *ap[5] = {"A", "B", "C", "D0", "D1"};
        for (int k = 0; k < 2; k++) {
          uint64_t lut = nl.param_bits(H.cell, k ? "LUT1" : "LUT0") & 0xffff;
          int pos[4] = {0, 1, 2, 3 + k};
          for (int v = 0; v < 32; v++) {
            bool consistent = true; // one net on two adder inputs takes one value
            for (int i = 0; i < 5; i++)
              for (int j = i + 1; j < 5; j++)
                if (H.in[i] >= 0 && H.in[i] == H.in[j] && (v >> i & 1) != (v >> j & 1))
                  consistent = false;
            if (!consistent)
              continue;
            ev.frontier.clear();
            for (int i = 0; i < 5; i++)
              if (H.in[i] >= 0)
                ev.frontier[H.in[i]] = v >> i & 1;
            int idx = 0;
            bool ok = true;
            for (int i = 0; i < 4; i++) {
              int x = ev.pinval(uint32_t(H.cell), ap[pos[i]]);
              if (x < 0)
                ok = false;
              idx |= (x > 0) << i;
            }
            int midx = 0;
            for (int i = 0; i < 4; i++)
              midx |= (H.in[pos[i]] >= 0 ? (v >> pos[i] & 1) : 0) << i;
            evals++;
            if (!ok || int(lut >> idx & 1) != int(H.mask >> (16 * k + midx) & 1)) {
              report(what + ": ALM " + pa.name + ": adder LUT" + std::to_string(k) + " differs");
              break;
            }
          }
        }
        continue;
      }
      int n = int(H.in.size());
      int32_t target = H.out;
      if (H.rt) {
        // Route-through: the register in this half reads the function.
        for (int f = 0; f < 2; f++)
          if (a.ff[h * 2 + f] >= 0 && !a.ffpin[h * 2 + f])
            target = nl.pin_net(uint32_t(a.ff[h * 2 + f]), "DATAIN");
      }
      for (int v = 0; v < (1 << n); v++) {
        ev.frontier.clear();
        for (int i = 0; i < n; i++)
          ev.frontier[H.in[i]] = v >> i & 1;
        int x = ev.net(target);
        evals++;
        if (x < 0 || x != int(H.mask >> v & 1)) {
          report(what + ": ALM " + pa.name + (h ? " bottom" : " top") + ": mask differs from the netlist function" +
                 (x < 0 ? " (input outside t.in)" : ""));
          break;
        }
      }
    }
  }
  printf("%s: %zu ALMs (%zu illegal), %zu chains, %zu labs, %zu blocks; %zu functions checked by %zu evaluations\n",
         what.c_str(), p.alms.size(), illegal, p.chains.size(), p.labs.size(), p.blocks.size(), funcs, evals);
}


// Hand-written netlist that exercises every inverter fold: a NOT between a
// LUT and its register (folded into the LUT), a NOT feeding a LUT input, an
// adder input and a clock enable (folded into the sinks), a NOT on a clock
// (clock inversion), and a NOT to an output port (kept as a LUT).
const char *folds_json = R"({"modules": {"folds": {"attributes": {"top": "1"},
 "ports": {"clk": {"direction": "input", "bits": [2]}, "a": {"direction": "input", "bits": [3]},
           "b": {"direction": "input", "bits": [4]}, "c": {"direction": "input", "bits": [5]},
           "q": {"direction": "output", "bits": [18, 17, 12, 22, 25]}},
 "cells": {
  "l1": {"type": "MISTRAL_ALUT2", "parameters": {"LUT": "0110"}, "port_directions": {"A": "input", "B": "input", "Q": "output"},
         "connections": {"A": [3], "B": [4], "Q": [10]}},
  "n1": {"type": "MISTRAL_NOT", "parameters": {}, "port_directions": {"A": "input", "Q": "output"}, "connections": {"A": [10], "Q": [11]}},
  "f1": {"type": "MISTRAL_FF", "parameters": {}, "port_directions": {"DATAIN": "input", "CLK": "input", "ENA": "input", "ACLR": "input", "SCLR": "input", "SLOAD": "input", "SDATA": "input", "Q": "output"},
         "connections": {"DATAIN": [11], "CLK": [2], "ENA": ["1"], "ACLR": ["1"], "SCLR": ["0"], "SLOAD": ["0"], "SDATA": ["0"], "Q": [12]}},
  "n2": {"type": "MISTRAL_NOT", "parameters": {}, "port_directions": {"A": "input", "Q": "output"}, "connections": {"A": [5], "Q": [13]}},
  "l2": {"type": "MISTRAL_ALUT3", "parameters": {"LUT": "10010111"}, "port_directions": {"A": "input", "B": "input", "C": "input", "Q": "output"},
         "connections": {"A": [13], "B": [3], "C": [12], "Q": [14]}},
  "f2": {"type": "MISTRAL_FF", "parameters": {}, "port_directions": {"DATAIN": "input", "CLK": "input", "ENA": "input", "ACLR": "input", "SCLR": "input", "SLOAD": "input", "SDATA": "input", "Q": "output"},
         "connections": {"DATAIN": [14], "CLK": [2], "ENA": [13], "ACLR": ["1"], "SCLR": ["0"], "SLOAD": ["0"], "SDATA": ["0"], "Q": [15]}},
  "n3": {"type": "MISTRAL_NOT", "parameters": {}, "port_directions": {"A": "input", "Q": "output"}, "connections": {"A": [2], "Q": [16]}},
  "f3": {"type": "MISTRAL_FF", "parameters": {}, "port_directions": {"DATAIN": "input", "CLK": "input", "ENA": "input", "ACLR": "input", "SCLR": "input", "SLOAD": "input", "SDATA": "input", "Q": "output"},
         "connections": {"DATAIN": [12], "CLK": [16], "ENA": [11], "ACLR": ["1"], "SCLR": ["0"], "SLOAD": ["0"], "SDATA": ["0"], "Q": [17]}},
  "n4": {"type": "MISTRAL_NOT", "parameters": {}, "port_directions": {"A": "input", "Q": "output"}, "connections": {"A": [15], "Q": [18]}},
  "ar0": {"type": "MISTRAL_ALUT_ARITH", "parameters": {"LUT0": "1010101010101010", "LUT1": "0011001100110011"},
          "port_directions": {"A": "input", "B": "input", "C": "input", "D0": "input", "D1": "input", "CI": "input", "SO": "output", "CO": "output"},
          "connections": {"A": [3], "B": [13], "C": ["0"], "D0": ["1"], "D1": ["0"], "CI": ["0"], "SO": [21], "CO": [20]}},
  "ar1": {"type": "MISTRAL_ALUT_ARITH", "parameters": {"LUT0": "1100110011001100", "LUT1": "0101010101010101"},
          "port_directions": {"A": "input", "B": "input", "C": "input", "D0": "input", "D1": "input", "CI": "input", "SO": "output", "CO": "output"},
          "connections": {"A": [4], "B": [12], "C": ["0"], "D0": ["0"], "D1": ["0"], "CI": [20], "SO": [22], "CO": [23]}},
  "f4": {"type": "MISTRAL_FF", "parameters": {}, "port_directions": {"DATAIN": "input", "CLK": "input", "ENA": "input", "ACLR": "input", "SCLR": "input", "SLOAD": "input", "SDATA": "input", "Q": "output"},
         "connections": {"DATAIN": [21], "CLK": [2], "ENA": ["1"], "ACLR": ["1"], "SCLR": [13], "SLOAD": ["0"], "SDATA": ["0"], "Q": [25]}}
 },
 "netnames": {"clk": {"hide_name": 0, "bits": [2]}, "c": {"hide_name": 0, "bits": [5]}}}}})";

} // namespace

int main(int argc, char **argv) {
  if (argc == 3) {
    Netlist nl = read_yosys_json(argv[1]);
    PackedNetlist p = read_pack(argv[2]);
    CHECK(check_netlist_hash(p.header, nl.hash).empty());
    check_pack(nl, p, argv[2]);
    // Rerun in memory: identical text (the file also carries meta lines; compare bodies).
    PrepackOptions opt; // as recorded in the pack's "meta options" line
    for (const auto &m : p.header.meta)
      if (m.first == "options") {
        opt.dense = m.second.find("density=low") == std::string::npos;
        opt.chain_fill = m.second.find("chain-spare=open") == std::string::npos;
        opt.route_through = m.second.find("route-through=off") == std::string::npos;
      }
    PrepackStats st;
    PackedNetlist q = prepack(nl, opt, st);
    q.header.meta = p.header.meta;
    CHECK(write_pack(q) == write_pack(p));
    return check_result("prepack");
  }
  {
    Netlist fl = read_yosys_json_buffer(folds_json, strlen(folds_json), "folds.json");
    PrepackOptions opt;
    PrepackStats st;
    PackedNetlist p = prepack(fl, opt, st);
    CHECK(st.not_out == 1);  // n1 into l1
    CHECK(st.not_sink == 2); // n2 (LUT, adder, enable, sync clear), n3 (clock)
    CHECK(st.not_kept == 1); // n4 to an output
    check_pack(fl, parse_pack(write_pack(p), "folds.pack"), "folds.json");
    // Control polarities: f2's enable and f4's clear read c inverted, f3 the inverted clock.
    alm::NetCtx ctx(fl);
    alm::absorb_from_pack(ctx, p);
    alm::Sig en = ctx.ctl(uint32_t(fl.find_cell("f2")), "ENA");
    CHECK(en.net == fl.find_net("c") && en.inv);
    alm::Sig ck = ctx.ctl(uint32_t(fl.find_cell("f3")), "CLK");
    CHECK(ck.net == fl.find_net("clk") && ck.inv && ck.global);
    alm::Sig sc = ctx.ctl(uint32_t(fl.find_cell("f4")), "SCLR");
    CHECK(sc.net == fl.find_net("c") && sc.inv);
    alm::Sig e3 = ctx.ctl(uint32_t(fl.find_cell("f3")), "ENA"); // n1 folded into l1: its output stays a net
    CHECK(e3.net == fl.pin_net(uint32_t(fl.find_cell("n1")), "Q") && !e3.inv);
    alm::Sig ac = ctx.ctl(uint32_t(fl.find_cell("f4")), "ACLR");
    CHECK(ac.none());
  }
  Netlist nl = read_yosys_json(std::string(QCV_TEST_DIR) + "/data/small.json");
  for (int variant = 0; variant < 4; variant++) {
    PrepackOptions opt;
    opt.dense = variant & 1;
    opt.chain_fill = variant & 2;
    opt.route_through = variant != 2;
    PrepackStats st;
    PackedNetlist p = prepack(nl, opt, st);
    std::string text = write_pack(p);
    PackedNetlist r = parse_pack(text, "small.pack");
    CHECK(write_pack(r) == text);
    check_pack(nl, r, "small.json variant " + std::to_string(variant));
    PrepackStats st2;
    CHECK(write_pack(prepack(nl, opt, st2)) == text);
  }
  return check_result("prepack");
}
