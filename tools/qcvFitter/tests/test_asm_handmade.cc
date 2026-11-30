// A design that never came from Quartus: a 4-bit counter on the DE10-Nano,
// written here as netlist + .pack + .place, routed with qfit's A* router on
// an empty device, assembled with qcvfitter's asm, and decoded again with
// unfit. Checks that asm needs nothing unfit produced (no hints, no side
// file) and that unfit gives back the same logic.
//
//   test_asm_handmade [outdir]   writes hand.{json,pack,place,route,rbf}, the
//                                unfit result hand_unfit.*, and hand_ref.v (the
//                                counter in RTL) for tests/k6/sim_calib.sh
//
// Logic (clk on V11 through the global clock buffer CMUXVG.42.0 output 1):
//   q0' = !q0, q1' = q1 ^ q0, q2' = q2 ^ (q1 & q0), q3' = q3 ^ (q2 & q1 & q0)
//   ALM 0: top LUT q0', bottom LUT q1' (5-LUT pair sharing A), their registers
//   ALM 1: top LUT q2', bottom LUT q3' (q2 reaches C for the top and E1 for
//          the bottom: one net on two pins)
//   q_out[3:0] = q3..q0 on the calibration designs' pins Y16 AA26 W15 AA23
#include "check.h"
#include "asm/asm.h"
#include "asm/lnetlist.h"
#include "asm/periph.h"
#include "asm/unfit.h"
#include "physnet.h"
#include "route.h"
#include "util/text.h"

#include <cstdio>
#include <map>

using namespace qcv;

int main(int argc, char **argv) {
  std::string out = argc > 1 ? argv[1] : "";
  Device dev;
  CV &cv = dev.cv();
  Periph PH(cv);

  // ---- netlist --------------------------------------------------------------
  LNetlist NL;
  int32_t clkp = NL.add_net("clk"), clk_in = NL.add_net("clk_in"), gclk = NL.add_net("gclk");
  int32_t q[4], d[4], pad[4];
  for (int i = 0; i < 4; i++) {
    q[i] = NL.add_net("q" + std::to_string(i));
    d[i] = NL.add_net("d" + std::to_string(i));
    pad[i] = NL.add_net("q_out[" + std::to_string(i) + "]");
    NL.port_bit("q_out", 1, i, pad[i]);
  }
  NL.port_bit("clk", 0, 0, clkp);
  auto &ib = NL.add_cell("clk$ib", "MISTRAL_IB");
  ib.conn("PAD", clkp);
  ib.conn("O", clk_in, true);
  auto &cb = NL.add_cell("gclk$buf", "MISTRAL_CLKBUF");
  cb.conn("A", clk_in);
  cb.conn("Q", gclk, true);
  struct L {
    const char *name;
    int n;
    uint64_t mask;
    std::vector<int32_t> in;
  };
  L luts[4] = {{"lut0", 2, 0x5, {q[0], LNetlist::C0}},
               {"lut1", 2, 0x6, {q[0], q[1]}},
               {"lut2", 3, 0x78, {q[0], q[1], q[2]}},
               {"lut3", 4, 0x7f80, {q[0], q[1], q[2], q[3]}}};
  static const char *const in_names[6] = {"A", "B", "C", "D", "E", "F"};
  for (int i = 0; i < 4; i++) {
    auto &c = NL.add_cell(luts[i].name, "MISTRAL_ALUT" + std::to_string(luts[i].n));
    for (int k = 0; k < luts[i].n; k++)
      c.conn(in_names[k], luts[i].in[size_t(k)]);
    c.param_bits("LUT", luts[i].mask, 1 << luts[i].n);
    c.conn("Q", d[i], true);
    auto &f = NL.add_cell("ff" + std::to_string(i), "MISTRAL_FF");
    f.conn("DATAIN", d[i]);
    f.conn("CLK", gclk);
    f.conn("ENA", LNetlist::C1);
    f.conn("ACLR", LNetlist::C1);
    f.conn("SCLR", LNetlist::C0);
    f.conn("SLOAD", LNetlist::C0);
    f.conn("SDATA", LNetlist::C0);
    f.conn("Q", q[i], true);
    auto &o = NL.add_cell("q_out[" + std::to_string(i) + "]$ob", "MISTRAL_OB");
    o.conn("PAD", pad[i], true);
    o.conn("I", q[i]);
  }
  NL.finalize_port_names();
  std::string json = NL.to_json();
  Netlist nl = read_yosys_json_buffer(json.data(), json.size(), "hand");
  CHECK(nl.issues.empty());
  std::string hash = fmt_hex64(nl.hash);

  // ---- placement --------------------------------------------------------------
  // A LAB near the pads, and the pads of the calibration designs.
  int lx = 70, ly = 8;
  CHECK(cv.pos_get_bels(CV::xy2pos(lx, ly)).size() > 0);
  PackedNetlist pk;
  pk.header.kind = "pack";
  pk.header.netlist = hash;
  PackedAlm a0, a1;
  a0.name = "alm0";
  a0.cell[SLOT_T_LUT] = "lut0";
  a0.cell[SLOT_T_FF0] = "ff0";
  a0.cell[SLOT_B_LUT] = "lut1";
  a0.cell[SLOT_B_FF0] = "ff1";
  a1.name = "alm1";
  a1.cell[SLOT_T_LUT] = "lut2";
  a1.cell[SLOT_T_FF0] = "ff2";
  a1.cell[SLOT_B_LUT] = "lut3";
  a1.cell[SLOT_B_FF0] = "ff3";
  pk.alms = {a0, a1};
  const char *pins[4] = {"Y16", "AA26", "W15", "AA23"};
  PlaceFile pl;
  pl.header.kind = "place";
  pl.header.netlist = hash;
  auto place = [&](const std::string &obj, Site s) {
    Placement p;
    p.obj = obj;
    p.placed = true;
    p.site = s;
    pl.objs.push_back(p);
  };
  place("alm0", Site{CV::LAB, lx, ly, 0});
  place("alm1", Site{CV::LAB, lx, ly, 1});
  Site padsite[4], clksite;
  for (int i = 0; i < 4; i++) {
    CHECK(dev.pin_site(pins[i], padsite[i]));
    PackedBlock b;
    b.name = "pad" + std::to_string(i);
    b.type = "GPIO";
    b.roles.push_back({"pad", "q_out[" + std::to_string(i) + "]$ob"});
    pk.blocks.push_back(b);
    place(b.name, padsite[i]);
  }
  CHECK(dev.pin_site("V11", clksite));
  {
    PackedBlock b;
    b.name = "padclk";
    b.type = "GPIO";
    b.roles.push_back({"pad", "clk$ib"});
    pk.blocks.push_back(b);
    place(b.name, clksite);
    PackedBlock c;
    c.name = "gbuf";
    c.type = "CMUXVG";
    c.roles.push_back({"buf", "gclk$buf"});
    pk.blocks.push_back(c);
    place(c.name, Site{CV::CMUXVG, 42, 0, 1});
  }
  CHECK(pk.validate().empty());

  // ---- routing (qfit's A* router on an empty device) ----------------------------
  cv.clear();
  qfit::PhysNetlist empty;
  qfit::Router router(cv, empty);
  pos_t lp = CV::xy2pos(lx, ly);
  auto alm_out = [&](int a, port_type_t pt) { return cv.pnode_to_rnode(CV::pnode(CV::LAB, lp, pt, a, -1)); };
  auto alm_in = [&](int a, port_type_t pt) { return cv.pnode_to_rnode(CV::pnode(CV::LAB, lp, pt, a, -1)); };
  struct R {
    std::string name;
    rnode_t root;
    std::vector<rnode_t> sinks;
  };
  std::vector<R> nets;
  // q0: ALM0 top FF0 -> A of ALM 0 and 1, pad 0. q1: ALM0 bottom FF0 -> B of
  // ALM 0 and 1, pad 1. q2: ALM1 top FF0 -> C and E1 of ALM 1, pad 2.
  // q3: ALM1 bottom FF0 -> D of ALM 1, pad 3.
  auto padsink = [&](int i) {
    pnode_t g = CV::pnode(CV::GPIO, CV::xy2pos(padsite[i].x, padsite[i].y), CV::DATAOUT, padsite[i].z, 0);
    return cv.pnode_to_rnode(PH.fabric_port(g));
  };
  nets.push_back({"q0", alm_out(0, CV::FFT0), {alm_in(0, CV::A), alm_in(1, CV::A), padsink(0)}});
  nets.push_back({"q1", alm_out(0, CV::FFB0), {alm_in(0, CV::B), alm_in(1, CV::B), padsink(1)}});
  nets.push_back({"q2", alm_out(1, CV::FFT0), {alm_in(1, CV::C), alm_in(1, CV::E1), padsink(2)}});
  nets.push_back({"q3", alm_out(1, CV::FFB0), {alm_in(1, CV::D), padsink(3)}});
  rnode_t gclk_root = cv.pnode_to_rnode(CV::pnode(CV::CMUXVG, CV::xy2pos(42, 0), CV::CLKOUT, 1, -1));
  nets.push_back({"gclk", gclk_root, {cv.pnode_to_rnode(CV::pnode(CV::LAB, lp, CV::CLKIN, -1, 0))}});
  std::map<rnode_t, std::string> root_name;
  for (auto &n : nets) {
    CHECK(n.root != 0);
    int id = router.new_net({n.root});
    for (rnode_t s : n.sinks) {
      CHECK(s != 0);
      std::string err;
      bool ok = router.route(id, s, &err);
      if (!ok)
        fprintf(stderr, "route %s -> %s failed: %s\n", n.name.c_str(), rnode_name(s).c_str(), err.c_str());
      CHECK(ok);
    }
    root_name[n.root] = n.name;
  }
  qfit::PhysNetlist pn;
  pn.extract(cv);
  std::unordered_map<rnode_t, rnode_t> src;
  for (const auto &l : cv.route_all_active_links())
    src[l.second] = l.first;
  RouteFile rt;
  rt.header.kind = "route";
  rt.header.netlist = hash;
  for (const auto &N : pn.nets) {
    auto it = root_name.find(N.driver);
    CHECK(it != root_name.end());
    if (it == root_name.end())
      continue;
    RoutedNet rn;
    rn.name = it->second;
    std::unordered_map<rnode_t, int32_t> idx;
    for (rnode_t w : N.wires) {
      int32_t par = -1;
      if (w != N.driver) {
        auto si = src.find(w);
        if (si != src.end() && idx.count(si->second))
          par = idx[si->second];
      }
      idx[w] = rn.add(Node::from(w), par);
      pnode_t p = cv.rnode_to_pnode(w);
      if (p && w != N.driver)
        rn.pins.push_back(PortNode::from(p));
    }
    rt.nets.push_back(rn);
  }
  // The pad drives the clock buffer through a dedicated connection: no
  // routing nodes, only the pin line naming the clock-mux input.
  {
    RoutedNet rn;
    rn.name = "clk_in";
    rn.pins.push_back(PortNode::from(CV::pnode(CV::CMUXVG, CV::xy2pos(42, 0), CV::CLKPIN, -1, 1)));
    rt.nets.push_back(rn);
  }
  // Round trip through the text formats, as the real flow would.
  pk = parse_pack(write_pack(pk), "hand.pack");
  pl = parse_place(write_place(pl), "hand.place");
  rt = parse_route(write_route(rt), "hand.route");

  // ---- asm -------------------------------------------------------------------
  Device dev2;
  AsmOptions ao;
  AsmResult ar = assemble(dev2.cv(), nl, pk, pl, rt, nullptr, ao);
  for (auto &e : ar.errors)
    fprintf(stderr, "asm: %s\n", e.c_str());
  CHECK(ar.errors.empty());
  CHECK_EQ(ar.stats.alms, size_t(2));
  CHECK_EQ(ar.stats.pads, size_t(5));
  CHECK_EQ(ar.stats.clkbufs, size_t(1));
  std::vector<uint8_t> rbf = save_rbf(dev2.cv());

  // ---- unfit of the result: same logic ------------------------------------------
  Device dev3;
  dev3.cv().rbf_load(rbf.data(), uint32_t(rbf.size()));
  UnfitOptions uo;
  // Port names for unfit, in Quartus .pin form (without one it names ports PIN_<ball>).
  std::string pinfile = (out.empty() ? std::string("/tmp") : out) + "/hand.pin";
  {
    std::string t = "clk : V11 : input : 3.3-V LVTTL : : 3B : Y\n";
    for (int i = 0; i < 4; i++)
      t += "q_out[" + std::to_string(i) + "] : " + pins[i] + " : output : 3.3-V LVTTL : : 5A : N\n";
    write_file(pinfile, t);
    uo.pin_file = pinfile;
  }
  UnfitResult ur = unfit(dev3.cv(), uo);
  for (auto &p : ur.stats.problems)
    fprintf(stderr, "unfit: %s\n", p.c_str());
  CHECK(ur.stats.problems.empty());
  CHECK_EQ(ur.stats.alms, size_t(2));
  CHECK_EQ(ur.stats.luts, size_t(4));
  CHECK_EQ(ur.stats.ffs, size_t(4));
  CHECK_EQ(ur.stats.pads, size_t(5));
  CHECK_EQ(ur.stats.clkbufs, size_t(1));
  CHECK_EQ(ur.stats.hints, size_t(0)); // the encoder's own choices: nothing to record

  if (!out.empty()) {
    write_file(out + "/hand.json", json);
    write_file(out + "/hand.pack", write_pack(pk));
    write_file(out + "/hand.place", write_place(pl));
    write_file(out + "/hand.route", write_route(rt));
    write_file(out + "/hand.rbf", std::string(rbf.begin(), rbf.end()));
    write_file(out + "/hand_unfit.json", ur.json);
    write_file(out + "/hand_unfit.pack", write_pack(ur.pack));
    write_file(out + "/hand_unfit.place", write_place(ur.place));
    write_file(out + "/hand_unfit.route", write_route(ur.route));
    std::string ref = "// the hand-made counter, as RTL (test_asm_handmade.cc)\n"
                      "module calib(input clk, output [3:0] q_out);\n"
                      "  reg [3:0] q = 0;\n  always @(posedge clk) q <= q + 1;\n  assign q_out = q;\nendmodule\n";
    write_file(out + "/hand_ref.v", ref);
  }
  return check_result("asm_handmade");
}
