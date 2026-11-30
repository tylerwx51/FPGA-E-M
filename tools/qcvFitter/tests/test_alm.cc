// Unit tests of the ALM/LAB legality model (src/alm/alm.h, docs/alm.md):
// accepted and rejected cases for each rule, and the incremental LabState
// against a rebuild, with its speed.
#include "alm/alm.h"
#include "check.h"
#include "util/text.h"

#include <cstdio>
#include <random>

using namespace qcv::alm;

namespace {

HalfReq lut(std::vector<Net> in, uint8_t out = OUT_GLOBAL) {
  HalfReq h;
  h.kind = HalfKind::LUT;
  h.in0 = in;
  h.out = out;
  return h;
}
HalfReq adder(std::vector<Net> in0, std::vector<Net> in1) {
  HalfReq h;
  h.kind = HalfKind::ARITH;
  h.in0 = in0;
  h.in1 = in1;
  h.out = OUT_GLOBAL;
  return h;
}
std::vector<Net> range(Net a, int n) {
  std::vector<Net> v;
  for (int i = 0; i < n; i++)
    v.push_back(a + i);
  return v;
}
RegReq reg(Net clk, bool pin = false, Net d = NO_NET) {
  RegReq r;
  r.used = true;
  r.pin = pin;
  r.d = d;
  r.ctl.clk = Sig{clk, false, true};
  return r;
}
AlmReq pair(HalfReq t, HalfReq b) {
  AlmReq q;
  q.h[0] = t;
  q.h[1] = b;
  return q;
}
std::string why(const AlmReq &q) {
  AlmResult r;
  check_alm(q, r);
  return r.why;
}

void lut_rules() {
  // Two halves: A, B shared; C/E0/F0 top, D/E1/F1 bottom.
  CHECK(alm_ok(pair(lut(range(10, 5)), lut(range(20, 3)))));      // 5+3 independent
  CHECK(alm_ok(pair(lut(range(10, 4)), lut(range(20, 4)))));      // 4+4 independent
  CHECK(alm_ok(pair(lut(range(10, 5)), lut({10, 11, 20, 21, 22})))); // 5+5, 2 shared
  CHECK(!alm_ok(pair(lut(range(10, 5)), lut({10, 20, 21, 22, 23})))); // 5+5, 1 shared
  CHECK(alm_ok(pair(lut(range(10, 5)), lut({10, 20, 21, 22}))));   // 5+4, 1 shared
  CHECK(!alm_ok(pair(lut(range(10, 5)), lut(range(20, 4)))));      // 5+4 disjoint = 9 inputs
  CHECK(!alm_ok(pair(lut(range(10, 6)), lut({}))));                // 6 inputs need the LUT6 topology
  AlmReq six;
  six.topo = AlmReq::LUT6;
  six.h[0] = lut(range(10, 6));
  CHECK(alm_ok(six));
  six.h[1] = lut({30});
  CHECK(!alm_ok(six)); // a 6-LUT uses both halves' masks
  six.h[1] = HalfReq();
  six.h[0].in0 = range(10, 7);
  CHECK(!alm_ok(six));
  // 6-LUT plus a pin-path register in the bottom half (E1 or F0 free? E1 is).
  six.h[0].in0 = range(10, 6);
  six.r[2] = reg(1, true, 40);
  CHECK(alm_ok(six));
  six.r[3] = reg(1, true, 41);
  CHECK(why(six).find("two different pin-path") != std::string::npos);
  // Adders: LUT0 reads A,B,C(own P),TA; LUT1 reads A,B,P,F. No LUT next to an adder.
  CHECK(alm_ok(pair(adder({10}, {11}), adder({12}, {13}))));
  CHECK(alm_ok(pair(adder({10, 11, 12}, {10, 11, 13}), adder({10, 11, 14}, {10, 11, 15}))));
  CHECK(!alm_ok(pair(adder({10}, {11}), lut({12}))));
  CHECK(alm_ok(pair(adder({10, 11, 12, 13}, {14}), adder({15, 16}, {17}))));      // 8 distinct nets on 8 pins
  CHECK(!alm_ok(pair(adder({10, 11, 12, 13}, {14}), adder({15, 16, 18}, {17})))); // bottom LUT0 needs A or B
}

void reg_rules() {
  // Register fed from the half's LUT, plus a pin-path register in the same half.
  AlmReq q = pair(lut(range(10, 3), OUT_NONE), lut(range(20, 3)));
  q.r[0] = reg(1);
  q.r[1] = reg(1, true, 30);
  CHECK(alm_ok(q));
  // Three outputs of one half to general routing: two registers and the LUT.
  CHECK(why(q).empty());
  q.r[0].q = OUT_GLOBAL;
  q.r[1].q = OUT_GLOBAL;
  q.h[0].out = OUT_GLOBAL;
  CHECK(!alm_ok(q));
  q.h[0].out = OUT_LOCAL; // FFx1L: LAB-local only
  CHECK(alm_ok(q));
  q.h[0].out = OUT_NONE;
  // Clock lines: t.ff0 and b.ff1 share TCLK_SEL, t.ff1 and b.ff0 share BCLK_SEL.
  q.r[3] = reg(2, true, 31);
  CHECK(!alm_ok(q)); // t.ff0 clk 1, b.ff1 clk 2
  q.r[3] = RegReq();
  q.r[2] = reg(2);
  CHECK(!alm_ok(q)); // t.ff1 clk 1, b.ff0 clk 2
  q.r[2] = RegReq();
  q.r[3] = reg(1, true, 31);
  q.r[3].ctl.ena = Sig{5, false, false};
  CHECK(!alm_ok(q)); // same clock, different enable
  q.r[0].ctl.ena = Sig{5, false, false};
  CHECK(alm_ok(q));
  // Async clear per half.
  q.r[1].ctl.aclr = Sig{7, true, false};
  CHECK(!alm_ok(q));
  q.r[0].ctl.aclr = Sig{7, true, false};
  CHECK(!alm_ok(q)); // b.ff1 has none: all registers of an ALM share their clear (INT, docs/flow.md)
  q.aclr_shared = false; // the hardware rule as the Quartus validator reads it: per half
  CHECK(alm_ok(q));
  q.aclr_shared = true;
  q.r[3].ctl.aclr = Sig{7, true, false};
  CHECK(alm_ok(q));
  // Sync clear: a packed register without clear next to a LUT-fed one with clear.
  AlmReq s = pair(lut(range(10, 3), OUT_NONE), HalfReq());
  s.r[0] = reg(1);
  s.r[0].ctl.sclr = Sig{8, false, false};
  CHECK(alm_ok(s));
  AlmResult r;
  check_alm(s, r);
  CHECK(r.sum.sload_req == SLOAD_MUST_NONE); // xSLOAD_EN enables the clear of a LUT-fed register
  s.r[1] = reg(1, true, 30);
  CHECK(!alm_ok(s));
  s.r[1].ctl.sclr = Sig{8, false, false};
  CHECK(alm_ok(s));
  // Pin data: top E0/F1, bottom E1/F0; a 5-input top LUT and 5-input bottom LUT leave no pin.
  AlmReq full = pair(lut({10, 11, 12, 13, 14}), lut({10, 11, 15, 16, 17}));
  full.r[0] = reg(1, true, 40);
  CHECK(!alm_ok(full));
  full.r[0].d = 14; // reuses a LUT input on E0 or F1
  CHECK(alm_ok(full));
  // Register-only ALM: route-through LUT + pin per half = 4 registers.
  AlmReq ro = pair(lut({10}, OUT_NONE), lut({11}, OUT_NONE));
  ro.r[0] = reg(1);
  ro.r[1] = reg(1, true, 12);
  ro.r[2] = reg(1);
  ro.r[3] = reg(1, true, 13);
  CHECK(alm_ok(ro));
  // A constant on the pin path takes an unrouted pin.
  ro.r[3].d = PIN_CONST;
  CHECK(alm_ok(ro));
}

AlmSummary sum_of(const AlmReq &q) {
  AlmResult r;
  bool ok = check_alm(q, r);
  CHECK(ok);
  return r.sum;
}

void lab_rules() {
  // Control lines.
  Line l1{Sig{1, false, true}, Sig{}}, l2{Sig{2, false, true}, Sig{}}, l3{Sig{3, false, true}, Sig{}};
  CHECK(control_feasible({l1, l2}, {Sig{}}, nullptr, nullptr).empty());
  CHECK(!control_feasible({l1, l2, l3}, {}, nullptr, nullptr).empty()); // 3 clock nets
  Line e1{Sig{1, false, true}, Sig{10}}, e2{Sig{1, false, true}, Sig{11}}, e3{Sig{1, true, true}, Sig{12}};
  CHECK(control_feasible({e1, e2, e3}, {Sig{}}, nullptr, nullptr).empty()); // 3 enables: DATAIN 2, 3, 0
  Line e4{Sig{2, false, true}, Sig{13}};
  CHECK(!control_feasible({e1, e2, e3, e4}, {}, nullptr, nullptr).empty()); // 4 lines
  Sig sc{20}, sl{21};
  CHECK(control_feasible({e1, e2, e3}, {Sig{}}, &sc, nullptr).empty());   // sclr on DATAIN1
  CHECK(!control_feasible({e1, e2, e3}, {Sig{}}, &sc, &sl).empty());      // and sload: no DATAIN left
  Sig ac{22, true, false};
  CHECK(!control_feasible({e1, e2, e3}, {ac}, nullptr, nullptr).empty()); // data aclr needs DATAIN3/2
  Sig acg{22, true, true};
  CHECK(control_feasible({e1, e2, e3}, {acg, Sig{}}, nullptr, nullptr).empty()); // global aclr: TCLK
  CHECK(!control_feasible({l1}, {acg, ac, Sig{}}, nullptr, nullptr).empty());    // 3 clear values
  Line dclk{Sig{30, false, false}, Sig{}}; // a clock from logic takes DATAIN0/1
  CHECK(control_feasible({dclk, e1, e2}, {Sig{}}, &sc, nullptr).empty());

  // LabState: 10 ALMs, inputs.
  LabState lab;
  std::vector<AlmSummary> s;
  for (int i = 0; i < 11; i++) {
    AlmReq q = pair(lut(range(1000 + 8 * i, 4)), lut(range(1004 + 8 * i, 4)));
    q.r[0] = reg(1);
    s.push_back(sum_of(q));
  }
  for (int i = 0; i < 5; i++)
    CHECK(lab.try_add(s[i]));
  CHECK(lab.ext_inputs() == 40);
  CHECK(!lab.try_add(s[5])); // 48 external inputs > 46
  CHECK(lab.alms() == 5);
  // Inputs driven inside the LAB do not count.
  AlmReq drv = pair(lut({1}), HalfReq());
  drv.drives = range(1040, 8);
  CHECK(lab.try_add(sum_of(drv)));
  CHECK(lab.try_add(s[5]));
  CHECK(lab.ext_inputs() == 41);
  // MLAB memory only in MLAB tiles, alone.
  AlmReq m;
  m.mlab = true;
  m.h[0].kind = m.h[1].kind = HalfKind::MLAB;
  AlmSummary ms = sum_of(m);
  ms.mlab = true;
  ms.group = 7;
  LabState plain, mtile(true);
  CHECK(!plain.try_add(ms));
  CHECK(mtile.try_add(ms));
  CHECK(!mtile.try_add(s[0]));
  CHECK(chain_head_ok(0) && chain_head_ok(5) && !chain_head_ok(3));
}

void incremental() {
  // Random ALMs, random add/remove; LabState must agree with a rebuild.
  std::mt19937 rng(7);
  std::vector<AlmSummary> pool;
  for (int i = 0; i < 400; i++) {
    AlmReq q = pair(lut({Net(100 + rng() % 80), Net(100 + rng() % 80)}), lut({Net(100 + rng() % 80)}));
    q.r[0] = reg(1 + rng() % 3);
    if (rng() % 3 == 0)
      q.r[0].ctl.ena = Sig{Net(10 + rng() % 4)};
    if (rng() % 4 == 0)
      q.r[0].ctl.sclr = Sig{Net(20 + rng() % 2)};
    q.drives = {Net(100 + rng() % 80)};
    AlmResult r;
    if (check_alm(q, r))
      pool.push_back(r.sum);
  }
  LabState lab;
  std::vector<int> in;
  size_t mismatch = 0;
  qcv::Timer t;
  long ops = 0;
  for (int it = 0; it < 200000; it++) {
    if (in.size() < 10 && (in.empty() || rng() % 2)) {
      int k = int(rng() % pool.size());
      if (lab.try_add(pool[k]))
        in.push_back(k);
    } else {
      size_t j = rng() % in.size();
      lab.remove(pool[in[j]]);
      in.erase(in.begin() + long(j));
    }
    ops++;
    if (it % 997 == 0) {
      LabState fresh;
      for (int k : in)
        fresh.add(pool[k]);
      mismatch += fresh.legal() != lab.legal() || fresh.ext_inputs() != lab.ext_inputs() ||
                  fresh.n_lines() != lab.n_lines();
      CHECK(lab.legal());
    }
  }
  double us = t.secs() * 1e6 / double(ops);
  printf("LabState: %ld add/remove operations, %.2f us each\n", ops, us);
  CHECK(mismatch == 0);
  CHECK(us < 20);
}

} // namespace

int main() {
  lut_rules();
  reg_rules();
  lab_rules();
  incremental();
  return check_result("alm");
}
