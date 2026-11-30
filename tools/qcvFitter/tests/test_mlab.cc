// B2: MLAB memory codec, legality and packing (docs/mlab.md).
//
//   test_mlab                          unit tests (no external data)
//   test_mlab --decode <netlist.json> <out.txt>
//       Function-test helper (tests/b2/sim.sh): prepack the netlist, encode
//       every memory LAB onto an MLAB site of a cleared device, read its
//       settings back from the device, decode them, and write the decoded
//       cells as references to nets of the original netlist (out.txt).
#include "alm/alm.h"
#include "alm/packreq.h"
#include "asm/lab.h"
#include "blocks/mlab/mlab.h"
#include "blocks/mlab/mlab_legal.h"
#include "check.h"
#include "device/device.h"
#include "formats/pack.h"
#include "netlist/netlist.h"
#include "prepack/prepack.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <random>
#include <set>

using namespace qcv;
using namespace qcv::mlab;
using qcv::lab::LabPins;

// Pins as a router following the model would set them. Read data leaves on
// FFx1 (top) / FFx0 (bottom), unless `alt`: FFx0 / FFx1L; read registers on
// FFT0 / FFB1.
static LabPins model_pins(const MemLab &m, int ck, bool alt = false) {
  LabPins P;
  P.cin[ck] = m.clk;
  if (m.we >= 2)
    P.din[2] = m.we;
  auto in = [](int32_t n) { return n >= 2 ? n : lab::NONE; };
  for (int i = 0; i < ABITS; i++)
    P.pin[waddr_alm[i]][lab::P_F1] = in(m.waddr[i]);
  for (int a = 0; a < ALMS_PER_LAB; a++) {
    if (!m.alm_used(a))
      continue;
    for (int k = 0; k < ABITS; k++)
      P.pin[a][raddr_pin[k]] = in(m.raddr[a][k]);
    for (int h = 0; h < 2; h++) {
      const Bit &B = m.bit[a][h];
      if (!B.used)
        continue;
      P.pin[a][h ? lab::P_E1 : lab::P_E0] = in(B.wdata);
      if (B.rdata != NOPIN) {
        int k = h == 0 ? (alt ? 0 : 1) : (alt ? 2 : 0);
        if (h == 0 && B.rreg != NOPIN)
          k = alt ? 2 : 1; // FFT0 carries the register
        P.out[a][h * 3 + k] = B.rdata;
      }
      if (B.rreg != NOPIN)
        P.out[a][h ? (alt ? lab::O_B1L : lab::O_B1) : lab::O_T0] = B.rreg;
    }
  }
  return P;
}

static MemLab random_lab(std::mt19937 &rng, int32_t &next, int nbits, bool rregs, bool shared_raddr) {
  MemLab m;
  auto net = [&] { return next++; };
  m.clk = net();
  m.we = net();
  for (auto &w : m.waddr)
    w = net();
  int32_t ra[ABITS];
  for (auto &r : ra)
    r = net();
  std::vector<int> slots(2 * ALMS_PER_LAB);
  for (int i = 0; i < 2 * ALMS_PER_LAB; i++)
    slots[size_t(i)] = i;
  std::shuffle(slots.begin(), slots.end(), rng);
  for (int i = 0; i < nbits; i++) {
    int a = slots[size_t(i)] / 2, h = slots[size_t(i)] % 2;
    Bit &B = m.bit[a][h];
    B.used = true;
    B.wdata = net();
    B.rdata = net();
    B.init = uint32_t(rng());
    if (rregs && rng() % 2)
      B.rreg = net();
  }
  for (int a = 0; a < ALMS_PER_LAB; a++)
    if (m.alm_used(a))
      for (int k = 0; k < ABITS; k++)
        m.raddr[a][k] = shared_raddr ? ra[k] : net();
  return m;
}

static std::function<int32_t(int, int, int)> src_of(const MemLab &m, int32_t &fresh) {
  return [&m, &fresh](int a, int h, int w) -> int32_t {
    const Bit &B = m.bit[a][h];
    int32_t n = w == 0 ? B.rdata : B.rreg;
    return n != NOPIN ? n : fresh++;
  };
}

static void test_contents_map() {
  std::set<int> seen;
  for (int h = 0; h < 2; h++)
    for (int w = 0; w < WORDS; w++)
      seen.insert(content_bit(h, w));
  CHECK_EQ(seen.size(), size_t(64));
  // Address 31 is all pins physically 0: bit 0 of the half's sub-LUT pair.
  CHECK_EQ(content_bit(0, 31), 0);
  CHECK_EQ(content_bit(1, 31), 32);
}

static void test_roundtrip(CV &cv) {
  std::mt19937 rng(12345);
  pos_t pos = cv.mlab_get_pos()[17];
  int n = 0;
  for (int t = 0; t < 80; t++) {
    int32_t next = 100;
    int nbits = 1 + int(rng() % 20);
    MemLab m = random_lab(rng, next, nbits, t % 3 != 0, t % 5 != 4);
    if (t % 7 == 3) // FIFO-like: a constant address bit (unrouted pins)
      for (int a = 0; a < ALMS_PER_LAB; a++) {
        m.waddr[4] = K1;
        if (m.alm_used(a))
          m.raddr[a][4] = K1;
      }
    if (t % 11 == 5)
      m.we = K1;
    int ck = t % 2;
    LabPins P = model_pins(m, ck, t % 4 == 1);
    Settings S;
    std::string err;
    std::vector<std::string> ex;
    bool ok = encode(m, P, S, err, &ex);
    CHECK(ok);
    if (!ok) {
      fprintf(stderr, "encode: %s\n", err.c_str());
      continue;
    }
    CHECK_EQ(ex.empty(), m.we != K1);
    // Through the device: clear, write, read back.
    cv.clear();
    CHECK(write_settings(cv, pos, S, &err));
    Settings back = read_settings(cv, pos);
    CHECK(back == S);
    CHECK(is_memory_lab(cv, pos));
    MemLab d;
    int32_t fresh = 1 << 20;
    ok = decode(back, P, src_of(m, fresh), d, err);
    CHECK(ok);
    if (!ok) {
      fprintf(stderr, "decode: %s\n", err.c_str());
      continue;
    }
    auto diff = compare(m, d);
    CHECK(diff.empty());
    for (auto &x : diff)
      fprintf(stderr, "  differs: %s\n", x.c_str());
    n++;
  }
  CHECK_EQ(n, 80);
}

static void test_encode_errors() {
  int32_t next = 100;
  std::mt19937 rng(7);
  MemLab m = random_lab(rng, next, 6, true, true);
  LabPins P = model_pins(m, 0);
  Settings S;
  std::string err;
  CHECK(encode(m, P, S, err));
  auto bad = [&](LabPins Q, const char *what) {
    Settings s2;
    std::string e;
    bool ok = encode(m, Q, s2, e);
    CHECK(!ok);
    if (ok)
      fprintf(stderr, "accepted: %s\n", what);
  };
  { LabPins Q = P; Q.cin[1] = m.clk; bad(Q, "both CLKIN"); }
  { LabPins Q = P; Q.cin[0] = lab::NONE; Q.din[0] = m.clk; bad(Q, "clock from DATAIN"); }
  { LabPins Q = P; Q.din[2] = 5; bad(Q, "wrong write enable"); }
  { LabPins Q = P; Q.pin[waddr_alm[0]][lab::P_F1] = 5; bad(Q, "wrong write address"); }
  { LabPins Q = P; Q.pin[0][lab::P_F1] = 5; bad(Q, "F1 of ALM 0"); }
  { LabPins Q = P; Q.aclr[0] = 5; bad(Q, "ACLR"); }
  // A read register on FFT1 (that would be the write-data register).
  for (int a = 0; a < ALMS_PER_LAB; a++)
    if (m.bit[a][0].rreg != NOPIN) {
      LabPins Q = P;
      Q.out[a][lab::O_T0] = lab::NONE;
      Q.out[a][lab::O_T1] = m.bit[a][0].rreg;
      bad(Q, "read register on FFT1");
      break;
    }
  // An address bit tied to 0 cannot be encoded.
  MemLab z = m;
  z.waddr[2] = K0;
  CHECK(!encode(z, P, S, err));
}

// The legality rule (docs/mlab.md section 5).
static void test_legality() {
  using namespace qcv::alm;
  auto half = [](alm::Net wd, alm::Net clk, alm::Net raddr0) {
    HalfReq h;
    h.kind = HalfKind::MLAB;
    h.in0 = {raddr0, 21, 22, 23, 24};
    h.in1 = {wd, 31, 32, 33, 34, 35, 36, clk};
    h.out = OUT_GLOBAL;
    return h;
  };
  AlmReq q;
  q.mlab = true;
  q.h[0] = half(40, 50, 20);
  q.h[1] = half(41, 50, 20);
  q.drives = {60, 61};
  AlmResult r;
  CHECK(check_alm(q, r));
  CHECK_EQ(r.pin[PE0], 40);
  CHECK_EQ(r.pin[PE1], 41);
  CHECK_EQ(r.pin[PF0], 24);
  CHECK_EQ(r.sum.nlines, 1); // write line: clock 50, enable 36
  CHECK(r.sum.line[0].clk.net == 50 && r.sum.line[0].ena.net == 36);
  // Read register in t.ff0 on the write clock: fine; two lines.
  AlmReq q2 = q;
  q2.r[0].used = true;
  q2.r[0].ctl.clk = Sig{50, false, true};
  CHECK(check_alm(q2, r));
  CHECK_EQ(r.sum.nlines, 2);
  q2.r[3] = q2.r[0];
  CHECK(check_alm(q2, r));
  auto rejects = [&](AlmReq x, const char *what) {
    AlmResult rr;
    bool ok = check_alm(x, rr);
    CHECK(!ok);
    if (ok)
      fprintf(stderr, "accepted: %s\n", what);
  };
  { AlmReq x = q; x.r[1] = q2.r[0]; rejects(x, "t.ff1 (write data register)"); }
  { AlmReq x = q; x.r[2] = q2.r[0]; rejects(x, "b.ff0 (write data register)"); }
  { AlmReq x = q2; x.r[0].ctl.ena = Sig{70}; rejects(x, "read register with enable"); }
  { AlmReq x = q2; x.r[0].ctl.clk = Sig{51, false, true}; rejects(x, "read register on another clock"); }
  { AlmReq x = q2; x.r[0].pin = true; x.r[0].d = 40; rejects(x, "pin-path register"); }
  { AlmReq x = q; x.h[1].in0[2] = 99; rejects(x, "halves with different read addresses"); }
  { AlmReq x = q; x.h[1].in1[3] = 99; rejects(x, "halves with different write ports"); }
  { AlmReq x = q; x.h[1] = HalfReq(); x.h[1].kind = HalfKind::LUT; x.h[1].in0 = {1, 2}; rejects(x, "logic half"); }
  { AlmReq x = q; x.h[1] = HalfReq(); x.r[3] = q2.r[0]; rejects(x, "read register without a bit"); }
  // Quartus validation: MLAB halves without nets are not checked for pins.
  AlmReq qv;
  qv.mlab = true;
  qv.h[0].kind = qv.h[1].kind = HalfKind::MLAB;
  qv.r[0] = q2.r[0];
  CHECK(check_alm(qv, r));
  // LAB: one memory group per LAB, MLAB tiles only, no logic beside it.
  CHECK(check_alm(q, r));
  AlmSummary s = r.sum;
  s.mlab = true;
  s.group = 0;
  LabState lab(true);
  for (int i = 0; i < 10; i++)
    CHECK(lab.try_add(s));
  CHECK(!lab.try_add(s)); // 11 ALMs
  LabState l2(true);
  CHECK(l2.try_add(s));
  AlmSummary s2 = s;
  s2.group = 1;
  CHECK(!l2.try_add(s2));
  LabState l3(false);
  l3.add(s);
  CHECK(!l3.legal());
  LabState l4(true);
  l4.add(s);
  AlmSummary logic;
  CHECK(!l4.try_add(logic));
}

static std::string net_ref(const Netlist &nl, int32_t n) {
  if (n == K0 || n == NET_CONST0)
    return "0";
  if (n == K1 || n == NET_CONST1)
    return "1";
  if (n < NET_FIRST_REAL || size_t(n) >= nl.nets.size())
    return "x";
  const Net &N = nl.nets[size_t(n)];
  const Pin *p = nullptr;
  if (N.dkind == DriverKind::CELL)
    p = &nl.pins[size_t(N.driver)];
  else if (N.sink_end > N.sink_begin)
    p = &nl.pins[nl.sinks[N.sink_begin]];
  if (!p)
    return "port:" + N.name;
  return nl.cells[p->cell].name + ":" + nl.port_names[p->port] + ":" + std::to_string(p->bit);
}

static int decode_netlist(const char *json, const char *out) {
  Netlist nl = read_yosys_json(json);
  PrepackOptions po;
  PrepackStats ps;
  PackedNetlist pk = prepack(nl, po, ps);
  std::map<std::string, const PackedAlm *> by_name;
  for (auto &a : pk.alms)
    by_name[a.name] = &a;
  Device dev;
  CV &cv = dev.cv();
  cv.clear();
  FILE *f = fopen(out, "w");
  int nlabs = 0, ncells = 0, nregs = 0, bad = 0;
  size_t site = 0;
  for (auto &L : pk.labs) {
    if (!L.mlab)
      continue;
    pos_t pos = cv.mlab_get_pos()[site++];
    std::vector<std::pair<int, const PackedAlm *>> alms;
    for (size_t i = 0; i < L.alms.size(); i++)
      alms.push_back({int(i), by_name.at(L.alms[i])});
    MemLab m;
    std::string err;
    if (!from_pack(nl, alms, m, err)) {
      fprintf(stderr, "%s: %s\n", L.name.c_str(), err.c_str());
      bad++;
      continue;
    }
    LabPins P = model_pins(m, nlabs % 2);
    Settings S;
    if (!encode(m, P, S, err) || !write_settings(cv, pos, S, &err)) {
      fprintf(stderr, "%s: %s\n", L.name.c_str(), err.c_str());
      bad++;
      continue;
    }
    MemLab d;
    int32_t fresh = 1 << 28;
    if (!decode(read_settings(cv, pos), P, src_of(m, fresh), d, err)) {
      fprintf(stderr, "%s: decode: %s\n", L.name.c_str(), err.c_str());
      bad++;
      continue;
    }
    nlabs++;
    for (auto &e : alms)
      for (int h = 0; h < 2; h++) {
        const std::string &cn = e.second->cell[size_t(SLOT_T_MLAB + h)];
        if (cn.empty())
          continue;
        const Bit &B = d.bit[e.first][h];
        if (!B.used) {
          fprintf(stderr, "%s: %s not decoded\n", L.name.c_str(), cn.c_str());
          bad++;
          continue;
        }
        ncells++;
        fprintf(f, "cell %s CLK1 %s A1EN %s A1DATA %s B1DATA %s INIT %08x", cn.c_str(), net_ref(nl, d.clk).c_str(),
                net_ref(nl, d.we).c_str(), net_ref(nl, B.wdata).c_str(), net_ref(nl, B.rdata).c_str(), B.init);
        for (int i = 0; i < ABITS; i++)
          fprintf(f, " A1ADDR.%d %s", i, net_ref(nl, d.waddr[i]).c_str());
        for (int i = 0; i < ABITS; i++)
          fprintf(f, " B1ADDR.%d %s", i, net_ref(nl, d.raddr[e.first][i]).c_str());
        fprintf(f, "\n");
        const std::string &fn = e.second->cell[size_t(h ? SLOT_B_FF1 : SLOT_T_FF0)];
        if (!fn.empty()) {
          nregs++;
          fprintf(f, "ff %s DATAIN %s CLK %s Q %s\n", fn.c_str(), net_ref(nl, B.rdata).c_str(),
                  net_ref(nl, d.clk).c_str(), net_ref(nl, B.rreg).c_str());
        }
      }
  }
  fclose(f);
  printf("decode: %d memory LABs, %d cells, %d read registers, %d failures\n", nlabs, ncells, nregs, bad);
  return bad ? 1 : 0;
}

int main(int argc, char **argv) {
  if (argc == 4 && !strcmp(argv[1], "--decode"))
    return decode_netlist(argv[2], argv[3]);
  test_contents_map();
  Device dev;
  test_roundtrip(dev.cv());
  test_encode_errors();
  test_legality();
  return check_result("mlab");
}
