// Unit tests of the assembler's pieces that need no reference bitstream:
// the LAB encoder against the decoder on synthetic logic, function
// reduction, the .bits side file, DQS16 slots, design-rule checks.
#include "check.h"
#include "asm/bitclass.h"
#include "asm/devextra.h"
#include "asm/drc.h"
#include "asm/labcodec.h"
#include "asm/periph.h"
#include "asm/unfit.h"

#include <cstdio>
#include <map>
#include <tuple>

using namespace qcv;
using namespace qcv::lab;

namespace {

// Encodes `al` with pins P, decodes the result, and returns the differences.
std::vector<std::string> codec_roundtrip(std::array<AlmLogic, ALMS_PER_LAB> &al, const LabPins &P,
                                         int32_t carry_in = NONE) {
  EncodeResult E = encode_lab(CV::LAB, CV::xy2pos(40, 20), al.data(), P, carry_in, NONE);
  std::vector<std::string> d = E.errors;
  struct Nets : DecodeNets {
    std::array<AlmLogic, ALMS_PER_LAB> *al;
    std::map<std::tuple<int, int, int>, int32_t> extra;
    int32_t next = 100000;
    int32_t source(int a, int h, int w) override {
      const HalfLogic &H = (*al)[size_t(a)].h[h];
      int32_t n = w == 0 ? H.out : w == 1 ? H.ff[0].q : w == 2 ? H.ff[1].q : w == 3 ? H.co : H.share_out;
      if (n != NONE)
        return n;
      auto k = std::make_tuple(a, h, w);
      if (!extra.count(k))
        extra[k] = next++;
      return extra[k];
    }
  } nets;
  nets.al = &al;
  bool used[ALMS_PER_LAB][2][3] = {};
  for (int a = 0; a < ALMS_PER_LAB; a++)
    for (int h = 0; h < 2; h++) {
      used[a][h][0] = al[size_t(a)].h[h].kind != HK_NONE;
      for (int f = 0; f < 2; f++)
        used[a][h][1 + f] = al[size_t(a)].h[h].ff[f].used;
    }
  DecodeResult D = decode_lab(E.lab, P, nets, E.lab.tto_dis ? carry_in : NONE, NONE, used);
  for (auto &p : D.problems)
    d.push_back("decode: " + p);
  for (int a = 0; a < ALMS_PER_LAB; a++)
    for (auto &x : compare_logic(al[size_t(a)], D.alm[a]))
      d.push_back("ALM " + std::to_string(a) + ": " + x);
  for (auto &x : d)
    fprintf(stderr, "  %s\n", x.c_str());
  return d;
}

FF plain_ff(int32_t q, int32_t d, int32_t clk) {
  FF f;
  f.used = true;
  f.q = q;
  f.d = d;
  f.clk = Sig{clk, false};
  f.ena = Sig{K1, false};
  f.aclr = Sig{K1, false};
  f.sclr = Sig{K0, false};
  f.sload = Sig{K0, false};
  f.sdata = K0;
  return f;
}

Fn fn(std::vector<int32_t> in, uint64_t tt) {
  Fn f;
  f.in = in;
  f.tt[0] = tt;
  return f;
}

} // namespace

int main() {
  // ---- Fn::reduce ------------------------------------------------------------
  {
    Fn f = fn({10, K0, 11}, 0x0a); // out = A & !B... with B = 0: depends on A only? tt over (A,B,C)
    f.reduce();
    // tt 0x0a = bits 1,3 -> out = A & !C? bit1: A=1,B=0,C=0 ; bit3: A=1,B=1,C=0 -> A & !C; B const 0 dropped
    CHECK_EQ(f.in.size(), size_t(2));
    CHECK(f.bit(1) && !f.bit(0) && !f.bit(2) && !f.bit(3));
    Fn g = fn({12, 12}, 0x9); // XNOR of a net with itself = 1
    g.reduce();
    CHECK(g.in.empty() && g.bit(0));
    Fn h = fn({13, K0}, 0x5); // !A padded
    h.reduce();
    CHECK(h.in.size() == 1 && h.bit(0) && !h.bit(1));
  }

  Device dev;
  // ---- LAB encoder vs decoder on synthetic logic -------------------------------
  const int32_t CLK = 50, ENA = 51, SCLR = 52, SLOAD = 53;
  {
    // Two 5-input LUTs sharing A and B, registered on the LUT path.
    std::array<AlmLogic, ALMS_PER_LAB> al;
    LabPins P;
    P.cin[0] = CLK;
    AlmLogic &A = al[0];
    A.h[0].kind = HK_LUT;
    A.h[0].out = 200;
    A.h[0].lut = fn({10, 11, 12, 13, 14}, 0x6996a55aull);
    A.h[1].kind = HK_LUT;
    A.h[1].out = 201;
    A.h[1].lut = fn({10, 11, 15, 16, 17}, 0x12345678ull);
    A.h[0].ff[0] = plain_ff(300, 200, CLK);
    A.h[1].ff[0] = plain_ff(301, 201, CLK);
    int pins_[8] = {10, 11, 12, 15, 13, 14, 16, 17}; // A B C D E0 F0 E1 F1
    for (int k = 0; k < P_COUNT; k++)
      P.pin[0][k] = pins_[k];
    P.out[0][O_T0] = 300;
    P.out[0][O_B0] = 301;
    CHECK(codec_roundtrip(al, P).empty());
  }
  {
    // A 6-input LUT with permuted pins, output on the bottom half.
    std::array<AlmLogic, ALMS_PER_LAB> al;
    LabPins P;
    AlmLogic &A = al[3];
    A.lut6 = true;
    A.lut6_half = 1;
    A.h[1].kind = HK_LUT;
    A.h[1].out = 210;
    A.h[1].lut = fn({20, 21, 22, 23, 24, 25}, 0x0123456789abcdefull);
    int pins_[8] = {23, 21, 20, 22, NONE, NONE, 25, 24};
    for (int k = 0; k < P_COUNT; k++)
      P.pin[3][k] = pins_[k];
    P.out[3][O_B1] = 210;
    CHECK(codec_roundtrip(al, P).empty());
  }
  {
    // A 3-ALM adder chain (6 bits) starting at ALM 4 after a carry
    // initialiser, the chain crossing ALM 4 -> 5 (BTO_DIS).
    std::array<AlmLogic, ALMS_PER_LAB> al;
    LabPins P;
    int32_t ci = K0;
    for (int a = 3; a < 6; a++)
      for (int h = 0; h < 2; h++) {
        HalfLogic &H = al[size_t(a)].h[h];
        H.kind = HK_ARITH;
        int32_t x = 400 + 10 * a + h, y = 500 + 10 * a + h;
        H.ain[0] = x;
        H.ain[1] = K1;
        H.ain[2] = y;
        H.ain[3] = K1;
        H.ain[4] = K1;
        H.lut0 = 0xaaaa; // q0 = A
        H.lut1 = 0x0f0f; // q1 = !C  -> SO = A + C + CI
        H.ci = ci;
        H.co = 600 + 2 * a + h;
        H.out = 700 + 2 * a + h;
        ci = H.co;
        P.pin[a][P_A] = 0; // filled below (A shared by both halves: use different ALMs' nets)
      }
    // Both halves share pin A: give each ALM's halves the same A net.
    for (int a = 3; a < 6; a++) {
      al[size_t(a)].h[1].ain[0] = al[size_t(a)].h[0].ain[0];
      P.pin[a][P_A] = al[size_t(a)].h[0].ain[0];
      P.pin[a][P_C] = al[size_t(a)].h[0].ain[2];
      P.pin[a][P_D] = al[size_t(a)].h[1].ain[2];
      for (int k : {P_B, P_E0, P_F0, P_E1, P_F1})
        P.pin[a][k] = NONE;
      P.out[a][O_T1] = al[size_t(a)].h[0].out;
      P.out[a][O_B1] = al[size_t(a)].h[1].out;
    }
    CHECK(codec_roundtrip(al, P).empty());
  }
  {
    // Registers with enable, synchronous clear and load, an inverted clock,
    // and a packed register fed from E0 next to a LUT.
    std::array<AlmLogic, ALMS_PER_LAB> al;
    LabPins P;
    P.cin[1] = CLK;
    P.din[2] = ENA;  // enable line 0
    P.din[3] = SCLR; // synchronous clear
    P.din[1] = SLOAD;
    AlmLogic &A = al[1];
    A.h[0].kind = HK_LUT;
    A.h[0].out = 220;
    A.h[0].lut = fn({30, 31, 32}, 0x96);
    A.h[0].ff[0] = plain_ff(320, 220, CLK);
    A.h[0].ff[0].clk.inv = true;
    A.h[0].ff[0].ena = Sig{ENA, false};
    A.h[0].ff[0].sclr = Sig{SCLR, true};
    A.h[0].ff[0].sload = Sig{SLOAD, false};
    A.h[0].ff[0].sdata = 34;
    A.h[1].ff[1] = plain_ff(321, 34, CLK); // bottom FF1 shares the top's clock select (T0 + B1)
    A.h[1].ff[1].clk.inv = true;
    A.h[1].ff[1].ena = Sig{ENA, false};
    A.h[1].ff[1].sclr = Sig{SCLR, true};
    int pins_[8] = {30, 31, 32, NONE, 34, NONE, 34, NONE}; // the bottom register takes E1, the top load data E0
    for (int k = 0; k < P_COUNT; k++)
      P.pin[1][k] = pins_[k];
    P.out[1][O_T0] = 320;
    P.out[1][O_B1] = 321;
    CHECK(codec_roundtrip(al, P).empty());
  }
  {
    // A register feeding its own LUT through FB (an accumulator bit).
    std::array<AlmLogic, ALMS_PER_LAB> al;
    LabPins P;
    P.cin[0] = CLK;
    AlmLogic &A = al[6];
    A.h[0].kind = HK_LUT;
    A.h[0].out = 230;
    A.h[0].lut = fn({40, 41, 330}, 0x6a);
    A.h[0].ff[0] = plain_ff(330, 230, CLK);
    P.pin[6][P_A] = 40;
    P.pin[6][P_B] = 41;
    P.out[6][O_T0] = 330;
    CHECK(codec_roundtrip(al, P).empty());
  }

  // ---- .bits side file ------------------------------------------------------------
  {
    BitsFile b;
    b.netlist = "0123456789abcdef";
    b.has_oram = true;
    b.oram[5] = 0xabaacd803full;
    OpaqueBits &o = b.blocks["M10K_5_10"];
    o.muxes.push_back({CV::LUT_MASK, 3, CV::MT_RAM, 64, {1, 2, 3, 4, 5, 6, 7, 8}});
    o.invs.push_back({dev.cv().pnode_to_rnode(CV::pnode(CV::LAB, CV::xy2pos(40, 20), CV::A, 0, -1)), true});
    o.mlab_ram = 1;
    o.raw.push_back(RawBit{true, 6, 3922, true});
    std::string t = write_bits(b);
    BitsFile c = parse_bits(t, "test.bits");
    CHECK_EQ(write_bits(c), t);
    CHECK_EQ(c.blocks["M10K_5_10"].raw.size(), size_t(1));
  }

  // ---- DQS16 slots (measured pairs, docs/asm.md) -----------------------------------
  {
    Periph PH(dev.cv());
    struct T {
      int gx, gy, pad, dx, dy, idx;
    } ts[] = {{89, 6, 0, 89, 8, 4},  {89, 8, 1, 89, 8, 9},  {89, 9, 3, 89, 8, 15}, {89, 25, 0, 89, 23, 12},
              {58, 0, 2, 60, 0, 14}, {60, 0, 0, 60, 0, 8},  {70, 0, 3, 68, 0, 7},  {80, 0, 3, 76, 0, 3},
              {74, 0, 2, 76, 0, 14}, {84, 0, 1, 84, 0, 9}};
    for (auto &t : ts) {
      pos_t d;
      int idx;
      bool ok = PH.dqs16_slot(CV::xy2pos(t.gx, t.gy), t.pad, d, idx);
      CHECK(ok && int(CV::pos2x(d)) == t.dx && int(CV::pos2y(d)) == t.dy && idx == t.idx);
      pos_t g;
      int pad;
      CHECK(PH.dqs16_pad(CV::xy2pos(t.dx, t.dy), t.idx, g, pad) && g == CV::xy2pos(t.gx, t.gy) && pad == t.pad);
    }
  }

  // ---- design rules -----------------------------------------------------------------
  {
    CV &cv = dev.cv();
    // A real link: an ALM input's source.
    rnode_t sink = cv.pnode_to_rnode(CV::pnode(CV::LAB, CV::xy2pos(40, 20), CV::A, 0, -1));
    auto srcs = rnode_sources_of(cv, sink);
    CHECK(!srcs.empty());
    RouteFile rt;
    RoutedNet a, b;
    a.name = "a";
    int32_t r0 = a.add(Node::from(srcs[0]), -1);
    a.add(Node::from(sink), r0);
    a.pins.push_back(PortNode::from(CV::pnode(CV::LAB, CV::xy2pos(40, 20), CV::A, 0, -1)));
    rt.nets.push_back(a);
    CHECK(drc_route(cv, rt).errors.empty());
    b.name = "b";
    b.add(Node::from(sink), -1); // the same node in a second net
    rt.nets.push_back(b);
    CHECK(!drc_route(cv, rt).errors.empty());
    // A parent the node's mux cannot select.
    RouteFile rt2;
    RoutedNet c;
    c.name = "c";
    int32_t s0 = c.add(Node::from(sink), -1);
    c.add(Node::from(srcs[0]), s0); // reversed
    rt2.nets.push_back(c);
    CHECK(!drc_route(cv, rt2).errors.empty());
    // try_link refuses what Mistral does not list, and DRC finds nothing in a cleared device.
    cv.clear();
    CHECK(!try_link(cv, sink, srcs[0]));
    CHECK(try_link(cv, srcs[0], sink));
    CHECK(invalid_rmux_values(cv).empty());
  }
  return check_result("asm");
}
