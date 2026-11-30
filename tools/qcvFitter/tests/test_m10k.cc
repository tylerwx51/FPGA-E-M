// B1/F2b unit tests: M10K settings table, contents layout, encode/decode of every
// supported configuration, Mistral's setters, rejections.
#include "blocks/m10k/m10k.h"
#include "check.h"
#include "device/device.h"

#include <cstdio>
#include <random>

using namespace qcv;
using namespace qcv::m10k;

namespace {

struct Conf {
  bool rom;
  int dbits;
  bool outreg;
  int rdclk;
  bool ce, re;
  bool tdp = false, ce_inv = false;
};

Cell make(const Conf &k, std::mt19937 &rng, int32_t &next) {
  Cell c;
  c.rom = k.rom;
  c.tdp = k.tdp;
  c.dbits = k.dbits;
  c.outreg = k.outreg;
  c.rdclk = k.rdclk;
  c.rdw_old = !k.rom && k.rdclk == 0;
  c.we_inv = !k.rom && (rng() & 1);
  c.ce_inv = k.ce_inv;
  c.resize();
  c.clk0 = next++;
  if (k.rdclk)
    c.clk1 = next++;
  if (k.ce)
    c.ce = next++;
  if (k.re)
    c.re = next++;
  int ab = c.abits();
  int used = 1 + int(rng() % unsigned(ab)); // low address bits in use, the rest unrouted (read 1)
  for (int i = 0; i < used; i++)
    c.raddr[size_t(i)] = next++;
  for (int i = 0; i < c.dbits; i++)
    if (rng() % 4)
      c.rdata[size_t(i)] = next++;
  if (!k.rom) {
    c.we = next++;
    for (int i = 0; i < used; i++)
      c.waddr[size_t(i)] = next++;
    for (int i = 0; i < c.dbits; i++)
      if (rng() % 4)
        c.wdata[size_t(i)] = next++;
  }
  if (k.tdp) { // port A reads, port B writes data that it never writes (as Quartus wires it)
    c.b_we = K0;
    for (int i = 0; i < c.dbits; i++) {
      if (rng() % 4)
        c.a_rdata[size_t(i)] = next++;
      if (rng() % 2)
        c.b_wdata[size_t(i)] = next++;
    }
  }
  for (auto &b : c.init)
    b = uint8_t(rng() & 1);
  return c;
}

} // namespace

int main() {
  std::mt19937 rng(1);

  // ---- contents layout ----
  for (int w : {1, 2, 5, 10, 20, 40}) {
    std::vector<uint8_t> init(size_t(1 << abits_of(w)) * size_t(w));
    for (auto &b : init)
      b = uint8_t(rng() & 1);
    bool canon = false;
    CHECK(rows_to_contents(w, contents_to_rows(w, init), &canon) == init);
    CHECK(canon);
  }
  {
    // 512 x 20, word 256 bit 0: flat bit 5120 = row 128, stored bit 0 (PERM[0] = 0), inverted.
    std::vector<uint8_t> init(512 * 20, 0);
    init[256 * 20] = 1;
    auto rows = contents_to_rows(20, init);
    CHECK_EQ(rows[128], ((uint64_t(1) << 40) - 1) & ~uint64_t(1));
    CHECK_EQ(rows[0], (uint64_t(1) << 40) - 1);
    // 4096 x 2, word 1 bit 0: row 0 lane 2 = flat 2 = stored bit 8 (PERM[8] = 2).
    std::vector<uint8_t> i2(4096 * 2, 0);
    i2[2] = 1;
    CHECK_EQ(contents_to_rows(2, i2)[0], ((uint64_t(1) << 40) - 1) & ~(uint64_t(1) << 8));
    // An unused lane (lane 4 of a group of five) set: not canonical.
    auto r2 = contents_to_rows(2, std::vector<uint8_t>(4096 * 2, 0));
    r2[0] &= ~(uint64_t(1) << 16); // PERM[16] = 4
    bool canon = true;
    rows_to_contents(2, r2, &canon);
    CHECK(!canon);
    // 8192 x 1, word 5: 2-bit word 2 bit 1 = row 0 lane 5*1 + 1 = 6 = stored bit 24 (PERM[24] = 6).
    std::vector<uint8_t> i1(8192, 0);
    i1[5] = 1;
    CHECK_EQ(contents_to_rows(1, i1)[0], ((uint64_t(1) << 40) - 1) & ~(uint64_t(1) << 24));
  }

  // ---- every supported configuration: encode, decode, same cell ----
  std::vector<Conf> confs;
  for (int w : {2, 5, 10, 20}) {
    confs.push_back({false, w, true, 0, true, true});   // Quartus dline-type
    confs.push_back({false, w, false, 0, false, true});  // Yosys MISTRAL_M10K
    confs.push_back({false, w, false, 0, false, false});
    confs.push_back({false, w, true, 1, true, false});   // Quartus, read side on clock line 1
    confs.push_back({true, w, false, 0, false, false});  // ROM in TDP mode
    confs.push_back({true, w, true, 0, false, false});
    confs.push_back({true, w, false, 0, false, true});   // ROM with a read enable (reads on port B)
  }
  confs.push_back({false, 40, true, 0, false, false});
  confs.push_back({false, 40, false, 0, false, true});
  confs.push_back({false, 40, false, 1, true, false});
  confs.push_back({true, 40, true, 0, false, false});
  confs.push_back({true, 40, false, 0, false, false});
  // F2b: the live-view fit, the 8-lane fit, and what the Yosys flow emits as QCV_M10K
  for (int w : {2, 5, 10, 20}) {
    confs.push_back({false, w, true, 0, false, true});        // field RAM (live-view fit), RE either
    confs.push_back({false, w, false, 1, false, false});      // the flow's dual-clock RAM
    confs.push_back({false, w, true, 1, false, true});
    confs.push_back({false, w, true, 0, false, false, true});  // display buffer (Quartus)
    confs.push_back({false, w, false, 0, false, false, true}); // display buffer (the flow)
  }
  confs.push_back({false, 40, false, 1, false, false});        // the flow's ram_dc
  confs.push_back({true, 1, false, 0, true, false});           // 8192 x 1 ROM (8-lane fit), CE
  confs.push_back({true, 1, false, 0, true, false, false, true}); // ... CE inverted
  Device dev;
  CV &cv = dev.cv();
  cv.clear();
  auto pos_list = cv.m10k_get_pos();
  CHECK_EQ(pos_list.size(), size_t(553));
  CHECK_EQ(sites(cv).size(), size_t(553));
  // Mistral's defaults are what the table says: a cleared device reads all default.
  size_t nondef = 0;
  for (pos_t p : pos_list)
    nondef += read_settings(cv, p).mux.size();
  CHECK_EQ(nondef, size_t(0));
  int n = 0, extrap = 0;
  int32_t next = 10;
  for (const auto &k : confs)
    for (int we = 0; we < 2; we++)
      for (int re = 0; re < 2; re++)
        for (int ce = 0; ce < 2; ce++) {
          if ((k.rom && we) || (!k.re && re) || (!k.ce && ce))
            continue;
          Cell c = make(k, rng, next);
          PinChoice pc;
          pc.we = k.rom ? -1 : we;
          pc.re = k.re ? re : -1;
          pc.ce = k.ce ? ce : -1;
          Settings s;
          std::string err;
          bool ex = false;
          if (!encode(c, pc, s, err, &ex)) {
            fprintf(stderr, "encode: %s\n", err.c_str());
            CHECK(false);
            continue;
          }
          extrap += ex;
          std::map<Port, int32_t> in, out;
          block_pins(c, pc, in, out);
          Cell d;
          PinChoice pd;
          std::string why;
          bool ok = decode(s, in, out, d, pd, why);
          if (!ok)
            fprintf(stderr, "decode (rom %d w %d outreg %d rdclk %d): %s\n", k.rom, k.dbits, k.outreg, k.rdclk, why.c_str());
          CHECK(ok);
          auto diffs = compare(c, d);
          for (auto &x : diffs)
            fprintf(stderr, "differs: %s\n", x.c_str());
          CHECK(diffs.empty());
          CHECK(pd.we == pc.we && pd.re == pc.re && pd.ce == pc.ce);
          // Through Mistral: write, read back, same settings.
          pos_t p = pos_list[size_t(n) % pos_list.size()];
          CHECK(write_settings(cv, p, s, &err));
          CHECK(diff(read_settings(cv, p), s).empty());
          n++;
        }
  printf("m10k: %d configurations x pin choices encoded and decoded (%d extrapolated)\n", n, extrap);

  // ---- rejections ----
  {
    Conf k{false, 20, true, 0, true, true};
    Cell c = make(k, rng, next);
    PinChoice pc{0, 0, 0};
    Settings s;
    std::string err, why;
    CHECK(encode(c, pc, s, err));
    std::map<Port, int32_t> in, out;
    block_pins(c, pc, in, out);
    Cell d;
    PinChoice pd;
    auto in2 = in;
    in2[{CV::ACLR, 0}] = 999; // an asynchronous clear: not modelled
    CHECK(!decode(s, in2, out, d, pd, why));
    auto s2 = s;
    s2.mux[CV::TOP_CLK_INV] = 1; // a setting the configuration does not explain
    CHECK(!decode(s2, in, out, d, pd, why));
    Cell w = c;
    w.dbits = 1;
    w.resize();
    CHECK(!encode(w, pc, s, err)); // 8192 x 1 RAM: only a ROM has a Quartus sample
    Cell r = c;
    r.rom = true;
    r.re = NOPIN;
    r.outreg = true;
    PinChoice pr{-1, -1, 0};
    CHECK(!encode(r, pr, s, err)); // ROM with CE and output register: not in the table
    // True dual port beyond the Quartus sample: port B writing, two clocks, CE, read enables.
    Conf kt{false, 10, false, 0, false, false, true};
    Cell t = make(kt, rng, next);
    PinChoice pt{0, -1, -1};
    CHECK(encode(t, pt, s, err));
    Cell t1 = t;
    t1.b_we = next++;
    CHECK(!encode(t1, pt, s, err));
    t1 = t;
    t1.b_we = NOPIN; // always writes
    CHECK(!encode(t1, pt, s, err));
    t1 = t;
    t1.rdclk = 1;
    t1.clk1 = next++;
    CHECK(!encode(t1, pt, s, err));
    t1 = t;
    t1.a_re = next++;
    CHECK(!encode(t1, pt, s, err));
    t1 = t;
    t1.ce = next++;
    PinChoice ptc{0, -1, 0};
    CHECK(!encode(t1, ptc, s, err));
    // Inverted CE without a CE net.
    Cell ci = c;
    ci.ce = NOPIN;
    ci.ce_inv = true;
    PinChoice pci{0, 0, -1};
    CHECK(!encode(ci, pci, s, err));
    // Narrow mode with lanes that do not carry the same net.
    Conf k5{false, 5, true, 0, true, true};
    Cell c5 = make(k5, rng, next);
    c5.wdata[0] = 4000;
    PinChoice p5{0, 0, 0};
    CHECK(encode(c5, p5, s, err));
    std::map<Port, int32_t> i5, o5;
    block_pins(c5, p5, i5, o5);
    i5[{CV::DATAAIN, 5}] = 4001;
    CHECK(!decode(s, i5, o5, d, pd, why));
  }
  return check_result("m10k");
}
