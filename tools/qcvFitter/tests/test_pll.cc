// B4: the fractional PLL. Solver against Quartus's reports, the codec against
// Mistral's defaults and the two reference bitstreams, placement data.
//
//   test_pll [-v]
//
// The bitstream checks need hw/fdtd2d's base.rbf (main checkout) and the
// uncompressed ddr_test (G3's work directory, /tmp/g3work/rbf/H.rbf, or
// QCV_DDR_RBF); without them those parts are skipped.
#include "check.h"
#include "asm/asm.h"
#include "asm/devextra.h"
#include "asm/periph.h"
#include "blocks/pll/pll.h"
#include "blocks/pll/pll_place.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <set>

using namespace qcv;

static bool verbose = false;

static std::string base_rbf() {
  const char *e = getenv("QCV_BASE_RBF");
  return e ? e : "/home/tyler/.t3/projects/fpga-cpu/hw/fdtd2d/build/qfit-base/base.rbf";
}
static std::string ddr_rbf() {
  const char *e = getenv("QCV_DDR_RBF");
  return e ? e : "/tmp/g3work/rbf/H.rbf";
}
static bool exists(const std::string &f) { return std::ifstream(f).good(); }

// The project's PLL (hw/fdtd2d/rtl/fdtd2d_top.sv) and ddr_test's.
static std::map<std::string, std::string> fdtd2d_params() {
  return {{"fractional_vco_multiplier", "true"},
          {"reference_clock_frequency", "50.0 MHz"},
          {"operation_mode", "direct"},
          {"number_of_clocks", "2"},
          {"output_clock_frequency0", "74.250000 MHz"},
          {"phase_shift0", "0 ps"},
          {"duty_cycle0", "50"},
          {"output_clock_frequency1", "74.250000 MHz"},
          {"phase_shift1", "6734 ps"},
          {"duty_cycle1", "50"},
          {"pll_type", "General"},
          {"pll_subtype", "General"}};
}
static std::map<std::string, std::string> ddr_params() {
  return {{"fractional_vco_multiplier", "false"},
          {"reference_clock_frequency", "50.0 MHz"},
          {"operation_mode", "direct"},
          {"number_of_clocks", "1"},
          {"output_clock_frequency0", "150.000000 MHz"},
          {"phase_shift0", "0 ps"},
          {"duty_cycle0", "50"},
          {"pll_type", "General"},
          {"pll_subtype", "General"}};
}

static void test_parse() {
  pll::Request rq;
  CHECK_EQ(pll::parse_request(fdtd2d_params(), rq), std::string());
  CHECK(rq.fractional);
  CHECK_EQ(rq.out.size(), size_t(2));
  CHECK(std::fabs(rq.out[1].phase - 6734) < 1e-9);
  // Yosys bit strings: integers and ASCII text.
  auto p = fdtd2d_params();
  p["number_of_clocks"] = "00000000000000000000000000000010";
  p["duty_cycle0"] = "00000000000000000000000000110010";
  CHECK_EQ(pll::parse_request(p, rq), std::string());
  CHECK_EQ(rq.out[0].duty, 50);
  // A value cut to 32 bits by the synthesis flow (" MHz") is refused.
  p["output_clock_frequency0"] = "00100000010011010100100001111010";
  std::string e = pll::parse_request(p, rq);
  CHECK(e.find("output_clock_frequency0") != std::string::npos);
  if (verbose)
    printf("truncated parameter: %s\n", e.c_str());
  // request_params is the inverse.
  CHECK_EQ(pll::parse_request(fdtd2d_params(), rq), std::string());
  auto back = pll::request_params(rq);
  for (auto &kv : fdtd2d_params())
    CHECK_EQ(back[kv.first], kv.second);
}

// Solver: Quartus's counter values (fit reports, docs/pll.md).
static void test_solver() {
  pll::Request rq;
  pll::Config c;
  CHECK_EQ(pll::parse_request(fdtd2d_params(), rq), std::string());
  CHECK_EQ(pll::solve(rq, {7, 5}, c), std::string());
  if (verbose)
    printf("fdtd2d: %s\n", pll::describe(c).c_str());
  CHECK_EQ(c.n.div(), 1);
  CHECK_EQ(c.m.div(), 8);
  CHECK(c.fractional);
  CHECK_EQ(c.k, 3908420153u); // "PLL Fractional Division 3908420153 / 4294967296"
  CHECK_EQ(c.out[0].cnt.div(), 6);
  CHECK_EQ(c.out[1].cnt.div(), 6);
  CHECK_EQ(c.out[0].prst, 1);  // "C Counter PRST 1", "PH Mux PRST 0"
  CHECK_EQ(c.out[1].prst, 4);  // "C Counter PRST 4"
  CHECK_EQ(c.out[0].phmux, 0);
  CHECK_EQ(c.out[1].phmux, 0);
  CHECK(std::fabs(c.vco() - 445.499999) < 1e-6);
  CHECK(std::fabs(c.out[0].freq - 74.25) < 1e-6);

  CHECK_EQ(pll::parse_request(ddr_params(), rq), std::string());
  CHECK_EQ(pll::solve(rq, {5}, c), std::string());
  if (verbose)
    printf("ddr_test: %s\n", pll::describe(c).c_str());
  CHECK_EQ(c.n.div(), 2);  // "N Counter 2"
  CHECK_EQ(c.m.div(), 12); // "M Counter 12"
  CHECK(!c.fractional);
  CHECK_EQ(c.out[0].cnt.div(), 2); // "C Counter 2"
  CHECK(std::fabs(c.vco() - 300.0) < 1e-9);

  // Other plans: legal settings or a clear refusal.
  struct Case {
    double fref;
    bool frac;
    std::vector<pll::OutReq> out;
    bool ok;
  };
  std::vector<Case> cases = {
      {50, false, {{100, 0, 50}}, true},
      {50, false, {{25, 0, 50}, {50, 0, 50}, {100, 2500, 50}}, true},
      {50, false, {{74.25, 0, 50}}, false},           // needs a fractional M
      {50, true, {{148.5, 0, 50}}, true},             // 1080p pixel clock
      {50, true, {{65, 0, 50}, {130, 0, 50}}, true},
      {50, false, {{33.333333, 0, 50}}, false},       // not exact in integer mode
      {50, false, {{0.5, 0, 50}}, false},             // below VCO/512
      {50, false, {{900, 0, 50}}, false},             // above the VCO
      {50, false, {{100, 1234, 50}}, false},          // phase not on an eighth-VCO step
      {50, false, {{100, 0, 33}}, false},             // duty not realisable
      {50, false, {{75, 0, 50}, {100, 0, 50}}, true}, // VCO 300
      {50, true, {{74.25, 0, 50}, {148.5, 0, 50}}, true},
  };
  for (auto &k : cases) {
    pll::Request r;
    r.fref = k.fref;
    r.fractional = k.frac;
    r.out = k.out;
    pll::Config s;
    std::string e = pll::solve(r, {}, s);
    if (verbose)
      printf("plan %.6f MHz %s, %zu outputs: %s\n", k.out[0].freq, k.frac ? "frac" : "int", k.out.size(),
             e.empty() ? pll::describe(s).c_str() : ("refused: " + e).c_str());
    CHECK_EQ(e.empty(), k.ok);
    if (!e.empty())
      continue;
    CHECK(s.vco() >= pll::VCO_MIN - 1e-9 && s.vco() <= pll::VCO_MAX + 1e-9);
    for (size_t i = 0; i < k.out.size(); i++) {
      CHECK(std::fabs(s.out[i].freq - k.out[i].freq) <= pll::FREQ_TOL);
      CHECK(std::fabs(s.out[i].duty - k.out[i].duty) < 1e-9);
    }
    // Encodable, and decodes to the same config.
    std::vector<std::tuple<std::string, int, uint64_t>> nd;
    for (auto &st : pll::settings(s))
      nd.emplace_back(st.mux, st.midx, strtoull(st.value.c_str(), nullptr, 0));
    pll::Config d;
    std::string why;
    CHECK(pll::decode_settings(nd, k.fref, d, why));
    CHECK_EQ(d.out.size(), s.out.size());
  }
}

// Mistral's defaults for the muxes the codec writes: an empty config's
// settings, written to a cleared device, read back as non-default exactly.
static void test_defaults(CV &cv) {
  cv.clear();
  pos_t pos = CV::xy2pos(0, 14);
  pll::Request rq;
  pll::Config c;
  pll::parse_request(fdtd2d_params(), rq);
  pll::solve(rq, {7, 5}, c);
  auto errs = pll::encode(cv, pos, c);
  CHECK(errs.empty());
  for (auto &e : errs)
    fprintf(stderr, "%s\n", e.c_str());
  pll::Config d;
  std::string why;
  CHECK(pll::decode(cv, pos, 50.0, d, why));
  if (!why.empty())
    fprintf(stderr, "decode: %s\n", why.c_str());
  CHECK_EQ(d.k, c.k);
  CHECK_EQ(d.out.size(), size_t(2));
  if (d.out.size() == 2) {
    CHECK_EQ(d.out[0].c, 7);
    CHECK_EQ(d.out[1].c, 5);
    CHECK_EQ(d.out[1].prst, 4);
  }
}

// Placement data.
static void test_place(const CV &cv) {
  Periph ph(cv);
  auto sites = pll::sites(cv);
  CHECK_EQ(sites.size(), size_t(6));
  // FPGA_CLK1_50 = PIN_V11 = GPIO(32,0).0 reaches FPLL(0,0) and (0,14) on CLKIN.0, (0,31) on CLKIN.2.
  auto ri = pll::ref_inputs(ph, CV::xy2pos(32, 0), 0);
  std::set<std::pair<int, int>> got;
  for (auto &r : ri)
    got.insert({int(CV::pos2y(r.fpll)), r.clkin});
  CHECK(got.count({14, 0}));
  CHECK(got.count({0, 0}));
  if (verbose)
    for (auto &r : ri)
      printf("V11 -> FPLL(%d,%d).CLKIN.%d\n", int(CV::pos2x(r.fpll)), int(CV::pos2y(r.fpll)), r.clkin);
  pos_t g;
  int z;
  CHECK(pll::ref_pad(ph, CV::xy2pos(0, 14), 0, g, z) && g == CV::xy2pos(32, 0) && z == 0);
  // Counter 7 of FPLL(0,14) -> CMUXVG(42,0).PLLIN.10, counter 5 -> CMUXHG(0,35).PLLIN.15 (fdtd2d).
  bool c7 = false, c5 = false;
  for (auto &o : pll::out_paths(ph, CV::xy2pos(0, 14))) {
    c7 |= o.c == 7 && o.bt == CV::CMUXVG && o.cmux == CV::xy2pos(42, 0) && o.pllin == 10;
    c5 |= o.c == 5 && o.bt == CV::CMUXHG && o.cmux == CV::xy2pos(0, 35) && o.pllin == 15;
  }
  CHECK(c7 && c5);
  CHECK_EQ(pll::counter_of(ph, CV::xy2pos(0, 14), CV::pnode(CV::CMUXHG, CV::xy2pos(0, 35), CV::PLLIN, -1, 15)), 5);
  // Feedback muxes: (0,14) -> CMUXVG(42,0) PLLMIN.0, (0,0) -> PLLMIN.2.
  pll::Feedback fb;
  CHECK(pll::feedback_mux(ph, CV::xy2pos(0, 14), fb) && fb.bt == CV::CMUXVG && fb.j == 0);
  CHECK(pll::feedback_mux(ph, CV::xy2pos(0, 0), fb) && fb.bt == CV::CMUXVG && fb.j == 2);
  for (pos_t s : sites) {
    pll::Path p = pll::feedback_route(cv, ph, s);
    if (verbose) {
      printf("feedback FPLL(%d,%d): %zu nodes ->%s\n", int(CV::pos2x(s)), int(CV::pos2y(s)), p.nodes.size(),
             p.sink ? CV::pn2s(p.sink).c_str() : " none");
      for (auto rn : p.nodes)
        printf("   %s\n", CV::rn2s(rn).c_str());
    }
  }
}

// From parameters to Quartus's bits: the PLL's request, the reference pin,
// the FPLL site, and the placement of its outputs (counter and clock buffer:
// the placer's choices) give the FPLL configuration of the reference
// bitstream bit for bit, with the reference-input, feedback, reset and
// clock-buffer input settings.
struct ClkBuf {
  block_type_t bt;
  int x, y, k;
};
static bool test_reference(const char *name, const std::string &rbf, const std::map<std::string, std::string> &params,
                           const char *pin, int fx, int fy, std::vector<int> counters, std::vector<ClkBuf> bufs) {
  if (!exists(rbf)) {
    printf("%s: %s not present, skipped\n", name, rbf.c_str());
    return false;
  }
  Device ref, mine;
  {
    std::ifstream f(rbf, std::ios::binary);
    std::string data((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    ref.cv().rbf_load(data.data(), uint32_t(data.size()));
  }
  CV &cv = mine.cv();
  cv.clear();
  Periph ph(cv);
  pos_t fpos = CV::xy2pos(fx, fy);
  pll::Request rq;
  CHECK_EQ(pll::parse_request(params, rq), std::string());
  pll::Config cfg;
  std::string e = pll::solve(rq, counters, cfg);
  CHECK_EQ(e, std::string());
  if (!e.empty())
    return false;
  const CV::pin_info_t *pi = cv.pin_find_name(pin);
  CHECK(pi != nullptr);
  pos_t gp = pi->pad & 0x3fff;
  int gz = int(pi->pad >> 14);
  cfg.clkin = -1;
  for (auto &r : pll::ref_inputs(ph, gp, gz))
    if (r.fpll == fpos)
      cfg.clkin = r.clkin;
  CHECK(cfg.clkin >= 0);
  auto errs = pll::encode(cv, fpos, cfg);
  CHECK(errs.empty());
  pll::Feedback fb;
  CHECK(pll::feedback_mux(ph, fpos, fb));
  CV::bmux_type_t fbm, testsyn, insel;
  CHECK(bmux_from_name(fb.mux, fbm) && bmux_from_name("TESTSYN_ENOUT_SELECT", testsyn) &&
        bmux_from_name("INPUT_SEL", insel));
  CHECK(set_bmux_text(cv, fb.bt, fb.cmux, fbm, -1, "PLL_MCNT0"));
  // Clock buffers: INPUT_SEL from the counter's dedicated input; CMUXHG
  // outputs also get TESTSYN_ENOUT_SELECT = PRE_SYNENB (every CMUXHG buffer
  // in both references, docs/pll.md).
  for (size_t i = 0; i < bufs.size(); i++) {
    const ClkBuf &b = bufs[i];
    pos_t bp = CV::xy2pos(b.x, b.y);
    int n = -1;
    for (auto &o : pll::out_paths(ph, fpos))
      if (o.c == cfg.out[i].c && o.bt == b.bt && o.cmux == bp)
        n = o.pllin;
    CHECK(n >= 0);
    int v = Periph::cmux_value(b.bt, b.k, CV::CMUX_PLLIN, n);
    CHECK(v >= 0);
    cv.bmux_r_set(b.bt, bp, insel, b.k, uint64_t(v));
    if (b.bt == CV::CMUXHG)
      CHECK(set_bmux_text(cv, b.bt, bp, testsyn, b.k, "PRE_SYNENB"));
  }
  // (1) Every FPLL block, bit for bit.
  std::vector<std::pair<int, pos_t>> keys;
  for (pos_t s : pll::sites(cv))
    keys.push_back({int(CV::FPLL), s});
  auto diffs = block_bit_diffs(ref.cv(), cv, keys);
  CHECK_EQ(diffs.size(), size_t(0));
  for (auto &d : diffs)
    fprintf(stderr, "%s: FPLL(%d,%d) bit %s %u %u differs (want %d)\n", name, int(CV::pos2x(d.first.second)),
            int(CV::pos2y(d.first.second)), d.second.pram ? "pram" : "cram", d.second.a, d.second.b, d.second.value);
  // (2) The clock-mux settings that belong to the PLL.
  auto same = [&](block_type_t bt, pos_t p, CV::bmux_type_t m, int idx, const char *what) {
    CV::bmux_setting_t a, b;
    bool ok = ref.cv().bmux_get(bt, p, m, idx, a) && cv.bmux_get(bt, p, m, idx, b) && a.s == b.s && a.r == b.r;
    if (!ok)
      fprintf(stderr, "%s: %s differs\n", name, what);
    CHECK(ok);
    return ok;
  };
  same(fb.bt, fb.cmux, fbm, 0, fb.mux.c_str());
  for (auto &b : bufs) {
    same(b.bt, CV::xy2pos(b.x, b.y), insel, b.k, "clock buffer INPUT_SEL");
    if (b.bt == CV::CMUXHG)
      same(b.bt, CV::xy2pos(b.x, b.y), testsyn, b.k, "clock buffer TESTSYN_ENOUT_SELECT");
  }
  // (3) The NRESET0 inverter.
  rnode_t nr = cv.pnode_to_rnode(CV::pnode(CV::FPLL, fpos, CV::NRESET0, -1, -1));
  bool inv_ref = false, inv_mine = false;
  for (auto &i : ref.cv().inv_get())
    if (i.node == nr)
      inv_ref = i.value;
  for (auto &i : cv.inv_get())
    if (i.node == nr)
      inv_mine = i.value;
  CHECK(inv_ref && inv_mine);
  // (4) Feedback route: Quartus's path from its root to the FPLL, against
  // the root and sink feedback_route() computes (the nodes between are the
  // router's choice).
  pll::Path fp = pll::feedback_route(cv, ph, fpos);
  CHECK(!fp.nodes.empty());
  std::map<rnode_t, rnode_t> par;
  for (auto &l : ref.cv().route_all_active_links())
    par[l.second] = l.first;
  std::vector<rnode_t> qpath;
  for (port_type_t pt : {CV::FBCLK_IN_L0, CV::FBCLK_IN_R0}) {
    rnode_t s = cv.pnode_to_rnode(CV::pnode(CV::FPLL, fpos, pt, -1, -1));
    if (s && par.count(s)) {
      for (rnode_t r = s; r; r = par.count(r) ? par[r] : 0)
        qpath.insert(qpath.begin(), r);
      CHECK_EQ(fp.sink, CV::pnode(CV::FPLL, fpos, pt, -1, -1));
    }
  }
  CHECK(!qpath.empty());
  if (!qpath.empty() && !fp.nodes.empty()) {
    CHECK_EQ(qpath.front(), fp.nodes.front());
    CHECK_EQ(qpath.back(), fp.nodes.back());
  }
  // Report.
  printf("%s: %s\n", name, pll::describe(cfg).c_str());
  printf("%s: FPLL bits identical: %s; feedback root %s, sink %s (Quartus: %zu nodes, ours %zu)\n", name,
         diffs.empty() ? "yes" : "NO", CV::rn2s(fp.nodes.empty() ? 0 : fp.nodes.front()).c_str(),
         fp.sink ? CV::pn2s(fp.sink).c_str() : "-", qpath.size(), fp.nodes.size());
  std::map<std::string, int> prov;
  for (auto &s : pll::settings(cfg)) {
    prov[pll::provenance(s.mux)]++;
    if (verbose)
      printf("  %-34s %3s %-12s %s\n", s.mux.c_str(), s.midx >= 0 ? std::to_string(s.midx).c_str() : "-",
             s.value.c_str(), pll::provenance(s.mux));
  }
  printf("%s: non-default FPLL settings: %d computed, %d fitted, %d copied; plus FPLL(0,73).PL_AUX_BG_POWERDOWN "
         "(copied), NRESET0 inverter, %s (computed from the site)\n",
         name, prov["computed"], prov["fitted"], prov["copied"], fb.mux.c_str());
  return true;
}

int main(int argc, char **argv) {
  verbose = argc > 1 && std::string(argv[1]) == "-v";
  test_parse();
  test_solver();
  {
    Device dev;
    test_defaults(dev.cv());
    test_place(dev.cv());
  }
  // fdtd2d: FPLL(0,14); outclk0 on C7 -> CMUXVG(42,0) output 2, outclk1 on C5 -> CMUXHG(0,35) output 3.
  test_reference("fdtd2d", base_rbf(), fdtd2d_params(), "V11", 0, 14, {7, 5},
                 {{CV::CMUXVG, 42, 0, 2}, {CV::CMUXHG, 0, 35, 3}});
  // ddr_test: FPLL(0,0); outclk0 on C5 -> CMUXVG(42,0) output 2.
  test_reference("ddr_test", ddr_rbf(), ddr_params(), "V11", 0, 0, {5}, {{CV::CMUXVG, 42, 0, 2}});
  return check_result("pll");
}
