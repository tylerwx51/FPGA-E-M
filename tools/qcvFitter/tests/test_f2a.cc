// Work package F2a tests (docs/flow.md 8).
//
//   test_f2a                          unit checks that need no design
//   test_f2a drc-negative <root>      passing builds of the block designs
//                                     (<root>/<design>/out/<design>.*, <root>/<design>/syn/<design>.json,
//                                     from tests/f2a/e2e_blocks.sh) corrupted on purpose once per new
//                                     rule: each corruption must make its rule fail, and the clean
//                                     files pass every rule
#include "check.h"
#include "asm/asm.h"
#include "asm/devextra.h"
#include "asm/periph.h"
#include "blocks/pll/pll.h"
#include "blocks/pll/pll_place.h"
#include "device/device.h"
#include "flow/drc_gate.h"
#include "flow/padpack.h"
#include "flow/physmap.h"
#include "formats/route.h"
#include "netlist/netlist.h"
#include "physnet.h"
#include "util/text.h"

#include <cstdio>
#include <cstring>
#include <set>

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

// One passing build of a block design.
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
  // The design's .qsf: the build report names it.
  std::string rep = read_file(root + "/" + name + "/out/report.txt");
  for (auto &l : split(rep, '\n'))
    if (l.rfind("qsf ", 0) == 0)
      b.qsf = read_qsf(std::string(l.substr(4)));
  return b;
}

// The pad (pos, z) of a .qsf location.
bool pad_of(const CV &cv, const Qsf &q, const std::string &port, pos_t &pos, int &z) {
  std::string loc = q.location(port);
  if (loc.rfind("PIN_", 0) == 0)
    loc = loc.substr(4);
  const CV::pin_info_t *pi = cv.pin_find_name(loc);
  if (!pi)
    return false;
  pos = pi->pad & 0x3fff;
  z = int(pi->pad >> 14);
  return true;
}

} // namespace

static int unit() {
  // The pad keys copied from Quartus's fdtd2d pads (unfit of base.rbf).
  bool od = false, oreg = false;
  for (auto &k : flow::open_drain_pad_keys())
    od |= k.first == "x.io.USE_OPEN_DRAIN" && k.second == "1";
  for (auto &k : flow::oreg_pad_keys())
    oreg |= k.first == "x.dqs.OUTREG_OUTPUT_SEL" && k.second == "SEL_SDR";
  CHECK(od);
  CHECK(oreg);
  CHECK(flow::is_feedback_net(flow::feedback_net_name("u_pll")));
  CHECK(!flow::is_feedback_net("u_pll"));
  // FPGA_CLK1_50 (V11) reaches FPLL(0,14) on CLKIN.0, which has a feedback path.
  Device dev;
  Periph PH(dev.cv());
  const CV::pin_info_t *pi = dev.cv().pin_find_name("V11");
  CHECK(pi);
  bool found = false;
  for (auto &r : pll::ref_inputs(PH, pi->pad & 0x3fff, int(pi->pad >> 14)))
    if (CV::pos2x(r.fpll) == 0 && CV::pos2y(r.fpll) == 14 && r.clkin == 0)
      found = !pll::feedback_route(dev.cv(), PH, r.fpll).nodes.empty();
  CHECK(found);
  return check_result("test_f2a");
}

static int drc_negative(const std::string &root) {
  Device dev;
  auto run = [&](const Build &b, const std::vector<uint8_t> &rbf, const Qsf *q = nullptr, const Netlist *nl = nullptr) {
    flow::DrcInput in;
    in.rbf = rbf;
    in.qsf = q ? q : &b.qsf;
    in.netlist = nl ? nl : &b.nl;
    in.route = &b.rt;
    in.sta_text = b.sta;
    return flow::run_drc(dev, in);
  };
  int ncase = 0, caught = 0;
  auto expect = [&](const char *what, const char *rule, const std::vector<flow::DrcRule> &r) {
    ncase++;
    bool ok = rule_failed(r, rule);
    caught += ok;
    printf("%-66s rule %-3s %s (failed: %s)\n", what, rule, ok ? "caught" : "MISSED", failed_rules(r).c_str());
    CHECK(ok);
  };
  std::map<std::string, Build> B;
  for (const char *n : {"blk_ram", "blk_pll", "blk_od", "blk_mul"}) {
    B[n] = load(root, n);
    auto r = run(B[n], B[n].rbf);
    printf("clean %-8s: failed rules %s\n", n, failed_rules(r).c_str());
    CHECK(failed_rules(r) == "none");
  }
  Device clean;
  clean.cv().clear();
  auto def_of = [&](block_type_t bt, pos_t pos, CV::bmux_type_t m, int i, CV::bmux_setting_t &s) {
    return clean.cv().bmux_get(bt, pos, m, i, s);
  };
  Device work;
  CV &cv = work.cv();
  Periph PH(cv);
  auto loaded = [&](const Build &b) { cv.rbf_load(b.rbf.data(), uint32_t(b.rbf.size())); };

  // ---- D8: the I/O register (blk_pll, HDMI_TX_DE has FAST_OUTPUT_REGISTER ON) ----
  {
    const Build &b = B["blk_pll"];
    loaded(b);
    pos_t pos, dq;
    int z, idx;
    CV::bmux_type_t m;
    CV::bmux_setting_t d;
    bool ok = pad_of(cv, b.qsf, "HDMI_TX_DE", pos, z) && PH.dqs16_slot(pos, z, dq, idx) &&
              bmux_from_name("OUTREG_OUTPUT_SEL", m) && def_of(CV::DQS16, dq, m, idx, d) &&
              cv.bmux_m_set(CV::DQS16, dq, m, idx, CV::bmux_type_t(d.s));
    CHECK(ok);
    expect("D8 the HDMI_TX_DE pad loses its output register (DQS16 default)", "D8", run(b, save_rbf(cv)));
    // The clean bitstream against a .qsf without FAST_OUTPUT_REGISTER.
    std::string txt = read_file(b.qsf.file), cut;
    for (auto &l : split(txt, '\n'))
      if (std::string(l).find("FAST_OUTPUT_REGISTER") == std::string::npos)
        cut += std::string(l) + "\n";
    Qsf q2 = parse_qsf(cut, b.qsf.file);
    expect("D8 an I/O register the .qsf does not ask for", "D8", run(b, b.rbf, &q2));
  }
  // ---- D8: open drain (blk_od) ------------------------------------------------
  {
    const Build &b = B["blk_od"];
    loaded(b);
    pos_t pos;
    int z;
    CV::bmux_type_t m;
    bool ok = pad_of(cv, b.qsf, "HDMI_I2C_SDA", pos, z) && bmux_from_name("USE_OPEN_DRAIN", m) &&
              cv.bmux_b_set(CV::GPIO, pos, m, z, false);
    CHECK(ok);
    expect("D8 HDMI_I2C_SDA no longer open drain (push-pull)", "D8", run(b, save_rbf(cv)));
    loaded(b);
    rnode_t rn = pad_of(cv, b.qsf, "HDMI_I2C_SCL", pos, z)
                     ? cv.pnode_to_rnode(PH.fabric_port(CV::pnode(CV::GPIO, pos, CV::DATAOUT, z, 0)))
                     : 0;
    CHECK(rn && cv.inv_set(rn, false));
    expect("D8 HDMI_I2C_SCL's DATAOUT inverter cleared (drives low when idle)", "D8", run(b, save_rbf(cv)));
  }
  // ---- D12: blocks decode into cells, as many as the netlist has (blk_ram) ----
  {
    const Build &b = B["blk_ram"];
    loaded(b);
    // A setting outside the M10K model on the first used M10K.
    pos_t m10k = 0;
    bool have = false;
    for (const auto &n : b.rt.nets)
      for (const auto &p : n.pins)
        if (p.bt == CV::M10K && !have) {
          m10k = CV::xy2pos(p.x, p.y);
          have = true;
        }
    CHECK(have);
    bool set = false;
    for (const char *name : {"A_ADDCLR_EN", "B_OUTCLR_EN", "BIST_MODE", "PR_EN"}) {
      CV::bmux_type_t m;
      CV::bmux_setting_t s;
      if (set || !bmux_from_name(name, m) || !cv.bmux_get(CV::M10K, m10k, m, 0, s) || s.type != CV::MT_BOOL)
        continue;
      set = cv.bmux_b_set(CV::M10K, m10k, m, 0, !s.s);
      if (set)
        printf("  (flipped M10K %s)\n", name);
    }
    CHECK(set);
    expect("D12 an M10K setting outside the model (block stays opaque)", "D12", run(b, save_rbf(cv)));
    expect("D12 the bitstream's blocks against another netlist (blk_mul's)", "D12",
           run(b, b.rbf, nullptr, &B["blk_mul"].nl));
  }
  // ---- D13: an M10K clock off the global network (blk_ram) ---------------------
  {
    const Build &b = B["blk_ram"];
    loaded(b);
    qfit::PhysNetlist pn;
    pn.extract(cv);
    bool done = false;
    for (const auto &n : b.rt.nets)
      for (const auto &p : n.pins) {
        if (done || p.bt != CV::M10K || p.port.pt != CV::CLKIN)
          continue;
        rnode_t r = cv.pnode_to_rnode(p.pnode());
        for (rnode_t s : rnode_sources_of(cv, r))
          if (!pn.wire_net.count(s) && try_link(cv, s, r)) {
            done = true;
            break;
          }
      }
    CHECK(done);
    expect("D13 an M10K clock input re-pointed off the clock network", "D13", run(b, save_rbf(cv)));
  }
  // ---- D14: the PLL (blk_pll) --------------------------------------------------
  {
    const Build &b = B["blk_pll"];
    pos_t fpll = 0;
    for (pos_t p : pll::sites(cv)) {
      loaded(b);
      pll::Config c;
      std::string why;
      if (pll::decode(cv, p, 50.0, c, why) && !c.out.empty())
        fpll = p;
    }
    CHECK(fpll != 0);
    loaded(b);
    CV::bmux_type_t m;
    CV::bmux_setting_t s;
    bool ok = bmux_from_name("M_CNT_HI_DIV_SETTING", m) && cv.bmux_get(CV::FPLL, fpll, m, 0, s);
    if (ok && s.type == CV::MT_NUM)
      ok = cv.bmux_n_set(CV::FPLL, fpll, m, 0, uint32_t(s.s + 1));
    else if (ok && s.type == CV::MT_RAM) {
      std::vector<uint8_t> r = s.r;
      r[0] = uint8_t(r[0] + 1);
      ok = cv.bmux_r_set(CV::FPLL, fpll, m, 0, r);
    } else
      ok = false;
    printf("  (M_CNT_HI_DIV_SETTING type %d, %s)\n", ok ? int(s.type) : -1, ok ? "incremented" : "not set");
    CHECK(ok);
    expect("D14 the feedback divider M changed (another VCO frequency)", "D14", run(b, save_rbf(cv)));
    // A counter a clock mux takes, disabled.
    loaded(b);
    pll::Config c;
    std::string why;
    CHECK(pll::decode(cv, fpll, 50.0, c, why));
    bool off = false;
    if (!c.out.empty()) {
      std::string name = "C" + std::to_string(c.out[0].c) + "_COUT_EN";
      if (bmux_from_name(name, m))
        off = cv.bmux_b_set(CV::FPLL, fpll, m, -1, false) || cv.bmux_b_set(CV::FPLL, fpll, m, 0, false);
    }
    CHECK(off);
    expect("D14 the counter of output 0 disabled (its clock mux takes it)", "D14", run(b, save_rbf(cv)));
  }
  printf("drc negative tests (F2a rules): %d of %d corruptions caught by their rule\n", caught, ncase);
  return check_result("test_f2a drc-negative");
}

// Development: what a routing node is (block port, its sources, what it drives).
static int node(const char *name) {
  Device dev;
  const CV &cv = dev.cv();
  rnode_t rn;
  if (!parse_rnode(name, rn)) {
    printf("not a node name\n");
    return 1;
  }
  pnode_t p = cv.rnode_to_pnode(rn);
  printf("%s: port %s\n", rnode_name(rn).c_str(), p ? CV::pn2s(p).c_str() : "-");
  for (rnode_t s : rnode_sources_of(cv, rn)) {
    pnode_t q = cv.rnode_to_pnode(s);
    printf("  source %s%s\n", rnode_name(s).c_str(), q ? (" = " + CV::pn2s(q)).c_str() : "");
  }
  return 0;
}

int main(int argc, char **argv) {
  if (argc == 3 && !strcmp(argv[1], "node"))
    return node(argv[2]);
  if (argc == 3 && !strcmp(argv[1], "drc-negative"))
    return drc_negative(argv[2]);
  return unit();
}
