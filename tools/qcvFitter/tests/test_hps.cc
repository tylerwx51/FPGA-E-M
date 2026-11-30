// H1/H2: the soc_system port map, the shell image format, and both against
// the two reference bitstreams (hw/fdtd2d's base.rbf and ddr_test's H.rbf):
//   - every stub port bit maps to a routing node (or a DDR pin of the shell);
//   - the decoded connectivity of each design agrees with the map (every HPS
//     input routed or tied as the map says, nothing else reaching the HPS);
//   - a design holding only the soc_system cell and the shell assembles to
//     the reference's tie-off inverters and HPS_CLOCKS settings (generated,
//     not copied: neither the shell nor a side file carries them).
//
//   test_hps [-v]
//
// Without the bitstreams (QCV_BASE_RBF, QCV_DDR_RBF override the paths) the
// bitstream parts are skipped.
#include "check.h"
#include "asm/asm.h"
#include "asm/lnetlist.h"
#include "asm/unfit.h"
#include "blocks/hps/hps_hooks.h"
#include "blocks/hps/hps_map.h"
#include "blocks/hps/sha256.h"
#include "blocks/hps/shell.h"
#include "netlist/netlist.h"
#include "util/text.h"

#include <cstdlib>
#include <fstream>
#include <map>
#include <set>

using namespace qcv;
using namespace qcv::hps;

static bool verbose = false;
static const std::string kMain = "/home/tyler/.t3/projects/fpga-cpu/";

static bool exists(const std::string &f) { return std::ifstream(f).good(); }
static std::string env_or(const char *e, const std::string &d) {
  const char *v = getenv(e);
  return v ? v : d;
}
static std::string base_rbf() { return env_or("QCV_BASE_RBF", kMain + "hw/fdtd2d/build/qfit-base/base.rbf"); }
static std::string ddr_rbf() {
  std::string e = env_or("QCV_DDR_RBF", "");
  if (!e.empty())
    return e;
  for (const char *p : {"/tmp/qcv/g3check/rbf/H.rbf", "/tmp/g3work/rbf/H.rbf"})
    if (exists(p))
      return p;
  return "/tmp/qcv/g3check/rbf/H.rbf";
}

static void test_sha() {
  CHECK_EQ(sha256_hex("abc"), std::string("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"));
  CHECK_EQ(sha256_hex(""), std::string("e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"));
  std::string m(1000, 'a');
  CHECK_EQ(sha256_hex(m), std::string("41edece42d63e8d9bf515a9ba6932e1c20cbc9f5a5d134645adb5db1b9737ea3"));
}

// Every stub port bit has its physical end; every pnode is a real block port
// with a routing node; no pnode serves two purposes.
static void test_map(const CV &cv) {
  const PortMap &M = port_map();
  std::map<std::string, std::set<int>> have;
  std::set<pnode_t> used;
  size_t bits = 0, nodes = 0;
  for (auto &c : M.in) {
    have[c.port].insert(c.bit);
    rnode_t rn = cv.pnode_to_rnode(c.pn);
    CHECK(rn != 0);
    CHECK(cv.rnode_to_pnode(rn) == c.pn);
    CHECK(used.insert(c.pn).second);
    nodes++;
  }
  for (auto &c : M.out) {
    have[c.port].insert(c.bit);
    rnode_t rn = cv.pnode_to_rnode(c.pn);
    CHECK(rn != 0);
    CHECK(used.insert(c.pn).second);
    nodes++;
  }
  for (auto &t : M.ties) {
    rnode_t rn = cv.pnode_to_rnode(t.pn);
    CHECK(rn != 0);
    CHECK(used.insert(t.pn).second);
  }
  // h2f_reset: a dedicated output with clock-mux destinations.
  auto dests = cv.p2p_from(M.h2f_reset_src);
  CHECK(!dests.empty());
  have["h2f_reset_reset_n"].insert(0);
  have["reset_reset_n"].insert(0); // not connected in the generated soc_system.v
  std::vector<std::string> errs;
  auto pins = shell_pins(cv, "", errs);
  CHECK(errs.empty());
  for (auto &p : pins)
    if (p.port != "-") {
      auto [b, bit] = split_bit_name(p.port);
      have[b].insert(bit);
    }
  for (auto &sp : stub_ports()) {
    bits += size_t(sp.width);
    CHECK_EQ(have[sp.name].size(), size_t(sp.width));
    if (have[sp.name].size() != size_t(sp.width))
      fprintf(stderr, "  port %s: %zu of %d bits mapped\n", sp.name.c_str(), have[sp.name].size(), sp.width);
  }
  CHECK_EQ(pins.size(), size_t(74));
  printf("map: %zu stub port bits; %zu fabric connections (%zu inputs, %zu outputs) on routing nodes, h2f_reset on "
         "%zu clock-mux inputs, %zu DDR pins (+2 reference), %zu constant ties\n",
         bits, nodes, M.in.size(), M.out.size(), dests.size(), pins.size() - 2, M.ties.size());
}

// RIGHT_CLOCK_SEL[0] bit 0 and the inverter Mistral lists on GOUT.51.80.45 are one CRAM bit.
static void test_clock_sel_bit(CV &cv) {
  cv.clear();
  rnode_t g;
  CHECK(parse_rnode("GOUT.51.80.45", g));
  auto inv_of = [&](bool &def) {
    for (auto &i : cv.inv_get())
      if (i.node == g) {
        def = i.def;
        return int(i.value);
      }
    return -1;
  };
  bool def = false;
  CHECK_EQ(inv_of(def), 1);
  CHECK(def);
  CHECK(cv.bmux_r_set(CV::HPS_CLOCKS, CV::xy2pos(CLOCKS_X, CLOCKS_Y), CV::RIGHT_CLOCK_SEL, 0, uint64_t(2)));
  CHECK_EQ(inv_of(def), 0);
  CHECK(!def);
  cv.clear();
}

static void test_shell_text(const CV &cv) {
  Shell s;
  std::vector<std::string> errs;
  s.pins = shell_pins(cv, "", errs);
  s.gpio.push_back(CV::xy2pos(89, 44));
  s.whole.push_back({CV::DLL, CV::xy2pos(89, 81)});
  s.has_oram = true;
  for (int i = 0; i < 32; i++)
    s.oram[i] = uint64_t(i) * 0x101;
  s.muxes.push_back(ShellMux{CV::DLL, CV::xy2pos(89, 81), CV::DLL_INPUT, -1, "TB_PLL1"});
  rnode_t rn;
  CHECK(parse_rnode("GOUT.51.61.5", rn));
  s.invs.push_back({rn, true});
  s.raw.push_back(RawBit{true, 3, 17, true});
  s.prov.push_back({"source", "x.rbf sha256 00"});
  std::string t = write_shell(s);
  Shell b = parse_shell(t, "t");
  CHECK_EQ(write_shell(b), t);
  CHECK_EQ(b.key(), s.key());
  CHECK_EQ(b.prov_sha("source"), std::string("00"));
  // Provenance is not in the key; configuration is.
  Shell c = b;
  c.prov.clear();
  CHECK_EQ(c.key(), s.key());
  c.invs[0].second = false;
  CHECK(c.key() != s.key());
  // An edited file no longer matches its key.
  std::string edited = t;
  size_t p = edited.find("inv GOUT.51.61.5 1");
  CHECK(p != std::string::npos);
  edited[p + 17] = '0';
  CHECK_THROWS(parse_shell(edited, "edited"));
  CHECK_EQ(memory_port_of("HPS_DDR3_DQ[7]"), std::string("memory_mem_dq[7]"));
  CHECK_EQ(memory_port_of("HPS_DDR3_CK_N"), std::string("memory_mem_ck_n[0]"));
  CHECK_EQ(memory_port_of("HPS_DDR3_RZQ"), std::string("memory_oct_rzqin[0]"));
  CHECK_EQ(memory_port_of("HPS_DDR3_ADDR[15]"), std::string(""));
}

// Status of each stub input bit in one design: 'r' routed, '0'/'1' tied.
using Status = std::map<std::string, char>;

static Status test_design(const std::string &rbf, const std::string &pin, const char *name, std::string &shell_key) {
  Status st;
  Device dev;
  CV &cv = dev.cv();
  std::string data = read_file(rbf);
  cv.rbf_load(data.data(), uint32_t(data.size()));
  UnfitOptions uo;
  uo.pin_file = pin;
  uo.bits_ref = "x.bits";
  uo.verify = false;
  UnfitResult r = unfit(cv, uo);
  CHECK(!r.shell.empty());
  if (r.shell.empty()) {
    for (auto &n : r.stats.notes)
      fprintf(stderr, "  %s\n", n.c_str());
    return st;
  }
  Shell shell = parse_shell(r.shell, name);
  shell_key = shell.key();
  Netlist nl = read_yosys_json_buffer(r.json.data(), r.json.size(), name);
  int32_t cell = nl.find_cell("u_soc");
  CHECK(cell >= 0);
  if (cell < 0)
    return st;
  // The cell's ports are the stub's (names, widths, directions).
  std::map<std::string, std::pair<int, PinDir>> ports;
  for (uint32_t i = nl.cells[size_t(cell)].pin_begin; i < nl.cells[size_t(cell)].pin_end; i++) {
    const Pin &p = nl.pins[i];
    auto &e = ports[nl.port_names[p.port]];
    e.first = std::max(e.first, int(p.bit) + 1);
    e.second = p.dir;
  }
  CHECK_EQ(ports.size(), stub_ports().size());
  for (auto &sp : stub_ports()) {
    auto it = ports.find(sp.name);
    CHECK(it != ports.end());
    if (it == ports.end())
      continue;
    CHECK_EQ(it->second.first, sp.width);
    PinDir want = sp.dir == 0 ? PinDir::IN : sp.dir == 1 ? PinDir::OUT : PinDir::INOUT;
    if (it->second.second != want)
      fprintf(stderr, "  %s: port %s direction differs\n", name, sp.name.c_str());
    CHECK(it->second.second == want);
  }
  // Routing: pins per net, roots.
  std::map<std::string, std::set<pnode_t>> pins_of;
  std::map<rnode_t, std::string> root_of;
  std::set<pnode_t> hps_pins;
  for (auto &rn : r.route.nets) {
    for (auto &p : rn.pins) {
      pins_of[rn.name].insert(p.pnode());
      if (is_hps_block(p.bt))
        hps_pins.insert(p.pnode());
    }
    for (size_t i = 0; i < rn.nodes.size(); i++)
      if (rn.parent[i] < 0)
        root_of[rn.nodes[i].rnode()] = rn.name;
  }
  std::map<rnode_t, bool> inv;
  for (auto &i : cv.inv_get())
    inv[i.node] = i.value;
  const PortMap &M = port_map();
  std::set<pnode_t> mapped_in;
  size_t routed = 0, tied0 = 0, tied1 = 0, outs = 0, bad = 0;
  for (auto &c : M.in) {
    mapped_in.insert(c.pn);
    int32_t n = nl.pin_net(uint32_t(cell), c.port, c.bit);
    std::string key = c.port + "[" + std::to_string(c.bit) + "]";
    bool tied = n == NET_CONST0 || n == NET_CONST1;
    char s = tied ? char('0' + n) : 'r';
    if (st.count(key) && st[key] != s)
      bad++;
    st[key] = s;
    rnode_t rn = cv.pnode_to_rnode(c.pn);
    if (tied) {
      // Unrouted, inverter = !value.
      bool ok = !hps_pins.count(c.pn) && inv[rn] == (n == NET_CONST0);
      bad += !ok;
      if (!ok)
        fprintf(stderr, "  %s: %s tied to %d but %s\n", name, key.c_str(), n, pn_text(c.pn).c_str());
      (n == NET_CONST0 ? tied0 : tied1)++;
    } else {
      bool ok = pins_of[nl.nets[size_t(n)].name].count(c.pn) && !inv[rn];
      bad += !ok;
      if (!ok)
        fprintf(stderr, "  %s: %s (%s) not routed to %s\n", name, key.c_str(), nl.nets[size_t(n)].name.c_str(),
                pn_text(c.pn).c_str());
      routed++;
    }
  }
  for (auto &t : M.ties) {
    bool ok = !hps_pins.count(t.pn) && inv[cv.pnode_to_rnode(t.pn)] == !t.value;
    bad += !ok;
    if (!ok)
      fprintf(stderr, "  %s: tie %s\n", name, pn_text(t.pn).c_str());
  }
  for (pnode_t p : hps_pins)
    if (!mapped_in.count(p)) {
      bad++;
      fprintf(stderr, "  %s: HPS input %s is routed but not in the map\n", name, pn_text(p).c_str());
    }
  for (auto &c : M.out) {
    auto it = root_of.find(cv.pnode_to_rnode(c.pn));
    if (it == root_of.end())
      continue;
    outs++;
    int32_t n = nl.pin_net(uint32_t(cell), c.port, c.bit);
    int32_t routed_net = nl.find_net(it->second);
    bool ok;
    if (!c.inv)
      ok = routed_net == n;
    else {
      const Net &N = nl.nets[size_t(routed_net)];
      ok = N.dkind == DriverKind::CELL && nl.cells[nl.pins[size_t(N.driver)].cell].kind == CellKind::NOT &&
           nl.pin_net(nl.pins[size_t(N.driver)].cell, "A") == n;
    }
    bad += !ok;
    if (!ok)
      fprintf(stderr, "  %s: output %s[%d] is not what %s carries\n", name, c.port.c_str(), c.bit, pn_text(c.pn).c_str());
  }
  // Every HPS output port that leaves into the fabric is a mapped one (or h2f_reset).
  std::set<pnode_t> mapped_out;
  for (auto &c : M.out)
    mapped_out.insert(c.pn);
  for (auto &e : root_of) {
    pnode_t p = cv.rnode_to_pnode(e.first);
    if (p && is_hps_block(CV::pn2bt(p)) && !mapped_out.count(p)) {
      bad++;
      fprintf(stderr, "  %s: HPS output %s used but not in the map\n", name, pn_text(p).c_str());
    }
  }
  int32_t h2f = nl.pin_net(uint32_t(cell), "h2f_reset_reset_n", 0);
  bool h2f_used = h2f >= NET_FIRST_REAL && !pins_of[nl.nets[size_t(h2f)].name].empty();
  CHECK_EQ(bad, size_t(0));
  printf("%s: soc_system inputs: %zu bits routed, %zu tied 0, %zu tied 1; %zu output bits used; h2f_reset %s; "
         "map disagreements %zu; shell %s\n",
         name, routed, tied0, tied1, outs, h2f_used ? "used" : "unused", bad, shell_key.c_str());
  if (verbose)
    for (auto &e : st)
      if (e.second != 'r')
        printf("  %s tied %c\n", e.first.c_str(), e.second);

  // ---- assemble only the soc_system cell and the shell ---------------------------
  LNetlist L;
  L.top = "stripped";
  LNetlist::Cell sc;
  sc.name = "u_soc";
  sc.type = "soc_system";
  RouteFile rt;
  std::vector<int32_t> rt_net;
  for (auto &sp : stub_ports())
    for (int b = 0; b < sp.width; b++) {
      std::string bn = sp.name + "[" + std::to_string(b) + "]";
      int32_t n = nl.pin_net(uint32_t(cell), sp.name, b);
      int32_t m;
      if (sp.dir == 0 && (n == NET_CONST0 || n == NET_CONST1))
        m = n;
      else {
        m = L.add_net("p_" + bn);
        L.port_bit("p_" + sp.name, sp.dir == 0 ? 0 : sp.dir == 1 ? 1 : 2, b, m);
        // Routed inputs keep their pin lines (no routing nodes); h2f_reset its clock-mux input.
        const std::string &orig = n >= 0 ? nl.nets[size_t(n)].name : std::string();
        if ((sp.dir == 0 || sp.name == "h2f_reset_reset_n") && pins_of.count(orig)) {
          RoutedNet rn;
          rn.name = "p_" + bn;
          std::set<pnode_t> mine; // this port bit's HPS ports (one net may serve several stub bits)
          for (auto &c : M.in)
            if (c.port == sp.name && c.bit == b)
              mine.insert(c.pn);
          for (pnode_t p : pins_of[orig])
            if (mine.count(p) || (sp.name == "h2f_reset_reset_n" && CV::pn2pt(p) == CV::PLLIN))
              rn.pins.push_back(PortNode::from(p));
          rt.nets.push_back(rn);
          rt_net.push_back(m);
        }
      }
      sc.conn(sp.name, m, sp.dir == 1, b);
    }
  for (auto &p : sc.ports)
    if (find_stub_port(p.name)->dir == 2)
      p.inout = true;
  L.cells.push_back(sc);
  L.finalize_port_names();
  for (size_t i = 0; i < rt.nets.size(); i++) // port nets are renamed as the reader names them
    rt.nets[i].name = L.net_names[size_t(rt_net[i])];
  std::string json = L.to_json();
  Netlist snl = read_yosys_json_buffer(json.data(), json.size(), "stripped");
  PackedNetlist pk;
  pk.blocks.push_back(prepack_block("u_soc"));
  PlaceFile pl;
  Placement P;
  P.obj = "u_soc";
  P.placed = true;
  P.site = fixed_site();
  pl.objs.push_back(P);
  for (Header *h : {&pk.header, &pl.header, &rt.header})
    h->netlist = fmt_hex64(snl.hash);
  pk.header.meta.push_back({"shell-key", shell.key()});
  Device out;
  AsmOptions ao;
  ao.shell_text = r.shell;
  AsmResult ar = assemble(out.cv(), snl, pk, pl, rt, nullptr, ao);
  for (auto &e : ar.errors)
    fprintf(stderr, "  %s stripped asm: %s\n", name, e.c_str());
  CHECK(ar.errors.empty());
  // HPS inverters and HPS_CLOCKS settings equal the reference.
  std::map<rnode_t, std::pair<bool, bool>> ref, got;
  for (auto &i : cv.inv_get()) {
    pnode_t p = cv.rnode_to_pnode(i.node);
    if (p && is_hps_block(CV::pn2bt(p)))
      ref[i.node] = {i.value, i.def};
  }
  for (auto &i : out.cv().inv_get()) {
    pnode_t p = out.cv().rnode_to_pnode(i.node);
    if (p && is_hps_block(CV::pn2bt(p)))
      got[i.node] = {i.value, i.def};
  }
  size_t inv_diff = 0, nondef = 0, generated = 0;
  Membership mem(out.cv(), shell);
  for (auto &e : ref) {
    if (got[e.first].first != e.second.first) {
      inv_diff++;
      fprintf(stderr, "  %s stripped: inverter %s differs\n", name, rnode_name(e.first).c_str());
    }
    if (!e.second.second) {
      nondef++;
      generated += !mem.node(e.first);
    }
  }
  size_t clk_diff = 0;
  std::string clk_vals;
  for (CV::bmux_type_t mx : {CV::RIGHT_CLOCK_SEL, CV::TOP_CLOCK_SEL})
    for (int k = 0; k < 9; k++) {
      CV::bmux_setting_t a, b;
      cv.bmux_get(CV::HPS_CLOCKS, CV::xy2pos(CLOCKS_X, CLOCKS_Y), mx, k, a);
      out.cv().bmux_get(CV::HPS_CLOCKS, CV::xy2pos(CLOCKS_X, CLOCKS_Y), mx, k, b);
      clk_diff += a.r != b.r;
      if (mx == CV::RIGHT_CLOCK_SEL && k == 0)
        clk_vals = std::to_string(a.r.empty() ? -1 : a.r[0]) + "/" + std::to_string(b.r.empty() ? -1 : b.r[0]);
    }
  CHECK_EQ(inv_diff, size_t(0));
  CHECK_EQ(clk_diff, size_t(0));
  size_t sd = 0;
  shell_diff(out.cv(), shell, 10, sd);
  CHECK_EQ(sd, size_t(0));
  printf("%s: soc_system cell + shell only: %zu HPS inverters compared, %zu differ (%zu non-default in the reference, "
         "%zu of them generated from the netlist, %zu from the shell); RIGHT_CLOCK_SEL[0] reference/generated %s; "
         "HPS_CLOCKS selects differing %zu\n",
         name, ref.size(), inv_diff, nondef, generated, nondef - generated, clk_vals.c_str(), clk_diff);
  return st;
}

int main(int argc, char **argv) {
  verbose = argc > 1 && std::string(argv[1]) == "-v";
  test_sha();
  Device dev;
  test_map(dev.cv());
  test_clock_sel_bit(dev.cv());
  test_shell_text(dev.cv());
  std::string e = base_rbf(), h = ddr_rbf();
  std::string ep = kMain + "hw/fdtd2d/output_files/fdtd2d.pin", hp = kMain + "hw/hps_ddr/output_files/ddr_test.pin";
  Status se, sh;
  std::string ke, kh;
  if (exists(e))
    se = test_design(e, exists(ep) ? ep : "", "fdtd2d", ke);
  else
    printf("fdtd2d: %s not present, skipped\n", e.c_str());
  if (exists(h))
    sh = test_design(h, exists(hp) ? hp : "", "ddr_test", kh);
  else
    printf("ddr_test: %s not present, skipped\n", h.c_str());
  if (!se.empty() && !sh.empty()) {
    CHECK_EQ(ke, kh);
    // Which input bits' mapping rests on one design only (routed in one, tied in the other)?
    size_t both = 0, only_e = 0, only_h = 0, neither = 0;
    std::string list;
    for (auto &x : se) {
      bool re = x.second == 'r', rh = sh[x.first] == 'r';
      both += re && rh, only_e += re && !rh, only_h += !re && rh, neither += !re && !rh;
      if (re != rh)
        list += " " + x.first + (re ? "(fdtd2d)" : "(ddr_test)");
    }
    printf("input bits routed in both designs %zu, only fdtd2d %zu, only ddr_test %zu, in neither %zu\n", both, only_e,
           only_h, neither);
    if (verbose)
      printf("routed in one design only:%s\n", list.c_str());
  }
  return check_result("hps");
}
