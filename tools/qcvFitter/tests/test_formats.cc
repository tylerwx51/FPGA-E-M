// Round trips of every stage file format, including a relative-coordinate
// tile and a partial route, plus parse errors and a speed check.
#include "check.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "formats/route.h"
#include "formats/sta.h"

#include <cstdio>

using namespace qcv;

static Node N(CV::rnode_type_t t, int x, int y, int z) {
  Node n;
  n.type = t;
  n.x = x;
  n.y = y;
  n.z = z;
  return n;
}

static PortNode P(block_type_t bt, int x, int y, int bi, const char *port, int pi = -1) {
  PortNode p;
  p.bt = bt;
  p.x = x;
  p.y = y;
  p.bindex = bi;
  CHECK(port_type_from_name(port, p.port.pt));
  p.port.index = pi;
  return p;
}

static void test_names() {
  const char *names[] = {"plain", "u_core.g_eng[3].x", "has space", "pct%sign", "-", "tab\there", "a,b", "\\esc"};
  for (const char *n : names) {
    std::string e = escape_name(n);
    CHECK(e.find(' ') == std::string::npos && e.find('\t') == std::string::npos);
    CHECK_EQ(unescape_name(e), std::string(n));
  }
  CHECK_EQ(escape_name("-"), std::string("%2D"));
  std::vector<std::string> l = {"a,b", "-", "c d", "%x"};
  std::string o;
  append_list(o, l);
  CHECK(o.find(' ') == std::string::npos);
  CHECK(parse_list(o) == l);

  Site s;
  CHECK(parse_site("LAB.012.030.3", s));
  CHECK(s.bt == CV::LAB && s.x == 12 && s.y == 30 && s.z == 3);
  CHECK_EQ(site_name(s), std::string("LAB.12.30.3"));
  CHECK_EQ(site_name(s, 10, 30), std::string("LAB.2.0.3"));
  CHECK(!parse_site("NOPE.1.2.3", s));
  CHECK(!parse_site("LAB.1.2", s));

  rnode_t rn = CV::rnode(CV::H14, 40u, 17u, 5u);
  CHECK_EQ(rnode_name(rn), std::string("H14.40.17.5"));
  rnode_t back = 0;
  CHECK(parse_rnode("H14.040.017.0005", back) && back == rn); // Mistral's padded rn2s form
  CHECK(parse_rnode(rnode_name(rn, 50, 20), back, 50, 20) && back == rn);
  CHECK_EQ(rnode_name(rn, 50, 20), std::string("H14.-10.-3.5"));
  CHECK(!parse_rnode("H14.-1.0.0", back)); // off the device
  CHECK_EQ(Node::from(rn, 50, 20).rnode(50, 20), rn);

  PortNode pn;
  CHECK(parse_portnode("LAB.12.30.3:A", pn) && pn.bindex == 3 && pn.port.index == -1);
  CHECK_EQ(portnode_name(pn), std::string("LAB.12.30.3:A"));
  CHECK(parse_portnode("LAB.12.30:DATAIN.2", pn) && pn.bindex == -1 && pn.port.index == 2);
  CHECK_EQ(portnode_name(pn), std::string("LAB.12.30:DATAIN.2"));
  CHECK_EQ(PortNode::from(pn.pnode(), 0, 0), pn);
  CHECK_EQ(PortNode::from(pn.pnode(4, 5), 4, 5), pn);
}

static PackedNetlist sample_pack() {
  PackedNetlist p;
  p.header.netlist = "0123456789abcdef";
  p.header.device = "5CSEBA6U23I7";
  PackedAlm a;
  a.name = "u_core.cnt[0]$alm";
  a.cell[SLOT_T_ARITH] = "cnt_add[0]";
  a.cell[SLOT_B_ARITH] = "cnt_add[1]";
  a.cell[SLOT_T_FF0] = "cnt_reg[0]";
  a.cell[SLOT_B_FF0] = "cnt_reg[1]";
  p.alms.push_back(a);
  PackedAlm b;
  b.name = "u_core.cnt[2]$alm";
  b.cell[SLOT_T_ARITH] = "cnt_add[2]";
  p.alms.push_back(b);
  PackedAlm c;
  c.name = "lut with space";
  c.cell[SLOT_T_LUT] = "a b";
  c.cell[SLOT_B_LUT] = "lut%2";
  c.cell[SLOT_T_FF1] = "r1";
  c.mask[0] = "6996";
  c.in[0] = {"n,1", "n2", "-", "n4"};
  c.absorbed = {"inv0", "inv1"};
  c.ext = {{"x.note", "hello"}};
  p.alms.push_back(c);
  PackedAlm d;
  d.name = "l6";
  d.cell[SLOT_LUT6] = "big";
  d.mask[0] = "0123456789ABCDEF";
  p.alms.push_back(d);
  PackedAlm m;
  m.name = "ram0";
  m.cell[SLOT_T_MLAB] = "mem.0.0.0";
  m.cell[SLOT_B_MLAB] = "mem.0.0.1";
  p.alms.push_back(m);
  p.chains.push_back({"cnt$chain", {"u_core.cnt[0]$alm", "u_core.cnt[2]$alm"}});
  p.labs.push_back({"mem$lab", true, {"ram0"}});
  PackedBlock k;
  k.name = "m10k0";
  k.type = "M10K";
  k.roles = {{"ram", "u_hb.mem.0.0.0"}};
  p.blocks.push_back(k);
  PackedBlock dsp;
  dsp.name = "dsp0";
  dsp.type = "DSP";
  dsp.roles = {{"m0", "mul_a"}, {"m1", "mul_b"}};
  p.blocks.push_back(dsp);
  PackedBlock io;
  io.name = "LED[0]";
  io.type = "GPIO";
  io.roles = {{"pad", "LED[0]_MISTRAL_OB_PAD"}, {"ff.out", "led_reg"}};
  p.blocks.push_back(io);
  return p;
}

static void test_pack() {
  PackedNetlist p = sample_pack();
  CHECK(p.validate().empty());
  std::string s1 = write_pack(p);
  PackedNetlist q = parse_pack(s1, "mem.pack");
  std::string s2 = write_pack(q);
  CHECK_EQ(s1, s2);
  CHECK_EQ(q.header.netlist, std::string("0123456789abcdef"));
  CHECK_EQ(q.alms.size(), size_t(5));
  CHECK_EQ(q.alms[2].name, std::string("lut with space"));
  CHECK_EQ(q.alms[2].cell[SLOT_T_LUT], std::string("a b"));
  CHECK_EQ(q.alms[2].cell[SLOT_B_LUT], std::string("lut%2"));
  CHECK(q.alms[2].in[0] == p.alms[2].in[0]);
  CHECK(q.alms[2].absorbed == p.alms[2].absorbed);
  CHECK(q.alms[2].get_ext("x.note") && *q.alms[2].get_ext("x.note") == "hello");
  CHECK_EQ(q.alms[3].mask[0], std::string("0123456789ABCDEF"));
  CHECK(q.chains[0].alms == p.chains[0].alms);
  CHECK(q.labs[0].mlab);
  CHECK(q.blocks[1].get("m1") && *q.blocks[1].get("m1") == "mul_b");

  // validate() finds conflicts.
  PackedNetlist bad = sample_pack();
  bad.alms[3].cell[SLOT_T_LUT] = "x";           // lut6 plus t.lut
  bad.alms[1].cell[SLOT_T_FF0] = "cnt_reg[0]";  // cell used twice
  bad.chains.push_back({"c2", {"u_core.cnt[2]$alm", "nope"}});
  CHECK_EQ(bad.validate().size(), size_t(4));

  CHECK_THROWS(parse_pack("qcv-pack 1\nalm a t.bogus=x\n", "t"));
  CHECK_THROWS(parse_pack("qcv-place 1\n", "t"));
  CHECK_THROWS(parse_pack("qcv-pack 1\nalm a t.mask=xyz\n", "t"));
  CHECK_THROWS(parse_pack("qcv-pack 1\nblock b NOTATYPE ram=x\n", "t"));
}

static void test_place() {
  // Full absolute placement.
  PlaceFile p;
  p.header.netlist = "0123456789abcdef";
  p.objs.push_back({"u_core.cnt[0]$alm", true, {CV::LAB, 12, 30, 0}, false, ""});
  p.objs.push_back({"u_core.cnt[2]$alm", true, {CV::LAB, 12, 30, 1}, true, ""});
  p.objs.push_back({"LED[0]", true, {CV::GPIO, 89, 4, 1}, true, ""});
  std::string s1 = write_place(p);
  PlaceFile q = parse_place(s1, "abs.place");
  CHECK_EQ(write_place(q), s1);
  CHECK(!q.header.relative);
  CHECK(q.find("u_core.cnt[2]$alm") && q.find("u_core.cnt[2]$alm")->locked);
  CHECK(q.find("LED[0]")->site == (Site{CV::GPIO, 89, 4, 1}));
  CHECK(!q.find("nope"));

  // A fitted tile stored relative to its origin: negative offsets, scope,
  // a two-rectangle region, boundary pins and a partial placement.
  PlaceFile t;
  t.header.netlist = "fedcba9876543210";
  t.header.relative = true;
  t.header.has_anchor = true;
  t.header.anchor_x = 21;
  t.header.anchor_y = 40;
  t.header.scope = "u_core.g_eng[3].u_eng";
  t.header.meta = {{"tile-class", "dsp20"}};
  Region &r = t.constraints.add_region("eng");
  r.rects.push_back({-1, 0, 8, 9});
  r.rects.push_back({0, 10, 3, 12});
  t.constraints.default_region = "eng";
  t.constraints.bpins.push_back({"x_in[0]", N(CV::H6, -1, 4, 12), false, true});
  t.constraints.bpins.push_back({"y_out[0]", N(CV::V4, 8, 2, 3), true, false});
  t.objs.push_back({"a$alm", true, {CV::LAB, -1, 0, 9}, false, ""});
  t.objs.push_back({"b$alm", true, {CV::MLAB, 2, 11, 0}, false, ""});
  t.objs.push_back({"c$alm", false, {}, false, ""});        // not placed yet
  t.objs.push_back({"d$alm", false, {}, false, "other"});   // not placed, own region
  std::string t1 = write_place(t);
  PlaceFile u = parse_place(t1, "tile.place");
  CHECK_EQ(write_place(u), t1);
  CHECK(u.header.relative && u.header.has_anchor && u.header.anchor_x == 21 && u.header.anchor_y == 40);
  CHECK_EQ(u.header.scope, std::string("u_core.g_eng[3].u_eng"));
  CHECK_EQ(u.header.full_name("a$alm"), std::string("u_core.g_eng[3].u_eng.a$alm"));
  CHECK_EQ(u.constraints.regions.size(), size_t(1));
  CHECK_EQ(u.constraints.regions[0].rects.size(), size_t(2));
  CHECK(u.constraints.region("eng")->contains(1, 11));
  CHECK(!u.constraints.region("eng")->contains(5, 11));
  CHECK(u.constraints.bpins == t.constraints.bpins);
  CHECK(!u.find("c$alm")->placed);
  CHECK_EQ(u.find("d$alm")->region, std::string("other"));
  CHECK_EQ(u.find("a$alm")->site.x, -1);
  // Stamp it at an origin: the sites become absolute.
  u.translate(21, 40);
  CHECK(u.find("a$alm")->site == (Site{CV::LAB, 20, 40, 9}));
  CHECK(u.constraints.region("eng")->contains(20, 40));
  CHECK_EQ(u.constraints.bpins[0].node.rnode(), CV::rnode(CV::H6, 20u, 44u, 12u));

  CHECK_THROWS(parse_place("qcv-place 1\nobj a LAB.1.2\n", "t"));
  CHECK_THROWS(parse_place("qcv-place 1\nobj a LAB.1.2.3 Q\n", "t"));
  CHECK_THROWS(parse_place("qcv-place 1\nregion r 5 5 4 4\n", "t"));
  CHECK_THROWS(parse_place("qcv-place 1\norigin sideways\n", "t"));
}

static void test_route() {
  // Partial, relative route of a tile: one net routed to one of its two
  // sinks, a locked clock net, and a boundary pin.
  RouteFile r;
  r.header.netlist = "fedcba9876543210";
  r.header.relative = true;
  r.constraints.bpins.push_back({"y_out[0]", N(CV::V4, 8, 2, 3), true, true});
  RoutedNet a;
  a.name = "cnt[0]";
  int32_t root = a.add(N(CV::GOUT, 0, 0, 3), -1);
  int32_t h = a.add(N(CV::H3, 0, 0, 17), root);
  int32_t td = a.add(N(CV::TD, 1, 0, 40), h);
  a.add(N(CV::GIN, 1, 0, 22), td);
  a.add(N(CV::LD, 0, 0, 2), root);
  a.pins.push_back(P(CV::LAB, 1, 0, 4, "C"));   // routed sink
  a.pins.push_back(P(CV::LAB, 0, 0, 7, "E0"));  // the other sink is still open
  r.nets.push_back(a);
  RoutedNet clk;
  clk.name = "clk";
  clk.locked = true;
  int32_t g = clk.add(N(CV::GCLK, 0, 0, 4), -1);
  clk.add(N(CV::TCLK, -2, -1, 1), g);
  clk.pins.push_back(P(CV::LAB, -2, -1, -1, "CLKIN", 0));
  r.nets.push_back(clk);
  RoutedNet open;
  open.name = "not routed yet";
  open.pins.push_back(P(CV::LAB, 3, 3, 0, "A"));
  r.nets.push_back(open);

  std::string s1 = write_route(r);
  RouteFile q = parse_route(s1, "tile.route");
  CHECK_EQ(write_route(q), s1);
  CHECK(q.header.relative);
  CHECK_EQ(q.nets.size(), size_t(3));
  CHECK_EQ(q.node_count(), size_t(7));
  CHECK(q.nets[0].nodes == a.nodes);
  CHECK(q.nets[0].parent == a.parent);
  CHECK(q.nets[0].pins[1] == a.pins[1]);
  CHECK(q.nets[1].locked);
  CHECK_EQ(q.nets[2].name, std::string("not routed yet"));
  CHECK(q.nets[2].nodes.empty());
  CHECK(q.constraints.bpins == r.constraints.bpins);
  q.translate(30, 20);
  CHECK_EQ(q.nets[1].nodes[1].rnode(), CV::rnode(CV::TCLK, 28u, 19u, 1u));
  CHECK_EQ(q.nets[1].pins[0].pnode(), CV::pnode(CV::LAB, 28u, 19u, q.nets[1].pins[0].port.pt, -1, 0));

  CHECK_THROWS(parse_route("qcv-route 1\nnet a\nH3.1.1.1 H3.0.0.0\n", "t"));  // parent not seen
  CHECK_THROWS(parse_route("qcv-route 1\nnet a\nH3.1.1.1 -\nH3.1.1.1 -\n", "t")); // node twice
  CHECK_THROWS(parse_route("qcv-route 1\nH3.1.1.1 -\n", "t"));                // node outside a net
  CHECK_THROWS(parse_route("qcv-route 1\nnet a\npin LAB.1.1.1\n", "t"));      // pin without port
}

static void test_sta() {
  StaFile s;
  s.header.netlist = "0123456789abcdef";
  s.clocks = {{"clk50", 20000}, {"pclk", 13468}};
  s.summaries = {{"pclk", -120, -900, 3000, 12}, {"clk50", SLACK_INF, 0, 0, 0}};
  s.nets = {{"cnt[0]", 1450, 0.25f}, {"const net", SLACK_INF, 0.0f}};
  s.conns = {{"cnt[0]", "u.lut", "A", 0, 1450, 0.25f}};
  StaPath p;
  p.id = 1;
  p.slack_ps = -120;
  p.launch = "pclk";
  p.capture = "pclk";
  p.required_ps = 13300;
  p.points = {{"r0", "Q", 0, 300, 300, "cnt[0]"}, {"u.lut", "Q", 0, 900, 600, "n"}, {"r1", "DATAIN", 0, 13420, 120, ""}};
  s.paths.push_back(p);
  std::string s1 = write_sta(s);
  StaFile q = parse_sta(s1, "t.sta");
  CHECK_EQ(write_sta(q), s1);
  CHECK_EQ(q.nets[1].slack_ps, SLACK_INF);
  CHECK_EQ(q.summaries[0].wns_ps, int64_t(-120));
  CHECK_EQ(q.paths[0].points.size(), size_t(3));
  CHECK(q.paths[0].points[2].net.empty());
  CHECK_THROWS(parse_sta("qcv-sta 1\nnet a 10 1.5\n", "t"));
  CHECK_THROWS(parse_sta("qcv-sta 1\npt a Q 0 1 1 -\n", "t"));
}

// Reading or writing must take well under a second per 100,000 objects.
static void test_speed() {
  const int n = 100000;
  PackedNetlist p;
  PlaceFile pl;
  RouteFile r;
  StaFile st;
  for (int i = 0; i < n; i++) {
    PackedAlm a;
    a.name = "u_core.g_eng[" + std::to_string(i % 32) + "].u_eng.cell_" + std::to_string(i) + "$alm";
    a.cell[SLOT_T_LUT] = "u_core.g_eng[3].u_eng.e10_p[0]_MISTRAL_FF_Q_1_DATAIN_MISTRAL_ALUT3_Q_" + std::to_string(i);
    a.cell[SLOT_T_FF0] = "u_core.g_eng[3].u_eng.e10_p[0]_MISTRAL_FF_Q_" + std::to_string(i);
    p.alms.push_back(std::move(a));
    pl.objs.push_back({p.alms.back().name, true, {CV::LAB, 1 + i % 80, 1 + (i / 80) % 70, i % 10}, false, ""});
    st.nets.push_back({"net_" + std::to_string(i), 1000 + i, 0.5f});
  }
  // About 5 routing nodes per net, 100,000 nodes in 20,000 nets.
  for (int i = 0; i < n / 5; i++) {
    RoutedNet rn;
    rn.name = "u_core.g_eng[3].u_eng.net_" + std::to_string(i);
    int32_t a = rn.add(N(CV::GOUT, 10 + i % 60, 10 + i % 50, i % 40), -1);
    int32_t b = rn.add(N(CV::H6, 10 + i % 60, 10 + i % 50, 100 + i % 200), a);
    rn.add(N(CV::TD, 12 + i % 60, 10 + i % 50, i % 80), b);
    int32_t c = rn.add(N(CV::V4, 10 + i % 60, 11 + i % 50, i % 300), a);
    rn.add(N(CV::TD, 10 + i % 60, 14 + i % 50, i % 80), c);
    rn.pins.push_back(P(CV::LAB, 12 + i % 60, 10 + i % 50, i % 10, "A"));
    r.nets.push_back(std::move(rn));
  }
  auto time = [](const char *what, auto &&fn) {
    Timer t;
    fn();
    double s = t.secs();
    printf("  %-28s %.3f s per 100k objects\n", what, s);
    CHECK(s < 1.0);
  };
  std::string sp, spl, sr, ss;
  time("pack write", [&] { sp = write_pack(p); });
  time("pack read", [&] { CHECK_EQ(parse_pack(sp, "p").alms.size(), size_t(n)); });
  time("place write", [&] { spl = write_place(pl); });
  time("place read", [&] { CHECK_EQ(parse_place(spl, "p").objs.size(), size_t(n)); });
  time("route write (nodes)", [&] { sr = write_route(r); });
  time("route read (nodes)", [&] { CHECK_EQ(parse_route(sr, "r").node_count(), size_t(n)); });
  time("sta write", [&] { ss = write_sta(st); });
  time("sta read", [&] { CHECK_EQ(parse_sta(ss, "s").nets.size(), size_t(n)); });
  printf("  sizes: pack %.1f MB, place %.1f MB, route %.1f MB, sta %.1f MB per 100k\n", sp.size() / 1e6,
         spl.size() / 1e6, sr.size() / 1e6, ss.size() / 1e6);
}

int main() {
  test_names();
  test_pack();
  test_place();
  test_route();
  test_sta();
  test_speed();
  return check_result("formats");
}
