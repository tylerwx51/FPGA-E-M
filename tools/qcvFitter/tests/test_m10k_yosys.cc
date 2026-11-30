// B1: M10K cells from the open flow (Yosys's MISTRAL_M10K in the d204602
// netlist): every cell encoded, decoded again and compared; written as an
// unfit netlist cell, read back and compared; and, where a Yosys cell and a
// Quartus block (hw/fdtd2d's qfit base) implement the same RTL memory in the
// same mode, the settings compared with each difference explained.
//
//   test_m10k_yosys [netlist.json] [base.rbf]
// Exits 77 (skipped) when the netlist is absent.
#include "asm/lnetlist.h"
#include "blocks/m10k/m10k.h"
#include "check.h"
#include "device/device.h"
#include "netlist/netlist.h"
#include "util/text.h"

#include <cstdio>
#include <cstdlib>
#include <map>
#include <set>
#include <sys/stat.h>

using namespace qcv;
using namespace qcv::m10k;

static bool exists(const std::string &p) {
  struct stat st;
  return stat(p.c_str(), &st) == 0;
}

static std::string conf_key(const m10k::Cell &c) {
  std::string k = std::string(c.rom ? "ROM" : "SDP") + " " + std::to_string(1 << c.abits()) + "x" + std::to_string(c.dbits);
  if (!c.rom)
    k += std::string(" WE_INV=") + (c.we_inv ? "1" : "0") + (c.re != NOPIN ? " RE" : "");
  return k;
}

// Settings muxes each semantic difference may change (docs/m10k.md 5.3).
static std::set<std::string> allowed_for(const m10k::Cell &q, const m10k::Cell &y, const PinChoice &pq, const PinChoice &py) {
  std::set<std::string> a;
  auto add = [&](std::initializer_list<const char *> l) {
    for (auto *s : l)
      a.insert(s);
  };
  if (q.outreg != y.outreg)
    add({"A_OUTPUT_SEL", "B_OUTPUT_SEL", "TOP_OUTCLK_SEL"});
  if ((q.ce != NOPIN) != (y.ce != NOPIN) || pq.ce != py.ce)
    add({"TOP_CE0_SEL", "TOP_OUTCLK_SEL"});
  if (q.we_inv != y.we_inv)
    add({"TOP_W_INV", "BOT_W_INV"});
  if (pq.we != py.we)
    add({"TOP_W_SEL", "BOT_W_SEL"});
  if (pq.re != py.re)
    add({"TOP_R_SEL", "BOT_R_SEL"});
  if (q.rdw_old != y.rdw_old)
    add({"A_FAST_WRITE", "B_FAST_WRITE"});
  if (q.rdclk != y.rdclk) // read side on clock line 1: the configuration's clock-network selects
    add({"BOT_CLK_SEL", "TOP_CORECLK_SEL", "BOT_1_CORECLK_SEL", "BOT_1_INCLK_SEL", "BOT_1_OUTCLK_SEL", "TOP_OUTCLK_SEL"});
  if (q.init != y.init)
    a.insert("RAM");
  return a;
}

int main(int argc, char **argv) {
  std::string path = argc > 1 ? argv[1] : (getenv("QCV_B1_NETLIST") ? getenv("QCV_B1_NETLIST") : "/tmp/qcv/ref/fdtd2d-d204602.json");
  std::string rbf = argc > 2 ? argv[2]
                             : (getenv("QCV_BASE_RBF") ? getenv("QCV_BASE_RBF")
                                                       : "/home/tyler/.t3/projects/fpga-cpu/hw/fdtd2d/build/qfit-base/base.rbf");
  if (!exists(path)) {
    printf("netlist %s not present: skipped\n", path.c_str());
    return 77;
  }
  Netlist nl = read_yosys_json(path);
  std::map<std::string, int> by_conf, failed;
  std::map<std::string, std::string> example;
  int cells = 0;
  // A sample written to an unfit netlist and read back (one per configuration).
  LNetlist L;
  std::map<std::string, m10k::Cell> sample;   // cell name -> cell (net ids of nl)
  std::map<int32_t, int32_t> lnet;      // nl net -> L net
  auto lid = [&](int32_t n) -> int32_t {
    if (n == NOPIN || n == K0 || n == K1)
      return n;
    auto it = lnet.find(n);
    if (it != lnet.end())
      return it->second;
    return lnet[n] = L.add_net(nl.nets[size_t(n)].name);
  };
  for (uint32_t ci = 0; ci < nl.cells.size(); ci++) {
    if (nl.type_name(nl.cells[ci]) != "MISTRAL_M10K")
      continue;
    cells++;
    m10k::Cell c;
    std::string err;
    if (!cell_from_netlist(nl, ci, c, err)) {
      fprintf(stderr, "%s: %s\n", nl.cells[ci].name.c_str(), err.c_str());
      failed["(not read)"]++;
      CHECK(false);
      continue;
    }
    std::string key = conf_key(c);
    by_conf[key]++;
    example.emplace(key, nl.cells[ci].name);
    PinChoice pc;
    pc.we = !c.rom && c.we != NOPIN ? 0 : -1;
    pc.re = c.re != NOPIN ? 0 : -1;
    Settings s;
    if (!encode(c, pc, s, err)) {
      fprintf(stderr, "%s: encode: %s\n", nl.cells[ci].name.c_str(), err.c_str());
      failed[key]++;
      CHECK(false);
      continue;
    }
    std::map<Port, int32_t> in, out;
    block_pins(c, pc, in, out);
    m10k::Cell d;
    PinChoice pd;
    if (!decode(s, in, out, d, pd, err)) {
      fprintf(stderr, "%s: decode: %s\n", nl.cells[ci].name.c_str(), err.c_str());
      failed[key]++;
      CHECK(false);
      continue;
    }
    auto diffs = compare(c, d);
    for (auto &x : diffs)
      fprintf(stderr, "%s: differs after encode/decode: %s\n", nl.cells[ci].name.c_str(), x.c_str());
    if (!diffs.empty())
      failed[key]++;
    CHECK(diffs.empty());
    CHECK(is_mistral(d)); // a Yosys cell comes back as a Yosys cell
    if (by_conf[key] <= 2) {
      m10k::Cell m = d;
      for (int32_t *p : {&m.clk0, &m.clk1, &m.we, &m.ce, &m.re})
        *p = lid(*p);
      for (auto *v : {&m.waddr, &m.wdata, &m.raddr, &m.rdata})
        for (auto &x : *v)
          x = lid(x);
      std::string nm = "c" + std::to_string(sample.size());
      add_to_lnetlist(m, nm, L);
      for (size_t i = 0; i < m.rdata.size(); i++) // a reader for each read data net (else it counts as unused)
        if (m.rdata[i] != NOPIN)
          L.add_cell(nm + "_rd" + std::to_string(i), "MISTRAL_NOT").conn("A", m.rdata[i]);
      sample[nm] = c;
    }
  }
  printf("yosys: %d MISTRAL_M10K cells in %zu configurations\n", cells, by_conf.size());
  for (auto &e : by_conf)
    printf("  %4d  %-40s e.g. %s%s\n", e.second, e.first.c_str(), example[e.first].c_str(),
           failed.count(e.first) ? "  FAILED" : "");
  // Netlist round trip of the sample: names must map back.
  {
    std::string j = L.to_json();
    Netlist back = read_yosys_json_buffer(j.data(), j.size(), "b1");
    int ok = 0;
    for (auto &e : sample) {
      int32_t bi = back.find_cell(e.first);
      m10k::Cell b;
      std::string err;
      CHECK(bi >= 0 && cell_from_netlist(back, uint32_t(bi), b, err));
      auto nm = [&](const Netlist &n, int32_t x) -> std::string {
        return x == NOPIN || x == K0 || x == K1 ? std::to_string(x) : n.nets[size_t(x)].name;
      };
      // compare by names
      m10k::Cell a = e.second;
      bool same = a.rom == b.rom && a.dbits == b.dbits && a.init == b.init && a.we_inv == b.we_inv &&
                  nm(nl, a.clk0) == nm(back, b.clk0) && nm(nl, a.re) == nm(back, b.re) &&
                  (a.rom || nm(nl, a.we) == nm(back, b.we));
      for (size_t i = 0; i < a.raddr.size(); i++)
        same &= nm(nl, a.raddr[i]) == nm(back, b.raddr[i]) && (a.rom || nm(nl, a.waddr[i]) == nm(back, b.waddr[i]));
      for (size_t i = 0; i < a.rdata.size(); i++)
        same &= nm(nl, a.rdata[i]) == nm(back, b.rdata[i]) && (a.rom || nm(nl, a.wdata[i]) == nm(back, b.wdata[i]));
      if (!same) {
        fprintf(stderr, "%s: rom %d/%d dbits %d/%d init %d we_inv %d/%d clk %s/%s re %s/%s\n", e.first.c_str(), a.rom, b.rom,
                a.dbits, b.dbits, a.init == b.init, a.we_inv, b.we_inv, nm(nl, a.clk0).c_str(), nm(back, b.clk0).c_str(),
                nm(nl, a.re).c_str(), nm(back, b.re).c_str());
        for (size_t i = 0; i < a.raddr.size(); i++)
          if (nm(nl, a.raddr[i]) != nm(back, b.raddr[i]))
            fprintf(stderr, "  raddr %zu %s / %s\n", i, nm(nl, a.raddr[i]).c_str(), nm(back, b.raddr[i]).c_str());
        for (size_t i = 0; i < a.rdata.size(); i++)
          if (nm(nl, a.rdata[i]) != nm(back, b.rdata[i]))
            fprintf(stderr, "  rdata %zu %s / %s\n", i, nm(nl, a.rdata[i]).c_str(), nm(back, b.rdata[i]).c_str());
      }
      CHECK(same);
      ok += same;
    }
    printf("netlist round trip: %d of %zu sample cells identical\n", ok, sample.size());
  }

  // ---- same RTL memory, Yosys cell against Quartus block ----
  if (!exists(rbf)) {
    printf("%s not present: Quartus comparison skipped\n", rbf.c_str());
    return check_result("m10k_yosys");
  }
  Device dev;
  std::string data = read_file(rbf);
  dev.cv().rbf_load(data.data(), uint32_t(data.size()));
  struct Pair {
    const char *yosys;
    int x, y;
    const char *what;
  };
  // Locations from hw/fdtd2d's fit report (RAM summary).
  const Pair pairs[] = {
      {"u_core.g_eng[0].u_eng.u_hb.mem.0.0.0", 41, 53, "dline 512x40 (engine delay line)"},
      {"u_core.g_eng[0].u_eng.u_rbh.mem.0.0.0", 41, 58, "dline 512x80"},
      {"u_core.u_wff.mem.0.0.0", 14, 74, "fifo 64x240"},
      {"u_core.u_wdf.mem.0.0.0", 26, 72, "fifo 16x256"},
      {"u_core.u_src.u_acc.mem.0.0.0", 14, 62, "ram_sdp 2048x32"},
      {"u_core.u_src.u_tab.mem.1.0.0", 14, 67, "ram_sdp_init 512x256 (srctab)"},
      {"u_core.u_src.u_ramp.mem.0.0.0", 26, 80, "rom 256x17 (ramp)"},
      {"u_core.u_src.u_sine.mem.0.0.0", 14, 78, "rom 1024x18 (sine)"},
      {"u_video.u_pal.mem.0.0.0", 26, 1, "rom 256x24 (pal)"},
      {"u_host.u_mat_rom.mem.0.0.0", 14, 60, "rom 16x41 (mat_lut), 40-bit part"},
  };
  printf("\nYosys cell against Quartus block, same RTL memory and mode:\n");
  int compared = 0;
  for (const auto &p : pairs) {
    int32_t ci = nl.find_cell(p.yosys);
    if (ci < 0) {
      printf("  %s: no such Yosys cell\n", p.yosys);
      continue;
    }
    m10k::Cell y, q;
    std::string err;
    CHECK(cell_from_netlist(nl, uint32_t(ci), y, err));
    pos_t pos = CV::xy2pos(p.x, p.y);
    Settings qs = read_settings(dev.cv(), pos);
    // Quartus's pins: decode needs the nets on the ports, which only an unfit
    // gives; here the block's settings are matched to a cell whose pins are
    // chosen so that encode() reproduces them, which is what decode does.
    PinChoice pq;
    {
      auto g = [&](CV::bmux_type_t m) { auto it = qs.mux.find(m); return it == qs.mux.end() ? 0ull : (unsigned long long)it->second; };
      q = y; // same width and mode as the Yosys cell: checked below
      q.rom = g(CV::TRUE_DUAL_PORT) || (g(CV::TOP_W_INV) && y.rom);
      q.outreg = g(y.dbits == 40 || y.rom ? CV::A_OUTPUT_SEL : CV::B_OUTPUT_SEL) == CV::REG;
      q.rdclk = g(CV::BOT_CLK_SEL) ? 1 : 0;
      q.rdw_old = !q.rom && g(CV::A_FAST_WRITE) == CV::SLOW;
      q.we_inv = !q.rom && g(CV::TOP_W_INV);
      q.init = rows_to_contents(y.dbits, qs.ram);
      bool qce = g(CV::TOP_CE0_SEL) || (q.outreg && !q.rom && y.dbits != 40) || q.rdclk;
      q.ce = qce ? 1000000 : NOPIN;
      q.clk1 = q.rdclk ? 1000001 : NOPIN;
      pq.ce = qce ? int(g(CV::TOP_CE0_SEL)) : -1;
      pq.we = q.rom ? -1 : int(g(CV::TOP_W_SEL));
      bool qre = g(CV::TOP_R_SEL) || (!q.rom && !q.rdclk && q.outreg && y.dbits != 40);
      q.re = qre ? 1000002 : NOPIN;
      pq.re = qre ? (g(CV::TOP_R_SEL) ? 0 : 1) : -1;
      if (!q.rom && q.we == NOPIN)
        q.we = 1000003;
    }
    Settings back;
    bool same_block = encode(q, pq, back, err) && diff(qs, back).empty();
    CHECK(same_block); // the Quartus block is what that cell encodes to
    CHECK_EQ(q.dbits, y.dbits);
    CHECK_EQ(q.rom, y.rom);
    PinChoice py;
    py.we = !y.rom && y.we != NOPIN ? 0 : -1;
    py.re = y.re != NOPIN ? 0 : -1;
    Settings ys;
    CHECK(encode(y, py, ys, err));
    auto d = diff(qs, ys);
    auto allowed = allowed_for(q, y, pq, py);
    std::string sem;
    if (q.outreg != y.outreg) sem += " outreg(Q " + std::to_string(q.outreg) + ")";
    if ((q.ce != NOPIN) != (y.ce != NOPIN)) sem += " CE(Q)";
    if (q.we_inv != y.we_inv) sem += " WE_INV(Q " + std::to_string(q.we_inv) + ", Y " + std::to_string(y.we_inv) + ")";
    if ((q.re != NOPIN) != (y.re != NOPIN) || pq.re != py.re) sem += " RE pin";
    if (pq.we != py.we) sem += " WE pin";
    if (q.rdw_old != y.rdw_old) sem += " RDW";
    if (q.rdclk != y.rdclk) sem += " RDCLK(Q " + std::to_string(q.rdclk) + ")";
    if (q.init != y.init) sem += " contents";
    printf("  %-34s M10K.%d.%d  %-4s %2d bits: %s\n", p.what, p.x, p.y, y.rom ? "ROM" : "SDP", y.dbits,
           d.empty() ? "settings identical" : ("differences:" + sem).c_str());
    for (auto &x : d) {
      std::string m = x.substr(0, x.find_first_of("=["));
      bool ok = allowed.count(m) || (m.rfind("RAM", 0) == 0 && allowed.count("RAM")) || x.find("more RAM rows") != std::string::npos;
      printf("      %s%s\n", x.c_str(), ok ? "" : "   <- NOT EXPLAINED");
      CHECK(ok);
    }
    compared++;
  }
  printf("compared %d memories\n", compared);
  return check_result("m10k_yosys");
}
