// F2b: every M10K cell the Yosys flow emits (MISTRAL_M10K, and QCV_M10K for
// dual-clock and true-dual-port RAM) encodes with every pin choice, decodes
// to the same cell, and survives the unfit netlist writer and the reader.
// Prints, per configuration, the count, the configuration-table row and
// whether that row has a Quartus sample (docs/m10k.md 4.3, 5.4).
//
//   test_m10k_flow <netlist.json>... [--quartus <rbf> <unfit.json> <block> <cell>]...
//
// With no netlist argument it reads tests/f2b/flow_cells.json, sample cells
// of every configuration from all ten commits' netlists. --quartus compares
// the settings of a flow cell with those of a Quartus block of the same RTL
// memory (<block>, e.g. M10K_38_10, as unfit decoded it from <rbf> into
// <unfit.json>): each difference must follow from a difference between the
// two cells. Exits 77 (skipped) when a named netlist is absent.
#include "asm/lnetlist.h"
#include "blocks/m10k/m10k.h"
#include "check.h"
#include "device/device.h"
#include "netlist/netlist.h"
#include "util/text.h"

#include <algorithm>
#include <cstdio>
#include <map>
#include <set>
#include <sys/stat.h>

using namespace qcv;
using namespace qcv::m10k;


static bool exists(const std::string &p) {
  struct stat st;
  return stat(p.c_str(), &st) == 0;
}

static bool net(int32_t n) { return n != NOPIN && n != K0 && n != K1; }

static std::string key_of(const std::string &type, const m10k::Cell &c) {
  std::string k = type + " " + (c.tdp ? "TDP" : c.rom ? "ROM" : "SDP") + " " + std::to_string(1 << c.abits()) + "x" +
                  std::to_string(c.dbits);
  if (c.rdclk)
    k += c.clk1 == c.clk0 ? " RDCLK1(same net)" : " two clocks";
  if (!c.rom)
    k += std::string(" WE_INV=") + (c.we_inv ? "1" : "0") + " RDW=" + (c.rdw_old ? "OLD" : "DONTCARE");
  if (net(c.re))
    k += " RE";
  if (net(c.ce))
    k += " CE";
  if (c.outreg)
    k += " OUTREG";
  if (!c.init.empty() && std::find(c.init.begin(), c.init.end(), 1) != c.init.end())
    k += " INIT";
  return k;
}

// Settings each semantic difference may change (docs/m10k.md 5.3, 5.4).
static std::set<std::string> allowed_for(const m10k::Cell &q, const m10k::Cell &y, const PinChoice &pq, const PinChoice &py) {
  std::set<std::string> a;
  auto add = [&](std::initializer_list<const char *> l) { a.insert(l.begin(), l.end()); };
  if (q.outreg != y.outreg)
    add({"A_OUTPUT_SEL", "B_OUTPUT_SEL"});
  if ((q.ce != NOPIN) != (y.ce != NOPIN) || pq.ce != py.ce)
    add({"TOP_CE0_SEL"});
  if ((q.ce != NOPIN) != (y.ce != NOPIN) && !q.rdclk)
    add({"TOP_OUTCLK_SEL"}); // seen only with CE on clock line 0 (sdp-ce-outreg vs sdp-outreg)
  if (q.we_inv != y.we_inv)
    add({"TOP_W_INV", "BOT_W_INV"});
  if (pq.we != py.we)
    add({"TOP_W_SEL", "BOT_W_SEL"});
  if (pq.re != py.re)
    add({"TOP_R_SEL", "BOT_R_SEL"});
  if (q.rdw_old != y.rdw_old)
    add({"A_FAST_WRITE", "B_FAST_WRITE"});
  if (q.rdclk != y.rdclk) // read side on clock line 1: that row's clock-network selects
    add({"BOT_CLK_SEL", "TOP_CORECLK_SEL", "BOT_1_CORECLK_SEL", "BOT_1_INCLK_SEL", "BOT_1_OUTCLK_SEL", "TOP_OUTCLK_SEL"});
  if (q.init != y.init)
    a.insert("RAM");
  return a;
}

int main(int argc, char **argv) {
  std::vector<std::string> paths;
  struct Q {
    std::string rbf, unfit, block, cell;
  };
  std::vector<Q> quartus;
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    if (a == "--quartus" && i + 4 < argc) {
      quartus.push_back({argv[i + 1], argv[i + 2], argv[i + 3], argv[i + 4]});
      i += 4;
    } else
      paths.push_back(a);
  }
  if (paths.empty())
    paths.push_back(std::string(QCV_TEST_DIR) + "/f2b/flow_cells.json");
  for (auto &p : paths)
    if (!exists(p)) {
      printf("netlist %s not present: skipped\n", p.c_str());
      return 77;
    }
  int total_cells = 0, total_choices = 0;
  for (const auto &path : paths) {
    Netlist nl = read_yosys_json(path);
    std::map<std::string, int> count, failed;
    std::map<std::string, std::string> example, row;
    std::map<std::string, bool> observed;
    LNetlist L;
    std::map<std::string, std::pair<m10k::Cell, std::string>> sample; // L cell -> (cell, type)
    std::map<int32_t, int32_t> lnet;
    auto lid = [&](int32_t n) -> int32_t {
      if (!net(n))
        return n;
      auto it = lnet.find(n);
      return it != lnet.end() ? it->second : (lnet[n] = L.add_net(nl.nets[size_t(n)].name));
    };
    int kinds_ok = 0, cells = 0;
    for (uint32_t ci = 0; ci < nl.cells.size(); ci++) {
      const std::string &type = nl.type_name(nl.cells[ci]);
      if (!is_m10k_type(type))
        continue;
      cells++;
      kinds_ok += nl.cells[ci].kind == CellKind::M10K;
      m10k::Cell c;
      std::string err;
      if (!cell_from_netlist(nl, ci, c, err)) {
        fprintf(stderr, "%s: %s\n", nl.cells[ci].name.c_str(), err.c_str());
        failed["(not read)"]++;
        CHECK(false);
        continue;
      }
      std::string key = key_of(type, c);
      count[key]++;
      example.emplace(key, nl.cells[ci].name);
      row[key] = config_name(c);
      // Every pin choice the router may make.
      bool bad = false;
      for (int we = -1; we < 2; we++)
        for (int re = -1; re < 2; re++)
          for (int ce = -1; ce < 2; ce++) {
            if ((we >= 0) != (!c.rom && net(c.we)) || (re >= 0) != net(c.re) || (ce >= 0) != net(c.ce))
              continue;
            PinChoice pc{we, re, ce};
            Settings s;
            bool ex = false;
            if (!encode(c, pc, s, err, &ex)) {
              if (!bad)
                fprintf(stderr, "%s: encode: %s\n", nl.cells[ci].name.c_str(), err.c_str());
              bad = true;
              continue;
            }
            observed[key] = !ex;
            std::map<Port, int32_t> in, out;
            block_pins(c, pc, in, out);
            m10k::Cell d;
            PinChoice pd;
            if (!decode(s, in, out, d, pd, err)) {
              if (!bad)
                fprintf(stderr, "%s: decode: %s\n", nl.cells[ci].name.c_str(), err.c_str());
              bad = true;
              continue;
            }
            auto diffs = compare(c, d);
            for (auto &x : diffs)
              fprintf(stderr, "%s: differs after encode/decode: %s\n", nl.cells[ci].name.c_str(), x.c_str());
            bad |= !diffs.empty() || pd.we != pc.we || pd.re != pc.re || pd.ce != pc.ce;
            // The decoded cell is written as the type it came from, except a
            // QCV_M10K that is exactly a MISTRAL_M10K.
            bad |= type == "MISTRAL_M10K" && !is_mistral(d);
            total_choices++;
          }
      if (bad)
        failed[key]++;
      CHECK(!bad);
      if (!bad && count[key] <= 2) {
        m10k::Cell m = c;
        for (int32_t *p : {&m.clk0, &m.clk1, &m.we, &m.ce, &m.re, &m.a_re, &m.b_we})
          *p = lid(*p);
        for (auto *v : {&m.waddr, &m.wdata, &m.raddr, &m.rdata, &m.a_rdata, &m.b_wdata})
          for (auto &x : *v)
            x = lid(x);
        std::string nm = "c" + std::to_string(sample.size());
        add_to_lnetlist(m, nm, L);
        for (auto *v : {&m.rdata, &m.a_rdata})
          for (size_t i = 0; i < v->size(); i++)
            if (net((*v)[i]))
              L.add_cell(nm + "_rd" + std::to_string(&(*v) == &m.rdata ? 0 : 1) + "_" + std::to_string(i), "MISTRAL_NOT")
                  .conn("A", (*v)[i]);
        sample[nm] = {c, type};
      }
    }
    total_cells += cells;
    CHECK_EQ(kinds_ok, cells); // the reader gives every M10K cell (both types) the M10K kind
    printf("%s: %d M10K cells (%d with cell kind M10K) in %zu configurations\n", path.c_str(), cells, kinds_ok,
           count.size());
    for (auto &e : count)
      printf("  %4d  %-72s %-20s %-13s e.g. %s%s\n", e.second, e.first.c_str(), row[e.first].c_str(),
             !observed.count(e.first) ? "-" : observed[e.first] ? "Quartus" : "extrapolated", example[e.first].c_str(),
             failed.count(e.first) ? "  FAILED" : "");
    // Writer and reader: the sample, written as unfit writes cells, reads back the same (by net names).
    std::string j = L.to_json();
    Netlist back = read_yosys_json_buffer(j.data(), j.size(), "f2b");
    int same_n = 0;
    for (auto &e : sample) {
      int32_t bi = back.find_cell(e.first);
      m10k::Cell b;
      std::string err;
      bool ok = bi >= 0 && cell_from_netlist(back, uint32_t(bi), b, err);
      CHECK(ok);
      if (!ok)
        continue;
      // Map b's net ids to the original netlist's through the names.
      auto to_nl = [&](int32_t x) -> int32_t {
        if (!net(x))
          return x;
        int32_t n = nl.find_net(back.nets[size_t(x)].name);
        return n < 0 ? -2 : n;
      };
      for (int32_t *p : {&b.clk0, &b.clk1, &b.we, &b.ce, &b.re, &b.a_re, &b.b_we})
        *p = to_nl(*p);
      for (auto *v : {&b.waddr, &b.wdata, &b.raddr, &b.rdata, &b.a_rdata, &b.b_wdata})
        for (auto &x : *v)
          x = to_nl(x);
      auto d = compare(e.second.first, b);
      for (auto &x : d)
        fprintf(stderr, "%s: differs after the netlist round trip: %s\n", e.first.c_str(), x.c_str());
      CHECK(d.empty());
      same_n += d.empty();
    }
    printf("  netlist round trip: %d of %zu sample cells identical\n", same_n, sample.size());

    // ---- against Quartus's block for the same RTL memory ----
    for (const auto &q : quartus) {
      int32_t ci = nl.find_cell(q.cell);
      if (ci < 0 || !exists(q.rbf) || !exists(q.unfit)) {
        printf("  Quartus comparison %s: input not present, skipped\n", q.cell.c_str());
        continue;
      }
      Netlist un = read_yosys_json(q.unfit);
      int32_t qi = un.find_cell(q.block);
      m10k::Cell y, qc;
      std::string err;
      CHECK(qi >= 0 && cell_from_netlist(un, uint32_t(qi), qc, err));
      CHECK(cell_from_netlist(nl, uint32_t(ci), y, err));
      int x = 0, yy = 0;
      sscanf(q.block.c_str(), "M10K_%d_%d", &x, &yy);
      Device dev;
      std::string data = read_file(q.rbf);
      dev.cv().rbf_load(data.data(), uint32_t(data.size()));
      Settings qs = read_settings(dev.cv(), CV::xy2pos(x, yy));
      // Quartus's pin choices: the ones under which its cell encodes to its settings.
      PinChoice pq;
      bool found = false;
      for (int we = -1; we < 2 && !found; we++)
        for (int re = -1; re < 2 && !found; re++)
          for (int ce = -1; ce < 2 && !found; ce++) {
            if ((we >= 0) != (!qc.rom && net(qc.we)) || (re >= 0) != net(qc.re) || (ce >= 0) != net(qc.ce))
              continue;
            Settings b;
            pq = PinChoice{we, re, ce};
            found = encode(qc, pq, b, err) && diff(qs, b).empty();
          }
      CHECK(found);
      PinChoice py;
      py.we = net(y.we) ? pq.we >= 0 ? pq.we : 0 : -1; // the router may take Quartus's pins: compare like with like
      py.re = net(y.re) ? 0 : -1;
      py.ce = net(y.ce) ? 0 : -1;
      Settings ys;
      CHECK(encode(y, py, ys, err));
      auto d = diff(qs, ys);
      auto allowed = allowed_for(qc, y, pq, py);
      std::string sem;
      if (qc.outreg != y.outreg) sem += " outreg(Quartus " + std::to_string(qc.outreg) + ")";
      if (net(qc.ce) != net(y.ce)) sem += std::string(" CE(") + (net(qc.ce) ? "Quartus" : "flow") + ")";
      if (qc.we_inv != y.we_inv) sem += " WE_INV";
      if (pq.we != py.we) sem += " WE pin";
      if (pq.re != py.re) sem += " RE pin";
      if (qc.rdw_old != y.rdw_old) sem += " RDW";
      if (qc.rdclk != y.rdclk) sem += " RDCLK(Quartus " + std::to_string(qc.rdclk) + ")";
      if (qc.init != y.init) sem += " contents";
      printf("  %s (%s) against Quartus %s (%s): %s\n", q.cell.c_str(), config_name(y).c_str(), q.block.c_str(),
             config_name(qc).c_str(), d.empty() ? "settings identical" : ("differences:" + sem).c_str());
      for (auto &e : d) {
        std::string m = e.substr(0, e.find_first_of("=["));
        bool ok = allowed.count(m) || (m.rfind("RAM", 0) == 0 && allowed.count("RAM")) || e.find("more RAM rows") != std::string::npos;
        printf("      %s%s\n", e.c_str(), ok ? "" : "   <- NOT EXPLAINED");
        CHECK(ok);
      }
    }
  }
  printf("total: %d M10K cells, %d cell x pin-choice encodings round-tripped\n", total_cells, total_choices);
  return check_result("m10k_flow");
}
