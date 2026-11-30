// B2: MLAB memory from the open flow (Yosys's MISTRAL_MLAB cells in the
// d204602 netlist): every memory LAB prepack forms is checked by the
// legality model, encoded (pins as a router following the model sets them),
// written to a device, read back, decoded, and compared with its cells; the
// decoded cells, written as unfit netlist cells and read back, equal them too.
// Where a Yosys LAB and a Quartus LAB (hw/fdtd2d's qfit base) implement the
// same RTL memory, their settings are compared and each difference is
// attributed (docs/mlab.md section 6.2).
//
//   test_mlab_yosys [netlist.json] [base.rbf] [fit.rpt]
// Exits 77 (skipped) when the netlist is absent.
#include "alm/packreq.h"
#include "asm/lab.h"
#include "asm/lnetlist.h"
#include "blocks/mlab/mlab.h"
#include "check.h"
#include "device/device.h"
#include "formats/pack.h"
#include "netlist/netlist.h"
#include "prepack/prepack.h"
#include "util/text.h"

#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <regex>
#include <set>
#include <sys/stat.h>

using namespace qcv;
using namespace qcv::mlab;
using qcv::lab::LabPins;

static bool exists(const std::string &p) {
  struct stat st;
  return stat(p.c_str(), &st) == 0;
}

// As in test_mlab.cc: read data on FFT1 / FFB0, read registers on FFT0 / FFB1.
static LabPins model_pins(const MemLab &m, int ck) {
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
      if (B.rdata != NOPIN)
        P.out[a][h ? lab::O_B0 : lab::O_T1] = B.rdata;
      if (B.rreg != NOPIN)
        P.out[a][h ? lab::O_B1 : lab::O_T0] = B.rreg;
    }
  }
  return P;
}

static std::string base_name(std::string s) {
  auto i = s.find(".mem");
  return i == std::string::npos ? s : s.substr(0, i);
}

// Per-ALM settings with the ALM index dropped, as a multiset of texts.
static std::map<std::string, int> classes(const Settings &s, bool lab_wide) {
  std::map<std::string, int> r;
  for (auto &e : s) {
    if ((e.first.second < 0) != lab_wide)
      continue;
    auto k = e.first;
    k.second = -1;
    r[setting_text(k, e.second)]++;
  }
  return r;
}

int main(int argc, char **argv) {
  std::string json = argc > 1 ? argv[1] : "/tmp/qcv/ref/fdtd2d-d204602.json";
  std::string rbf = argc > 2 ? argv[2] : "/home/tyler/.t3/projects/fpga-cpu/hw/fdtd2d/build/qfit-base/base.rbf";
  std::string rpt = argc > 3 ? argv[3] : "/home/tyler/.t3/projects/fpga-cpu/hw/fdtd2d/output_files/fdtd2d.fit.rpt";
  if (!exists(json)) {
    printf("netlist %s not present: skipped\n", json.c_str());
    return 77;
  }
  Netlist nl = read_yosys_json(json);
  PrepackOptions po;
  PrepackStats ps;
  PackedNetlist pk = prepack(nl, po, ps);
  std::map<std::string, const PackedAlm *> by_name;
  for (auto &a : pk.alms)
    by_name[a.name] = &a;
  size_t ncells = 0;
  for (auto &c : nl.cells)
    ncells += c.kind == CellKind::MLAB;

  // Legality model on every ALM of the pack (MLAB ALMs included).
  alm::PackReqs reqs = alm::load_pack_reqs(nl, pk);
  size_t bad_mlab = 0;
  for (auto &b : reqs.bad)
    if (b.find(".mem") != std::string::npos || b.find("mlab") != std::string::npos)
      bad_mlab++;
  CHECK_EQ(bad_mlab, size_t(0));
  for (size_t i = 0; i < reqs.bad.size() && i < 5; i++)
    fprintf(stderr, "rejected: %s\n", reqs.bad[i].c_str());

  Device dev;
  CV &cv = dev.cv();
  cv.clear();
  int nlabs = 0, ok = 0, regs = 0, folded = 0;
  size_t cells_done = 0;
  std::map<std::string, std::vector<std::pair<MemLab, Settings>>> by_mem; // memory name -> LABs
  std::map<std::string, int> per_mem_labs;
  size_t site = 0;
  for (auto &L : pk.labs) {
    if (!L.mlab)
      continue;
    nlabs++;
    std::vector<std::pair<int, const PackedAlm *>> alms;
    for (size_t i = 0; i < L.alms.size(); i++)
      alms.push_back({int(i), by_name.at(L.alms[i])});
    // Every LAB in the pack is also a legal LAB for the model.
    alm::LabState ls(true);
    for (size_t i = 0; i < pk.alms.size(); i++)
      for (auto &a : L.alms)
        if (pk.alms[i].name == a)
          ls.add(reqs.sum[i]);
    CHECK(ls.legal());
    if (!ls.legal())
      fprintf(stderr, "%s: LAB rejected: %s\n", L.name.c_str(), ls.why().c_str());
    MemLab m;
    std::string err;
    if (!from_pack(nl, alms, m, err)) {
      fprintf(stderr, "%s: %s\n", L.name.c_str(), err.c_str());
      CHECK(false);
      continue;
    }
    for (int i = 0; i < ABITS; i++)
      folded += m.waddr[i] == K1;
    pos_t pos = cv.mlab_get_pos()[site++ % cv.mlab_get_pos().size()];
    LabPins P = model_pins(m, 0);
    Settings S;
    if (!encode(m, P, S, err) || !write_settings(cv, pos, S, &err)) {
      fprintf(stderr, "%s: encode: %s\n", L.name.c_str(), err.c_str());
      CHECK(false);
      continue;
    }
    int32_t fresh = 1 << 28;
    auto src = [&](int a, int h, int w) -> int32_t {
      const Bit &B = m.bit[a][h];
      int32_t n = w == 0 ? B.rdata : B.rreg;
      return n != NOPIN ? n : fresh++;
    };
    MemLab d;
    Settings back = read_settings(cv, pos);
    CHECK(back == S);
    if (!decode(back, P, src, d, err)) {
      fprintf(stderr, "%s: decode: %s\n", L.name.c_str(), err.c_str());
      CHECK(false);
      continue;
    }
    auto diff = compare(m, d);
    CHECK(diff.empty());
    for (auto &x : diff)
      fprintf(stderr, "%s: %s\n", L.name.c_str(), x.c_str());
    // Decoded cells as unfit netlist cells, read back: same MemLab.
    {
      LNetlist ln;
      std::map<int32_t, int32_t> to_ln;
      auto mapn = [&](int32_t n) -> int32_t {
        if (n < NET_FIRST_REAL)
          return n == NOPIN ? NOPIN : (n == K1 ? 1 : 0);
        auto it = to_ln.find(n);
        if (it != to_ln.end())
          return it->second;
        int32_t x = ln.add_net("n" + std::to_string(n));
        return to_ln[n] = x;
      };
      MemLab dl = d;
      dl.clk = mapn(d.clk);
      dl.we = mapn(d.we);
      for (auto &w : dl.waddr)
        w = mapn(w);
      for (int a = 0; a < ALMS_PER_LAB; a++) {
        for (auto &r : dl.raddr[a])
          r = mapn(r);
        for (auto &B : dl.bit[a]) {
          B.wdata = mapn(B.wdata);
          B.rdata = mapn(B.rdata);
          B.rreg = mapn(B.rreg);
        }
      }
      PackedNetlist p2;
      for (int a = 0; a < ALMS_PER_LAB; a++) {
        if (!dl.alm_used(a))
          continue;
        PackedAlm PA;
        PA.name = "a" + std::to_string(a);
        for (int h = 0; h < 2; h++)
          if (dl.bit[a][h].used) {
            add_to_lnetlist(dl, a, h, PA.name, ln);
            PA.cell[size_t(SLOT_T_MLAB + h)] = PA.name + (h ? ".b.mlab" : ".t.mlab");
            if (dl.bit[a][h].rreg != NOPIN)
              PA.cell[size_t(h ? SLOT_B_FF1 : SLOT_T_FF0)] = PA.name + (h ? ".b.ff1" : ".t.ff0");
          }
        p2.alms.push_back(PA);
      }
      std::string js = ln.to_json();
      Netlist n2 = read_yosys_json_buffer(js.data(), js.size(), "lab");
      std::vector<std::pair<int, const PackedAlm *>> a2;
      size_t k = 0;
      for (int a = 0; a < ALMS_PER_LAB; a++)
        if (dl.alm_used(a))
          a2.push_back({a, &p2.alms[k++]});
      MemLab r;
      if (!from_pack(n2, a2, r, err)) {
        fprintf(stderr, "%s: cells read back: %s\n", L.name.c_str(), err.c_str());
        CHECK(false);
      } else {
        // Compare in the original net space.
        auto un = [&](int32_t n) -> int32_t {
          if (n < NET_FIRST_REAL)
            return n == NET_CONST0 ? K0 : n == NET_CONST1 ? K1 : NOPIN;
          const std::string &nm = n2.nets[size_t(n)].name;
          return nm.size() > 1 && nm[0] == 'n' ? std::stoi(nm.substr(1)) : NOPIN;
        };
        r.clk = un(r.clk);
        r.we = un(r.we);
        for (auto &w : r.waddr)
          w = un(w);
        for (int a = 0; a < ALMS_PER_LAB; a++) {
          for (auto &x : r.raddr[a])
            x = r.alm_used(a) ? un(x) : x;
          for (auto &B : r.bit[a])
            if (B.used) {
              B.wdata = un(B.wdata);
              B.rdata = B.rdata == NOPIN ? NOPIN : un(B.rdata);
              B.rreg = B.rreg == NOPIN ? NOPIN : un(B.rreg);
            }
        }
        auto d2 = compare(d, r);
        CHECK(d2.empty());
        for (auto &x : d2)
          fprintf(stderr, "%s: cells read back: %s\n", L.name.c_str(), x.c_str());
      }
    }
    ok++;
    for (int a = 0; a < ALMS_PER_LAB; a++)
      for (auto &B : m.bit[a]) {
        cells_done += B.used;
        regs += B.rreg != NOPIN;
      }
    std::string first = alms[0].second->cell[SLOT_T_MLAB];
    std::string mem = base_name(first);
    by_mem[mem].push_back({m, S});
  }
  printf("open flow: %zu MISTRAL_MLAB cells, %d memory LABs, %d encode/decode/compare equal, %zu cells, "
         "%d read registers absorbed, %d constant address bits folded\n",
         ncells, nlabs, ok, cells_done, regs, folded);
  CHECK_EQ(ok, nlabs);
  CHECK_EQ(cells_done, ncells);
  std::map<std::string, std::pair<int, int>> kinds; // memory without engine index -> (memories, LABs)
  for (auto &e : by_mem) {
    std::string k = std::regex_replace(e.first, std::regex("g_eng\\[[0-9]+\\]"), "g_eng[*]");
    kinds[k].first++;
    kinds[k].second += int(e.second.size());
  }
  for (auto &k : kinds)
    printf("  %-40s %3d memories, %3d LABs\n", k.first.c_str(), k.second.first, k.second.second);

  // ---- against Quartus's LABs for the same RTL memory ----------------------------
  if (!exists(rbf) || !exists(rpt)) {
    printf("Quartus bitstream or report not present: comparison skipped\n");
    return check_result("mlab_yosys");
  }
  Device qd;
  {
    std::ifstream f(rbf, std::ios::binary);
    std::vector<uint8_t> data((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    qd.cv().rbf_load(data.data(), uint32_t(data.size()));
  }
  std::ifstream rf(rpt);
  std::string line;
  struct Pair {
    const char *rpt_key, *yosys_mem;
  };
  const Pair pairs[] = {
      {"g_eng[0].u_eng|lut_ram:g_kh[0].u_kh|", "u_core.g_eng[0].u_eng.g_kh[0].u_kh"},
      {"g_eng[0].u_eng|lut_ram:g_ke[0].u_ke|", "u_core.g_eng[0].u_eng.g_ke[0].u_ke"},
      {"g_eng[5].u_eng|lut_ram:g_kh[1].u_kh|", "u_core.g_eng[5].u_eng.g_kh[1].u_kh"},
  };
  std::vector<std::string> lines;
  while (std::getline(rf, line))
    if (line.find("; MLAB ") != std::string::npos)
      lines.push_back(line);
  int compared = 0;
  for (auto &pr : pairs) {
    std::vector<pos_t> qlabs;
    for (auto &l : lines)
      if (l.find(pr.rpt_key) != std::string::npos) {
        std::regex re("LAB_X([0-9]+)_Y([0-9]+)_N0");
        for (auto it = std::sregex_iterator(l.begin(), l.end(), re); it != std::sregex_iterator(); ++it)
          qlabs.push_back(CV::xy2pos(std::stoi((*it)[1]), std::stoi((*it)[2])));
      }
    auto yi = by_mem.find(pr.yosys_mem);
    if (qlabs.empty() || yi == by_mem.end()) {
      fprintf(stderr, "comparison: %s not found\n", pr.yosys_mem);
      CHECK(false);
      continue;
    }
    // Match LABs by bit count (the 21-bit ke table: 20 + 1 in both).
    for (auto &y : yi->second) {
      int ybits = y.first.bits_used();
      for (pos_t qp : qlabs) {
        Settings qs = read_settings(qd.cv(), qp);
        int qbits = 0;
        // Quartus's used bits: halves with a set mask region are not visible
        // without pins; count TPKREG0 entries (used ALMs) instead.
        int qalms = 0, yalms = 0;
        for (auto &e : qs)
          qalms += e.first.first == CV::TPKREG0;
        for (int a = 0; a < ALMS_PER_LAB; a++)
          yalms += y.first.alm_used(a);
        (void)qbits;
        if ((ybits == 1) != (qalms == 1))
          continue;
        // Re-encode the Yosys LAB with Quartus's clock input, so that only
        // real differences remain.
        int ck = qs.count({int(CV::CLK0_INV), -1}) ? 1 : 0;
        Settings ys;
        std::string err;
        encode(y.first, model_pins(y.first, ck), ys, err);
        auto qw = classes(qs, true), yw = classes(ys, true);
        printf("compare %s: Yosys %d bits in %d ALMs, Quartus LAB (%d,%d) %d ALMs\n", pr.yosys_mem, ybits, yalms,
               int(CV::pos2x(qp)), int(CV::pos2y(qp)), qalms);
        bool lab_same = qw == yw;
        printf("  LAB-wide settings: %s\n", lab_same ? "identical" : "differ");
        CHECK(lab_same);
        auto qa = classes(qs, false), ya = classes(ys, false);
        std::set<std::string> keys;
        for (auto &e : qa)
          keys.insert(e.first);
        for (auto &e : ya)
          keys.insert(e.first);
        for (auto &k : keys) {
          int a = qa.count(k) ? qa[k] : 0, b = ya.count(k) ? ya[k] : 0;
          if (a == b)
            continue;
          // Attribution: per used ALM settings scale with the used ALMs;
          // xDFFk = which output port carries the read data (router).
          std::string why;
          if (k.find("DFF") != std::string::npos)
            why = "output port choice (routing)";
          else if (a == qalms && b == yalms)
            why = "one per used ALM";
          else
            why = "UNEXPLAINED";
          printf("  %-32s Quartus %2d  Yosys %2d  (%s)\n", k.c_str(), a, b, why.c_str());
          CHECK(why != "UNEXPLAINED");
        }
        compared++;
        break;
      }
    }
  }
  printf("compared %d Yosys LABs with Quartus LABs of the same memory\n", compared);
  CHECK(compared >= 3);
  return check_result("mlab_yosys");
}
