// qfit command line. Subcommands:
//   qfit extract <model> <base.rbf>   recover and summarise the physical netlist
#include "decode.h"
#include "eco.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <map>
#include <string>

using namespace qfit;

static std::vector<uint8_t> load_file(const char *path) {
  std::ifstream f(path, std::ios::binary);
  if (!f) {
    perror(path);
    exit(2);
  }
  return std::vector<uint8_t>(std::istreambuf_iterator<char>(f), {});
}

static double secs_since(std::chrono::steady_clock::time_point t) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count();
}

static int cmd_extract(int argc, char **argv) {
  if (argc != 2) {
    fprintf(stderr, "usage: qfit extract <model> <base.rbf>\n");
    return 1;
  }
  auto t0 = std::chrono::steady_clock::now();
  CV *cv = CV::get_model(argv[0]);
  if (!cv) {
    fprintf(stderr, "unknown model %s\n", argv[0]);
    return 1;
  }
  auto rbf = load_file(argv[1]);
  cv->rbf_load(rbf.data(), rbf.size());
  double t_load = secs_since(t0);

  auto t1 = std::chrono::steady_clock::now();
  PhysNetlist pn;
  pn.extract(*cv);
  double t_ext = secs_since(t1);

  size_t sinks = 0, wires = 0, no_drv = 0;
  std::map<std::string, size_t> drv_types;
  for (const auto &n : pn.nets) {
    sinks += n.sinks.size();
    wires += n.wires.size();
    if (!n.driver_port)
      no_drv++;
    std::string t = n.driver_port ? CV::block_type_names[CV::pn2bt(n.driver_port)]
                                  : std::string("rnode:") + CV::rnode_type_names[CV::rn2t(n.driver)];
    drv_types[t]++;
  }
  printf("load %.2fs  extract %.2fs\n", t_load, t_ext);
  printf("nets %zu  sinks %zu  wires %zu  nets without block driver %zu\n",
         pn.nets.size(), sinks, wires, no_drv);
  for (const auto &d : drv_types)
    printf("  driver %-12s %zu\n", d.first.c_str(), d.second);
  delete cv;
  return 0;
}

CV *qfit::load_model(const char *model, const char *rbf_path) {
  CV *cv = CV::get_model(model);
  if (!cv) {
    fprintf(stderr, "unknown model %s\n", model);
    exit(1);
  }
  auto rbf = load_file(rbf_path);
  cv->rbf_load(rbf.data(), rbf.size());
  return cv;
}

// qfit sim <model> <rbf> <cycles> [flag=0|1 ...]
// Prints the output pin names, then one line per cycle with each pin's value
// after that cycle's rising edge.
static int cmd_sim(int argc, char **argv) {
  if (argc < 3) {
    fprintf(stderr, "usage: qfit sim <model> <rbf> <cycles> [flag=0|1 ...]\n");
    return 1;
  }
  Conventions c;
  std::map<std::string, bool *> flags = {
      {"lut_in_inv", &c.lut_in_inv},     {"lut_out_inv", &c.lut_out_inv},
      {"pk_sel_pin_when_set", &c.pk_sel_pin_when_set}, {"pk_swap", &c.pk_swap}, {"pin_d_inv", &c.pin_d_inv},
      {"feedback_inv", &c.feedback_inv}, {"powerup_one", &c.powerup_one},
      {"undriven_one", &c.undriven_one}, {"sclr_ignore", &c.sclr_ignore}, {"carry_block_cut", &c.carry_block_cut}, {"sum_inv", &c.sum_inv}, {"clk_bits_swapped", &c.clk_bits_swapped}, {"sload_const", &c.sload_const}, {"carry_block_cut_unless_bto", &c.carry_block_cut_unless_bto}, {"cut_carry", &c.cut_carry}, {"datain_inv", &c.datain_inv}, {"datain_undriven_one", &c.datain_undriven_one},
      {"sclr_active_low", &c.sclr_active_low}, {"en_flip", &c.en_flip}, {"aclr_active_low", &c.aclr_active_low},
  };
  std::string dumpff, force;
  for (int i = 3; i < argc; i++) {
    std::string a = argv[i];
    if (a.rfind("dumpff=", 0) == 0) {
      dumpff = a.substr(7);
      continue;
    }
    if (a.rfind("force=", 0) == 0) {
      force = a.substr(6);
      continue;
    }
    auto eq = a.find('=');
    std::map<std::string, int *> ints = {{"clk_half", &c.clk_half}, {"sclr_half", &c.sclr_half},
                                         {"sload_half", &c.sload_half}, {"pk_half", &c.pk_half},
                                         {"carry_lab_in", &c.carry_lab_in}, {"alm5_force", &c.alm5_force},
                                         {"sclr_mode", &c.sclr_mode}, {"sload_mode", &c.sload_mode},
                                         {"clk_sel_flip", &c.clk_sel_flip}, {"clk_inv_flip", &c.clk_inv_flip}};
    auto ii = eq == std::string::npos ? ints.end() : ints.find(a.substr(0, eq));
    if (ii != ints.end()) {
      *ii->second = atoi(a.substr(eq + 1).c_str());
      continue;
    }
    auto it = flags.find(a.substr(0, eq));
    if (eq == std::string::npos || it == flags.end()) {
      fprintf(stderr, "unknown flag %s\n", argv[i]);
      return 1;
    }
    *it->second = a.substr(eq + 1) != "0";
  }
  CV *cv = load_model(argv[0], argv[1]);
  Design d;
  d.decode(*cv);
  fprintf(stderr, "%s", d.warnings.c_str());
  Sim s(d, c);
  for (const auto &o : d.outputs)
    printf("%s ", o.name.c_str());
  printf("\n");
  int n = atoi(argv[2]);
  // dumpff=<file>: header "x,y,alm,half,ff ..." then every used register's value per cycle.
  FILE *ffo = dumpff.empty() ? nullptr : fopen(dumpff.c_str(), "w");
  std::vector<std::array<int, 3>> used;
  for (size_t i = 0; i < d.alms.size(); i++)
    for (int h = 0; h < 2; h++)
      for (int k = 0; k < 3; k++)
        if (d.alms[i].out[h * 3 + k] >= 0 && d.alms[i].h[h].out_reg[k]) {
          std::array<int, 3> u{int(i), h, k == 0 ? 0 : 1};
          if (used.empty() || used.back() != u)
            used.push_back(u);
        }
  if (ffo) {
    for (auto &u : used)
      fprintf(ffo, "%d,%d,%d,%d,%d ", CV::pos2x(d.alms[u[0]].pos), CV::pos2y(d.alms[u[0]].pos), d.alms[u[0]].idx, u[1], u[2]);
    fprintf(ffo, "\n");
  }
  // force=<file>: one line per cycle with a value (0/1, '-' to leave alone)
  // per register in dumpff column order, loaded before that cycle's edge.
  std::vector<std::string> forced;
  if (!force.empty()) {
    std::ifstream ff(force);
    std::string line;
    while (std::getline(ff, line))
      forced.push_back(line);
  }
  for (int i = 0; i < n; i++) {
    if (i < int(forced.size())) {
      const std::string &row = forced[i];
      for (size_t k = 0; k < used.size() && k < row.size(); k++)
        if (row[k] == '0' || row[k] == '1')
          s.set_ff(used[k][0], used[k][1], used[k][2], row[k] - '0');
      s.resettle();
    }
    s.cycle();
    if (ffo) {
      for (auto &u : used)
        fputc('0' + s.ff(u[0], u[1], u[2]), ffo);
      fputc('\n', ffo);
    }
    uint64_t v = s.outputs();
    for (size_t k = 0; k < d.outputs.size(); k++)
      putchar('0' + ((v >> k) & 1));
    printf(" %d\n", s.comb_passes);
  }
  if (ffo)
    fclose(ffo);
  delete cv;
  return 0;
}

// qfit ffs <model> <rbf>: list registers whose output is routed, as
// "x y alm half ff" (for matching against Quartus back-annotation).
static int cmd_ffs(int argc, char **argv) {
  if (argc != 2)
    return 1;
  CV *cv = load_model(argv[0], argv[1]);
  Design d;
  d.decode(*cv);
  for (const auto &A : d.alms)
    for (int h = 0; h < 2; h++)
      for (int k = 0; k < 3; k++)
        if (A.out[h * 3 + k] >= 0 && A.h[h].out_reg[k])
          printf("%d %d %d %d %d\n", CV::pos2x(A.pos), CV::pos2y(A.pos), A.idx, h, k == 0 ? 0 : 1);
  delete cv;
  return 0;
}

// qfit alm <model> <rbf> <x> <y> <alm>: one ALM's decoded configuration and
// what drives each of its inputs.
static int cmd_alm(int argc, char **argv) {
  if (argc != 5)
    return 1;
  CV *cv = load_model(argv[0], argv[1]);
  Design d;
  d.decode(*cv);
  int x = atoi(argv[2]), y = atoi(argv[3]), a = atoi(argv[4]);
  static const char *in_names[] = {"A", "B", "C", "D", "E0", "F0", "E1", "F1"};
  static const char *out_names[] = {"FFT0", "FFT1", "FFT1L", "FFB0", "FFB1", "FFB1L"};
  for (const auto &A : d.alms) {
    if (int(CV::pos2x(A.pos)) != x || int(CV::pos2y(A.pos)) != y || A.idx != a)
      continue;
    printf("%s %d %d alm %d  mask %016llx arith %d share %d\n", CV::block_type_names[A.bt], x, y, a,
           (unsigned long long)A.mask, A.arith, A.share);
    for (int h = 0; h < 2; h++) {
      const Half &H = A.h[h];
      printf("  %s mode %d ef_f %d pkreg %d%d sload_en %d sclr_dis %d clk %d clr %d fb_ff1 %d out_reg %d%d%d\n",
             h ? "bot" : "top", H.mode, H.ef_sel_f, H.pkreg[0], H.pkreg[1], H.sload_en, H.sclr_dis, H.clk_sel,
             H.clr_sel, H.feedback_ff1, H.out_reg[0], H.out_reg[1], H.out_reg[2]);
    }
    for (int k = 0; k < IN_COUNT; k++)
      if (A.in[k] >= 0)
        printf("  in %-2s <- %s\n", in_names[k], CV::pn2s(d.pn.nets[A.in[k]].driver_port).c_str());
    for (int k = 0; k < OUT_COUNT; k++)
      if (A.out[k] >= 0)
        printf("  out %-5s -> net %d (%zu sinks)\n", out_names[k], A.out[k], d.pn.nets[A.out[k]].sinks.size());
  }
  delete cv;
  return 0;
}

static void save_file(const char *path, const std::vector<uint8_t> &d) {
  std::ofstream f(path, std::ios::binary);
  f.write((const char *)d.data(), d.size());
  if (!f) {
    perror(path);
    exit(2);
  }
}

// Load and save unchanged: checks that Mistral's writer gives a loadable file.
static int cmd_roundtrip(int argc, char **argv) {
  if (argc != 3) {
    fprintf(stderr, "usage: qfit roundtrip <model> <in.rbf> <out.rbf>\n");
    return 1;
  }
  CV *cv = load_model(argv[0], argv[1]);
  std::vector<uint8_t> out;
  cv->rbf_save(out);
  save_file(argv[2], out);
  delete cv;
  return 0;
}

// Resource survey of the decoded design: free LABs/ALMs, carry chain crossings.
static int cmd_survey(int argc, char **argv) {
  if (argc != 2) {
    fprintf(stderr, "usage: qfit survey <model> <rbf>\n");
    return 1;
  }
  CV *cv = load_model(argv[0], argv[1]);
  Design d;
  d.decode(*cv);
  auto alm_free = [&](const Alm &A) {
    for (int k = 0; k < IN_COUNT; k++)
      if (A.in[k] >= 0) return false;
    for (int k = 0; k < OUT_COUNT; k++)
      if (A.out[k] >= 0) return false;
    return true;
  };
  size_t free_alm[2] = {}, free_lab[2] = {}, nlab[2] = {};
  std::map<std::pair<int, int>, int> cross; // (alm0 of crossing chain, tto_dis) counts
  for (size_t l = 0; l < d.labs.size(); l++) {
    const Lab &L = d.labs[l];
    int m = L.bt == CV::MLAB;
    nlab[m]++;
    int nf = 0;
    for (int a = 0; a < 10; a++)
      nf += alm_free(d.alms[L.first_alm + a]);
    free_alm[m] += nf;
    bool ctl = false;
    for (int k = 0; k < 4; k++) ctl |= L.datain[k] >= 0;
    for (int k = 0; k < 2; k++) ctl |= L.clkin[k] >= 0;
    if (nf == 10 && !ctl) free_lab[m]++;
    const Alm &A0 = d.alms[L.first_alm];
    int p = d.carry_prev[L.first_alm];
    bool chain_in = A0.arith && p >= 0 && d.alms[p].arith;
    cross[{chain_in, L.tto_dis}]++;
    const Alm &A5 = d.alms[L.first_alm + 5];
    bool c5 = A5.arith && d.alms[L.first_alm + 4].arith;
    cross[{10 + c5, L.bto_dis}]++;
  }
  if (getenv("QFIT_LIST_FREE"))
    for (const auto &L : d.labs) {
      bool f = true;
      for (int a = 0; a < 10; a++) f &= alm_free(d.alms[L.first_alm + a]);
      for (int k = 0; k < 4; k++) f &= L.datain[k] < 0;
      for (int k = 0; k < 2; k++) f &= L.clkin[k] < 0;
      if (f) printf("free %s %d %d\n", L.bt == CV::LAB ? "LAB" : "MLAB", CV::pos2x(L.pos), CV::pos2y(L.pos));
    }
  printf("LAB: %zu, fully free %zu, free ALMs %zu\n", nlab[0], free_lab[0], free_alm[0]);
  printf("MLAB: %zu, fully free %zu, free ALMs %zu\n", nlab[1], free_lab[1], free_alm[1]);
  for (auto &kv : cross)
    printf("%s=%d dis=%d: %d LABs\n", kv.first.first >= 10 ? "alm4->5 both arith" : "alm9(above)->0 both arith",
           kv.first.first % 10, kv.first.second, kv.second);
  delete cv;
  return 0;
}

// All block settings of one LAB/MLAB (non-default unless "all").
static int cmd_bmux(int argc, char **argv) {
  if (argc < 4) {
    fprintf(stderr, "usage: qfit bmux <model> <rbf> <x> <y> [all]\n");
    return 1;
  }
  CV *cv = load_model(argv[0], argv[1]);
  CV::pos_t pos = CV::xy2pos(atoi(argv[2]), atoi(argv[3]));
  bool any = atoi(argv[2]) < 0; // x < 0: every LAB, LAB-wide settings only
  bool all = argc > 4;
  for (const auto &s : cv->bmux_get()) {
    if (any && s.midx != -1)
      continue;
    if ((!any && s.pos != pos) || (s.btype != CV::LAB && s.btype != CV::MLAB) || (s.def && !all))
      continue;
    printf("%s %s.%d = ", CV::block_type_names[s.btype], CV::bmux_type_names[s.mux], s.midx);
    if (s.type == CV::MT_MUX)
      printf("%s", CV::bmux_type_names[s.s]);
    else if (s.type == CV::MT_RAM) {
      for (size_t i = s.r.size(); i-- > 0;)
        printf("%02x", s.r[i]);
    } else
      printf("%u", s.s);
    printf("%s\n", s.def ? " (def)" : "");
  }
  delete cv;
  return 0;
}

// Routing graph facts around one ALM.
static int cmd_rninfo(int argc, char **argv) {
  CV *cv = load_model(argv[0], argv[1]);
  int x = atoi(argv[2]), y = atoi(argv[3]), a = atoi(argv[4]);
  size_t n = 0, ns = 0, fixed = 0, none = 0;
  for (const auto &r : cv->rnodes()) {
    n++;
    if (r.pattern() == 0xfe) fixed++;
    if (r.pattern() == 0xff) none++;
    for (auto s : r.sources()) { (void)s; ns++; }
  }
  printf("rnodes %zu sources %zu fixed %zu none %zu\n", n, ns, fixed, none);
  CV::pos_t pos = CV::xy2pos(x, y);
  CV::block_type_t bt = CV::LAB;
  for (auto p : cv->mlab_get_pos()) if (p == pos) bt = CV::MLAB;
  static const CV::port_type_t pts[] = {CV::A, CV::B, CV::C, CV::D, CV::E0, CV::F0, CV::E1, CV::F1, CV::FFT0, CV::FFT1, CV::FFT1L, CV::FFB0, CV::FFB1, CV::FFB1L};
  for (auto pt : pts) {
    pnode_t pn = CV::pnode(bt, pos, pt, a, -1);
    rnode_t rn = cv->pnode_to_rnode(pn);
    printf("%s -> %s", CV::pn2s(pn).c_str(), rn ? CV::rn2s(rn).c_str() : "-");
    for (const auto &r : cv->rnodes())
      if (r.id() == rn) {
        printf(" pattern %d sources", r.pattern());
        int k = 0;
        for (auto s : r.sources()) if (k++ < 6) printf(" %s", CV::rn2s(s).c_str());
        printf(" (%d)", k);
      }
    printf("\n");
  }
  for (int i = 0; i < 2; i++) {
    pnode_t pn = CV::pnode(bt, pos, CV::CLKIN, -1, i);
    rnode_t rn = cv->pnode_to_rnode(pn);
    printf("%s -> %s", CV::pn2s(pn).c_str(), rn ? CV::rn2s(rn).c_str() : "-");
    for (const auto &r : cv->rnodes())
      if (r.id() == rn) {
        printf(" pattern %d sources", r.pattern());
        for (auto s : r.sources()) printf(" %s", CV::rn2s(s).c_str());
      }
    printf("\n");
  }
  for (int i = 0; i < 4; i++) {
    pnode_t pn = CV::pnode(bt, pos, CV::DATAIN, -1, i);
    rnode_t rn = cv->pnode_to_rnode(pn);
    printf("%s -> %s\n", CV::pn2s(pn).c_str(), rn ? CV::rn2s(rn).c_str() : "-");
  }
  delete cv;
  return 0;
}

// Every block input and the block output driving it, for diffing two bitstreams.
static int cmd_drivers(int argc, char **argv) {
  if (argc != 2) {
    fprintf(stderr, "usage: qfit drivers <model> <rbf>\n");
    return 1;
  }
  CV *cv = load_model(argv[0], argv[1]);
  PhysNetlist pn;
  pn.extract(*cv);
  for (const auto &n : pn.nets)
    for (size_t k = 0; k < n.sinks.size(); k++)
      if (n.sink_ports[k])
        printf("%s %s\n", CV::pn2s(n.sink_ports[k]).c_str(),
               n.driver_port ? CV::pn2s(n.driver_port).c_str() : CV::rn2s(n.driver).c_str());
  delete cv;
  return 0;
}

int main(int argc, char **argv) {
  if (argc < 2) {
    fprintf(stderr, "usage: qfit <extract|sim> ...\n");
    return 1;
  }
  if (!strcmp(argv[1], "extract"))
    return cmd_extract(argc - 2, argv + 2);
  if (!strcmp(argv[1], "alm"))
    return cmd_alm(argc - 2, argv + 2);
  if (!strcmp(argv[1], "ffs"))
    return cmd_ffs(argc - 2, argv + 2);
  if (!strcmp(argv[1], "drivers"))
    return cmd_drivers(argc - 2, argv + 2);
  if (!strcmp(argv[1], "eco"))
    return cmd_eco(argc - 2, argv + 2);
  if (!strcmp(argv[1], "bmux"))
    return cmd_bmux(argc - 2, argv + 2);
  if (!strcmp(argv[1], "rninfo"))
    return cmd_rninfo(argc - 2, argv + 2);
  if (!strcmp(argv[1], "survey"))
    return cmd_survey(argc - 2, argv + 2);
  if (!strcmp(argv[1], "roundtrip"))
    return cmd_roundtrip(argc - 2, argv + 2);
  if (!strcmp(argv[1], "sim"))
    return cmd_sim(argc - 2, argv + 2);
  fprintf(stderr, "unknown command %s\n", argv[1]);
  return 1;
}
