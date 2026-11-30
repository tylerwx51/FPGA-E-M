// qcvfitter info <netlist.json> [--qsf f] [--sdc f] [--top T] [--depth N]
//                [--issues N] [--model M] [--no-device]
// Cell counts by type and by instance, load time and memory, invariant
// problems, constraint summary, and device site counts.
#include "cmd/commands.h"
#include "constraints/constraints.h"
#include "device/device.h"
#include "netlist/netlist.h"
#include "util/text.h"

#include <algorithm>
#include <array>
#include <memory>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>

namespace qcv {

namespace {

// Column order of tools/qcvFitter/synth/by_module.py, so the totals compare 1:1.
const CellKind table_kinds[] = {CellKind::ALUT2, CellKind::ALUT3,      CellKind::ALUT4,  CellKind::ALUT5,
                                CellKind::ALUT6, CellKind::ALUT_ARITH, CellKind::NOT,    CellKind::FF,
                                CellKind::MLAB,  CellKind::M10K,       CellKind::MUL18X18, CellKind::MUL27X27};

using Counts = std::array<size_t, size_t(CellKind::COUNT)>;

std::string row(const Counts &c) {
  std::string s;
  for (CellKind k : table_kinds)
    if (c[size_t(k)]) {
      if (!s.empty())
        s += ' ';
      s += std::string(cell_kind_name(k)) + "=" + std::to_string(c[size_t(k)]);
    }
  return s;
}

std::string port_bit_name(const TopPort &p, size_t i) {
  return p.nets.size() == 1 ? p.name : p.name + "[" + std::to_string(i) + "]";
}

void usage() {
  fprintf(stderr, "usage: qcvfitter info <netlist.json> [--qsf f] [--sdc f] [--top T] [--depth N] [--issues N]\n"
                  "                      [--model M] [--no-device]\n");
}

} // namespace

int cmd_info(int argc, char **argv) {
  std::string json, qsf_path, sdc_path, top, model = DEFAULT_MODEL;
  int depth = 1;
  size_t max_issues = 10;
  bool device = true;
  for (int i = 0; i < argc; i++) {
    std::string a = argv[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= argc) {
        usage();
        exit(1);
      }
      return argv[++i];
    };
    if (a == "--qsf")
      qsf_path = val();
    else if (a == "--sdc")
      sdc_path = val();
    else if (a == "--top")
      top = val();
    else if (a == "--depth")
      depth = atoi(val().c_str());
    else if (a == "--issues")
      max_issues = size_t(atoi(val().c_str()));
    else if (a == "--model")
      model = val();
    else if (a == "--no-device")
      device = false;
    else if (a[0] == '-') {
      usage();
      return 1;
    } else if (json.empty())
      json = a;
    else {
      usage();
      return 1;
    }
  }
  if (json.empty()) {
    usage();
    return 1;
  }

  // ---------------------------------------------------------------- netlist
  Timer t;
  ReadOptions ro;
  ro.top = top;
  ro.fitter_rewrites = false; // F2c: Yosys's netlist as written (the stages see the rewritten one)
  Netlist nl = read_yosys_json(json, ro);
  double load_s = t.secs();
  printf("netlist   %s (top %s)\n", json.c_str(), nl.top.c_str());
  printf("load      %.2f s, peak memory %.0f MiB\n", load_s, peak_rss_mib());
  printf("hash      %s\n", fmt_hex64(nl.hash).c_str());
  size_t port_bits = 0;
  for (const auto &p : nl.ports)
    port_bits += p.nets.size();
  printf("size      %zu cells, %zu nets, %zu pins, %zu ports (%zu bits), %zu instances\n", nl.cells.size(),
         nl.nets.size() - NET_FIRST_REAL, nl.pins.size(), nl.ports.size(), port_bits, nl.instances.size() - 1);

  Counts total{};
  std::map<std::string, size_t> other_types;
  for (const Cell &c : nl.cells) {
    total[size_t(c.kind)]++;
    if (c.kind == CellKind::BLACKBOX || c.kind == CellKind::OTHER)
      other_types[nl.type_name(c)]++;
  }
  printf("\ncells by type\n");
  for (size_t k = 0; k < size_t(CellKind::COUNT); k++)
    if (total[k] && CellKind(k) != CellKind::BLACKBOX && CellKind(k) != CellKind::OTHER)
      printf("  %-18s %8zu\n", cell_kind_name(CellKind(k)), total[k]);
  for (const auto &e : other_types)
    printf("  %-18s %8zu  (%s)\n", e.first.c_str(), e.second,
           std::any_of(nl.cells.begin(), nl.cells.end(),
                       [&](const Cell &c) { return c.kind == CellKind::BLACKBOX && nl.type_name(c) == e.first; })
               ? "black box"
               : "unknown type, kept generically");
  printf("total     %s\n", row(total).c_str());
  size_t halves = total[size_t(CellKind::ALUT2)] + total[size_t(CellKind::ALUT3)] + total[size_t(CellKind::ALUT4)] +
                  total[size_t(CellKind::ALUT5)] + total[size_t(CellKind::ALUT6)] +
                  total[size_t(CellKind::ALUT_ARITH)] + total[size_t(CellKind::MLAB)];
  printf("ALUT halves (LUT + arith + MLAB): %zu of 83820\n", halves);
  printf("DSP: %zu MUL18X18 + %zu MUL27X27 (+%zu MUL9X9)\n", total[size_t(CellKind::MUL18X18)],
         total[size_t(CellKind::MUL27X27)], total[size_t(CellKind::MUL9X9)]);

  // By instance at the requested depth.
  std::map<std::string, Counts> by_inst;
  for (const Cell &c : nl.cells) {
    std::string p = nl.instance_prefix(c.inst, depth);
    by_inst[p.empty() ? std::string("(top)") : p][size_t(c.kind)]++;
  }
  std::vector<std::pair<std::string, Counts>> rows(by_inst.begin(), by_inst.end());
  auto sum = [](const Counts &c) {
    size_t s = 0;
    for (size_t v : c)
      s += v;
    return s;
  };
  std::stable_sort(rows.begin(), rows.end(), [&](auto &a, auto &b) { return sum(a.second) > sum(b.second); });
  printf("\ncells by instance (depth %d, %zu groups)\n", depth, rows.size());
  for (size_t i = 0; i < rows.size() && i < 40; i++)
    printf("  %-28s %7zu  %s\n", rows[i].first.c_str(), sum(rows[i].second), row(rows[i].second).c_str());
  if (rows.size() > 40)
    printf("  ... %zu more\n", rows.size() - 40);

  // D1: kept modules of a hierarchical netlist (docs/modules.md)
  if (!nl.modules.empty()) {
    printf("\nkept modules (%zu; instances expanded, names exact)\n", nl.modules.size());
    for (const ModuleDef &m : nl.modules) {
      size_t bits = 0;
      for (const TopPort &tp : m.def->ports)
        bits += tp.nets.size();
      printf("  %-28s hash %s  %6zu cells  %5zu port bits  x%zu  (%s%s)\n", m.name.c_str(),
             fmt_hex64(m.hash).c_str(), m.def->cells.size(), bits, m.instances.size(),
             nl.modinsts[m.instances[0]].path.c_str(), m.instances.size() > 1 ? ", ..." : "");
    }
  }

  printf("\nchecks    %zu multiply driven nets, %zu undriven nets, %zu inputs tied to x\n", nl.n_multi_driven,
         nl.n_undriven, nl.n_x_sinks);
  for (size_t i = 0; i < nl.issues.size() && i < max_issues; i++)
    printf("  %s\n", nl.issues[i].c_str());
  if (nl.issues.size() > max_issues)
    printf("  ... %zu more (--issues N)\n", nl.issues.size() - max_issues);

  // ---------------------------------------------------------------- constraints
  std::unique_ptr<Device> dev;
  if (device) {
    Timer td;
    dev.reset(new Device(model));
    printf("\ndevice    %s, %d x %d tiles (loaded in %.2f s)\n", model.c_str(), dev->width(), dev->height(),
           td.secs());
    auto n = [&](block_type_t bt) { return dev->tiles(bt).size(); };
    printf("  LAB      %5zu tiles, %6zu ALM sites\n", n(CV::LAB), dev->sites(CV::LAB).size());
    printf("  MLAB     %5zu tiles, %6zu ALM sites (LAB-capable, also LUTRAM)\n", n(CV::MLAB),
           dev->sites(CV::MLAB).size());
    printf("  M10K     %5zu\n  DSP      %5zu\n", n(CV::M10K), n(CV::DSP));
    printf("  GPIO     %5zu tiles, %6zu bonded pads\n", n(CV::GPIO), dev->sites(CV::GPIO).size());
    printf("  FPLL     %5zu\n  CMUXHG/VG/CR %zu/%zu/%zu (global/regional clock muxes), CBUF %zu\n", n(CV::FPLL),
           n(CV::CMUXHG), n(CV::CMUXVG), n(CV::CMUXCR), n(CV::CBUF));
    size_t hps = 0;
    for (auto &e : dev->block_type_counts())
      if (std::string(CV::block_type_names[e.first]).rfind("HPS_", 0) == 0)
        hps += e.second;
    printf("  HPS      %5zu blocks (HPS_*), JTAG %zu\n", hps, n(CV::JTAG));
    printf("  other   ");
    for (auto &e : dev->block_type_counts()) {
      std::string nm = CV::block_type_names[e.first];
      if (nm.rfind("HPS_", 0) == 0 || e.first == CV::LAB || e.first == CV::MLAB || e.first == CV::M10K ||
          e.first == CV::DSP || e.first == CV::GPIO || e.first == CV::FPLL || e.first == CV::CMUXHG ||
          e.first == CV::CMUXVG || e.first == CV::CMUXCR || e.first == CV::CBUF || e.first == CV::JTAG)
        continue;
      printf(" %s=%zu", nm.c_str(), e.second);
    }
    printf("\n");
  }

  if (!qsf_path.empty()) {
    Qsf q = read_qsf(qsf_path);
    printf("\nqsf       %s\n", qsf_path.c_str());
    printf("  device %s (%s), top %s; %zu global, %zu instance, %zu location assignments\n", q.device.c_str(),
           q.family.c_str(), q.top.c_str(), q.globals.size(), q.instances.size(), q.locations.size());
    if (!q.top.empty() && q.top != nl.top)
      printf("  warning: qsf top %s differs from netlist top %s\n", q.top.c_str(), nl.top.c_str());
    if (dev && !q.device.empty() && q.device != dev->model())
      printf("  warning: qsf device %s differs from model %s\n", q.device.c_str(), dev->model().c_str());
    size_t placed = 0, unplaced = 0, badpin = 0;
    std::map<std::string, size_t> standards, strengths;
    std::vector<std::string> missing;
    for (const TopPort &p : nl.ports)
      for (size_t i = 0; i < p.nets.size(); i++) {
        std::string b = port_bit_name(p, i);
        auto as = q.assignments(b);
        if (as.count("IO_STANDARD"))
          standards[as["IO_STANDARD"]]++;
        if (as.count("CURRENT_STRENGTH_NEW"))
          strengths[as["CURRENT_STRENGTH_NEW"]]++;
        std::string loc = q.location(b);
        if (loc.empty()) {
          unplaced++;
          if (missing.size() < 8)
            missing.push_back(b);
          continue;
        }
        placed++;
        if (dev && !dev->pin(loc)) {
          badpin++;
          printf("  warning: %s -> %s is not a pin of %s\n", b.c_str(), loc.c_str(), dev->model().c_str());
        }
      }
    printf("  netlist port bits: %zu with a location, %zu without", placed, unplaced);
    for (auto &m : missing)
      printf(" %s", m.c_str());
    printf(unplaced > missing.size() ? " ...\n" : "\n");
    if (badpin)
      printf("  %zu locations are not pins of the device\n", badpin);
    for (auto &e : standards)
      printf("  IO_STANDARD %-34s %zu bits\n", ('"' + e.first + '"').c_str(), e.second);
    for (auto &e : strengths)
      printf("  CURRENT_STRENGTH_NEW %-25s %zu bits\n", ('"' + e.first + '"').c_str(), e.second);
    std::map<std::string, size_t> names;
    for (const auto &a : q.instances)
      names[a.name]++;
    printf("  instance assignment kinds:");
    for (auto &e : names)
      printf(" %s=%zu", e.first.c_str(), e.second);
    printf("\n");
    for (auto &u : q.unknown)
      printf("  not understood: %s\n", u.c_str());
  }

  if (!sdc_path.empty()) {
    Sdc s = read_sdc(sdc_path);
    printf("\nsdc       %s\n", sdc_path.c_str());
    for (const auto &c : s.clocks) {
      printf("  clock %s period %.3f ns on %s{", c.name.c_str(), c.period_ns, c.targets.kind.c_str());
      for (size_t i = 0; i < c.targets.patterns.size(); i++)
        printf("%s%s", i ? " " : "", c.targets.patterns[i].c_str());
      printf("}\n");
    }
    for (const auto &g : s.generated)
      printf("  generated clock %s (x%d/%d)\n", g.name.c_str(), g.multiply_by, g.divide_by);
    printf("  derive_pll_clocks %s, derive_clock_uncertainty %s\n", s.derive_pll_clocks ? "yes" : "no",
           s.derive_clock_uncertainty ? "yes" : "no");
    size_t fp = 0, mc = 0, md = 0;
    for (const auto &e : s.exceptions)
      (e.kind == SdcException::FALSE_PATH ? fp : e.kind == SdcException::MULTICYCLE ? mc : md)++;
    printf("  %zu clock groups, %zu false paths, %zu multicycle, %zu min/max delay, %zu I/O delays, %zu uncertainties\n",
           s.groups.size(), fp, mc, md, s.io_delays.size(), s.uncertainties.size());
    for (auto &u : s.unknown)
      printf("  not understood: %s\n", u.c_str());
  }
  return 0;
}

} // namespace qcv
