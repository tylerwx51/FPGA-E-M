// qcvfitter build -- the whole flow for one design (work package INT,
// docs/flow.md): prepack, place, clock buffers, route, sta, asm, drc.
//
//   qcvfitter build <netlist.json> --qsf f --sdc f -o <outdir> [--name N]
//                   [--seed N] [--threads N] [--pins quartus.pin] [--io-banks B,..]
//                   [--place-opt "ARGS"] [--route-opt "ARGS"] [--allow-timing-fail]
//
// Writes <outdir>/<name>.{pack,place,route,sta,sta.rpt,rbf,pin,drc} and
// <outdir>/report.txt. Stops at the first stage that fails, with that stage's
// exit code, and says which one it was.
#include "cmd/commands.h"
#include "alm/alm.h"
#include "blocks/hps/hps_netlist.h"
#include "blocks/hps/sha256.h"
#include "blocks/hps/shell.h"
#include "constraints/constraints.h"
#include "device/device.h"
#include "flow/physmap.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "netlist/netlist.h"
#include "tile/flow.h"
#include "util/text.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <unistd.h>
#include <sstream>
#include <sys/stat.h>

namespace qcv {

namespace {

const char *kUsage =
    "usage: qcvfitter build <netlist.json> --qsf f --sdc f -o <outdir> [--name N] [--seed N] [--threads N]\n"
    "                       [--pins quartus.pin] [--io-banks B,..] [--place-opt \"ARGS\"] [--route-opt \"ARGS\"]\n"
    "                       [--lab-inputs N] [--prepack-local on|off] [--prepack-module-local on|off] [--dup] [--dup-opt \"ARGS\"] [--allow-timing-fail]\n"
    "                       [--shell f.shell] [--qsys soc_system.qsys]\n"
    "                       [--tiles [--tile-cache dir] [--tile-fill F] [--tile-max N] [--tile-only M] [--tile-jobs N]\n"
    "                                [--tile-period ns] [--tile-seed N] [--tile-iters N] [--tile-module-local on|off]]\n";

std::vector<std::string> split_args(const std::string &s) {
  std::vector<std::string> v;
  std::istringstream is(s);
  std::string a;
  while (is >> a)
    v.push_back(a);
  return v;
}

struct Stage {
  std::string name;
  int rc = 0;
  double secs = 0, rss = 0;
};

int run_cmd(int (*fn)(int, char **), const std::string &name, std::vector<std::string> args, std::vector<Stage> &log) {
  std::vector<char *> av;
  for (auto &a : args)
    av.push_back(a.data());
  av.push_back(nullptr);
  printf("\n== build: %s\n", name.c_str());
  fflush(stdout);
  Timer t;
  int rc;
  try {
    rc = fn(int(args.size()), av.data());
  } catch (const Error &e) {
    fprintf(stderr, "qcvfitter %s: %s\n", name.c_str(), e.what());
    rc = 1;
  }
  fflush(stdout);
  log.push_back({name, rc, t.secs(), peak_rss_mib()});
  return rc;
}

// D2-D4 (docs/tiles.md 5): a step that is a library call, logged like a stage.
template <class F> int run_fn(const std::string &name, F fn, std::vector<Stage> &log) {
  printf("\n== build: %s\n", name.c_str());
  fflush(stdout);
  Timer t;
  int rc;
  try {
    rc = fn();
  } catch (const Error &e) {
    fprintf(stderr, "qcvfitter %s: %s\n", name.c_str(), e.what());
    rc = 1;
  }
  fflush(stdout);
  log.push_back({name, rc, t.secs(), peak_rss_mib()});
  return rc;
}

// F2c (docs/hps.md 2): the HPS/DDR shell of a design that instantiates
// soc_system. The design's .qsys is --qsys, else the one its .qsf names
// (QIP_FILE <dir>/synthesis/<name>.qip -> <dir>.qsys beside the .qsf). The
// shell is --shell, else the recorded image (tools/qcvFitter/shell/*.shell)
// whose provenance names that .qsys's sha256. No .qsys, or no shell for it:
// refused (asm checks the pairing again).
std::string select_shell(const std::string &qsf_path, std::string &qsys, std::string &shell) {
  if (qsys.empty()) {
    Qsf q = read_qsf(qsf_path);
    for (auto &g : q.globals)
      if (g.name == "QIP_FILE" && g.value.find("/synthesis/") != std::string::npos) {
        std::string dir = qsf_path.substr(0, qsf_path.rfind('/') + 1);
        qsys = dir + g.value.substr(0, g.value.find('/')) + ".qsys";
      }
    if (qsys.empty())
      return "the design instantiates soc_system, but its .qsf names no Platform Designer .qip; pass --qsys";
  }
  std::string sha = hps::sha256_file(qsys);
  if (sha.empty())
    return "cannot read " + qsys + " (the design's soc_system .qsys; generate it from the project's Makefile, or pass "
           "--qsys)";
  if (!shell.empty())
    return "";
  std::string dir = hps::default_shell_dir();
  std::vector<std::string> hits;
  if (DIR *d = opendir(dir.c_str())) {
    while (dirent *e = readdir(d)) {
      std::string f = e->d_name;
      if (f.size() > 6 && f.substr(f.size() - 6) == ".shell") {
        hps::Shell sh = hps::read_shell(dir + "/" + f);
        if (sh.prov_sha("qsys") == sha)
          hits.push_back(dir + "/" + f);
      }
    }
    closedir(d);
  }
  std::sort(hits.begin(), hits.end());
  if (hits.empty())
    return "no recorded HPS/DDR shell in " + dir + " for " + qsys + " (sha256 " + sha +
           "): record one from a Quartus fit of that .qsys (shell/record.sh, docs/hps.md 2)";
  if (hits.size() > 1) {
    std::string k = hps::read_shell(hits[0]).key();
    for (auto &h : hits)
      if (hps::read_shell(h).key() != k)
        return "two recorded shells with different keys for " + qsys + ": " + hits[0] + ", " + h;
  }
  shell = hits[0];
  return "";
}

} // namespace

int cmd_build(int argc, char **argv) {
  std::string json, qsf, sdc, out, name = "design", pins, banks, place_opt, route_opt, shell, qsys;
  int seed = 1, threads = 4, lab_inputs = 36;
  std::string dup_opt;      // Q1: duplication after the first placement ("" = off)
  bool dup = false;
  bool allow_timing_fail = false;
  bool prepack_local = true; // K3b: local packing (docs/placer.md 9), on in the flow
  // A1 (docs/area.md): kept modules (D1) packed dense; dense packing cannot glue
  // two instances together, and it saves about 10% of each engine's ALMs
  bool prepack_module_local = false;
  bool tiles = false;        // design D: kept modules fitted once per class and stamped (docs/tiles.md)
  tile::BuildOptions topt;
  for (int i = 0; i < argc; i++) {
    std::string a = argv[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= argc)
        throw Error("build: " + a + " needs a value");
      return argv[++i];
    };
    if (a == "--qsf")
      qsf = val();
    else if (a == "--sdc")
      sdc = val();
    else if (a == "-o")
      out = val();
    else if (a == "--name")
      name = val();
    else if (a == "--seed")
      seed = atoi(val().c_str());
    else if (a == "--threads")
      threads = atoi(val().c_str());
    else if (a == "--pins")
      pins = val();
    else if (a == "--io-banks")
      banks = val();
    else if (a == "--place-opt")
      place_opt = val();
    else if (a == "--route-opt")
      route_opt = val();
    else if (a == "--lab-inputs")
      lab_inputs = atoi(val().c_str());
    else if (a == "--dup")
      dup = true;
    else if (a == "--dup-opt")
      dup_opt = val(), dup = true;
    else if (a == "--allow-timing-fail")
      allow_timing_fail = true;
    else if (a == "--shell")
      shell = val();
    else if (a == "--qsys")
      qsys = val();
    else if (a == "--tiles")
      tiles = true;
    else if (a.rfind("--tile-", 0) == 0) {
      std::string v = val();
      if (!tile::parse_option(a, v, topt))
        throw Error("build: unknown option " + a);
    }
    else if (a == "--prepack-local") {
      std::string v = val();
      if (v != "on" && v != "off")
        throw Error("build: --prepack-local on|off");
      prepack_local = v == "on";
    } else if (a == "--prepack-module-local") { // A1
      std::string v = val();
      if (v != "on" && v != "off")
        throw Error("build: --prepack-module-local on|off");
      prepack_module_local = v == "on";
    }
    else if (a[0] != '-' && json.empty())
      json = a;
    else {
      fputs(kUsage, stderr);
      return 1;
    }
  }
  if (json.empty() || qsf.empty() || sdc.empty() || out.empty()) {
    fputs(kUsage, stderr);
    return 1;
  }
  mkdir(out.c_str(), 0755);
  alm::set_default_ext_inputs(lab_inputs); // prepack and place run in this process
  alm::set_local_drives_only(true);         // only FFx1/FFx1L reach the LAB's own inputs without a TD
  std::string P = out + "/" + name;
  std::string th = std::to_string(threads);
  std::vector<Stage> log;
  Timer total;
  std::string failed;
  auto finish = [&](int rc) {
    std::string r = "qcvfitter build report\nnetlist " + json + "\nqsf " + qsf + "\nsdc " + sdc +
                    (shell.empty() ? "" : "\nshell " + shell + "\nqsys " + qsys) + "\nseed " +
                    std::to_string(seed) + "\nlab-inputs " + std::to_string(lab_inputs) +
                    "\nprepack-local " + (prepack_local ? "on" : "off") +
                    "\nprepack-module-local " + (prepack_module_local ? "on" : "off") + "\n" + (tiles ? "tiles on\n" : "");
    for (auto &s : log) {
      char b[160];
      snprintf(b, sizeof b, "stage %-8s rc %d  %7.2f s  peak %6.0f MiB\n", s.name.c_str(), s.rc, s.secs, s.rss);
      r += b;
    }
    char b[160];
    snprintf(b, sizeof b, "total %.2f s\nresult %s\n", total.secs(), rc == 0 ? "PASS" : ("FAIL at " + failed).c_str());
    r += b;
    write_file(out + "/report.txt", r);
    printf("\n%s", r.c_str());
    return rc;
  };

  // 0. the HPS/DDR shell, before anything long runs
  {
    Netlist nl = read_yosys_json(json);
    std::string e;
    bool soc = hps::find_soc_cell(nl, &e) >= 0 || !e.empty();
    if (!e.empty()) {
      fprintf(stderr, "build: %s\n", e.c_str());
      failed = "shell";
      return finish(1);
    }
    if (soc) {
      std::string why = select_shell(qsf, qsys, shell);
      if (!why.empty()) {
        fprintf(stderr, "build: %s\n", why.c_str());
        failed = "shell";
        return finish(1);
      }
      printf("build: soc_system: shell %s (key %s), .qsys %s\n", shell.c_str(), hps::read_shell(shell).key().c_str(),
             qsys.c_str());
    } else if (!shell.empty()) {
      fprintf(stderr, "build: --shell given, but the design has no soc_system\n");
      failed = "shell";
      return finish(1);
    }
  }
  // 1. prepack (with --tiles: pack, floorplan, tile fits, stamps; docs/tiles.md 5)
  if (tiles) {
    if (topt.cache.empty())
      topt.cache = out + "/tiles";
    topt.threads = threads;
    topt.glue_local = prepack_local;
    if (int rc = run_fn("tiles", [&] { return tile::prepare(json, qsf, P, topt); }, log)) {
      failed = "tiles";
      return finish(rc);
    }
  } else if (int rc = run_cmd(cmd_prepack, "prepack",
                              {json, "--qsf", qsf, "-o", P + ".pack", "--local", prepack_local ? "on" : "off",
                               "--module-local", prepack_module_local ? "on" : "off"}, log)) {
    failed = "prepack";
    return finish(rc);
  }
  // 2. place
  {
    // Clock buffers and PLLs are left to step 3, which puts each PLL where its
    // reference pin reaches it and each buffer on a clock mux its pad, PLL
    // counter or logic can reach.
    std::vector<std::string> a = {json, P + ".pack", "-o", P + ".place", "--qsf", qsf, "--seed", std::to_string(seed),
                                  "--threads", th, "--skip-type", "CMUXHG,CMUXVG,FPLL", "--star-weight", "1"};
    if (!pins.empty())
      a.insert(a.end(), {"--pins", pins});
    if (!banks.empty())
      a.insert(a.end(), {"--io-banks", banks});
    if (tiles)
      a.insert(a.end(), {"--fixed", P + ".fixed.place"});
    for (auto &x : split_args(place_opt))
      a.push_back(x);
    if (int rc = run_cmd(cmd_place, "place", a, log)) {
      failed = "place";
      return finish(rc);
    }
  }
  // 2b. physical synthesis (Q1, docs/timing.md): duplicate the drivers of
  // critical high-fanout nets near their sink clusters, then pack and place
  // the new netlist; every later stage uses it (<outdir>/<name>.dup.json).
  if (dup) {
    std::string dj = P + ".dup.json";
    std::vector<std::string> a = {json, P + ".pack", P + ".place", "--sdc", sdc, "-o", dj, "--threads", th,
                                  "--report", P + ".dup.txt"};
    for (auto &x : split_args(dup_opt))
      a.push_back(x);
    if (int rc = run_cmd(cmd_dup, "dup", a, log)) {
      failed = "dup";
      return finish(rc);
    }
    json = dj;
    if (int rc = run_cmd(cmd_prepack, "prepack2",
                         {json, "--qsf", qsf, "-o", P + ".pack", "--local", prepack_local ? "on" : "off"}, log)) {
      failed = "prepack2";
      return finish(rc);
    }
    std::vector<std::string> b = {json, P + ".pack", "-o", P + ".place", "--qsf", qsf, "--seed", std::to_string(seed),
                                  "--threads", th, "--skip-type", "CMUXHG,CMUXVG,FPLL", "--star-weight", "1"};
    if (!pins.empty())
      b.insert(b.end(), {"--pins", pins});
    if (!banks.empty())
      b.insert(b.end(), {"--io-banks", banks});
    for (auto &x : split_args(place_opt))
      b.push_back(x);
    if (int rc = run_cmd(cmd_place, "place2", b, log)) {
      failed = "place2";
      return finish(rc);
    }
  }
  // 3. clock buffers onto the global clock mux their pad reaches; pin file
  {
    printf("\n== build: clocks\n");
    Timer t;
    Netlist nl = read_yosys_json(json);
    PackedNetlist pk = read_pack(P + ".pack");
    PlaceFile pl = read_place(P + ".place");
    Device dev;
    std::vector<std::string> errs;
    for (auto &m : flow::place_clock_buffers(dev, nl, pk, pl, errs))
      printf("%s\n", m.c_str());
    for (auto &e : errs)
      fprintf(stderr, "build: %s\n", e.c_str());
    if (errs.empty()) {
      write_file(P + ".pack", write_pack(pk));
      write_file(P + ".place", write_place(pl));
      // Quartus-style .pin file (ports by ball), so unfit names the ports.
      std::string pf = "-- written by qcvfitter build\n";
      for (const auto &B : pk.blocks) {
        const std::string *pc = B.get("pad");
        const Placement *p = pl.find(B.name);
        if (!pc || !p || !p->placed || p->site.bt != CV::GPIO)
          continue;
        int32_t c = nl.find_cell(*pc);
        if (c < 0)
          continue;
        CellKind k = nl.cells[size_t(c)].kind;
        int32_t pn = nl.pin_net(uint32_t(c), "PAD");
        if (pn < 0)
          continue;
        const CV::pin_info_t *pi = dev.cv().pin_find_pos(CV::xy2pos(p->site.x, p->site.y), p->site.z);
        if (!pi)
          continue;
        pf += nl.nets[size_t(pn)].name + " : " + pi->name + " : " +
              (k == CellKind::IB ? "input" : k == CellKind::OB ? "output" : "bidir") + " : 3.3-V LVTTL : : : Y\n";
      }
      // F2c: the shell's pins (DDR3 and reference voltages), as Quartus lists
      // them, so unfit maps them to soc_system's memory ports.
      if (!shell.empty())
        for (const auto &sp : hps::read_shell(shell).pins) {
          std::string dir = sp.port == "-" ? ""
                            : sp.port.rfind("memory_mem_dq", 0) == 0 ? "bidir"
                            : sp.port.rfind("memory_oct", 0) == 0    ? "input"
                                                                     : "output";
          pf += sp.name + " : " + sp.ball + " : " + dir + " : " + (dir.empty() ? "" : "SSTL-15 Class I") +
                " : : 6A : N\n";
        }
      write_file(P + ".pin", pf);
    }
    log.push_back({"clocks", errs.empty() ? 0 : 1, t.secs(), peak_rss_mib()});
    if (!errs.empty()) {
      failed = "clocks";
      return finish(1);
    }
  }
  // 4. route
  {
    // 500 iterations: with threads the router is not deterministic, and the
    // full 8703173 converged at 166 in one run and stopped at 200 with one
    // overused node in another (docs/flow.md 8). --route-opt overrides.
    // Timing-driven (Q1, docs/timing.md): criticalities from the timing
    // analysis of the design's .sdc between iterations; hot tiles only once
    // the overuse stalls.
    std::vector<std::string> a = {json, P + ".pack", P + ".place", "-o", P + ".route", "--threads", th, "--check",
                                  "--hot", "1", "--hot-after", "-1", "--max-iters", "500", "--timing", "--sdc", sdc,
                                  "--timing-every", "2", "--polish", "12"};
    for (auto &x : split_args(route_opt))
      a.push_back(x);
    if (tiles) {
      if (int rc = run_fn("route", [&] { return tile::route(json, P, topt); }, log)) {
        failed = "route";
        return finish(rc);
      }
    } else if (int rc = run_cmd(cmd_route, "route", a, log)) {
      failed = "route";
      return finish(rc);
    }
  }
  // 5. sta
  if (int rc = run_cmd(cmd_sta, "sta",
                       {json, P + ".pack", P + ".place", P + ".route", "--sdc", sdc, "-o", P + ".sta", "--report",
                        P + ".sta.rpt", "--threads", th},
                       log)) {
    failed = "sta";
    return finish(rc);
  }
  // 6. asm
  std::vector<std::string> asm_args = {json, P + ".pack", P + ".place", P + ".route", "--qsf", qsf, "-o", P + ".rbf"};
  if (!shell.empty())
    asm_args.insert(asm_args.end(), {"--shell", shell, "--qsys", qsys});
  if (int rc = run_cmd(cmd_asm, "asm", asm_args, log)) {
    failed = "asm";
    return finish(rc);
  }
  // 7. drc
  {
    std::vector<std::string> a = {P + ".rbf", "--qsf", qsf, "--netlist", json, "--sta", P + ".sta", "--route",
                                  P + ".route", "-o", P + ".drc"};
    if (!pins.empty())
      a.insert(a.end(), {"--pins", pins});
    if (allow_timing_fail)
      a.push_back("--allow-timing-fail");
    if (!shell.empty())
      a.insert(a.end(), {"--shell", shell});
    if (int rc = run_cmd(cmd_drc, "drc", a, log)) {
      failed = "drc";
      return finish(rc);
    }
  }
  return finish(0);
}

} // namespace qcv
