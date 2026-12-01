// qcvfitter prepack <netlist.json> [--qsf f] -o <out.pack> [options]
//   --density high|low     pair unrelated LUTs / registers (high, default) or only connected ones
//   --chain-spare fill|open  lone registers may (fill, default) or may not use carry-chain ALMs' free slots
//   --no-route-through     register-only ALMs without route-through LUTs (2 registers per ALM)
//   --fit-rpt <file>       compare with a Quartus fit report of the same design
//   --top T                top module
//   --modules on|off       D1: with a hierarchical netlist (kept modules), pack each module once and
//                          replicate it (on, default), or pack the expanded netlist flat (off)
//   --module-dir D         D1: per-module packs and port maps (default <out>.modules)
//   --module-local on|off  A1: --local for the kept modules alone (default: as --local)
// qcvfitter prepack --validate-rbf <file.rbf>
//   decode a Quartus bitstream and check every ALM and LAB with the legality model
// Work package K2; rules and file conventions in docs/alm.md.
#include "alm/packreq.h"
#include "alm/quartus.h"
#include "cmd/commands.h"
#include "constraints/constraints.h"
#include "netlist/netlist.h"
#include "prepack/modpack.h"
#include "prepack/prepack.h"
#include "util/text.h"

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>

namespace qcv {

namespace {

const char *usage = "qcvfitter prepack <netlist.json> [--qsf f] -o <out.pack> [--density high|low] "
                    "[--chain-spare fill|open] [--local on|off] [--module-local on|off] [--no-route-through] [--no-dsp-regs] [--fit-rpt f] [--top T] "
                    "[--modules on|off] [--module-dir D]\n"
                    "qcvfitter prepack --validate-rbf <quartus.rbf>";

// Re-reads every ALM of the written pack and checks it with the model.
size_t check_pack(const Netlist &nl, const PackedNetlist &p, std::string &first) {
  alm::PackReqs r = alm::load_pack_reqs(nl, p);
  if (!r.bad.empty())
    first = r.bad[0];
  return r.bad.size();
}

} // namespace

int cmd_prepack(int argc, char **argv) {
  std::string in, out, rbf, qsf, fit, top, moddir;
  bool modules = true;
  PrepackOptions opt;
  for (int i = 0; i < argc; i++) {
    std::string a = argv[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= argc)
        throw Error("prepack: " + a + " needs a value");
      return argv[++i];
    };
    if (a == "--validate-rbf")
      rbf = val();
    else if (a == "-o")
      out = val();
    else if (a == "--qsf")
      qsf = val();
    else if (a == "--fit-rpt")
      fit = val();
    else if (a == "--top")
      top = val();
    else if (a == "--density") {
      std::string v = val();
      if (v != "high" && v != "low")
        throw Error("prepack: --density high|low");
      opt.dense = v == "high";
    } else if (a == "--local") {
      std::string v = val();
      if (v != "on" && v != "off")
        throw Error("prepack: --local on|off");
      opt.local = v == "on";
    } else if (a == "--module-local") { // A1: kept modules' own locality (default: as --local)
      std::string v = val();
      if (v != "on" && v != "off")
        throw Error("prepack: --module-local on|off");
      opt.module_local = v == "on";
    } else if (a == "--chain-spare") {
      std::string v = val();
      if (v != "fill" && v != "open")
        throw Error("prepack: --chain-spare fill|open");
      opt.chain_fill = v == "fill";
    } else if (a == "--modules") {
      std::string v = val();
      if (v != "on" && v != "off")
        throw Error("prepack: --modules on|off");
      modules = v == "on";
    } else if (a == "--module-dir") {
      moddir = val();
    } else if (a == "--no-route-through")
      opt.route_through = false;
    else if (a == "--no-dsp-regs") // B3
      opt.dsp_regs = false;
    else if (a[0] != '-' && in.empty())
      in = a;
    else {
      fprintf(stderr, "usage: %s\n", usage);
      return 1;
    }
  }
  if (!rbf.empty()) {
    Timer t;
    auto r = alm::validate_rbf(rbf);
    printf("%s", r.text().c_str());
    printf("time %.2f s\n", t.secs());
    return r.alms_ok == r.alms_used && r.labs_ok == r.labs_used ? 0 : 3;
  }
  if (in.empty() || out.empty()) {
    fprintf(stderr, "usage: %s\n", usage);
    return 1;
  }
  Timer t;
  ReadOptions ro;
  ro.top = top;
  Netlist nl = read_yosys_json(in, ro);
  double t_read = t.secs();
  Qsf q;
  if (!qsf.empty()) {
    // F2a: FAST_OUTPUT_REGISTER pads take their register (flow/padpack.h);
    // any that cannot are listed in the statistics.
    q = read_qsf(qsf);
    opt.qsf = &q;
  }
  PrepackStats st;
  PackedNetlist p;
  HierPack hp;
  bool hier = modules && !nl.modules.empty();
  if (hier) {
    // D1 (docs/modules.md 4): each kept module packed once, replicated per instance
    Timer th;
    hp = prepack_modules(nl, opt);
    p = std::move(hp.whole);
    st = hp.glue;
    st.secs = th.secs();
    if (moddir.empty())
      moddir = out + ".modules";
    std::filesystem::create_directories(moddir);
    for (const ModulePack &mp : hp.modules) {
      std::string base = moddir + "/" + escape_name(nl.modules[mp.module].name);
      write_file(base + ".pack", write_module_pack(nl, mp));
      write_file(base + ".ports", write_port_map(nl, mp.module));
    }
  } else {
    p = prepack(nl, opt, st);
  }
  p.header.meta.push_back({"source", escape_name(in)});
  p.header.meta.push_back({"options", std::string("density=") + (opt.dense ? "high" : "low") +
                                          ",chain-spare=" + (opt.chain_fill ? "fill" : "open") +
                                          (opt.local ? ",local=on" : "") + (hier ? ",modules=on" : "") +
                                          (hier && opt.module_local >= 0 ? std::string(",module-local=") + (opt.module_local ? "on" : "off") : "") +
                                          ",route-through=" + (opt.route_through ? "on" : "off")});
  auto errs = p.validate();
  if (!errs.empty()) {
    for (auto &e : errs)
      fprintf(stderr, "validate: %s\n", e.c_str());
    return 3;
  }
  std::string text = write_pack(p);
  {
    std::ofstream f(out, std::ios::binary);
    f << text;
    if (!f)
      throw Error("cannot write " + out);
  }
  double t_pack = st.secs;
  Timer tc;
  std::string first;
  size_t bad = check_pack(nl, p, first);
  if (hier) {
    printf("glue (cells outside kept instances):\n%s", st.text().c_str());
    for (const ModulePack &mp : hp.modules)
      printf("module %s (hash %s, x%zu):\n%s", nl.modules[mp.module].name.c_str(),
             fmt_hex64(nl.modules[mp.module].hash).c_str(), mp.instances.size(), mp.st.text().c_str());
    printf("%s", hp.text().c_str());
    printf("files     %zu module packs and port maps in %s\n", hp.modules.size(), moddir.c_str());
  } else {
    printf("%s", st.text().c_str());
  }
  printf("check     %zu ALMs re-read from the pack: %zu legal%s%s\n", p.alms.size(), p.alms.size() - bad,
         bad ? "; first rejection: " : "", first.c_str());
  printf("time      read %.2f s, prepack %.2f s, check %.2f s, total %.2f s; peak RSS %.0f MiB\n", t_read, t_pack,
         tc.secs(), t.secs(), peak_rss_mib());
  if (!fit.empty()) {
    FitReportNumbers q = read_fit_report(fit);
    if (!q.ok) {
      printf("quartus   no numbers in %s\n", fit.c_str());
    } else {
      size_t logic = st.alms - st.alm_mlab;
      printf("quartus   ALMs needed %ld, used %ld (LUT+reg %ld, LUT %ld, reg %ld, memory %ld); LABs %ld; "
             "registers %ld; LUTs for logic %ld, route-throughs %ld\n",
             q.alms_needed, q.alms_used, q.alms_lut_reg, q.alms_lut, q.alms_reg, q.alms_mem, q.labs, q.registers,
             q.luts_logic, q.route_through);
      printf("compare   ALMs %zu vs Quartus used %ld (%+.1f%%), needed %ld (%+.1f%%); registers %zu vs %ld\n", st.alms,
             q.alms_used, 100.0 * (double(st.alms) - q.alms_used) / q.alms_used, q.alms_needed,
             100.0 * (double(st.alms) - q.alms_needed) / std::max(1L, q.alms_needed), st.regs, q.registers);
      (void)logic;
    }
  }
  return bad ? 3 : 0;
}

} // namespace qcv
