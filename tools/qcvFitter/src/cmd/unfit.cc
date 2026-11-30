// qcvfitter unfit <in.rbf> -o <prefix> [--pin calib.pin] [--no-verify]
//   Decodes a configured bitstream (e.g. a Quartus fit, as reference data)
//   into <prefix>.json (netlist), .pack, .place, .route and .bits (opaque
//   block settings and the option RAM). `qcvfitter asm` of these files gives
//   the same configuration. See docs/asm.md.
// qcvfitter unfit --consts <uncompressed.rbf>    C++ tables for devextra.cc
// qcvfitter unfit --survey <in.rbf>              non-default settings by block (development)
#include "asm/bitclass.h"
#include "asm/devextra.h"
#include "asm/unfit.h"
#include "cmd/commands.h"
#include "util/text.h"

#include <cstdio>
#include <map>

namespace qcv {

static void load_rbf(Device &dev, const std::string &path) {
  std::string rbf = read_file(path);
  dev.cv().rbf_load(rbf.data(), uint32_t(rbf.size()));
}

static int survey(const char *path) {
  Device dev;
  load_rbf(dev, path);
  CV &cv = dev.cv();
  std::map<std::string, int> cnt;
  for (auto &s : cv.bmux_get()) {
    if (s.def)
      continue;
    std::string k = std::string(CV::block_type_names[s.btype]) + "." + CV::bmux_type_names[s.mux];
    if (s.btype != CV::LAB && s.btype != CV::MLAB) {
      printf("bmux %s(%d,%d).%s[%d] = %s\n", CV::block_type_names[s.btype], CV::pos2x(s.pos), CV::pos2y(s.pos),
             CV::bmux_type_names[s.mux], s.midx, bmux_value_text(s).c_str());
      k += "=" + bmux_value_text(s);
    }
    cnt[k]++;
  }
  for (auto &e : cnt)
    printf("count %-40s %d\n", e.first.c_str(), e.second);
  for (auto &i : cv.inv_get())
    if (!i.def) {
      pnode_t pn = cv.rnode_to_pnode(i.node);
      printf("inv %s %s = %d\n", rnode_name(i.node).c_str(), pn ? CV::pn2s(pn).c_str() : "-", i.value);
    }
  return 0;
}

int cmd_unfit(int argc, char **argv) {
  if (argc == 2 && std::string(argv[0]) == "--survey")
    return survey(argv[1]);
  if (argc == 2 && std::string(argv[0]) == "--consts") {
    Device dev;
    load_rbf(dev, argv[1]);
    fputs(dump_constants(dev.cv()).c_str(), stdout);
    return 0;
  }
  std::string in, prefix;
  UnfitOptions opt;
  for (int i = 0; i < argc; i++) {
    std::string a = argv[i];
    if (a == "-o" && i + 1 < argc)
      prefix = argv[++i];
    else if (a == "--pin" && i + 1 < argc)
      opt.pin_file = argv[++i];
    else if (a == "--no-verify")
      opt.verify = false;
    else if (in.empty() && a[0] != '-')
      in = a;
    else {
      in.clear();
      break;
    }
  }
  if (in.empty() || prefix.empty()) {
    fprintf(stderr, "usage: qcvfitter unfit <in.rbf> -o <prefix> [--pin <file.pin>] [--no-verify]\n"
                    "       writes <prefix>.json .pack .place .route .bits\n");
    return 1;
  }
  Timer t;
  Device dev;
  load_rbf(dev, in);
  double t_load = t.secs();
  auto slash = prefix.rfind('/');
  opt.bits_ref = (slash == std::string::npos ? prefix : prefix.substr(slash + 1)) + ".bits";
  UnfitResult r = unfit(dev.cv(), opt);
  double t_unfit = t.secs() - t_load;
  write_file(prefix + ".json", r.json);
  write_file(prefix + ".pack", write_pack(r.pack));
  write_file(prefix + ".place", write_place(r.place));
  write_file(prefix + ".route", write_route(r.route));
  write_file(prefix + ".bits", r.bits);
  if (!r.shell.empty()) // H1: the HPS/DDR shell image (docs/hps.md)
    write_file(prefix + ".shell", r.shell);
  printf("%s", format_unfit_stats(r.stats).c_str());
  printf("load %.2f s, unfit %.2f s, write %.2f s\n", t_load, t_unfit, t.secs() - t_load - t_unfit);
  return r.stats.problems.empty() ? 0 : 3;
}

} // namespace qcv
