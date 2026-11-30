// qcvfitter shell extract <in.rbf> --pin <file.pin> [--qsys <soc_system.qsys>] -o <out.shell>
//   Records the HPS/DDR shell image of a Quartus bitstream (H1, docs/hps.md).
// qcvfitter shell check <file.shell> <in.rbf>   shell-owned settings of a bitstream that differ from the image
// qcvfitter shell blank <file.shell> <in.rbf>   shell-owned and HPS settings that are not at their defaults
//                                              (a design without soc_system: expected none)
// qcvfitter shell show <file.shell>             key, provenance and contents in short
// qcvfitter shell map                           soc_system port bits -> HPS block ports and routing nodes (H2)
#include "blocks/hps/hps_map.h"
#include "blocks/hps/sha256.h"
#include "blocks/hps/shell.h"
#include "cmd/commands.h"
#include "util/text.h"

#include <cstdio>
#include <map>

namespace qcv {

namespace {

std::string base(const std::string &p) { return p.substr(p.rfind('/') + 1); }

void load(Device &dev, const std::string &path) {
  std::string rbf = read_file(path);
  dev.cv().rbf_load(rbf.data(), uint32_t(rbf.size()));
}

void summary(const hps::Shell &s) {
  std::map<std::string, size_t> per;
  for (auto &m : s.muxes)
    per[CV::block_type_names[m.bt]]++;
  printf("key %s: %zu pins, %zu GPIO blocks, %zu whole blocks, %zu settings, %zu inverters, %zu raw bits\n",
         s.key().c_str(), s.pins.size(), s.gpio.size(), s.whole.size(), s.muxes.size(), s.invs.size(), s.raw.size());
  for (auto &e : per)
    printf("  settings %-8s %zu\n", e.first.c_str(), e.second);
  for (auto &p : s.prov)
    printf("  %s %s\n", p.first.c_str(), p.second.c_str());
}

int usage() {
  fprintf(stderr, "usage: qcvfitter shell extract <in.rbf> --pin <file.pin> [--qsys <file.qsys>] -o <out.shell>\n"
                  "       qcvfitter shell check <file.shell> <in.rbf>\n"
                  "       qcvfitter shell blank <file.shell> <in.rbf>\n"
                  "       qcvfitter shell show <file.shell>\n"
                  "       qcvfitter shell map\n");
  return 1;
}

} // namespace

int cmd_shell(int argc, char **argv) {
  if (argc < 1)
    return usage();
  std::string sub = argv[0];
  if (sub == "map") {
    Device dev;
    fputs(hps::map_table(dev.cv()).c_str(), stdout);
    return 0;
  }
  if (sub == "show" && argc == 2) {
    summary(hps::read_shell(argv[1]));
    return 0;
  }
  if (sub == "check" && argc == 3) {
    hps::Shell s = hps::read_shell(argv[1]);
    Device dev;
    load(dev, argv[2]);
    size_t n = 0;
    auto d = hps::shell_diff(dev.cv(), s, 50, n);
    for (auto &l : d)
      printf("  %s\n", l.c_str());
    printf("shell %s vs %s: %zu differing shell settings\n", s.key().c_str(), argv[2], n);
    return n ? 4 : 0;
  }
  if (sub == "blank" && argc == 3) {
    hps::Shell s = hps::read_shell(argv[1]);
    Device dev;
    load(dev, argv[2]);
    const CV &cv = dev.cv();
    auto t = hps::shell_touched(cv, s);
    size_t hps_set = 0;
    for (auto &b : cv.bmux_get())
      if (!b.def && hps::is_hps_block(b.btype)) {
        t.push_back(std::string("HPS setting ") + CV::block_type_names[b.btype] + " " + CV::bmux_type_names[b.mux]);
        hps_set++;
      }
    for (auto &i : cv.inv_get()) {
      pnode_t p = cv.rnode_to_pnode(i.node);
      if (!i.def && p && hps::is_hps_block(CV::pn2bt(p))) {
        t.push_back("HPS inverter " + hps::pn_text(p));
        hps_set++;
      }
    }
    for (size_t i = 0; i < t.size() && i < 50; i++)
      printf("  %s\n", t[i].c_str());
    printf("%s: %zu shell-owned or HPS settings not at their defaults (%zu on HPS blocks)\n", argv[2], t.size(), hps_set);
    return t.empty() ? 0 : 4;
  }
  if (sub != "extract")
    return usage();
  std::string in, pin, qsys, out;
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    if (a == "--pin" && i + 1 < argc)
      pin = argv[++i];
    else if (a == "--qsys" && i + 1 < argc)
      qsys = argv[++i];
    else if (a == "-o" && i + 1 < argc)
      out = argv[++i];
    else if (in.empty() && a[0] != '-')
      in = a;
    else
      return usage();
  }
  if (in.empty() || out.empty())
    return usage();
  Timer t;
  Device dev;
  load(dev, in);
  std::vector<std::string> errs;
  std::string pin_text = pin.empty() ? std::string() : read_file(pin);
  auto pins = hps::shell_pins(dev.cv(), pin_text, errs);
  hps::Shell s;
  if (errs.empty())
    s = hps::extract_shell(dev.cv(), pins, errs);
  for (auto &e : errs)
    fprintf(stderr, "shell: error: %s\n", e.c_str());
  if (!errs.empty())
    return 3;
  std::string rbf = read_file(in);
  s.prov.push_back({"source", base(in) + " sha256 " + hps::sha256_hex(rbf)});
  if (!qsys.empty()) {
    std::string h = hps::sha256_file(qsys);
    if (h.empty())
      fail("cannot read " + qsys);
    s.prov.push_back({"qsys", base(qsys) + " sha256 " + h});
  } else
    s.prov.push_back({"qsys", "-"});
  if (!pin.empty())
    s.prov.push_back({"pins", base(pin) + " sha256 " + hps::sha256_hex(pin_text)});
  else
    s.prov.push_back({"pins", "- (qcvFitter's built-in list of this device's HPS DDR3 balls)"});
  write_file(out, hps::write_shell(s));
  summary(s);
  printf("wrote %s (%.2f s)\n", out.c_str(), t.secs());
  return 0;
}

} // namespace qcv
