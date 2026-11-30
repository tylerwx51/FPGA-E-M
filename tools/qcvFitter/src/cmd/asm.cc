// qcvfitter asm <netlist.json> <in.pack> <in.place> <in.route> [--bits f] [--qsf f] [--shell f] [--qsys f]
//               [--no-hints] [--no-verify] -o <out.rbf>
//   Assembles a placed and routed design into an uncompressed .rbf. The
//   .bits side file (opaque blocks, option RAM) defaults to the one the
//   .pack's `meta bits` line names, next to the .pack. See docs/asm.md.
#include "asm/asm.h"
#include "asm/bitclass.h"
#include "asm/drc.h"
#include "asm/unfit.h"
#include "cmd/commands.h"
#include "util/text.h"

#include <cstdio>
#include <fstream>

namespace qcv {

// qcvfitter asm --compare <a.rbf> <b.rbf> [max-lines]
//   Loads both through Mistral and lists the differing configuration bits
//   by G3 class (a logic, b routing, c I/O, d periphery, e unattributed).
static int compare(int argc, char **argv) {
  Device da, db;
  std::string a = read_file(argv[0]), b = read_file(argv[1]);
  da.cv().rbf_load(a.data(), uint32_t(a.size()));
  db.cv().rbf_load(b.data(), uint32_t(b.size()));
  size_t lines = argc > 2 ? size_t(std::stoul(argv[2])) : 100;
  BitDiff d = compare_bits(da.cv(), db.cv(), lines);
  printf("A=%s\nB=%s\n%s", argv[0], argv[1], format_bitdiff(d).c_str());
  printf("total differing bits %llu in %zu owners\n", (unsigned long long)d.total(), d.owners_differing);
  return d.total() ? 4 : 0;
}

int cmd_asm(int argc, char **argv) {
  if (argc >= 3 && std::string(argv[0]) == "--compare")
    return compare(argc - 1, argv + 1);
  std::vector<std::string> pos;
  std::string out, qsf, shell, bits_path;
  AsmOptions opt;
  for (int i = 0; i < argc; i++) {
    std::string a = argv[i];
    if (a == "-o" && i + 1 < argc)
      out = argv[++i];
    else if (a == "--qsf" && i + 1 < argc)
      qsf = argv[++i];
    else if (a == "--shell" && i + 1 < argc)
      shell = argv[++i];
    else if (a == "--qsys" && i + 1 < argc) // H1: checked against the shell's provenance
      opt.qsys = argv[++i];
    else if (a == "--bits" && i + 1 < argc)
      bits_path = argv[++i];
    else if (a == "--no-hints")
      opt.use_hints = false;
    else if (a == "--no-verify")
      opt.verify = false;
    else if (!a.empty() && a[0] != '-')
      pos.push_back(a);
    else {
      pos.clear();
      break;
    }
  }
  if (pos.size() != 4 || out.empty()) {
    fprintf(stderr, "usage: qcvfitter asm <netlist.json> <in.pack> <in.place> <in.route> [--bits f] [--qsf f]\n"
                    "                     [--shell f] [--qsys f] [--no-hints] [--no-verify] -o <out.rbf>\n");
    return 1;
  }
  Timer t;
  Netlist nl = read_yosys_json(pos[0]);
  PackedNetlist pk = read_pack(pos[1]);
  PlaceFile pl = read_place(pos[2]);
  RouteFile rt = read_route(pos[3]);
  if (bits_path.empty())
    for (auto &m : pk.header.meta)
      if (m.first == "bits") {
        std::string dir = pos[1].substr(0, pos[1].rfind('/') + 1);
        bits_path = dir + unescape_name(m.second);
      }
  BitsFile bf;
  bool have_bits = false;
  if (!bits_path.empty()) {
    bf = parse_bits(read_file(bits_path), bits_path);
    have_bits = true;
  }
  Qsf q;
  if (!qsf.empty()) {
    q = read_qsf(qsf);
    opt.qsf = &q;
  }
  opt.shell = shell;
  if (shell.empty()) // H1: the shell unfit wrote beside the .pack (meta shell), as for the .bits
    for (auto &m : pk.header.meta)
      if (m.first == "shell")
        opt.shell = pos[1].substr(0, pos[1].rfind('/') + 1) + unescape_name(m.second);
  double t_read = t.secs();
  Device dev;
  AsmResult r = assemble(dev.cv(), nl, pk, pl, rt, have_bits ? &bf : nullptr, opt);
  double t_asm = t.secs() - t_read;
  for (auto &w : r.warnings)
    fprintf(stderr, "asm: warning: %s\n", w.c_str());
  for (size_t i = 0; i < r.errors.size(); i++)
    if (i < 200)
      fprintf(stderr, "asm: error: %s\n", r.errors[i].c_str());
  printf("asm: %zu LABs, %zu ALMs, %zu nets (%zu routing links), %zu pads, %zu clock buffers, %zu opaque blocks, "
         "%zu hints applied\n",
         r.stats.labs, r.stats.alms, r.stats.nets, r.stats.links, r.stats.pads, r.stats.clkbufs, r.stats.opaque,
         r.stats.hints);
  if (r.stats.xreg_checked && r.errors.empty())
    printf("asm: %zu ALMs: prepack's register choices (x.reg) agree with the cells\n", r.stats.xreg_checked);
  if (!r.errors.empty()) {
    fprintf(stderr, "asm: %zu errors, no bitstream written\n", r.errors.size());
    return 3;
  }
  // Design rules on the routing as given and on the configured device.
  DrcResult dr = drc_route(dev.cv(), rt, true, &nl);
  DrcResult dc = drc_config(dev.cv());
  for (auto *d : {&dr, &dc})
    for (size_t i = 0; i < d->errors.size(); i++)
      if (i < 50)
        fprintf(stderr, "asm: drc: %s\n", d->errors[i].c_str());
  printf("asm: drc: %zu routing violations (%zu checked), %zu configuration violations (%zu checked)\n",
         dr.errors.size(), dr.checked, dc.errors.size(), dc.checked);
  auto data = save_rbf(dev.cv());
  write_file(out, std::string(data.begin(), data.end()));
  printf("asm: read %.2f s, assemble %.2f s, wrote %s (%zu bytes)\n", t_read, t_asm, out.c_str(), data.size());
  return 0;
}

} // namespace qcv
