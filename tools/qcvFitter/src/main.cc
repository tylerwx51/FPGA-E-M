// qcvfitter: fits a Yosys netlist onto the DE10-Nano's Cyclone V. One binary,
// one subcommand per stage (see PLAN.md, README.md).
#include "cmd/commands.h"
#include "util/text.h"

#include <cstdio>
#include <cstring>

namespace {

struct Command {
  const char *name;
  int (*fn)(int, char **);
  const char *help;
};

const Command commands[] = {
    {"info", qcv::cmd_info, "netlist, constraint and device summary"},
    {"build", qcv::cmd_build, "netlist + .qsf + .sdc -> every stage, .rbf, drc (docs/flow.md)"},
    {"prepack", qcv::cmd_prepack, "netlist -> packed netlist (.pack)        [K2, stub]"},
    {"place", qcv::cmd_place, "packed netlist -> placement (.place)      [K3, stub]"},
    {"clocks", qcv::cmd_clocks, "clock buffers onto global clock muxes; .pin file (build's step 3)"},
    {"route", qcv::cmd_route, "placement -> routing (.route)             [K4, stub]"},
    {"sta", qcv::cmd_sta, "timing analysis (.sta)                    [K5, stub]"},
    {"dup", qcv::cmd_dup, "duplicate drivers of critical high-fanout nets (netlist -> netlist) [Q1]"},
    {"asm", qcv::cmd_asm, "bitstream assembly (.rbf)                 [K6, stub]"},
    {"drc", qcv::cmd_drc, "bitstream design rule check               [K6, stub]"},
    {"bitsim", qcv::cmd_bitsim, "simulate the bitstream against the RTL     [K6, stub]"},
    {"unfit", qcv::cmd_unfit, "bitstream -> netlist + .pack/.place/.route (reference data) [K6, stub]"},
    {"shell", qcv::cmd_shell, "HPS/DDR shell image: extract, check, show, map [H1]"},
    {"modules", qcv::cmd_modules, "kept modules of a hierarchical netlist: hashes, boundaries [D1]"},
    {"tile", qcv::cmd_tile, "design D: floorplan, tile fit, stamped-copy comparison [D2-D4]"},
    {"rbf2route", qcv::cmd_rbf2route, "routing of an existing bitstream -> .route (reference data)"},
};

void usage() {
  fprintf(stderr, "usage: qcvfitter <command> [args]\n\ncommands:\n");
  for (const auto &c : commands)
    fprintf(stderr, "  %-9s %s\n", c.name, c.help);
}

} // namespace

int qcv::not_implemented(const char *name, const char *package, const char *usage) {
  fprintf(stderr, "qcvfitter %s: not implemented yet (work package %s)\nusage: %s\n", name, package, usage);
  return 2;
}

int main(int argc, char **argv) {
  if (argc < 2 || !strcmp(argv[1], "-h") || !strcmp(argv[1], "--help")) {
    usage();
    return argc < 2 ? 1 : 0;
  }
  for (const auto &c : commands)
    if (!strcmp(argv[1], c.name)) {
      try {
        return c.fn(argc - 2, argv + 2);
      } catch (const qcv::Error &e) {
        fprintf(stderr, "qcvfitter %s: %s\n", c.name, e.what());
        return 1;
      }
    }
  fprintf(stderr, "qcvfitter: unknown command '%s'\n", argv[1]);
  usage();
  return 1;
}
