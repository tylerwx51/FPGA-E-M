// qcvfitter asm -- work package K6 (see PLAN.md). Stub until then.
#include "cmd/commands.h"

namespace qcv {

int cmd_asm(int argc, char **argv) {
  (void)argc;
  (void)argv;
  return not_implemented("asm", "K6", "qcvfitter asm <netlist.json> <in.pack> <in.place> <in.route> [--qsf f] -o <out.rbf>");
}

} // namespace qcv
