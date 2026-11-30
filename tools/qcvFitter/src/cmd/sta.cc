// qcvfitter sta -- work package K5 (see PLAN.md). Stub until then.
#include "cmd/commands.h"

namespace qcv {

int cmd_sta(int argc, char **argv) {
  (void)argc;
  (void)argv;
  return not_implemented("sta", "K5", "qcvfitter sta <netlist.json> <in.pack> <in.place> [<in.route>] [--sdc f] -o <out.sta>");
}

} // namespace qcv
