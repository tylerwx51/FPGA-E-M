// qcvfitter place -- work package K3 (see PLAN.md). Stub until then.
#include "cmd/commands.h"

namespace qcv {

int cmd_place(int argc, char **argv) {
  (void)argc;
  (void)argv;
  return not_implemented("place", "K3", "qcvfitter place <netlist.json> <in.pack> [--qsf f] [--sta f] [--fixed in.place] -o <out.place>");
}

} // namespace qcv
