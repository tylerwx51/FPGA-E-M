// qcvfitter route -- work package K4 (see PLAN.md). Stub until then.
#include "cmd/commands.h"

namespace qcv {

int cmd_route(int argc, char **argv) {
  (void)argc;
  (void)argv;
  return not_implemented("route", "K4", "qcvfitter route <netlist.json> <in.pack> <in.place> [--sta f] [--fixed in.route] -o <out.route>");
}

} // namespace qcv
