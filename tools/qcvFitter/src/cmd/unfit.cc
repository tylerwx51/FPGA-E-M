// qcvfitter unfit -- work package K6 (see PLAN.md). Stub until then.
#include "cmd/commands.h"

namespace qcv {

int cmd_unfit(int argc, char **argv) {
  (void)argc;
  (void)argv;
  return not_implemented("unfit", "K6", "qcvfitter unfit <in.rbf> -o <out-prefix>   (writes .json .pack .place .route)");
}

} // namespace qcv
