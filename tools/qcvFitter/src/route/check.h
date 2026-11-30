// Independent check of a routed .route file against the router's input.
// It does not use the router's graph or bookkeeping: it reads Mistral's
// mux source lists itself and checks, per net,
//   - every node exists and every non-root node's parent is one of its real
//     sources in the device (a mux input or its fixed link);
//   - every root is a source the input allowed (an input root or a `bpin in`);
//   - every input pin is reached (its pnode_to_rnode is in the tree) and is
//     listed; with permute_alm, the pins of each ALM's data inputs
//     (A B C D E0 E1 F0 F1) may be permuted, so only the count per ALM must
//     match; every `bpin out` node is in the tree;
//   - no routing node is in two nets, including the nodes a used node drives
//     through fixed links;
//   - locked nets are unchanged; nodes of a net with a region lie inside it;
//   - the output has exactly the input's nets.
#pragma once

#include "formats/route.h"

#include <string>
#include <vector>

namespace qcv::route {

struct CheckOptions {
  bool permute_alm = false;
  size_t max_errors = 50;
};

struct CheckReport {
  bool ok = true;
  std::vector<std::string> errors; // first max_errors
  size_t error_count = 0;
  size_t nets = 0, nodes = 0, pins = 0, locked = 0, dangling = 0; // dangling: leaves that are not sinks
  std::string summary() const;
};

CheckReport check_route(const CV &cv, const RouteFile &in, const RouteFile &out, const CheckOptions &o);

// Is this an ALM data input (A B C D E0 E1 F0 F1 of a LAB/MLAB ALM)?
bool is_alm_data_input(const PortNode &p);

} // namespace qcv::route
