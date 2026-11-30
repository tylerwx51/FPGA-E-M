// Design-rule checks for routed and assembled designs, as library functions
// (a later package builds `qcvfitter drc` on them). Each returns a list of
// violations, one line each; empty means clean.
#pragma once
#include "device/device.h"
#include "formats/route.h"
#include "netlist/netlist.h"

#include <string>
#include <vector>

namespace qcv {

struct DrcResult {
  std::vector<std::string> errors;
  size_t checked = 0; // items looked at (nodes, pins, muxes)
};

// .route against the routing graph:
//  - every node exists on the device, appears once in its net and in no other net
//  - every node's parent is one of the sources Mistral lists for it (its mux can select it)
//  - every pin (block input port) is reached by one net only, and, when
//    `require_routed`, its routing node is in that net's tree
//  - with a netlist: every net name is a netlist net
DrcResult drc_route(const CV &cv, const RouteFile &rt, bool require_routed = true, const Netlist *nl = nullptr);

// A configured device (e.g. an assembled .rbf loaded into Mistral):
//  - no routing mux holds a value Mistral does not list for it
//  - no block mux holds a value Mistral does not list (mux or number settings)
//  - every block input reached through the routing has a driver: the tree it
//    sits in starts at a block output, not at a wire nothing drives
DrcResult drc_config(const CV &cv);

} // namespace qcv
