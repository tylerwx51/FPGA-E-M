// Front ends of the router: they turn stage files into a route::Problem and
// the result back into a .route file.
//
// (a) from_route_file: a .route whose nets carry their sources (root node
//     lines) and pins, with or without trees. With `reroute`, unlocked
//     trees are discarded down to their roots; leaves of a discarded tree
//     that are not behind a pin become node sinks, so nothing the old tree
//     reached is lost. Locked nets keep their trees. `bpin NET NODE in` adds
//     a source, `bpin ... out` a node sink. This is what the tests use: the
//     Quartus routing exported by rbf2route, stripped to its endpoints.
// (b) from_netlist: netlist + .pack + .place (formats.md sections 1, 3, 4),
//     plus an optional partial .route with locked nets, bpins and regions.
//     Written against the documented formats before prepack and the placer
//     exist; see docs/router.md for what is untested.
#pragma once

#include "formats/route.h"
#include "route/router.h"

#include <string>
#include <unordered_map>
#include <vector>

namespace qcv {
class Netlist;
struct PackedNetlist;
struct PlaceFile;
class Device;
} // namespace qcv

namespace qcv::route {

struct FrontOptions {
  bool reroute = false;     // (a): discard unlocked trees
  bool lock_clocks = false; // keep clock-network nets at their input trees (else route them)
  bool permute_alm = false; // (a) test mode: an ALM's 8 data inputs are one permutable sink set
  std::unordered_map<std::string, float> crit; // net name -> criticality (from .sta)
};

// What a Problem's sinks mean in the file, to write it back.
struct Mapping {
  std::vector<std::vector<uint8_t>> sink_is_pin; // per net, per sink: 1 = a block pin, 0 = a node (bpin out, bare leaf)
  size_t clock_nets = 0, clock_locked = 0, node_sinks = 0, permutable_sinks = 0, dedicated_pins = 0;
  std::vector<std::string> warnings;
};

Problem from_route_file(const CV &cv, const RouteFile &in, const FrontOptions &o, Mapping &m);

// Builds the output file: the input's header and constraints, one net per
// Problem net, in order, with the routed tree and one pin per routed pin sink.
RouteFile to_route_file(const CV &cv, const RouteFile &in, const Problem &p, const Mapping &m, const Result &r);
// One net of it (Problem net i with its result).
RoutedNet to_routed_net(const CV &cv, const RouteFile &in, const Problem &p, const Mapping &m, size_t i,
                        const NetResult &nr);

// Reads `net <name> <slack> <crit>` lines of a .sta file.
std::unordered_map<std::string, float> read_sta_crit(const std::string &path);

// (b) Netlist front end. `fixed` may be null.
Problem from_netlist(const Device &dev, const Netlist &nl, const PackedNetlist &pk, const PlaceFile &pl,
                     const RouteFile *fixed, const FrontOptions &o, Mapping &m, RouteFile &skeleton);

} // namespace qcv::route
