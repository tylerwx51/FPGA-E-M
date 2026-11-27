// Physical netlist recovered from a configured Cyclone V (a Quartus bitstream
// loaded into libmistral): every routed net as a driver, its sinks and the
// routing wires it occupies.
#pragma once

#include "cyclonev.h"

#include <cstdint>
#include <unordered_map>
#include <vector>

namespace qfit {

using CV = mistral::CycloneV;
using rnode_t = CV::rnode_t;
using pnode_t = CV::pnode_t;

struct PhysNet {
  rnode_t driver = 0;           // root wire (no active source in the fabric)
  pnode_t driver_port = 0;      // block output feeding it, 0 if unknown
  std::vector<rnode_t> sinks;   // leaf wires
  std::vector<pnode_t> sink_ports; // block inputs at the leaves (0 if none)
  std::vector<rnode_t> wires;   // every wire of the tree, driver included
};

struct PhysNetlist {
  std::vector<PhysNet> nets;
  std::unordered_map<rnode_t, uint32_t> wire_net; // wire -> index in nets

  // Recover all nets from the routing muxes currently set in the model.
  void extract(const CV &cv);
};

} // namespace qfit
