// Per-node delay estimate used by the timing-driven cost. An interface so
// the timing package (K5) can replace the estimate without touching the
// router: the router asks for one number per routing node, in ps, once at
// start-up.
#pragma once

#include "route/graph.h"

#include <memory>

namespace qcv::route {

class DelayModel {
public:
  virtual ~DelayModel() = default;
  // Delay (ps) added by entering routing node `id` (the node's own wire and
  // the mux in front of it).
  virtual float node_delay_ps(const Graph &g, uint32_t id) const = 0;
  virtual const char *name() const = 0;
};

// nextpnr-mistral's per-wire-type delays (1.1 V, 100 C, worst of rise and
// fall), the same table qfit's router uses for its estimate.
class TypeDelayModel : public DelayModel {
public:
  float node_delay_ps(const Graph &g, uint32_t id) const override;
  const char *name() const override { return "type-table (nextpnr-mistral, 1.1 V 100 C)"; }
};

std::unique_ptr<DelayModel> default_delay_model();

} // namespace qcv::route
