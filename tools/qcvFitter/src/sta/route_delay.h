// The router's per-node delay interface (route/delay.h) answered by the K5
// delay model: typical simulated delay per node type and line length, times
// the fitted routing scale (docs/sta.md). The router can use it instead of
// route::default_delay_model(); nothing in src/route depends on it.
#pragma once

#include "route/delay.h"
#include "sta/delay.h"

#include <memory>

namespace qcv::sta {

class RouteDelay : public route::DelayModel {
public:
  explicit RouteDelay(sta::DelayModel &m) : m_(m) {}
  float node_delay_ps(const route::Graph &g, uint32_t id) const override { return float(m_.node_typical(g.rnode(id))); }
  const char *name() const override { return "K5 delay model (Mistral analog sim, slow 100 C, fitted route scale)"; }

private:
  sta::DelayModel &m_;
};

inline std::unique_ptr<route::DelayModel> route_delay_model(sta::DelayModel &m) { return std::make_unique<RouteDelay>(m); }

} // namespace qcv::sta
