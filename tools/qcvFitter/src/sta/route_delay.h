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

// The router's delay model in timing-driven mode (docs/timing.md): K5's
// built-in typical delay per node type (fdtd2d's simulated means, the table
// of DelayModel::node_typical before anything is learnt), times the routing
// scale. Fixed, so the routing does not depend on what was simulated before.
class TypeTableDelay : public route::DelayModel {
public:
  explicit TypeTableDelay(double route_scale) {
    for (int t = 0; t < 64; t++) {
      int d;
      switch (CV::rnode_type_t(t)) {
      case CV::GIN: d = 78; break;
      case CV::GOUT: d = 124; break;
      case CV::TD: d = 140; break;
      case CV::LD: d = 85; break;
      case CV::H3: d = 166; break;
      case CV::H6: d = 243; break;
      case CV::H14: d = 274; break;
      case CV::V2: d = 168; break;
      case CV::V4: d = 236; break;
      case CV::V12: d = 287; break;
      case CV::WM: d = 0; break;
      default: d = sta::DelayModel::fallback(CV::rnode_type_t(t)); break;
      }
      tab_[t] = float(d * route_scale);
    }
  }
  float node_delay_ps(const route::Graph &g, uint32_t id) const override { return tab_[g.type(id) & 63]; }
  const char *name() const override { return "K5 typical delay per node type x route_scale"; }

private:
  float tab_[64];
};

} // namespace qcv::sta
