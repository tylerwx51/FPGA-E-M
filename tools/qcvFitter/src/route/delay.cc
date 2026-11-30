#include "route/delay.h"

namespace qcv::route {

float TypeDelayModel::node_delay_ps(const Graph &g, uint32_t id) const {
  switch (g.type(id)) {
  case CV::GIN: return 100;
  case CV::H14: return 291;
  case CV::H3: return 226;
  case CV::H6: return 275;
  case CV::V12: return 374;
  case CV::V2: return 231;
  case CV::V4: return 294;
  case CV::TD: return 208;
  case CV::WM: return 0;
  default: return 50;
  }
}

std::unique_ptr<DelayModel> default_delay_model() { return std::make_unique<TypeDelayModel>(); }

} // namespace qcv::route
