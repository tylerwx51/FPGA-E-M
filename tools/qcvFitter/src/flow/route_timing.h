// Timing feedback for the router (work package Q1, docs/timing.md): the K5
// timing analysis run on the router's current trees between iterations,
// giving each connection (route sink) a criticality from its slack.
//
// Before the first iteration the analysis uses placement estimates for every
// connection; after that it analyses the routed trees (unrouted sinks count
// as zero delay), first in full, then incrementally (Sta::update_nets) for
// the nets the router changed. Criticality of a sink with slack s:
//   c = clamp(1 - (s - w) / (R - w), 0, 1) ^ crit_exp
// with w = min(0, worst slack over all clocks) and R the largest setup
// relationship (crit_abs: w = 0, so every failing connection has 1).
#pragma once

#include "constraints/constraints.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "formats/route.h"
#include "netlist/netlist.h"
#include "route/frontend.h"
#include "route/router.h"

#include <memory>
#include <string>
#include <vector>

namespace qcv {
class Device;
namespace sta {
class DelayModel;
class Sta;
} // namespace sta
} // namespace qcv

namespace qcv::flow {

struct RouteTimingOptions {
  int threads = 4;
  float crit_exp = 2.f;
  bool verbose = true;
  std::string delay_cache; // "" = the default cache file
  std::string timing;      // CellTiming overrides (sta --timing)
  // A full analysis every N calls, incremental (Sta::update_nets) in between.
  // 1 = always full: with overused nodes (two nets on one routing node) the
  // incremental update drifts (8703173: -6.8 against -13.2 ns after 8 updates).
  int full_every = 1;
  bool crit_abs = false;   // criticality on an absolute scale (see the file comment)
};

class StaRouteHook : public route::TimingHook {
public:
  // All references must outlive the hook. `skeleton` is the router front
  // end's file (its nets parallel to p.nets).
  StaRouteHook(Device &dev, const Netlist &nl, const PackedNetlist &pk, const PlaceFile &pl, const Sdc &sdc,
               const RouteFile &skeleton, const route::Problem &p, const route::Mapping &m,
               const RouteTimingOptions &o);
  ~StaRouteHook() override;
  bool update(int iter, const std::vector<route::NetResult> &nets, const std::vector<uint32_t> &changed,
              std::vector<std::vector<float>> &crit) override;

  // Last analysis: worst slack and failing endpoints over all clocks (ps).
  int64_t wns = 0, tns = 0;
  int64_t failing = 0;
  double secs_total = 0;
  int calls = 0;

private:
  Device &dev_;
  const Netlist &nl_;
  const PackedNetlist &pk_;
  const PlaceFile &pl_;
  const Sdc &sdc_;
  const RouteFile &skel_;
  const route::Problem &p_;
  const route::Mapping &m_;
  RouteTimingOptions o_;
  std::unique_ptr<sta::DelayModel> model_;
  std::unique_ptr<sta::Sta> sta_;
  bool routed_ = false;
  RouteFile rf_;
  std::vector<int32_t> net_id_;                  // problem net -> netlist net (-1)
  std::vector<std::vector<PortNode>> sink_pins_; // problem net -> pins of its pin sinks, in sink order
};

} // namespace qcv::flow
