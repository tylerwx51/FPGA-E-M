// qcvFitter router core: negotiated congestion (PathFinder, in the RWRoute
// style) over Mistral's routing graph.
//
// The core routes a list of connections. A net has one or more source
// nodes (its driver's routing nodes, or a boundary pin where it enters a
// region) and a list of sinks; a sink is a set of equivalent routing nodes
// of which the router picks one (LUT input permutation), with a one-to-one
// rule inside the set. Locked nets keep their tree and block its nodes.
// Front ends (frontend.h) build the Problem from stage files.
//
// See docs/router.md for the algorithm, parameters and measured results.
#pragma once

#include "formats/common.h"
#include "route/delay.h"
#include "route/graph.h"
#include "route/lookahead.h"

#include <memory>
#include <string>
#include <vector>

namespace qcv::route {

struct Sink {
  std::vector<rnode_t> cands; // equivalent sink nodes; one entry = fixed sink
  float crit = 0;             // criticality in [0, 1]
};

struct NetSpec {
  std::string name;
  std::vector<rnode_t> roots;  // source nodes (driver, boundary pins "in")
  std::vector<Sink> sinks;
  bool locked = false;         // keep `tree` as it is; never rip up
  bool clock = false;          // uses the clock networks (reported; routed or locked by the front end)
  int region = -1;             // index into Problem::regions; nodes must lie inside
  // (node, parent or 0 for a root). Locked nets: the fixed tree. Unlocked
  // nets: an optional starting route, kept where it is legal and useful.
  std::vector<std::pair<rnode_t, rnode_t>> tree;
};

struct Problem {
  std::vector<NetSpec> nets;
  std::vector<Region> regions;
};

struct NetResult;

// Timing feedback between iterations (Options::timing with a hook): the
// router passes the current trees and asks for new criticalities per sink.
// `changed` lists the nets whose trees differ from the previous call (all
// nets on the first call). `iter` is the iteration just finished, 0 before
// the first. Return false to keep the old criticalities. Implemented by
// flow::StaRouteHook (src/flow/route_timing.h) with the K5 timing analysis.
class TimingHook {
public:
  virtual ~TimingHook() = default;
  virtual bool update(int iter, const std::vector<NetResult> &nets, const std::vector<uint32_t> &changed,
                      std::vector<std::vector<float>> &crit) = 0;
};

struct Options {
  int threads = 16;
  int max_iters = 200;
  float pres_fac0 = 0.5f;   // present-congestion factor, first iteration
  float pres_mult = 1.6f;   // growth per iteration
  float pres_max = 1e6f;
  float hist_fac = 0.5f;    // historical cost added per unit of overuse per iteration
  float astar_fac = 1.2f;   // weight on the lookahead (>1 trades optimality for speed)
  int bb_margin = 10;       // bounding box margin in tiles, at the start
  int bb_margin_max = 12;   // grown by one each time a connection is rerouted for congestion
  int hot_radius = 0;       // also rip up connections through tiles within this distance of an overused node (-1: off)
  int hot_after = 4;        // from this iteration on; -1: from the first iteration whose overuse fell by less than hot_stall
  float pres_crit = 2.f;    // with timing: connections at least this critical see the present-congestion factor capped (2 = off) ...
  float pres_crit_cap0 = 10.f; // ... at this after timing_dense iterations, growing by pres_crit_growth per iteration
  float pres_crit_growth = 1.1f;
  float hot_crit = 2.f;     // with timing: connections at least this critical are not ripped up for hot tiles (2 = off)
  float hot_frac = 1.0f;    // share of the hot-tile connections ripped up per iteration (by a hash of connection and iteration)
  float hot_stall = 0.2f;   // (hot_after -1) relative drop in overused nodes below which the overuse counts as stalled
  int timing_dense = 8;     // with a hook: every iteration up to this one, then every timing_every-th
  int big_tree = 1000;      // trees larger than this start each search near the sink
  float other_h = 0.1f;     // A* estimate per tile for targets other than GOUT (clock inputs, node sinks)
  bool timing = false;      // use criticalities: cost = (1-c) congestion + c delay
  float delay_norm = 1.0f / 200; // ps -> cost units for the delay term
  float crit_max = 0.99f;   // criticalities are capped here, so congestion always counts a little
  float crit_max_tail = 0.99f; // ... and here after timing_dense iterations (the congestion end game)
  TimingHook *hook = nullptr; // timing feedback (with timing); null: the sinks' fixed criticalities
  int timing_every = 1;     // call the hook after every N-th iteration after timing_dense (and before the first)
  int timing_until = 1000000; // ... up to this iteration
  bool force_tail = false;  // forced timing reroutes also after timing_dense (and up to 3 rounds once legal)
  float crit_reroute = 0.8f; // after a timing update, reroute connections at least this critical ...
  float slack_reroute = 1.1f; // ... whose routed delay exceeds this times the delay lookahead's estimate
  // With a hook, once the routing is legal: up to this many rounds of
  // rerouting critical connections (crit >= polish_crit, routed delay above
  // the slack_reroute test) on free nodes only, by delay, kept only where the
  // delay falls. The routing stays legal (T1, docs/timing.md 7).
  int polish_rounds = 0;
  float polish_crit = 0.7f;
  float polish_victim = 0.5f; // nets whose connections are all below this criticality may give way ...
  float polish_pen = 1.0f;    // ... at this cost per node taken (cost units: delay_norm ps)
  float polish_budget = 3000.f; // a displaced connection may lose at most this * (1 - sqrt(crit)) ps
  long max_expand = 3000000; // per search
  bool verbose = true;
  int report_max = 40;      // overused nodes listed on failure
};

struct IterStat {
  int iter;
  size_t routed;      // connections routed this iteration
  size_t overused;    // nodes used by more than one net after it
  size_t nodes;       // routing nodes in use (all nets, locked included)
  size_t unrouted;    // connections without a route after it
  double secs;        // wall time of the iteration
  float pres;
  double timing_secs = 0; // of which in the timing hook
  size_t timing_rerouted = 0; // connections ripped up for timing before it
};

struct NetResult {
  std::vector<std::pair<rnode_t, rnode_t>> tree; // parents first; parent 0 = root
  std::vector<rnode_t> sink_nodes;               // per Sink: chosen node, 0 if unrouted
};

// A node that was overused in some iteration (history > 0) or is overused at
// the end: the router's congestion map (route --cong-out, docs/m1.md).
struct CongNode {
  rnode_t node;
  float hist;     // accumulated history cost
  uint16_t over;  // nets on the node beyond one, at the end
};

struct Result {
  bool ok = false;
  std::vector<IterStat> iters;
  std::vector<NetResult> nets;     // parallel to Problem::nets
  size_t nodes_used = 0;
  size_t connections = 0;
  size_t overused = 0;
  double secs = 0;
  std::vector<std::string> problems; // overused nodes with competing nets, unroutable connections, input errors
  std::vector<CongNode> cong;        // congestion map
};

// Everything that depends only on the device: the graph, the lookahead and
// the delay model. Built once per process (graph ~2 s, lookahead cached).
struct Context {
  explicit Context(const CV &cv, const std::string &model, int threads = 16, bool verbose = true);
  const CV &cv;
  Graph g;
  Lookahead la;
  std::unique_ptr<DelayModel> delay;
  std::vector<float> base_cost; // per rnode type
  // Timing-driven routing: per-node delays from `d` (replaces `delay`) and a
  // second lookahead over them (delay to the target, ps), cached like `la`.
  void enable_timing(std::unique_ptr<DelayModel> d, const std::string &model, int threads);
  Lookahead la_delay;
  std::vector<float> type_delay; // per rnode type: the smallest node delay of that type (lookahead costs)
  // Both lookaheads interleaved (one cache line per query): {congestion, delay}.
  struct LA2 {
    float c, d;
  };
  std::vector<LA2> la2;
  const LA2 &h2(CV::rnode_type_t t, int dx, int dy) const {
    return la2[(size_t(t) * Lookahead::DIM + size_t(dx + Lookahead::OFF)) * Lookahead::DIM + size_t(dy + Lookahead::OFF)];
  }
};

Result route(Context &ctx, const Problem &p, const Options &o);

} // namespace qcv::route
