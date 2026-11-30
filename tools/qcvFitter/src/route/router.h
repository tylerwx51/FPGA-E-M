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
  int hot_after = 4;        // from this iteration on
  int big_tree = 1000;      // trees larger than this start each search near the sink
  float other_h = 0.1f;     // A* estimate per tile for targets other than GOUT (clock inputs, node sinks)
  bool timing = false;      // use criticalities: cost = (1-c) congestion + c delay
  float delay_norm = 1.0f / 200; // ps -> cost units for the delay term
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
};

Result route(Context &ctx, const Problem &p, const Options &o);

} // namespace qcv::route
