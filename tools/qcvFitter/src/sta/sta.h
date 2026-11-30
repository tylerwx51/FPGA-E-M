// K5 static timing analysis over a placed (and optionally routed) design.
//
// Timing nodes are the netlist's cell pins plus the top-level port bits.
// Edges are net connections (driver pin -> sink pin; routing delay along the
// routed tree, or a placement estimate) and cell arcs (LUT input -> output by
// physical ALM input, adder inputs and carry, pad buffers). Registers start
// paths at Q (clock arrival + clock-to-output) and end them at their data,
// enable, clear and load pins (setup and hold checks against the capture
// clock's arrival). Clock arrival at each register is the delay through
// the routed clock tree from the clock buffer, so skew between registers is
// part of every check. Blocks without a timing model (M10K, DSP, MLAB memory,
// PLL, HPS, JTAG; QCV_OPAQUE_* from unfit) are registered boundaries with
// placeholder clock-to-output and setup times (CellTiming::opaque_*).
//
// Clocks come from the .sdc: create_clock, create_generated_clock,
// derive_pll_clocks (altera_pll parameters, or the FPLL's counter settings
// from an unfit side file), clock groups, false paths and multicycles from
// and to ports, cells and clocks, set_input/output_delay. Anything else is
// reported as not understood.
//
// Arrival and required times are kept per launch clock, so several clock
// domains and their relationships are handled exactly. Setup uses max
// delays, hold min delays (Mistral's min scale of the same simulation);
// launch and capture clock paths use the same delay type, which is common
// clock pessimism removal for a deterministic model.
#pragma once

#include "constraints/constraints.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "formats/route.h"
#include "formats/sta.h"
#include "netlist/netlist.h"
#include "sta/delay.h"

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace qcv::sta {

constexpr int32_t T_NONE = INT32_MIN / 4;  // no arrival
constexpr int32_t T_INF = INT32_MAX / 4;   // no requirement

struct ClockDef {
  std::string name;
  int64_t period = 0;          // ps
  int64_t rise = 0, fall = 0;  // waveform edges within the period
  bool pll = false;            // derived from a PLL (uncertainty class)
  bool is_virtual = false;
  std::vector<int32_t> nets;   // where it is defined (source nets)
  int group = -1;              // asynchronous clock group (-1: related to all)
  std::string origin;          // human-readable: which constraint made it
};

struct StaOptions {
  int threads = 0;
  int npaths = 10;             // worst setup paths to report (distinct endpoints)
  int nhold_paths = 3;
  bool conns = false;          // write conn lines
  std::string bits;            // unfit side file (.bits) for FPLL settings; default from pack meta
  std::string timing;          // CellTiming overrides "k=v,..."
};

enum class EdgeKind : uint8_t { NET, CELL, CARRY, INTERNAL, PLACEHOLDER };  // PLACEHOLDER: arc of an unmodelled block

struct TEdge {
  uint32_t from, to;
  int32_t dmax, dmin;
  EdgeKind kind;
  int32_t net;                 // NET edges: netlist net; else -1
};

// A setup or hold check at an endpoint pin.
struct Check {
  uint32_t node;               // endpoint timing node
  int16_t clock;               // capture clock
  bool hold_only = false;
  int32_t clk_arr_max, clk_arr_min; // capture clock arrival at the register
  int32_t tsu, th;             // setup and hold time at the endpoint
  int32_t ext = 0;             // output delay (ports)
  bool placeholder = false;    // at a block without a timing model
};

struct PathPoint {
  uint32_t node;
  int32_t arrival, incr;
  EdgeKind via;                // how this point was reached
  bool clock = false;          // launch-clock point (not data)
};

struct Path {
  int64_t slack;
  int64_t required;
  int launch, capture;
  bool hold = false;
  int32_t launch_edge = 0, capture_edge = 0, clk_launch = 0, clk_capture = 0, tsu = 0, unc = 0;
  std::vector<PathPoint> pts;
};

struct ClockSummary {
  int clock;
  int64_t wns = INT64_MAX, tns = 0;
  int64_t endpoints = 0, failing = 0;
  int64_t whs = INT64_MAX, ths = 0;
  int64_t hold_failing = 0;
  // The same over endpoints in modelled logic only (registers, ports), and
  // over paths that start there too (no placeholder block on either end).
  int64_t wns_lab = INT64_MAX, whs_lab = INT64_MAX;
};

class Sta {
public:
  Sta(const Netlist &nl, const PackedNetlist &pack, const PlaceFile &place, const RouteFile *route,
      const Sdc &sdc, Device &dev, const StaOptions &opt);

  // Build: configures the device's routing from the .route (if any), computes
  // routing delays, builds the graph and the clocks. `model` may carry a loaded cache.
  void build(DelayModel &model);
  // Full analysis (setup and hold).
  void analyse();
  // Incremental: new delays for some nets (e.g. after a reroute), then
  // re-propagate only the affected cone. Same result as analyse().
  void update_nets(DelayModel &model, const RouteFile &route, const std::vector<int32_t> &nets);

  // Worst setup slack (ps, INT64_MAX if unconstrained) at each of `pins`,
  // route pins of netlist net `net`: over the netlist sink pins of that net
  // that sit behind the pin (the matching of sink_delay; ALM data inputs by
  // ALM, so it does not depend on which exchangeable input was chosen). A
  // pin no sink matches gets the net's worst slack. For the router.
  std::vector<int64_t> pin_slacks(int32_t net, const std::vector<PortNode> &pins) const;
  // Largest setup relationship (the criticality reference) and worst slack over all clocks.
  int64_t crit_ref() const { return crit_ref_; }
  int64_t worst_slack() const;

  StaFile result(int npaths) const;
  // Routed delay against the placement estimate over all routed data
  // connections between different tiles: text with fit and correlation.
  std::string estimate_check(DelayModel &model) const;
  // Diagnosis dump (docs/timing.md): one `C` line per routed data connection
  // between two placed sites (net, fanout, tiles, routed delay, estimate,
  // slack) and one `P` line per failing setup endpoint (its worst path split
  // into routing, cells, carry, blocks, clock skew; LUT levels; the longest
  // routing hop and its net).
  std::string diag_dump(DelayModel &model) const;
  std::string report_text(int npaths) const;   // readable path report
  std::string summary_text() const;

  // Introspection (tests, compare scripts).
  const std::vector<ClockDef> &clocks() const { return clocks_; }
  const std::vector<ClockSummary> &summaries() const { return sums_; }
  const std::vector<Path> &worst_paths() const { return paths_; }
  const std::vector<Path> &worst_hold_paths() const { return hold_paths_; }
  int32_t arrival(uint32_t node, int clock) const { return arr_[size_t(node) * K_ + size_t(clock)]; }
  int32_t arrival_min(uint32_t node, int clock) const { return amin_[size_t(node) * K_ + size_t(clock)]; }
  int64_t node_slack(uint32_t node) const;
  int64_t net_slack(int32_t net) const;
  uint32_t pin_node(uint32_t pin) const { return pin; }
  int32_t port_node(int port, int bit) const;
  std::string node_name(uint32_t node) const;
  std::string node_location(uint32_t node) const;
  int32_t clock_arrival(uint32_t ff_cell) const;   // max, -1/T_NONE if unclocked
  std::vector<std::string> notes;                  // modelling notes and unknown constraints
  struct Counts {
    size_t nodes = 0, edges = 0, checks = 0, loops_broken = 0, unclocked_ffs = 0, opaque_cells = 0,
           opaque_unclocked = 0, est_conns = 0, routed_conns = 0, internal_conns = 0, missing_pins = 0;
  } counts;
  double t_route = 0, t_graph = 0, t_analyse = 0;

private:
  // graph.cc
  void map_cells();
  void route_delays(DelayModel &model, const RouteFile &route, const std::vector<int32_t> *only);
  void build_graph(DelayModel &model);
  void sink_delay(DelayModel &model, int32_t net, uint32_t sink_pin, int32_t &dmax, int32_t &dmin, int &phys);
  void topo_sort();
  void lut_arc(uint32_t pin, int &dmax, int &dmin) const;
  // clocks.cc
  void build_clocks();
  void tag_clock_nets();
  void clock_arrivals(DelayModel &model);
  int64_t setup_rel(int launch, int capture) const;
  int64_t hold_rel(int launch, int capture) const;
  void apply_exceptions();
  // analyse.cc
  void forward(const std::vector<uint32_t> *seeds);
  void backward(const std::vector<uint32_t> *seeds);
  void checks_and_summaries();
  void lab_only_summaries();
  Path trace(uint32_t end, int launch, bool hold, const Check &c) const;

  const Netlist &nl_;
  const PackedNetlist &pack_;
  const PlaceFile &place_;
  const RouteFile *route_;
  const Sdc &sdc_;
  Device &dev_;
  StaOptions opt_;
  CellTiming ct_;

public:
  // Graph (public for tests and the incremental demo).
  uint32_t n_nodes_ = 0;
  std::vector<TEdge> edges_;
  std::vector<uint32_t> in_beg_, in_idx_, out_beg_, out_idx_;
  std::vector<uint32_t> topo_;     // data nodes in topological order
  std::vector<uint32_t> level_;    // topological level per node
  std::vector<int32_t> launch_clk_;   // per node: clock launching here (startpoints), -1
  std::vector<int32_t> launch_t_;     // per node: launch arrival (max) at a startpoint
  std::vector<int32_t> launch_tmin_;  // min
  std::vector<Check> checks_;
  std::vector<uint32_t> placeholder_start_;
  bool skip_placeholder_ = false;  // forward(): ignore PLACEHOLDER arcs (modelled-logic summary)  // startpoints at blocks without a model
  std::vector<uint8_t> no_start_, no_end_;  // false-path filters per node
  std::vector<int32_t> cell_site_;     // cell -> index into sites_ (-1 none)
  std::vector<Site> sites_;
  std::vector<std::string> cell_obj_;  // cell -> pack object name
  std::vector<int8_t> pin_phys_;       // sink pin -> physical ALM input 0..5 (A..F), -1
  std::vector<int16_t> net_clock_;     // net -> clock index (-1)
  std::vector<uint8_t> net_clock_inv_;
  std::vector<int32_t> ff_clk_max_, ff_clk_min_;  // per cell: clock arrival at its clock pin
  std::vector<ClockDef> clocks_;
  int n_base_clocks_ = -1;           // clocks from the .sdc and PLLs; derived inverted ones follow
  std::vector<std::vector<uint8_t>> cut_;        // [launch][capture] false path between clocks
  std::vector<std::vector<int32_t>> mc_setup_, mc_hold_;  // clock-to-clock multicycles
  // Per routed net: sink route pins with their delays.
  struct RoutePin {
    PortNode pn;
    int32_t dmax, dmin;
  };
  std::vector<std::vector<RoutePin>> net_pins_;
  std::vector<uint8_t> net_routed_;
  std::vector<std::vector<rnode_t>> net_nodes_;        // routing nodes per net (for rip-up)
  std::unordered_map<rnode_t, int32_t> node_owner_;    // routing node -> net
  bool configured_ = false;                            // device muxes hold the routing
  size_t K_ = 1;                       // clocks (arrays are node-major, K_ per node)
  std::vector<int32_t> arr_, amin_, req_;
  std::vector<ClockSummary> sums_;
  std::vector<Path> paths_, hold_paths_;
  std::vector<int32_t> port_node_base_;  // per top port: first node id
  int64_t crit_ref_ = 1;
};

// FPLL decoding from an unfit side file: VCO period and counter divisions.
struct PllCounters {
  std::string block;           // pack block name, e.g. FPLL_0_14
  double vco_mult = 0;         // M / N (fractional)
  int vco_div = 1;
  std::vector<std::pair<int, int>> counters; // (k, division) of enabled outputs
};
std::vector<PllCounters> read_fpll_bits(const std::string &bits_path);

} // namespace qcv::sta
