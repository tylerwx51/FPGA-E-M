// qcvFitter placer (work package K3): ALM-level simulated annealing with the
// LAB rules of src/alm as a legality check. docs/placer.md describes the
// model, the moves, the cost and the options.
//
// Objects ("atoms") are the .pack's ALMs and blocks. A LAB tile is ten ALM
// slots whose contents must pass alm::LabState. Carry chains are rigid runs of
// consecutive slots down a column; `lab` groups (MLAB memories) share one LAB;
// blocks take sites of their Mistral block type.
#pragma once

#include "alm/packreq.h"
#include "device/device.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "netlist/netlist.h"

#include <cstdint>
#include <string>
#include <vector>

namespace qcv {
struct Qsf;
struct StaFile;
}

namespace qcv::place {

struct Options {
  uint64_t seed = 1;
  // E1: LABs formed by a greedy clustering pass, frozen; only whole LAB
  // contents (and blocks) move. E2: ALM moves between LABs (default).
  bool e1 = false;
  // E4 knobs. chain_mid: a chain may start at ALM 0 or 5 (alm.md 3.4), else
  // only at ALM 0. chain_fill: ALMs outside chains may share a LAB with chain
  // ALMs, else a LAB holding chain ALMs holds nothing else.
  bool chain_mid = false;
  bool chain_any = false;       // with chain_mid: carry-initialiser heads at any ALM (--chain-head any)
  bool chain_fill = false;
  // Carry bypass (docs/placer.md 2): a chain may skip ALMs 0-4 of the LAB
  // tiles below its first LAB (carry enters at ALM 5), or ALMs 5-9 of MLAB
  // tiles (carry leaves from ALM 4), as Quartus's chains do.
  bool chain_bypass = false;
  int e1_fill = 10;             // E1 clustering: ALMs per LAB target
  double inner = 1.0;           // moves per temperature = inner * N^(4/3)
  double t0_scale = 0;          // > 0: initial temperature = t0_scale * stddev of trial move costs
  double t0_acc = 0.05;         // else: temperature at which uphill trial moves are accepted at this rate
  double rlim0 = 0;             // initial range limit (0: from t0_scale and the region size)
  double timing_weight = 1.0;   // cost multiplier 1 + w * crit^e on a net's wirelength
  double crit_exp = 8.0;        // final criticality exponent (ramps from 1)
  // Q1 (docs/timing.md): on nets with at least star_fanout pins, also cost the
  // driver's distance to the far edges of the net's box (its longest
  // connection), weighted star_weight * timing_weight * crit^e. HPWL alone
  // does not see where a high-fanout driver sits inside its box.
  double star_weight = 0.0;
  int star_fanout = 16;
  double cong_weight = 1.0;     // cost multiplier 1 + w * mean penalty over the net's box
  double cong_target = 1.5;     // utilisation relative to the mean above which a tile is penalised
  double lab_swap_prob = 0.1;   // E2: share of moves that swap whole LAB contents
  int qp_rounds = 30;           // analytic start: quadratic solve + spread rounds
  double qp_growth = 1.3;       // anchor weight growth per round
  bool qp_hier = false;         // analytic start: keep module instances together (labels; see placer.md)
  int global = 2;               // start: 1 min-cut global placement (global.cc), 0 quadratic (analytic), 2 both, the better
  int gp_leaf = 4;              // min-cut: regions of at most this many tiles are leaves
  double gp_slack = 0.02;       // min-cut: ALM fill of a half up to the region's fill + this
  double gp_fill = 0.95;        // min-cut: ... and at most this
  double gp_min_fill = 0.6;     // min-cut: a sparse region's halves may always fill to this
  double gp_auto_fill = 0.3;    // --global best: below this ALM fill (and in E1) only the quadratic start
  bool refine = false;          // input positions without L are a starting point, not kept
  // A .pack read back from a Quartus bitstream by unfit: chains derived from
  // the netlist, ALMs the model rejects kept without LAB constraints, opaque
  // LAB/MLAB blocks fixed with their tiles closed to ALMs (docs/placer.md).
  bool unfit_pack = false;
  bool quench_only = false;     // skip annealing, run the greedy final pass only
  int threads = 1;              // reserved; the annealer is single-threaded (docs/placer.md)
  bool verbose = true;
  std::string report;           // write the per-temperature table here as well
};

// External inputs besides the .pack.
struct Inputs {
  const PlaceFile *init = nullptr;      // fixed objects, partial placement, regions
  const Qsf *qsf = nullptr;             // pin locations and I/O standards
  const StaFile *sta = nullptr;         // net criticalities
  std::string cong_file;                // router feedback (docs/placer.md, "congestion input")
  std::vector<std::pair<std::string, std::string>> pin_fix; // port bit -> pin name (e.g. from Quartus .pin)
  std::vector<std::string> only;        // keep objects whose first cell starts with one of these prefixes
  std::vector<std::string> skip_types;  // leave blocks of these types unplaced (no sites modelled yet)
  std::vector<std::string> exclude;     // leave objects whose first cell starts with one of these unplaced
  std::vector<Rect> region;             // --region: default region for LAB, M10K and DSP objects
  std::vector<std::string> io_banks;    // allowed banks for pads without a location ("" = rule in placer.md)
};

struct TempRow {
  int iter;
  double t, rlim, acc, wl, hpwl, tcost, ccost, cong_peak, cost;
  double crit_exp;
};

struct Result {
  PlaceFile place;                      // every kept object placed
  // Report numbers.
  size_t alms = 0, blocks = 0, labs_used = 0, chains = 0, groups = 0, fixed = 0;
  size_t unconstrained_alms = 0;        // unfit_pack: ALMs the model rejects, placed without LAB constraints
  size_t trusted_alms = 0;              // unfit_pack: rejected ALMs placed with alm::trusted_summary
  size_t relaxed_labs = 0, relaxed_over = 0; // kept LABs over the input limit; still over it at the end
  std::vector<int> alms_per_lab;        // histogram, index = ALMs in the LAB (0..10)
  size_t region_labs = 0;               // LAB tiles of the ALMs' region, when they all share one
  std::string region_name;
  double hpwl_start = 0;                // after the initial placement, before annealing
  std::string start;                    // which start was used: min-cut or quadratic
  double start_hpwl_mincut = 0, start_hpwl_qp = 0; // --global best: both starts' HPWL
  double hpwl = 0;                      // sum over nets of (bbox width + height), clock nets excluded
  double wl = 0;                        // same with the fanout correction q(n)
  std::vector<double> hpwl_by_fanout;   // nets of 2-3, 4-16, 17-64, 65+ pins
  std::vector<int> nets_by_fanout;
  double est_delay = 0;                 // built-in timing estimate: longest path (ps), last update
  double cong_peak = 0;                 // max estimated utilisation of any LAB tile
  double cong_mean = 0, cong_peak_rel = 0;
  double cost = 0;
  double secs_total = 0, secs_init = 0, secs_anneal = 0;
  double gp_secs = 0;                   // min-cut global placement (part of init)
  double gp_hpwl = 0;                   // HPWL with every node at its leaf centre
  int gp_levels = 0, gp_leaves = 0;
  uint64_t moves = 0, evaluated = 0, accepted = 0;
  uint64_t no_prop = 0, outside = 0, illegal = 0;
  double moves_per_sec = 0;
  int nets = 0;
  std::vector<TempRow> rows;
  std::string caps;                     // router-feedback caps in force (--cong 'lab' lines), as 'lab' lines
  std::string text() const;             // human-readable report
};

// Places the pack. Throws Error when the input cannot be placed (not enough
// sites, an impossible constraint).
Result run(Device &dev, const Netlist &nl, const PackedNetlist &pack, const Inputs &in, const Options &opt);

// Wirelength of a given placement under the placer's net model (for
// comparisons, e.g. with Quartus's placement): sum of HPWL and of q(n)*HPWL.
struct WlStats {
  double hpwl = 0, wl = 0;
  int nets = 0, missing = 0;
};
WlStats measure(Device &dev, const Netlist &nl, const PackedNetlist &pack, const PlaceFile &pl);

// Independent legality check of a .place (does not use the annealer's state):
// see check.cc. Returns the problems found (empty = legal).
struct CheckOptions {
  bool chain_mid = false;          // allow chain heads at ALM 5
  bool chain_any = false;          // and carry-initialiser heads at any ALM
  bool chain_bypass = false;       // allow the LAB (enter at 5) and MLAB (leave from 4) carry bypass
  // A pack from unfit: chains derived from the netlist (it has no chain lines);
  // ALMs the model rejects get alm::trusted_summary (counted, not errors).
  bool unfit_pack = false;
  bool chain_fill_rule = false;    // also require: no non-chain ALM in a LAB with chain ALMs
  bool require_all = true;         // every object of the pack (or of `only`) placed
  std::vector<std::string> only;
  std::vector<std::string> skip_types;
  std::vector<std::string> exclude;
  const PlaceFile *constraints = nullptr; // fixed objects and regions to verify
  std::vector<Rect> region;        // --region as given to the placer
};
struct CheckReport {
  std::vector<std::string> errors;
  size_t alms = 0, blocks = 0, labs = 0, chains = 0;
  size_t trusted = 0;              // unfit_pack: ALMs checked by LAB rules only (trusted_summary)
  std::string text() const;
};
CheckReport check(Device &dev, const Netlist &nl, const PackedNetlist &pack, const PlaceFile &pl,
                  const CheckOptions &opt);

// Carry chains of a pack (pack ALM indices in carry order): its chain lines,
// or with `derive` and none in the pack (unfit writes none), the netlist's
// adder CO -> CI connections.
std::vector<std::vector<int32_t>> pack_chains(const Netlist &nl, const PackedNetlist &pk, bool derive);
// The chain headed by this ALM may start at any ALM: its top half is an adder
// whose carry out ignores its carry in, and whose sum is unused
// (alm::arith_carry_initialiser).
bool chain_head_free(const Netlist &nl, const PackedNetlist &pk, int32_t alm);

// --only matching: the cell's name or its instance path + "." starts with a prefix.
bool only_match(const Netlist &nl, const std::vector<std::string> &only, const std::string &cell);

// Reads a Quartus .pin file: port bit -> pin name, for user-assigned and
// fitter-assigned pins.
std::vector<std::pair<std::string, std::string>> read_quartus_pin(const std::string &path);

} // namespace qcv::place
