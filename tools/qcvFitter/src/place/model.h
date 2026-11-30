// Placer internals shared by placer.cc, timing.cc and measure: atoms, nets,
// LAB tiles and block sites. Not a public interface.
#pragma once

#include "place/placer.h"

#include <array>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace qcv::place {

enum AtomKind : uint8_t { A_ALM, A_BLOCK };

struct Atom {
  uint8_t kind = A_ALM;
  bool locked = false;
  bool pad = false;          // GPIO block
  int16_t region = -1;       // index into Model::regions
  int32_t pack = -1;         // index into pack.alms or pack.blocks
  int32_t chain = -1, coff = 0;
  int32_t group = -1;
  int32_t stype = -1;        // block: index into Model::stypes
  uint32_t banks = ~0u;      // pad: allowed I/O banks (bit per bank id)
  int32_t first_cell = -1;   // first netlist cell (names, timing)
};

struct SiteType {
  block_type_t bt;
  std::vector<Site> sites;   // sorted by (x, y, z)
  std::vector<int32_t> occ;  // atom on each site, -1 free
  std::vector<int8_t> bank;  // GPIO: bank id per site, -1 unusable (HPS pin)
};

struct LabTile {
  int16_t x, y;
  bool mlab;
};

struct Model {
  Device &dev;
  const Netlist &nl;
  const PackedNetlist &pk;
  alm::PackReqs reqs;
  int W = 0, H = 0;
  bool strict = true;                         // reject packs with ALMs the legality model rejects
  bool derive_chains = false;                 // no chain lines in the pack: derive chains from CO -> CI
  int derived_chains = 0;

  std::vector<Atom> at;
  std::vector<int32_t> alm_atom, blk_atom;    // pack index -> atom, -1 if filtered out
  std::vector<std::vector<int32_t>> chains;   // atoms in carry order
  std::vector<uint8_t> chain_free;            // chain_head_free: the head may sit at any ALM
  std::vector<std::vector<int32_t>> groups;   // `lab` groups
  std::vector<uint8_t> group_mlab;
  std::vector<int32_t> cell_atom;             // netlist cell -> atom

  // Nets: placement nets connect >= 2 atoms; clock nets are excluded.
  std::vector<int32_t> net_raw;               // placement net -> representative netlist net
  std::vector<uint32_t> np_begin;             // CSR: pins (atoms) of net i
  std::vector<int32_t> np;
  std::vector<uint32_t> an_begin;             // CSR: nets of atom i
  std::vector<int32_t> an;
  std::vector<float> q;                       // fanout correction
  std::vector<int32_t> raw_pnet;              // netlist net -> placement net or -1
  int clock_nets = 0;

  // Device.
  std::vector<LabTile> labs;
  std::vector<int32_t> tile_lab;              // x*H + y -> lab index or -1
  std::vector<SiteType> stypes;
  std::vector<std::string> bank_names;

  std::vector<Region> regions;

  Model(Device &d, const Netlist &n, const PackedNetlist &p) : dev(d), nl(n), pk(p) {}
  void build_atoms(const std::vector<std::string> &only, const std::vector<std::string> &skip_types = {},
                   const std::vector<std::string> &exclude = {});
  void build_nets();
  void build_device();
  int lab_at(int x, int y) const {
    return x < 0 || y < 0 || x >= W || y >= H ? -1 : tile_lab[size_t(x) * H + y];
  }
  int stype_of(block_type_t bt, bool create);
  int find_site(int st, const Site &s) const;
  std::string atom_name(int a) const {
    return at[a].kind == A_ALM ? pk.alms[at[a].pack].name : pk.blocks[at[a].pack].name;
  }
};

float fanout_q(int pins);

} // namespace qcv::place

namespace qcv::place {

// Built-in timing estimate (no .sta): levelised arrival/required times over
// the netlist's combinational cells, each connection delayed by K5's
// placement estimate for its tile distance, giving a criticality per
// placement net. timing.cc.
class TimingEst {
public:
  void build(const Model &m);
  // Atom positions (loc < 0: unplaced). Fills crit (size = placement nets).
  // Returns the longest path delay in ps.
  double update(const Model &m, const std::vector<int16_t> &px, const std::vector<int16_t> &py,
                const std::vector<int32_t> &loc, std::vector<float> &crit);

private:
  struct In {
    int32_t net;
    int32_t sink;   // atom of the cell reading it
    int16_t delay;  // cell delay from this input
  };
  struct End {
    int32_t net, sink; // sink atom (-1: a top-level port)
    int16_t tsu;
  };
  std::vector<int32_t> order;            // comb cells, topological
  std::vector<uint32_t> in_begin, out_begin;
  std::vector<In> ins;
  std::vector<int32_t> outs;
  std::vector<End> ends;                 // endpoint connections (registers, blocks, ports)
  std::vector<int32_t> src_arr;          // netlist net -> arrival at its driver if a source, else -1
  std::vector<int32_t> drv_atom;         // netlist net -> atom of its driving cell, -1
  std::vector<int16_t> est;              // routing delay estimate by (|dx|, |dy|), ps
  int est_w = 0, est_h = 0;
  std::vector<float> arr, req;
};

} // namespace qcv::place

namespace qcv::place {

// Global placement by recursive min-cut bisection (global.cc, docs/placer.md 5).
// Nodes are the movable units (free ALMs, chains, lab groups, DSP and M10K
// blocks) with their demand of four resources; the device offers them per
// tile (cap). Each bisection splits a region's capacity in two halves and
// partitions its nodes (multilevel FM, nets to the outside as terminals on
// the side they lie) so that each half's demand fits its capacity.
enum GpRes { GP_ALM, GP_MLAB, GP_DSP, GP_M10K, GP_NRES };
struct GpNode {
  std::vector<int32_t> atoms;
  std::array<int32_t, GP_NRES> w{};  // ALM slots, empty MLAB tiles, DSP sites, M10K sites
};
struct GpParams {
  int threads = 1;
  uint64_t seed = 1;
  int leaf_area = 4;          // regions of at most this many tiles are not split
  double fill_slack = 0.02;   // a half may fill its ALM capacity to the region's fill + this
  double fill_max = 0.95;     // ... but never above this
  double fill_ratio = 1.1;    // ... or to this times the region's fill, if more
  double fill_min = 0.6;      // ... and always to this (a sparse design is not spread over the device)
  int multi_cut_nodes = 2000; // regions with this many nodes try several cut lines
  bool verbose = false;
};
struct GpResult {
  std::vector<double> x, y;    // target per node (centre of its leaf region)
  std::vector<int32_t> leaf;   // leaf region per node
  int levels = 0, leaves = 0;
  double cut_weight = 0;       // total weight of nets cut, over all bisections
};
// fixed_xy: per atom x*1024+y when it is fixed (placed and in no node), else -1.
// cap[r]: capacity per tile (x*H+y) of each resource; root: the region to place in.
GpResult mincut_place(const Model &m, const std::vector<GpNode> &nodes, const std::vector<int32_t> &fixed_xy,
                      const std::array<std::vector<float>, GP_NRES> &cap, const Rect &root, const GpParams &p);

} // namespace qcv::place
