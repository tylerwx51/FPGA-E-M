// qcvFitter placer: initial placement and simulated annealing at the ALM
// level. docs/placer.md explains the model, moves, cost and schedule.
#include "place/model.h"

#include "constraints/constraints.h"
#include "formats/sta.h"
#include "util/text.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <numeric>
#include <thread>
#include <functional>

namespace qcv::place {

namespace {

// Deterministic generator (xoshiro256**), independent of the C++ library.
struct Rng {
  uint64_t s[4];
  explicit Rng(uint64_t seed) {
    uint64_t z = seed + 0x9e3779b97f4a7c15ull;
    for (auto &v : s) {
      z += 0x9e3779b97f4a7c15ull;
      uint64_t x = z;
      x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ull;
      x = (x ^ (x >> 27)) * 0x94d049bb133111ebull;
      v = x ^ (x >> 31);
    }
  }
  static uint64_t rotl(uint64_t x, int k) { return (x << k) | (x >> (64 - k)); }
  uint64_t next() {
    uint64_t r = rotl(s[1] * 5, 7) * 9, t = s[1] << 17;
    s[2] ^= s[0];
    s[3] ^= s[1];
    s[1] ^= s[2];
    s[0] ^= s[3];
    s[2] ^= t;
    s[3] = rotl(s[3], 45);
    return r;
  }
  uint32_t below(uint32_t n) { return uint32_t(((next() >> 32) * uint64_t(n)) >> 32); }
  int range(int lo, int hi) { return lo + int(below(uint32_t(hi - lo + 1))); } // inclusive
  double uni() { return double(next() >> 11) * (1.0 / 9007199254740992.0); }
};

struct BB {
  int16_t x0, x1, y0, y1;
  int32_t cx0, cx1, cy0, cy1; // pins on each edge
};

struct Mv {
  int32_t a;
  int16_t x, y, z;
  int32_t loc; // LAB index (ALM) or site index (block)
};

// Routing capacity per tile (wire-tiles of H and V wires), from Mistral's
// routing graph. Computed once per process.
struct Capacity {
  int W = 0, H = 0;
  std::vector<float> h, v;
};
const Capacity &capacity(Device &dev) {
  static Capacity c;
  if (c.W)
    return c;
  c.W = dev.width();
  c.H = dev.height();
  c.h.assign(size_t(c.W) * c.H, 0.f);
  c.v.assign(size_t(c.W) * c.H, 0.f);
  for (const auto &r : dev.cv().rnodes()) {
    rnode_t id = r.id();
    int len = 0;
    bool horiz = true;
    switch (CV::rn2t(id)) {
    case CV::H3: len = 3; break;
    case CV::H6: len = 6; break;
    case CV::H14: len = 14; break;
    case CV::V2: len = 2, horiz = false; break;
    case CV::V4: len = 4, horiz = false; break;
    case CV::V12: len = 12, horiz = false; break;
    default: break;
    }
    if (!len)
      continue;
    int x = int(CV::rn2x(id)), y = int(CV::rn2y(id));
    for (int k = -(len - 1) / 2; k <= len / 2; k++) {
      int xx = horiz ? x + k : x, yy = horiz ? y : y + k;
      if (xx < 0 || yy < 0 || xx >= c.W || yy >= c.H)
        continue;
      (horiz ? c.h : c.v)[size_t(xx) * c.H + yy] += 1.f;
    }
  }
  return c;
}

// Per-thread move state. In a parallel phase each worker owns a column
// strip [x0, x1]: it moves only atoms that start the phase there, to places
// there, and reads other atoms at their phase-start positions (snapshot), so
// its results depend only on its own moves: deterministic for a given seed
// and thread count. Net boxes are cached per worker during the phase.
struct Worker {
  int id = 0;
  bool par = false;
  int x0 = 0, x1 = 1 << 20, y0 = 0, y1 = 1 << 20;
  uint32_t phase = 0;
  Rng rng{1};
  std::vector<Mv> mv, old;
  bool span_mode = false;
  int mc = -1;                     // chain whose shape mode the move changes (-1 none)
  uint8_t mc_new = 0, mc_old = 0;
  std::vector<std::pair<int32_t, int32_t>> span_pairs;
  std::vector<int32_t> lab_stamp, net_stamp, net_tidx, touched_labs, touched;
  std::vector<BB> tbb;
  std::vector<double> tcost, tocost;
  std::vector<uint8_t> tfull;
  int32_t lstamp = 0, nstamp = 0;
  std::vector<BB> lbb;
  std::vector<double> lcost;
  std::vector<uint32_t> lph;
  std::vector<int32_t> movers;
  double rep_d = 0;                // repair-penalty change of the move (touched LABs)
  uint64_t accepted = 0;
  uint64_t evaluated = 0; // moves that were legal and costed (the acceptance rate's base, as VPR)
  uint64_t no_prop = 0, outside = 0, illegal = 0; // why the others were not
};

class Placer {
public:
  Placer(Model &m, const Inputs &in, const Options &o) : m(m), in(in), o(o), rng(o.seed) {}
  Result run();

private:
  Model &m;
  const Inputs &in;
  const Options &o;
  Rng rng;
  Result res;

  // Placement state.
  std::vector<int16_t> px, py, pz;
  std::vector<int32_t> loc;           // LAB index (ALM) / site index (block); -1 unplaced
  std::vector<int32_t> slot;          // lab*10 + z -> atom
  std::vector<alm::LabState> lst;
  std::vector<int32_t> sidx;          // LAB -> its LabState in lst (whole-LAB swaps swap indices)
  // Repair mode for LABs whose kept (fixed) contents alone exceed the input
  // limit (a kept part of a legal LAB can, under the strict input count,
  // docs/placer.md 6): per LabState, the ceiling on its external inputs (-1:
  // the normal limit applies), which only falls; the excess over the limit
  // is a cost (REPAIR_W per input) so the annealer brings drivers back.
  std::vector<int16_t> rcap;
  std::vector<int32_t> rover;         // excess inputs per LabState at the last accepted move
  size_t n_relaxed = 0;
  int ext_lim = 46;
  static constexpr double REPAIR_W = 20.0;
  int over_lim(int s) const { return rcap[s] < 0 ? 0 : std::max(0, lst[s].ext_inputs() - ext_lim); }
  // Router feedback caps per LAB tile (E3, docs/m1.md): `lab X Y inputs N |
  // alms N` absolute, `dinputs K | dalms K` relative to the starting
  // placement's count on that tile. -1: no cap. They stay with the tile.
  std::vector<int16_t> tcap_in, tcap_alm;
  struct CapReq {
    int l;
    int in_abs = -1, alm_abs = -1, in_d = 0, alm_d = 0;
  };
  std::vector<CapReq> cap_reqs;
  void read_caps();
  void apply_caps();
public:
  std::string caps_text() const;
private:
  void tighten(int l) {
    int s = sidx[l];
    if (rcap[s] >= 0)
      rcap[s] = int16_t(std::max(ext_lim, std::min<int>(rcap[s], lst[s].ext_inputs())));
  }
  std::vector<int16_t> nchain, nfree, nalm, nmem;
  std::vector<uint8_t> movable;       // atom may move
  std::vector<int32_t> movers;        // movable atoms
  std::vector<int32_t> keep_site;     // init: atom kept where the input put it
  std::vector<std::string> pad_std;   // pad atom: I/O standard
  std::vector<Rect> rbox;             // bounding box per region
  // Chain shapes (docs/placer.md 2): per chain its mode (0 contiguous, 1 LAB
  // bypass, 2 MLAB bypass, 3 some other legal shape from the input) and the
  // (head slot, mode) options it may take.
  std::vector<uint8_t> cmode;
  std::vector<std::vector<std::pair<int8_t, int8_t>>> hopts;

  // Nets.
  std::vector<BB> bb;
  std::vector<double> ncost;
  std::vector<float> crit, wfac;
  std::vector<int32_t> pdrv;          // placement net -> atom of its driver, -1
  std::vector<float> wstar;           // star cost weight per net (Options::star_weight)
  std::vector<int32_t> hp;
  double total = 0;
  double cur_exp = 1;
  TimingEst tim;
  bool have_sta = false;

  // Congestion.
  std::vector<float> ext_pen;
  std::vector<double> pen_ps;         // (W+1)*(H+1) prefix sums of the penalty
  float cap_floor_h = 0, cap_floor_v = 0;
  double cong_peak = 0, cong_mean = 0, cong_peak_rel = 0;

  // Workers (0 = the serial one) and the parallel-phase snapshot.
  std::vector<Worker> wk;
  std::vector<int16_t> snx, sny;
  std::vector<int16_t> owner;
  uint32_t phase_ctr = 0;

  // ---- setup
  void setup_constraints();
  void setup_pads();
  void place_kept();
  bool initial(bool try_mincut); // true if the min-cut start was used
  void place_blocks();
  void analytic(const std::vector<std::vector<int32_t>> &ua, const std::vector<int> &usz, std::vector<double> &ux,
                std::vector<double> &uy, std::vector<int> &tgx, std::vector<int> &tgy);
  void tiles_near(int x, int y, int region, std::vector<int32_t> &out) const;
  std::string inst_key(int32_t a) const { // depth-2 instance of the atom's first cell
    int c = m.at[a].first_cell;
    return c >= 0 ? m.nl.instance_prefix(m.nl.cells[c].inst, 2) : std::string();
  }
  std::vector<int32_t> label;          // qp_hier: module label per atom (see make_labels)
  std::vector<std::string> label_name;
  void make_labels();
  std::vector<int32_t> btgt;          // block: analytic target x*1024+y, -1 none
  // Min-cut global placement (global.cc): target per atom (-1: none) and the
  // leaf region of free ALMs and chains, the clustering key.
  std::vector<double> mcx, mcy;
  std::vector<int32_t> ckey;
  bool run_mincut();
  // Greedy LAB clustering of free ALMs; with seeds (the ALMs of chains' last
  // LABs), first fills those LABs (fill_out[i]).
  std::vector<std::vector<int32_t>> cluster(const std::vector<int32_t> &alms, int target,
                                            const std::vector<std::vector<int32_t>> &seeds,
                                            std::vector<std::vector<int32_t>> &fill_out);
  bool region_ok(int a, int x, int y) const {
    int r = m.at[a].region;
    return r < 0 || m.regions[r].contains(x, y);
  }
  bool pad_ok(int a, int site) const {
    if (!m.at[a].pad)
      return true;
    int b = m.stypes[m.at[a].stype].bank[site];
    return b >= 0 && (m.at[a].banks >> b & 1);
  }
  bool lab_ok(int l) const {
    if (!o.chain_fill && nchain[l] && nfree[l])
      return false;
    if (nmem[l] && !m.labs[l].mlab) // LabStates are built MLAB-capable; the tile rule is checked here
      return false;
    int s = sidx[l];
    if (rcap[s] >= 0 && lst[s].ext_inputs() > rcap[s])
      return false;
    if (!tcap_in.empty() && ((tcap_in[l] >= 0 && lst[s].ext_inputs() > tcap_in[l]) ||
                             (tcap_alm[l] >= 0 && nalm[l] > tcap_alm[l])))
      return false;
    return carry_ok(l) && lst[s].legal();
  }
  // Carry rules of one LAB from its slot contents: a chain entering at ALM 5
  // from the LAB above (bypass) needs a LAB tile; one leaving from ALM 4
  // needs an MLAB tile, and then no chain may also leave from ALM 9.
  bool carry_ok(int l) const {
    const int32_t *s = &slot[size_t(l) * 10];
    int a5 = s[5];
    if (a5 >= 0 && m.at[a5].chain >= 0 && m.at[a5].coff > 0 &&
        s[4] != m.chains[m.at[a5].chain][size_t(m.at[a5].coff) - 1] && m.labs[l].mlab)
      return false;
    int a4 = s[4];
    if (a4 >= 0 && m.at[a4].chain >= 0) {
      const auto &ch = m.chains[m.at[a4].chain];
      size_t k = size_t(m.at[a4].coff);
      if (k + 1 < ch.size() && s[5] != ch[k + 1]) {
        if (!m.labs[l].mlab)
          return false;
        int a9 = s[9];
        if (a9 >= 0 && m.at[a9].chain >= 0 && size_t(m.at[a9].coff) + 1 < m.chains[m.at[a9].chain].size())
          return false;
      }
    }
    return true;
  }
  // ---- state changes
  void vacate(int a);
  void occupy(int a, int x, int y, int z, int l);
  bool apply(Worker &w); // w.mv -> state; false (state unchanged) if a LAB becomes illegal
  void swap_labs(int a, int b);
  void revert(Worker &w);
  // ---- cost
  void bb_full(int n, BB &b, const Worker *w = nullptr) const;
  double net_cost(int n, const BB &b, const Worker *w = nullptr) const;
  void recompute_all();
  void update_crit();
  void update_penalty();
  double eval_delta(Worker &w);
  void commit_delta(Worker &w);
  // ---- moves
  bool pick_lab_tile(Worker &w, int a, int cx, int cy, int r, bool need_mlab, int &tx, int &ty);
  bool propose(Worker &w, int r);
  bool propose_alm(Worker &w, int a, int r);
  bool propose_span(Worker &w, int a, int r, bool need_mlab);
  bool propose_chain_slots(Worker &w, int a, int r);
  bool propose_chain_swap(Worker &w, int a, int r);
  std::vector<std::vector<int32_t>> chains_by_len; // chain indices per length
  size_t n_movable = 0;                             // movable atoms (the schedule's N)
  bool propose_block(Worker &w, int a, int r);
  // Slot (lab*10 + z) of ALM i of a chain of length L with head (hx, hy, z0)
  // in `mode`; -1 off the device. Mode 0: consecutive slots. Mode 1: the
  // first LAB from z0 to 9, then ALMs 5-9 of each LAB below. Mode 2 (z0 < 5):
  // the first LAB from z0 to 4, then ALMs 0-4 of each LAB below, the last LAB
  // contiguous (up to 10).
  int chain_slot(int hx, int hy, int z0, int mode, int L, int i) const {
    int dy, z;
    if (mode == 1) {
      int n1 = 10 - z0;
      if (i < n1)
        dy = 0, z = z0 + i;
      else
        dy = 1 + (i - n1) / 5, z = 5 + (i - n1) % 5;
    } else if (mode == 2) {
      int n1 = 5 - z0;
      if (i < n1) {
        dy = 0, z = z0 + i;
      } else {
        int j = i - n1, R = L - n1, tl = R > 10 ? (R - 10 + 4) / 5 : 0;
        if (j < 5 * tl)
          dy = 1 + j / 5, z = j % 5;
        else
          dy = 1 + tl, z = j - 5 * tl;
      }
    } else {
      dy = (z0 + i) / 10, z = (z0 + i) % 10;
    }
    int l = m.lab_at(hx, hy - dy);
    return l < 0 ? -1 : l * 10 + z;
  }
  int chain_mode_of(int c) const; // shape of a placed chain (3 if no standard one)
  void make_hopts();
  bool try_move(Worker &w, int r, double t);
  size_t run_phases(double t, int r, size_t moves); // parallel: returns accepted moves
  void init_worker(Worker &w);
  void anneal();
  void finish();
};

// ------------------------------------------------------------------ setup

void Placer::setup_constraints() {
  // Regions from the input .place, plus --region as region "place".
  Constraints c;
  if (in.init)
    c = in.init->constraints;
  m.regions = c.regions;
  int cli = -1;
  if (!in.region.empty()) {
    Region r;
    r.name = "place";
    for (auto &x : m.regions)
      if (x.name == "place")
        fail("place: region name 'place' is reserved for --region");
    r.rects = in.region;
    cli = int(m.regions.size());
    m.regions.push_back(r);
  }
  int dflt = -1;
  if (!c.default_region.empty()) {
    for (size_t i = 0; i < m.regions.size(); i++)
      if (m.regions[i].name == c.default_region)
        dflt = int(i);
    if (dflt < 0)
      fail("place: default-region " + c.default_region + " is not defined");
  }
  std::unordered_map<std::string, const Placement *> pidx;
  if (in.init)
    for (const Placement &p : in.init->objs)
      pidx[in.init->header.full_name(p.obj)] = &p;
  auto region_has_sites = [&](int r, const Atom &a) {
    // default regions apply only to object kinds with sites inside them
    for (const Rect &rc : m.regions[r].rects)
      for (int x = std::max(0, rc.x0); x <= std::min(m.W - 1, rc.x1); x++)
        for (int y = std::max(0, rc.y0); y <= std::min(m.H - 1, rc.y1); y++) {
          if (a.kind == A_ALM) {
            if (m.lab_at(x, y) >= 0)
              return true;
          } else {
            for (const Site &s : m.stypes[a.stype].sites)
              if (s.x == x && s.y == y)
                return true;
          }
        }
    return false;
  };
  std::map<std::pair<int, int>, bool> has_cache; // (region, kind/stype) -> has sites
  for (size_t ai = 0; ai < m.at.size(); ai++) {
    Atom &a = m.at[ai];
    auto it = pidx.find(m.atom_name(int(ai)));
    if (it != pidx.end() && !it->second->region.empty()) {
      int r = -1;
      for (size_t i = 0; i < m.regions.size(); i++)
        if (m.regions[i].name == it->second->region)
          r = int(i);
      if (r < 0)
        fail("place: object " + it->second->obj + " names undefined region " + it->second->region);
      a.region = int16_t(r);
      continue;
    }
    int r = -1;
    if (cli >= 0 && (a.kind == A_ALM || m.stypes[a.stype].bt == CV::M10K || m.stypes[a.stype].bt == CV::DSP))
      r = cli;
    else if (dflt >= 0)
      r = dflt;
    if (r >= 0) {
      auto key = std::make_pair(r, a.kind == A_ALM ? -1 : a.stype);
      auto hc = has_cache.find(key);
      if (hc == has_cache.end())
        hc = has_cache.emplace(key, region_has_sites(r, a)).first;
      if (hc->second)
        a.region = int16_t(r);
    }
  }
  // Chains and groups: one region for all members.
  for (auto *set : {&m.chains, &m.groups})
    for (auto &v : *set)
      for (int32_t a : v)
        if (m.at[a].region != m.at[v[0]].region)
          fail("place: members of a chain or lab group are in different regions (" + m.atom_name(v[0]) + ", " +
               m.atom_name(a) + ")");
  rbox.clear();
  for (auto &r : m.regions) {
    Rect b{1 << 20, 1 << 20, -1, -1};
    for (auto &rc : r.rects) {
      b.x0 = std::min(b.x0, rc.x0);
      b.y0 = std::min(b.y0, rc.y0);
      b.x1 = std::max(b.x1, rc.x1);
      b.y1 = std::max(b.y1, rc.y1);
    }
    b.x0 = std::max(b.x0, 0);
    b.y0 = std::max(b.y0, 0);
    b.x1 = std::min(b.x1, m.W - 1);
    b.y1 = std::min(b.y1, m.H - 1);
    rbox.push_back(b);
  }
}

// Pads: locations from --pins / the .qsf; allowed banks for the others.
void Placer::setup_pads() {
  pad_std.assign(m.at.size(), "");
  std::map<std::string, std::string> fixpin;
  for (auto &p : in.pin_fix)
    fixpin[p.first] = p.second;
  std::vector<std::string> bank_std(m.bank_names.size());
  std::vector<int32_t> unfixed;
  for (size_t ai = 0; ai < m.at.size(); ai++) {
    Atom &a = m.at[ai];
    if (!a.pad)
      continue;
    // Port bit name: the net on the pad cell's PAD pin.
    std::string port;
    int32_t pn = a.first_cell >= 0 ? m.nl.pin_net(uint32_t(a.first_cell), "PAD") : -1; // opaque pads have no cell
    if (pn >= NET_FIRST_REAL)
      port = m.nl.nets[pn].name;
    std::string std_;
    if (in.qsf && !port.empty()) {
      auto as = in.qsf->assignments(port);
      auto it = as.find("IO_STANDARD");
      if (it != as.end())
        std_ = it->second;
    }
    pad_std[ai] = std_;
    if (keep_site[ai] >= 0)
      continue;
    std::string pin;
    auto f = fixpin.find(port);
    if (f != fixpin.end())
      pin = f->second;
    else if (in.qsf && !port.empty())
      pin = in.qsf->location(port);
    if (!pin.empty()) {
      Site s;
      if (!m.dev.pin_site(pin, s))
        fail("place: port " + port + ": unknown pin " + pin);
      int si = m.find_site(a.stype, s);
      if (si < 0)
        fail("place: port " + port + ": pin " + pin + " is not a usable GPIO pad");
      keep_site[ai] = si;
      a.locked = true;
    } else {
      unfixed.push_back(int32_t(ai));
    }
  }
  for (size_t ai = 0; ai < m.at.size(); ai++)
    if (m.at[ai].pad && keep_site[ai] >= 0) {
      int b = m.stypes[m.at[ai].stype].bank[keep_site[ai]];
      if (b >= 0 && bank_std[b].empty())
        bank_std[b] = pad_std[ai];
    }
  for (int32_t ai : unfixed) {
    uint32_t mask = 0;
    for (size_t b = 0; b < m.bank_names.size() && b < 32; b++) {
      bool ok;
      if (!in.io_banks.empty())
        ok = std::find(in.io_banks.begin(), in.io_banks.end(), m.bank_names[b]) != in.io_banks.end();
      else
        ok = bank_std[b].empty() || bank_std[b] == pad_std[ai];
      if (ok)
        mask |= 1u << b;
    }
    m.at[ai].banks = mask;
  }
}

void Placer::vacate(int a) {
  int l = loc[a];
  if (l < 0)
    return;
  if (m.at[a].kind == A_ALM) {
    slot[size_t(l) * 10 + pz[a]] = -1;
    lst[sidx[l]].remove(m.reqs.sum[m.at[a].pack]);
    nalm[l]--;
    nmem[l] -= m.reqs.sum[m.at[a].pack].mlab;
    (m.at[a].chain >= 0 ? nchain : nfree)[l]--;
  } else {
    m.stypes[m.at[a].stype].occ[l] = -1;
  }
  loc[a] = -1;
}

void Placer::occupy(int a, int x, int y, int z, int l) {
  px[a] = int16_t(x);
  py[a] = int16_t(y);
  pz[a] = int16_t(z);
  loc[a] = l;
  if (m.at[a].kind == A_ALM) {
    slot[size_t(l) * 10 + z] = a;
    lst[sidx[l]].add(m.reqs.sum[m.at[a].pack]);
    nalm[l]++;
    nmem[l] += m.reqs.sum[m.at[a].pack].mlab;
    (m.at[a].chain >= 0 ? nchain : nfree)[l]++;
  } else {
    m.stypes[m.at[a].stype].occ[l] = a;
  }
}

// Router feedback caps (E3): `lab X Y inputs N | alms N | dinputs K | dalms K`
// lines of the --cong file.
void Placer::read_caps() {
  if (in.cong_file.empty())
    return;
  std::string txt = read_file(in.cong_file);
  LineReader lr(txt, in.cong_file);
  std::map<int, CapReq> reqs;
  while (lr.next()) {
    auto &t = lr.tok();
    if (t[0] != "lab")
      continue;
    if (t.size() < 5)
      lr.error("expected 'lab X Y inputs|alms|dinputs|dalms N'");
    int x = int(to_int(lr, t[1])), y = int(to_int(lr, t[2])), v = int(to_int(lr, t[4]));
    int l = m.lab_at(x, y);
    if (l < 0)
      continue;
    CapReq &r = reqs[l];
    r.l = l;
    if (t[3] == "inputs")
      r.in_abs = r.in_abs < 0 ? v : std::min(r.in_abs, v);
    else if (t[3] == "alms")
      r.alm_abs = r.alm_abs < 0 ? v : std::min(r.alm_abs, v);
    else if (t[3] == "dinputs")
      r.in_d += v;
    else if (t[3] == "dalms")
      r.alm_d += v;
    else
      lr.error("expected inputs, alms, dinputs or dalms");
  }
  for (auto &kv : reqs)
    cap_reqs.push_back(kv.second);
}

// Resolves the caps against the starting placement (call after the input
// positions are occupied). A cap never goes below 1 ALM / 8 inputs.
void Placer::apply_caps() {
  if (cap_reqs.empty())
    return;
  tcap_in.assign(m.labs.size(), -1);
  tcap_alm.assign(m.labs.size(), -1);
  for (const CapReq &r : cap_reqs) {
    int l = r.l, s = sidx[l];
    int ci = r.in_abs, ca = r.alm_abs;
    if (r.in_d > 0) {
      int base = nalm[l] ? lst[s].ext_inputs() : ext_lim;
      ci = ci < 0 ? base - r.in_d : std::min(ci, base - r.in_d);
    }
    if (r.alm_d > 0) {
      int base = nalm[l] ? nalm[l] : 10;
      ca = ca < 0 ? base - r.alm_d : std::min(ca, base - r.alm_d);
    }
    if (ci >= 0)
      tcap_in[l] = int16_t(std::max(8, ci));
    if (ca >= 0)
      tcap_alm[l] = int16_t(std::max(1, ca));
  }
}

std::string Placer::caps_text() const {
  std::string t = "# qcvfitter place: router-feedback caps in force (lab X Y inputs|alms N)\n";
  for (size_t l = 0; l < tcap_in.size(); l++) {
    if (tcap_in[l] >= 0)
      t += "lab " + std::to_string(m.labs[l].x) + " " + std::to_string(m.labs[l].y) + " inputs " +
           std::to_string(tcap_in[l]) + "\n";
    if (tcap_alm[l] >= 0)
      t += "lab " + std::to_string(m.labs[l].x) + " " + std::to_string(m.labs[l].y) + " alms " +
           std::to_string(tcap_alm[l]) + "\n";
  }
  return t;
}

// Objects the input .place already places: fixed (L) or kept (no --refine)
// or starting positions (--refine).
void Placer::place_kept() {
  for (size_t ai = 0; ai < m.at.size(); ai++) {
    int si = keep_site[ai];
    if (si == -1)
      continue;
    const Atom &a = m.at[ai];
    if (a.kind == A_BLOCK) {
      if (m.stypes[a.stype].occ[si] >= 0)
        fail("place: site of " + m.atom_name(int(ai)) + " is used twice in the input");
      const Site &s = m.stypes[a.stype].sites[si];
      occupy(int(ai), s.x, s.y, s.z, si);
    } else {
      int l = si / 10, z = si % 10;
      if (slot[size_t(si)] >= 0)
        fail("place: ALM slot of " + m.atom_name(int(ai)) + " is used twice in the input");
      occupy(int(ai), m.labs[l].x, m.labs[l].y, z, l);
    }
  }
  apply_caps();
  // A LAB the input makes illegal: input positions that are only a start
  // (--refine) leave it first, whole chains and groups at a time; if the
  // fixed rest exceeds only the input limit, the LAB is repaired (rcap).
  for (size_t l = 0; l < m.labs.size(); l++) {
    if (!nalm[l] || lab_ok(int(l)))
      continue;
    // Over a router-feedback cap only: free ALMs leave first, each time the
    // one whose removal saves the most inputs (E3 splits the LAB).
    if (!tcap_in.empty() && (tcap_in[l] >= 0 || tcap_alm[l] >= 0)) {
      while (!lab_ok(int(l))) {
        int s = sidx[l], best = -1, bestv = 1 << 30;
        for (int z = 0; z < 10; z++) {
          int a = slot[l * 10 + z];
          if (a < 0 || m.at[a].locked || m.at[a].chain >= 0 || m.at[a].group >= 0)
            continue;
          lst[s].remove(m.reqs.sum[m.at[a].pack]);
          int v = lst[s].ext_inputs();
          lst[s].add(m.reqs.sum[m.at[a].pack]);
          if (v < bestv)
            bestv = v, best = a;
        }
        if (best < 0)
          break;
        vacate(best);
        keep_site[best] = -1;
      }
      if (lab_ok(int(l)))
        continue;
    }
    for (int z = 0; z < 10 && !lab_ok(int(l)); z++) {
      int a = slot[l * 10 + z];
      if (a < 0 || m.at[a].locked)
        continue;
      const Atom &A = m.at[a];
      std::vector<int32_t> unit = A.chain >= 0 ? m.chains[A.chain] : A.group >= 0 ? m.groups[A.group] : std::vector<int32_t>{a};
      for (int32_t b : unit) {
        vacate(b);
        keep_site[b] = -1;
      }
    }
    if (lab_ok(int(l)))
      continue;
    int s = sidx[l];
    alm::LabLimits big;
    big.ext_inputs = 1 << 14;
    alm::LabState st(true, big);
    for (int z = 0; z < 10; z++)
      if (slot[l * 10 + z] >= 0)
        st.add(m.reqs.sum[m.at[slot[l * 10 + z]].pack]);
    if (!st.legal() || !carry_ok(int(l)))
      fail("place: input placement has an illegal LAB at " + std::to_string(m.labs[l].x) + "," +
           std::to_string(m.labs[l].y) + ": " + lst[s].why());
    lst[s] = st;
    rcap[s] = int16_t(st.ext_inputs());
    rover[s] = over_lim(s);
    n_relaxed++;
  }
  res.relaxed_labs = n_relaxed;
}

// Greedy LAB clustering (VPR-style attraction): seed with the next free ALM
// in pack order, add the most attracted legal ALM until `target`, then fill
// from pack order.
std::vector<std::vector<int32_t>> Placer::cluster(const std::vector<int32_t> &alms, int target,
                                                  const std::vector<std::vector<int32_t>> &seeds,
                                                  std::vector<std::vector<int32_t>> &fill_out) {
  std::vector<std::vector<int32_t>> out;
  std::vector<uint8_t> elig(m.at.size(), 0), done(m.at.size(), 0);
  std::vector<float> gain(m.at.size(), 0.f);
  for (int32_t a : alms)
    elig[a] = 1;
  std::vector<int32_t> cand;
  size_t fillp = 0;
  // With qp_hier, a LAB only combines ALMs of one depth-2 instance (so that
  // the analytic start can keep instances together).
  std::vector<int32_t> key(m.at.size(), 0);
  if (o.qp_hier && !label.empty())
    key = label;
  else if (!ckey.empty() && !o.e1) // E1 forms full LABs: leaves of a sparse design are too small
    key = ckey;
  int32_t cur_key = 0;
  // Grows one LAB: st/mem hold what is already in it; adds ALMs of `alms`.
  auto grow = [&](alm::LabState &st, std::vector<int32_t> &mem, std::vector<int32_t> &added, int limit) {
    auto attract = [&](int32_t a) {
      for (uint32_t k = m.an_begin[a]; k < m.an_begin[a + 1]; k++) {
        int n = m.an[k];
        int fan = int(m.np_begin[n + 1] - m.np_begin[n]);
        if (fan > 32)
          continue;
        float w = 1.f / float(fan - 1);
        for (uint32_t j = m.np_begin[n]; j < m.np_begin[n + 1]; j++) {
          int32_t b = m.np[j];
          if (!elig[b] || done[b] || key[b] != cur_key)
            continue;
          if (gain[b] == 0.f)
            cand.push_back(b);
          if (gain[b] >= 0.f)
            gain[b] += w;
        }
      }
    };
    auto add = [&](int32_t a) {
      st.add(m.reqs.sum[m.at[a].pack]);
      mem.push_back(a);
      added.push_back(a);
      done[a] = 1;
      attract(a);
    };
    for (int32_t a : mem)
      attract(a);
    while (int(mem.size()) < limit) {
      int32_t best = -1;
      for (int32_t b : cand)
        if (!done[b] && gain[b] > 0.f && (best < 0 || gain[b] > gain[best] || (gain[b] == gain[best] && b < best)))
          best = b;
      if (best >= 0) {
        if (st.try_add(m.reqs.sum[m.at[best].pack])) {
          st.remove(m.reqs.sum[m.at[best].pack]);
          add(best);
        } else {
          gain[best] = -1.f; // not for this LAB
        }
        continue;
      }
      // No attracted candidate: fill from pack order.
      int tries = 0;
      bool got = false;
      for (size_t p = fillp; p < alms.size() && tries < 400; p++) {
        int32_t b = alms[p];
        if (done[b] || key[b] != cur_key)
          continue;
        tries++;
        if (st.try_add(m.reqs.sum[m.at[b].pack])) {
          st.remove(m.reqs.sum[m.at[b].pack]);
          add(b);
          got = true;
          break;
        }
      }
      while (fillp < alms.size() && done[alms[fillp]])
        fillp++;
      if (!got)
        break;
    }
    for (int32_t b : cand)
      gain[b] = 0.f;
    cand.clear();
  };
  fill_out.assign(seeds.size(), {});
  for (size_t i = 0; i < seeds.size(); i++) {
    alm::LabState st(true);
    std::vector<int32_t> mem = seeds[i];
    cur_key = key[seeds[i][0]];
    for (int32_t a : mem)
      st.add(m.reqs.sum[m.at[a].pack]);
    grow(st, mem, fill_out[i], 10);
  }
  for (size_t si = 0; si < alms.size(); si++) {
    int32_t seed = alms[si];
    if (done[seed])
      continue;
    alm::LabState st(true);
    std::vector<int32_t> mem, added;
    cur_key = key[seed];
    st.add(m.reqs.sum[m.at[seed].pack]);
    mem.push_back(seed);
    done[seed] = 1;
    grow(st, mem, added, target);
    out.push_back(std::move(mem));
  }
  return out;
}

bool Placer::initial(bool try_mincut) {
  // Snake order of LAB tiles per region (-1 = whole device), column by column.
  std::map<int, std::vector<int32_t>> snake;
  auto snake_of = [&](int r) -> std::vector<int32_t> & {
    auto it = snake.find(r);
    if (it != snake.end())
      return it->second;
    std::vector<int32_t> v;
    int x0 = 0, x1 = m.W - 1, y0 = 0, y1 = m.H - 1;
    if (r >= 0)
      x0 = rbox[r].x0, x1 = rbox[r].x1, y0 = rbox[r].y0, y1 = rbox[r].y1;
    for (int x = x0, col = 0; x <= x1; x++) {
      bool any = false;
      for (int k = 0; k <= y1 - y0; k++) {
        int y = (col & 1) ? y0 + k : y1 - k;
        int l = m.lab_at(x, y);
        if (l >= 0 && (r < 0 || m.regions[r].contains(x, y))) {
          v.push_back(l);
          any = true;
        }
      }
      col += any;
    }
    return snake.emplace(r, std::move(v)).first->second;
  };

  // Units to place: groups, chains, clusters of free ALMs.
  struct Unit {
    int kind; // 0 group, 1 chain, 2 cluster
    int rank;
    std::vector<int32_t> alms;
    std::vector<int32_t> fill; // chain: free ALMs for the spare slots of its last LAB (chain_fill)
  };
  std::vector<Unit> units;
  for (size_t g = 0; g < m.groups.size(); g++)
    if (loc[m.groups[g][0]] < 0)
      units.push_back({0, m.at[m.groups[g][0]].pack, m.groups[g], {}});
  for (size_t c = 0; c < m.chains.size(); c++)
    if (loc[m.chains[c][0]] < 0)
      units.push_back({1, m.at[m.chains[c][0]].pack, m.chains[c], {}});
  std::map<int, std::vector<int32_t>> free_by_region;
  for (size_t ai = 0; ai < m.at.size(); ai++) {
    const Atom &a = m.at[ai];
    if (a.kind == A_ALM && a.chain < 0 && a.group < 0 && loc[ai] < 0)
      free_by_region[a.region].push_back(int32_t(ai));
  }
  size_t nchain_units = units.size();
  bool mc = try_mincut && !o.qp_hier && run_mincut();
  if (!mc) {
    ckey.clear();
    mcx.clear();
    mcy.clear();
  }
  if (mc)
    for (auto &kv : free_by_region)
      std::stable_sort(kv.second.begin(), kv.second.end(), [&](int32_t a, int32_t b) { return ckey[a] < ckey[b]; });
  if (o.qp_hier) {
    make_labels();
    for (auto &kv : free_by_region)
      std::stable_sort(kv.second.begin(), kv.second.end(), [&](int32_t a, int32_t b) { return label[a] < label[b]; });
  }
  for (auto &kv : free_by_region) {
    // Chains' last LABs in this region are filled first (chain_fill).
    std::vector<std::vector<int32_t>> seeds, fills;
    std::vector<size_t> seed_unit;
    if (o.chain_fill)
      for (size_t u = 0; u < nchain_units; u++) {
        const auto &ch = units[u].alms;
        if (units[u].kind != 1 || m.at[ch[0]].region != kv.first || ch.size() % 10 == 0)
          continue;
        seeds.emplace_back(ch.begin() + (ch.size() - 1) / 10 * 10, ch.end());
        seed_unit.push_back(u);
      }
    auto cl = cluster(kv.second, o.e1 ? o.e1_fill : 10, seeds, fills);
    for (size_t i = 0; i < seeds.size(); i++)
      units[seed_unit[i]].fill = std::move(fills[i]);
    for (auto &c : cl) {
      int rank = m.at[c[0]].pack;
      units.push_back({2, rank, std::move(c), {}});
    }
  }
  std::stable_sort(units.begin(), units.end(), [](const Unit &a, const Unit &b) {
    if ((a.kind == 0) != (b.kind == 0))
      return a.kind == 0;
    return a.rank < b.rank;
  });

  auto try_put = [&](const std::vector<int32_t> &alms, const std::vector<int> &slots) {
    // slots: lab*10+z per ALM; all must be free, in region; LABs legal after.
    for (size_t i = 0; i < alms.size(); i++) {
      int s = slots[i];
      if (s < 0 || slot[size_t(s)] >= 0)
        return false;
      const LabTile &t = m.labs[s / 10];
      if (!region_ok(alms[i], t.x, t.y))
        return false;
    }
    for (size_t i = 0; i < alms.size(); i++) {
      const LabTile &t = m.labs[slots[i] / 10];
      occupy(alms[i], t.x, t.y, slots[i] % 10, slots[i] / 10);
    }
    bool ok = true;
    for (size_t i = 0; i < alms.size() && ok; i++)
      ok = lab_ok(slots[i] / 10);
    if (!ok)
      for (int32_t a : alms)
        vacate(a);
    else if (n_relaxed)
      for (int sl2 : slots)
        if (rcap[sidx[sl2 / 10]] >= 0) {
          rover[sidx[sl2 / 10]] = over_lim(sidx[sl2 / 10]);
          tighten(sl2 / 10);
        }
    return ok;
  };
  // Analytic targets per unit (star-model quadratic positions, spread by
  // recursive bisection over the free LAB capacity), then each unit goes to
  // the nearest legal tile, chains and groups first.
  std::vector<int> tgx(units.size()), tgy(units.size());
  {
    // Blocks not yet placed join as size-0 units (snapped to their sites).
    std::vector<int32_t> blks;
    for (size_t a = 0; a < m.at.size(); a++)
      if (m.at[a].kind == A_BLOCK && loc[a] < 0 && !m.stypes[m.at[a].stype].sites.empty())
        blks.push_back(int32_t(a));
    size_t nlu = units.size();
    std::vector<std::vector<int32_t>> ua(nlu + blks.size());
    std::vector<int> usz(ua.size(), 0);
    for (size_t u = 0; u < nlu; u++) {
      ua[u] = units[u].alms;
      ua[u].insert(ua[u].end(), units[u].fill.begin(), units[u].fill.end());
      usz[u] = units[u].kind == 1 ? int((units[u].alms.size() + 9) / 10) : 1;
    }
    for (size_t i = 0; i < blks.size(); i++)
      ua[nlu + i] = {blks[i]};
    tgx.resize(ua.size());
    tgy.resize(ua.size());
    // Start positions: the snake order (a spread start for the iteration).
    std::map<int, size_t> cur2;
    std::vector<double> ux(ua.size(), m.W / 2.0), uy(ua.size(), m.H / 2.0);
    for (size_t u = 0; u < nlu; u++) {
      int r = m.at[units[u].alms[0]].region;
      auto &sn = snake_of(r);
      size_t &c = cur2[r];
      const LabTile &t = m.labs[sn[std::min(c, sn.size() - 1)]];
      ux[u] = t.x, uy[u] = t.y;
      c += size_t(usz[u]);
    }
    if (mc) {
      for (size_t u = 0; u < ua.size(); u++) {
        double sx = 0, sy = 0;
        int k = 0;
        for (int32_t a : ua[u])
          if (mcx[a] >= 0)
            sx += mcx[a], sy += mcy[a], k++;
        if (k)
          tgx[u] = int(std::lround(sx / k)), tgy[u] = int(std::lround(sy / k));
        else
          tgx[u] = int(ux[u]), tgy[u] = int(uy[u]);
      }
    } else {
      analytic(ua, usz, ux, uy, tgx, tgy);
    }
    btgt.assign(m.at.size(), -1);
    for (size_t i = 0; i < blks.size(); i++)
      btgt[blks[i]] = tgx[nlu + i] * 1024 + tgy[nlu + i];
  }
  std::vector<size_t> order(units.size());
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
    // MLAB groups first (they need empty MLAB tiles, which chains may also
    // take), then chains by length, then clusters.
    int ka = units[a].kind, kb = units[b].kind;
    if (ka != kb)
      return ka < kb;
    if (ka != 2 && units[a].alms.size() != units[b].alms.size())
      return units[a].alms.size() > units[b].alms.size();
    return false;
  });
  // One free ALM into any free slot (of its region) that keeps the LAB legal:
  // the tiles nearest the current unit's target first (cur_near), else the
  // region's snake order.
  const std::vector<int32_t> *cur_near = nullptr;
  auto put_single = [&](int32_t a, int avoid_lab) {
    const std::vector<int32_t> &sn = cur_near ? *cur_near : snake_of(m.at[a].region);
    for (size_t j = 0; j < sn.size(); j++) {
      int l = sn[j];
      if (l == avoid_lab || nalm[l] >= 10)
        continue;
      for (int z = 0; z < 10; z++)
        if (slot[size_t(l) * 10 + z] < 0 && try_put({a}, {l * 10 + z}))
          return true;
    }
    return false;
  };
  // A chain or group into `slots`, moving free ALMs found there elsewhere.
  auto put_evicting = [&](const std::vector<int32_t> &alms, const std::vector<int> &slots) {
    std::vector<std::pair<int32_t, int>> ev; // evicted atom, its slot
    for (size_t i = 0; i < slots.size(); i++) {
      int sidx_ = slots[i];
      if (sidx_ < 0)
        return false;
      int b = slot[size_t(sidx_)];
      if (b < 0)
        continue;
      if (m.at[b].chain >= 0 || m.at[b].group >= 0 || m.at[b].locked)
        return false;
      ev.push_back({b, sidx_});
    }
    if (ev.empty())
      return false; // nothing to evict: try_put already failed here
    for (auto &e : ev)
      vacate(e.first);
    bool ok = try_put(alms, slots);
    size_t done = 0;
    if (ok)
      for (; done < ev.size(); done++)
        if (!put_single(ev[done].first, -1))
          break;
    if (ok && done == ev.size())
      return true;
    for (size_t i = 0; i < done; i++)
      vacate(ev[i].first);
    if (ok)
      for (int32_t a : alms)
        vacate(a);
    for (auto &e : ev) {
      const LabTile &t = m.labs[e.second / 10];
      occupy(e.first, t.x, t.y, e.second % 10, e.second / 10);
    }
    return false;
  };
  std::vector<int> sl;
  for (size_t ui : order) {
    Unit &u = units[ui];
    int r = m.at[u.alms[0]].region;
    bool placed = false;
    std::vector<int32_t> near;
    tiles_near(tgx[ui], tgy[ui], r, near);
    cur_near = &near;
    // Chains with spare-slot fillers: first with them, then alone (the
    // fillers then go ALM by ALM, below).
    std::vector<int32_t> loose;
    int uc = u.kind == 1 ? m.at[u.alms[0]].chain : -1;
    for (int pass = 0; pass < (u.fill.empty() ? 1 : 2) && !placed; pass++) {
    if (pass == 1) {
      loose = u.fill;
      u.fill.clear();
    }
    // Chains try each of their (head slot, shape) options on each tile.
    size_t nh = uc >= 0 ? hopts[uc].size() : 1;
    for (size_t k = 0; k < near.size() * nh && !placed; k++) {
      int l = near[k / nh];
      int z0 = uc >= 0 ? hopts[uc][k % nh].first : 0, md = uc >= 0 ? hopts[uc][k % nh].second : 0;
      const LabTile &t = m.labs[l];
      sl.clear();
      if (u.kind == 0) {
        if (nalm[l] || (m.group_mlab[m.at[u.alms[0]].group] && !t.mlab))
          continue;
        for (size_t i = 0; i < u.alms.size(); i++)
          sl.push_back(l * 10 + int(i));
      } else if (u.kind == 1) {
        int L = int(u.alms.size());
        for (int i = 0; i < L; i++)
          sl.push_back(chain_slot(t.x, t.y, z0, md, L, i));
        if (!u.fill.empty() && std::find(sl.begin(), sl.end(), -1) == sl.end()) {
          // Fillers: free slots of the chain's LABs, last LAB first.
          size_t want = sl.size() + u.fill.size();
          for (int j = L - 1; j >= 0 && sl.size() < want; j--) {
            int lab = sl[size_t(j)] / 10;
            if (j < L - 1 && lab == sl[size_t(j) + 1] / 10)
              continue;
            for (int z = 0; z < 10 && sl.size() < want; z++)
              if (slot[size_t(lab) * 10 + z] < 0 && std::find(sl.begin(), sl.end(), lab * 10 + z) == sl.end())
                sl.push_back(lab * 10 + z);
          }
          while (sl.size() < want)
            sl.push_back(-1);
        }
      } else {
        if (10 - nalm[l] < int(u.alms.size()))
          continue;
        for (int z = 0; z < 10 && sl.size() < u.alms.size(); z++)
          if (slot[size_t(l) * 10 + z] < 0)
            sl.push_back(l * 10 + z);
      }
      if (u.fill.empty()) {
        placed = try_put(u.alms, sl);
      } else {
        std::vector<int32_t> all = u.alms;
        all.insert(all.end(), u.fill.begin(), u.fill.end());
        placed = try_put(all, sl);
      }
    }
    }
    if (!placed && u.kind != 2) {
      // Eviction pass (partial placements, dense regions).
      if (!u.fill.empty()) {
        loose = u.fill;
        u.fill.clear();
      }
      size_t nh2 = uc >= 0 ? hopts[uc].size() : 1;
      for (size_t k = 0; k < near.size() * nh2 && !placed; k++) {
        int l = near[k / nh2];
        int z0 = uc >= 0 ? hopts[uc][k % nh2].first : 0, md = uc >= 0 ? hopts[uc][k % nh2].second : 0;
        const LabTile &t = m.labs[l];
        if (u.kind == 0 && m.group_mlab[m.at[u.alms[0]].group] && !t.mlab)
          continue;
        sl.clear();
        int L = int(u.alms.size());
        for (int i = 0; i < L; i++)
          sl.push_back(u.kind == 1 ? chain_slot(t.x, t.y, z0, md, L, i) : l * 10 + i);
        placed = put_evicting(u.alms, sl);
      }
    }
    if (placed && loose.empty())
      continue;
    if (!placed && (u.kind != 2 || o.e1)) {
      // Diagnose: the unit's first LAB alone in an empty MLAB-capable LAB.
      alm::LabState st(true);
      for (int32_t a : u.alms) {
        st.add(m.reqs.sum[m.at[a].pack]);
        if (st.alms() == 10)
          break;
      }
      std::string why = st.why();
      fail(std::string("place: no room for ") + (u.kind == 0 ? "lab group " : u.kind == 1 ? "chain " : "LAB cluster ") +
           m.atom_name(u.alms[0]) + " (" + std::to_string(u.alms.size()) + " ALMs)" +
           (r >= 0 ? " in region " + m.regions[r].name : "") + (why.empty() ? "" : "; alone in a LAB: " + why));
    }
    // Fallback: ALM by ALM into any LAB that stays legal (a cluster that did
    // not fit whole, or a chain's fillers).
    if (placed)
      u.alms = loose;
    for (int32_t a : u.alms) {
      bool ok = put_single(a, -1);
      // Ejection: take the slot of another free ALM b, then re-home b.
      for (size_t k = 0; k < near.size() && !ok; k++) {
        int l = near[k];
        for (int z = 0; z < 10 && !ok; z++) {
          int b = slot[size_t(l) * 10 + z];
          if (b < 0 || m.at[b].chain >= 0 || m.at[b].group >= 0 || m.at[b].locked)
            continue;
          const LabTile &t = m.labs[l];
          if (!region_ok(a, t.x, t.y))
            continue;
          vacate(b);
          occupy(a, t.x, t.y, z, l);
          if (lab_ok(l))
            ok = put_single(b, l);
          if (!ok) {
            vacate(a);
            occupy(b, t.x, t.y, z, l);
          }
        }
      }
      if (!ok)
        fail("place: no legal slot for ALM " + m.atom_name(a) + (r >= 0 ? " in region " + m.regions[r].name : ""));
    }
  }
  place_blocks();
  return mc;
}

// Module labels for the analytic start: the depth-2 instance of each atom's
// first cell; atoms whose instance is the parent of other instances (the
// top, or "u_core" holding "u_core.g_eng[k]") are unlabelled, because the
// name heuristic files generated cells there (formats.md 1). They take the
// majority label of their net neighbours (nets of <= 32 pins), repeatedly.
void Placer::make_labels() {
  size_t na = m.at.size();
  std::map<std::string, int32_t> ids;
  std::vector<std::string> keys(na);
  for (size_t a = 0; a < na; a++)
    keys[a] = inst_key(int32_t(a));
  for (size_t a = 0; a < na; a++)
    ids.emplace(keys[a], 0);
  int32_t n = 0;
  label_name.clear();
  for (auto &kv : ids) {
    kv.second = n++;
    label_name.push_back(kv.first);
  }
  std::vector<uint8_t> parent(label_name.size(), 0);
  for (size_t i = 0; i < label_name.size(); i++)
    for (size_t j = 0; j < label_name.size(); j++)
      if (i != j && (label_name[i].empty() ||
                     label_name[j].compare(0, label_name[i].size() + 1, label_name[i] + ".") == 0))
        parent[i] = 1;
  label.assign(na, -1);
  std::vector<size_t> open;
  for (size_t a = 0; a < na; a++) {
    int32_t id = ids[keys[a]];
    if (parent[id])
      open.push_back(a);
    else
      label[a] = id;
  }
  std::vector<double> score(label_name.size(), 0.0);
  std::vector<int32_t> seen;
  for (int sweep = 0; sweep < 20; sweep++) {
    size_t changed = 0;
    for (size_t a : open) {
      seen.clear();
      for (uint32_t k = m.an_begin[a]; k < m.an_begin[a + 1]; k++) {
        int nn = m.an[k];
        uint32_t f = m.np_begin[nn + 1] - m.np_begin[nn];
        if (f > 32)
          continue;
        for (uint32_t j = m.np_begin[nn]; j < m.np_begin[nn + 1]; j++) {
          int32_t l = label[m.np[j]];
          if (l < 0 || m.np[j] == int32_t(a))
            continue;
          if (score[l] == 0.0)
            seen.push_back(l);
          score[l] += 1.0 / double(f - 1);
        }
      }
      int32_t best = label[a];
      double bs = 0;
      for (int32_t l : seen)
        if (score[l] > bs || (score[l] == bs && l < best))
          bs = score[l], best = l;
      for (int32_t l : seen)
        score[l] = 0.0;
      if (best != label[a] && best >= 0) {
        label[a] = best;
        changed++;
      }
    }
    if (!changed)
      break;
  }
  for (size_t a : open)
    if (label[a] < 0)
      label[a] = ids[keys[a]];
}

// LAB tiles of a region ordered by ring distance from (x, y).
void Placer::tiles_near(int x, int y, int region, std::vector<int32_t> &out) const {
  out.clear();
  int R = std::max(m.W, m.H);
  for (int r = 0; r <= R; r++) {
    for (int dx = -r; dx <= r; dx++) {
      int dys[2] = {r - std::abs(dx), -(r - std::abs(dx))};
      for (int k = 0; k < (dys[0] == 0 ? 1 : 2); k++) {
        int xx = x + dx, yy = y + dys[k];
        int l = m.lab_at(xx, yy);
        if (l >= 0 && (region < 0 || m.regions[region].contains(xx, yy)))
          out.push_back(l);
      }
    }
  }
}

// Min-cut global placement of everything unplaced (docs/placer.md 5). Needs
// one region (or none) for every unplaced ALM; DSP and M10K blocks of another
// region are left to place_blocks.
bool Placer::run_mincut() {
  int rg = -2;
  for (size_t a = 0; a < m.at.size(); a++)
    if (m.at[a].kind == A_ALM && loc[a] < 0) {
      if (rg == -2)
        rg = m.at[a].region;
      else if (rg != m.at[a].region)
        return false;
    }
  if (rg == -2)
    return false;
  Timer t;
  std::vector<GpNode> nodes;
  std::vector<int32_t> fixed_xy(m.at.size(), -1);
  std::vector<uint8_t> in_node(m.at.size(), 0);
  auto add = [&](const std::vector<int32_t> &atoms, std::array<int32_t, GP_NRES> w) {
    GpNode nd;
    nd.atoms = atoms;
    nd.w = w;
    for (int32_t a : atoms)
      in_node[a] = 1;
    nodes.push_back(std::move(nd));
  };
  for (size_t g = 0; g < m.groups.size(); g++)
    if (loc[m.groups[g][0]] < 0)
      add(m.groups[g], {10, m.group_mlab[g] ? 1 : 0, 0, 0});
  for (size_t c = 0; c < m.chains.size(); c++)
    if (loc[m.chains[c][0]] < 0)
      add(m.chains[c], {int32_t(m.chains[c].size()), 0, 0, 0});
  for (size_t a = 0; a < m.at.size(); a++) {
    const Atom &A = m.at[a];
    if (loc[a] >= 0 || in_node[a])
      continue;
    if (A.kind == A_ALM && A.chain < 0 && A.group < 0)
      add({int32_t(a)}, {1, 0, 0, 0});
    else if (A.kind == A_BLOCK && A.region == rg) {
      block_type_t bt = m.stypes[A.stype].bt;
      if (bt == CV::DSP)
        add({int32_t(a)}, {0, 0, 1, 0});
      else if (bt == CV::M10K)
        add({int32_t(a)}, {0, 0, 0, 1});
    }
  }
  for (size_t a = 0; a < m.at.size(); a++)
    if (loc[a] >= 0)
      fixed_xy[a] = px[a] * 1024 + py[a];
  Rect root{0, 0, m.W - 1, m.H - 1};
  if (rg >= 0)
    root = rbox[rg];
  std::array<std::vector<float>, GP_NRES> cap;
  for (auto &c : cap)
    c.assign(size_t(m.W) * m.H, 0.f);
  auto inreg = [&](int x, int y) { return rg < 0 || m.regions[rg].contains(x, y); };
  for (size_t l = 0; l < m.labs.size(); l++) {
    const LabTile &lt = m.labs[l];
    if (m.lab_at(lt.x, lt.y) != int(l) || !inreg(lt.x, lt.y))
      continue;
    size_t ti = size_t(lt.x) * m.H + lt.y;
    cap[GP_ALM][ti] += float(10 - nalm[l]);
    if (lt.mlab && nalm[l] == 0)
      cap[GP_MLAB][ti] += 1.f;
  }
  for (const SiteType &st : m.stypes) {
    int r = st.bt == CV::DSP ? GP_DSP : st.bt == CV::M10K ? GP_M10K : -1;
    if (r < 0)
      continue;
    for (size_t si = 0; si < st.sites.size(); si++)
      if (st.occ[si] < 0 && inreg(st.sites[si].x, st.sites[si].y))
        cap[r][size_t(st.sites[si].x) * m.H + st.sites[si].y] += 1.f;
  }
  GpParams gp;
  gp.threads = std::max(1, o.threads);
  gp.seed = o.seed;
  gp.leaf_area = o.gp_leaf;
  gp.fill_slack = o.gp_slack;
  gp.fill_max = o.gp_fill;
  gp.fill_min = o.gp_min_fill;
  gp.verbose = o.verbose;
  GpResult r = mincut_place(m, nodes, fixed_xy, cap, root, gp);
  mcx.assign(m.at.size(), -1.0);
  mcy.assign(m.at.size(), -1.0);
  ckey.assign(m.at.size(), -1);
  for (size_t i = 0; i < nodes.size(); i++)
    for (int32_t a : nodes[i].atoms) {
      mcx[a] = r.x[i];
      mcy[a] = r.y[i];
      ckey[a] = r.leaf[i];
    }
  res.gp_secs = t.secs();
  {
    // HPWL with every node at its leaf centre (before legalisation).
    double h = 0;
    for (size_t n = 0; n + 1 < m.np_begin.size(); n++) {
      double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
      for (uint32_t k = m.np_begin[n]; k < m.np_begin[n + 1]; k++) {
        int a = m.np[k];
        double x = mcx[a] >= 0 ? mcx[a] : (loc[a] >= 0 ? px[a] : -1), y = mcx[a] >= 0 ? mcy[a] : py[a];
        if (x < 0)
          continue;
        x0 = std::min(x0, x), x1 = std::max(x1, x), y0 = std::min(y0, y), y1 = std::max(y1, y);
      }
      if (x1 >= x0)
        h += (x1 - x0) + (y1 - y0);
    }
    res.gp_hpwl = h;
  }
  res.gp_levels = r.levels;
  res.gp_leaves = r.leaves;
  if (o.verbose)
    printf("  mincut: %zu nodes, %d levels, %d leaves, cut weight %.0f, hpwl at leaf centres %.0f, %.2f s\n",
           nodes.size(), r.levels, r.leaves, r.cut_weight, res.gp_hpwl, res.gp_secs);
  return true;
}

void Placer::make_hopts() {
  cmode.assign(m.chains.size(), 0);
  hopts.assign(m.chains.size(), {});
  for (size_t c = 0; c < m.chains.size(); c++) {
    int L = int(m.chains[c].size());
    std::vector<int> zs = {0};
    if (o.chain_mid) {
      zs.push_back(5);
      if (o.chain_any && m.chain_free[c])
        for (int z = 1; z < 10; z++)
          if (z != 5)
            zs.push_back(z);
    }
    auto &v = hopts[c];
    for (int z : zs)
      v.push_back({int8_t(z), 0});
    if (o.chain_bypass)
      for (int z : zs) {
        if (L > 10 - z)
          v.push_back({int8_t(z), 1});
        if (z < 5 && L > 5 - z)
          v.push_back({int8_t(z), 2});
      }
  }
}

int Placer::chain_mode_of(int c) const {
  const auto &ch = m.chains[c];
  int h = ch[0], L = int(ch.size());
  for (int md = 0; md < 3; md++) {
    bool ok = true;
    for (int i = 0; i < L && ok; i++)
      ok = loc[ch[i]] >= 0 && chain_slot(px[h], py[h], pz[h], md, L, i) == loc[ch[i]] * 10 + pz[ch[i]];
    if (ok)
      return md;
  }
  return 3;
}

void Placer::analytic(const std::vector<std::vector<int32_t>> &ua, const std::vector<int> &usz,
                      std::vector<double> &ux, std::vector<double> &uy, std::vector<int> &tgx,
                      std::vector<int> &tgy) {
  size_t nu = ua.size();
  if (!nu)
    return;
  std::vector<int32_t> unit_of(m.at.size(), -1);
  for (size_t u = 0; u < nu; u++)
    for (int32_t a : ua[u])
      unit_of[a] = int32_t(u);
  // Unit-level nets: units and fixed (already placed) atoms.
  struct UNet {
    std::vector<int32_t> u;
    double fx = 0, fy = 0;
    int nf = 0;
    double w = 0;
  };
  std::vector<UNet> nets;
  std::vector<std::vector<int32_t>> unets(nu);
  for (size_t n = 0; n + 1 < m.np_begin.size(); n++) {
    uint32_t k0 = m.np_begin[n], k1 = m.np_begin[n + 1];
    if (k1 - k0 > 64)
      continue;
    UNet un;
    for (uint32_t k = k0; k < k1; k++) {
      int a = m.np[k];
      if (unit_of[a] >= 0) {
        if (std::find(un.u.begin(), un.u.end(), unit_of[a]) == un.u.end())
          un.u.push_back(unit_of[a]);
      } else if (loc[a] >= 0) {
        un.fx += px[a], un.fy += py[a], un.nf++;
      }
    }
    int pins = int(un.u.size()) + un.nf;
    if (un.u.empty() || pins < 2)
      continue;
    un.w = 1.0 / double(pins - 1);
    for (int32_t u : un.u)
      unets[u].push_back(int32_t(nets.size()));
    nets.push_back(std::move(un));
  }
  // Quadratic system over unit positions and one centre per net of 3+ pins
  // (star model; 2-pin nets are direct edges), solved by Jacobi-
  // preconditioned conjugate gradients, x and y separately. Fixed atoms are
  // constants; later rounds add anchors to the spread positions.
  size_t nv = nu;
  std::vector<int32_t> centre(nets.size(), -1);
  for (size_t n = 0; n < nets.size(); n++)
    if (nets[n].u.size() + nets[n].nf >= 3)
      centre[n] = int32_t(nv++);
  struct E { int32_t i, j; double w; };
  std::vector<E> edges;
  std::vector<double> diag0(nv, 0.0), bx0(nv, 0.0), by0(nv, 0.0);
  for (size_t n = 0; n < nets.size(); n++) {
    const UNet &N = nets[n];
    int pins = int(N.u.size()) + N.nf;
    if (centre[n] >= 0) {
      double w = 1.0 / double(pins - 1);
      int32_t c = centre[n];
      for (int32_t u : N.u) {
        edges.push_back({u, c, w});
        diag0[u] += w, diag0[c] += w;
      }
      if (N.nf) { // fixed pins pull the centre
        double wf = w * N.nf;
        diag0[c] += wf;
        bx0[c] += w * N.fx, by0[c] += w * N.fy;
      }
    } else if (N.u.size() == 2) {
      edges.push_back({N.u[0], N.u[1], 1.0});
      diag0[N.u[0]] += 1, diag0[N.u[1]] += 1;
    } else { // one unit and one fixed pin
      diag0[N.u[0]] += 1;
      bx0[N.u[0]] += N.fx, by0[N.u[0]] += N.fy;
    }
  }
  std::vector<double> X(nv), Y(nv);
  for (size_t u = 0; u < nu; u++)
    X[u] = ux[u], Y[u] = uy[u];
  for (size_t n = 0; n < nets.size(); n++)
    if (centre[n] >= 0) {
      double sx = nets[n].fx, sy = nets[n].fy;
      for (int32_t u : nets[n].u)
        sx += ux[u], sy += uy[u];
      double k = double(nets[n].u.size() + nets[n].nf);
      X[centre[n]] = sx / k, Y[centre[n]] = sy / k;
    }
  std::vector<double> ax(nu), ay(nu);
  std::vector<int> grank; // instance rank per unit (qp_hier), empty if unused
  auto solve = [&](std::vector<double> &x, const std::vector<double> &diag, const std::vector<double> &rhs) {
    size_t N = x.size();
    std::vector<double> r(N), z(N), p(N), q(N);
    auto mul = [&](const std::vector<double> &v, std::vector<double> &out) {
      for (size_t i = 0; i < N; i++)
        out[i] = diag[i] * v[i];
      for (const E &e : edges) {
        out[e.i] -= e.w * v[e.j];
        out[e.j] -= e.w * v[e.i];
      }
    };
    mul(x, q);
    double rz = 0, r0 = 0;
    for (size_t i = 0; i < N; i++) {
      r[i] = rhs[i] - q[i];
      z[i] = r[i] / diag[i];
      p[i] = z[i];
      rz += r[i] * z[i];
      r0 += r[i] * r[i];
    }
    for (int it = 0; it < 300 && rz > 1e-12 * (r0 + 1e-30); it++) {
      mul(p, q);
      double pq = 0;
      for (size_t i = 0; i < N; i++)
        pq += p[i] * q[i];
      if (pq <= 0)
        break;
      double al = rz / pq, rz2 = 0;
      for (size_t i = 0; i < N; i++) {
        x[i] += al * p[i];
        r[i] -= al * q[i];
        z[i] = r[i] / diag[i];
        rz2 += r[i] * z[i];
      }
      double be = rz2 / rz;
      rz = rz2;
      for (size_t i = 0; i < N; i++)
        p[i] = z[i] + be * p[i];
    }
  };
  const int rounds = std::max(1, o.qp_rounds);
  for (int round = 0; round < rounds; round++) {
    // Anchors: weak pull to the start (round 0, keeps the system definite),
    // then to the spread positions with a growing weight.
    double aw = round == 0 ? 1e-3 : 0.01 * std::pow(o.qp_growth, round - 1);
    std::vector<double> diag = diag0, bx = bx0, by = by0;
    for (size_t u = 0; u < nu; u++) {
      double a = aw * std::max(diag0[u], 1.0);
      double tx = round == 0 ? ux[u] : ax[u], ty = round == 0 ? uy[u] : ay[u];
      diag[u] += a, bx[u] += a * tx, by[u] += a * ty;
    }
    for (size_t v = nu; v < nv; v++)
      if (diag[v] <= 0)
        diag[v] = 1e-6;
    solve(X, diag, bx);
    solve(Y, diag, by);
    for (size_t u = 0; u < nu; u++)
      ux[u] = X[u], uy[u] = Y[u];
    if (round == 0 && o.qp_hier) {
      grank.assign(nu, 0);
      // Symmetry break: identical module instances solve to the same spot,
      // and spreading by coordinate would interleave them. The first spread
      // sorts by (rank of the unit's depth-2 instance, solved position), so
      // each instance gets a contiguous area; later rounds refine it.
      std::map<std::string, int> gid;
      std::vector<int> ug(nu);
      for (size_t u = 0; u < nu; u++) {
        int a = ua[u][0];
        std::string key = label.empty() ? inst_key(a) : label_name[label[a]];
        ug[u] = gid.emplace(key, int(gid.size())).first->second;
      }
      if (gid.size() > 1) {
        std::vector<double> gx(gid.size(), 0), gy(gid.size(), 0);
        std::vector<int> gn(gid.size(), 0);
        for (size_t u = 0; u < nu; u++)
          gx[ug[u]] += ux[u], gy[ug[u]] += uy[u], gn[ug[u]]++;
        std::vector<int> ord(gid.size());
        std::iota(ord.begin(), ord.end(), 0);
        std::vector<std::string> names(gid.size());
        for (auto &kv : gid)
          names[kv.second] = kv.first;
        // Natural order of names ("g_eng[2]" before "g_eng[10]") breaks ties.
        auto natless = [](const std::string &a, const std::string &b) {
          size_t i = 0, j = 0;
          while (i < a.size() && j < b.size()) {
            if (isdigit((unsigned char)a[i]) && isdigit((unsigned char)b[j])) {
              size_t i2 = i, j2 = j;
              while (i2 < a.size() && isdigit((unsigned char)a[i2]))
                i2++;
              while (j2 < b.size() && isdigit((unsigned char)b[j2]))
                j2++;
              long va = std::stol(a.substr(i, i2 - i)), vb = std::stol(b.substr(j, j2 - j));
              if (va != vb)
                return va < vb;
              i = i2, j = j2;
            } else {
              if (a[i] != b[j])
                return a[i] < b[j];
              i++, j++;
            }
          }
          return a.size() - i < b.size() - j;
        };
        std::stable_sort(ord.begin(), ord.end(), [&](int a, int b) {
          double ka = (gx[a] + gy[a]) / gn[a], kb = (gx[b] + gy[b]) / gn[b];
          if (std::fabs(ka - kb) > 1e-6)
            return ka < kb;
          return natless(names[a], names[b]);
        });
        std::vector<int> rank(gid.size());
        for (size_t k = 0; k < ord.size(); k++)
          rank[ord[k]] = int(k);
        for (size_t u = 0; u < nu; u++)
          grank[u] = rank[ug[u]];
      }
    }
    // Spread keys: the instance rank first (if any), then the solved position.
    if (!grank.empty())
      for (size_t u = 0; u < nu; u++)
        ux[u] = X[u] + 1e6 * grank[u], uy[u] = Y[u] + 1e6 * grank[u];
    // Spread: recursive bisection per region over free LAB capacity.
    std::map<int, std::vector<int32_t>> by_region;
    for (size_t u = 0; u < nu; u++)
      if (usz[u] > 0)
        by_region[m.at[ua[u][0]].region].push_back(int32_t(u));
    // Blocks: nearest free site of their type to the solved position.
    {
      std::vector<std::vector<uint8_t>> taken(m.stypes.size());
      for (size_t t = 0; t < m.stypes.size(); t++)
        taken[t].assign(m.stypes[t].sites.size(), 0);
      for (size_t u = 0; u < nu; u++) {
        if (usz[u] > 0)
          continue;
        int a = ua[u][0];
        const SiteType &st = m.stypes[m.at[a].stype];
        int best = -1;
        double bd = 1e18;
        for (size_t si = 0; si < st.sites.size(); si++) {
          if (st.occ[si] >= 0 || taken[m.at[a].stype][si] || !region_ok(a, st.sites[si].x, st.sites[si].y) ||
              !pad_ok(a, int(si)))
            continue;
          double d = std::fabs(st.sites[si].x - ux[u]) + std::fabs(st.sites[si].y - uy[u]);
          if (d < bd)
            bd = d, best = int(si);
        }
        if (best >= 0) {
          taken[m.at[a].stype][best] = 1;
          tgx[u] = st.sites[best].x, tgy[u] = st.sites[best].y;
        } else {
          tgx[u] = int(ux[u]), tgy[u] = int(uy[u]);
        }
      }
    }
    for (auto &kv : by_region) {
      int rg = kv.first;
      int X0 = 0, X1 = m.W - 1, Y0 = 0, Y1 = m.H - 1;
      if (rg >= 0)
        X0 = rbox[rg].x0, X1 = rbox[rg].x1, Y0 = rbox[rg].y0, Y1 = rbox[rg].y1;
      size_t H1 = size_t(m.H) + 1;
      std::vector<double> ps((size_t(m.W) + 1) * H1, 0.0);
      for (int x = 0; x < m.W; x++)
        for (int y = 0; y < m.H; y++) {
          int l = m.lab_at(x, y);
          double c = (l >= 0 && (rg < 0 || m.regions[rg].contains(x, y))) ? (10 - nalm[l]) / 10.0 : 0.0;
          ps[size_t(x + 1) * H1 + y + 1] = c + ps[size_t(x) * H1 + y + 1] + ps[size_t(x + 1) * H1 + y] -
                                           ps[size_t(x) * H1 + y];
        }
      auto cap = [&](int x0, int y0, int x1, int y1) {
        return ps[size_t(x1 + 1) * H1 + y1 + 1] - ps[size_t(x0) * H1 + y1 + 1] - ps[size_t(x1 + 1) * H1 + y0] +
               ps[size_t(x0) * H1 + y0];
      };
      std::function<void(std::vector<int32_t> &, int, int, int, int)> split = [&](std::vector<int32_t> &v, int x0,
                                                                                 int y0, int x1, int y1) {
        if (v.empty())
          return;
        double C = cap(x0, y0, x1, y1);
        if (v.size() == 1 || (x0 == x1 && y0 == y1) || C <= 0) {
          for (int32_t u : v)
            tgx[u] = (x0 + x1) / 2, tgy[u] = (y0 + y1) / 2;
          return;
        }
        bool vert = (x1 - x0) >= (y1 - y0); // cut between columns
        int lo = vert ? x0 : y0, hi = vert ? x1 : y1;
        int cut = lo;
        double best = 1e18;
        for (int c = lo; c < hi; c++) {
          double cl = vert ? cap(x0, y0, c, y1) : cap(x0, y0, x1, c);
          double d = std::fabs(cl - C / 2);
          if (d < best)
            best = d, cut = c;
        }
        double cl = vert ? cap(x0, y0, cut, y1) : cap(x0, y0, x1, cut);
        std::stable_sort(v.begin(), v.end(), [&](int32_t a, int32_t b) {
          double pa = vert ? ux[a] : uy[a], pb = vert ? ux[b] : uy[b];
          return pa != pb ? pa < pb : a < b;
        });
        double S = 0;
        for (int32_t u : v)
          S += usz[u];
        double want = S * cl / C, acc = 0;
        size_t k = 0;
        while (k < v.size() && acc + usz[v[k]] / 2.0 <= want)
          acc += usz[v[k++]];
        if (!grank.empty() && grank[v.front()] != grank[v.back()]) {
          // Several instances: cut at the instance boundary nearest the
          // capacity split, then size the cut to the two parts.
          size_t best_k = 0;
          double best_d = 1e18, a2 = 0;
          for (size_t j = 1; j < v.size(); j++) {
            a2 += usz[v[j - 1]];
            if (grank[v[j]] != grank[v[j - 1]] && std::fabs(a2 - want) < best_d)
              best_d = std::fabs(a2 - want), best_k = j;
          }
          if (best_k > 0) {
            k = best_k;
            double sl = 0;
            for (size_t j = 0; j < k; j++)
              sl += usz[v[j]];
            double target = C * sl / S, bd = 1e18;
            for (int c = lo; c < hi; c++) {
              double cl2 = vert ? cap(x0, y0, c, y1) : cap(x0, y0, x1, c);
              if (std::fabs(cl2 - target) < bd)
                bd = std::fabs(cl2 - target), cut = c;
            }
          }
        }
        std::vector<int32_t> a(v.begin(), v.begin() + k), b(v.begin() + k, v.end());
        if (vert) {
          split(a, x0, y0, cut, y1);
          split(b, cut + 1, y0, x1, y1);
        } else {
          split(a, x0, y0, x1, cut);
          split(b, x0, cut + 1, x1, y1);
        }
      };
      split(kv.second, X0, Y0, X1, Y1);
    }
    for (size_t u = 0; u < nu; u++)
      ax[u] = tgx[u], ay[u] = tgy[u];
  }
}

void Placer::place_blocks() {
  for (size_t ai = 0; ai < m.at.size(); ai++) {
    const Atom &a = m.at[ai];
    if (a.kind != A_BLOCK || loc[ai] >= 0)
      continue;
    SiteType &st = m.stypes[a.stype];
    if (st.sites.empty())
      fail("place: block " + m.atom_name(int(ai)) + ": the device has no " + CV::block_type_names[st.bt] + " sites");
    // Centroid of placed neighbours.
    double sx = 0, sy = 0;
    int cnt = 0;
    for (uint32_t k = m.an_begin[ai]; k < m.an_begin[ai + 1]; k++) {
      int n = m.an[k];
      if (m.np_begin[n + 1] - m.np_begin[n] > 64)
        continue;
      for (uint32_t j = m.np_begin[n]; j < m.np_begin[n + 1]; j++) {
        int b = m.np[j];
        if (b != int(ai) && loc[b] >= 0) {
          sx += px[b];
          sy += py[b];
          cnt++;
        }
      }
    }
    double cx = cnt ? sx / cnt : m.W / 2.0, cy = cnt ? sy / cnt : m.H / 2.0;
    if (ai < btgt.size() && btgt[ai] >= 0)
      cx = btgt[ai] / 1024, cy = btgt[ai] % 1024, cnt = 1;
    if (!cnt && a.region >= 0)
      cx = (rbox[a.region].x0 + rbox[a.region].x1) / 2.0, cy = (rbox[a.region].y0 + rbox[a.region].y1) / 2.0;
    int best = -1;
    double bd = 1e18;
    for (size_t s = 0; s < st.sites.size(); s++) {
      if (st.occ[s] >= 0 || !region_ok(int(ai), st.sites[s].x, st.sites[s].y) || !pad_ok(int(ai), int(s)))
        continue;
      double d = std::fabs(st.sites[s].x - cx) + std::fabs(st.sites[s].y - cy);
      if (d < bd)
        bd = d, best = int(s);
    }
    if (best < 0)
      fail("place: no free " + std::string(CV::block_type_names[st.bt]) + " site for " + m.atom_name(int(ai)));
    occupy(int(ai), st.sites[best].x, st.sites[best].y, st.sites[best].z, best);
  }
}

// ------------------------------------------------------------------ cost

void Placer::bb_full(int n, BB &b, const Worker *w) const {
  bool view = w && w->par;
  b.x0 = b.y0 = INT16_MAX;
  b.x1 = b.y1 = INT16_MIN;
  b.cx0 = b.cx1 = b.cy0 = b.cy1 = 0;
  for (uint32_t k = m.np_begin[n]; k < m.np_begin[n + 1]; k++) {
    int a = m.np[k];
    int16_t x = px[a], y = py[a];
    if (view && owner[a] != w->id)
      x = snx[a], y = sny[a];
    if (x < b.x0)
      b.x0 = x, b.cx0 = 1;
    else if (x == b.x0)
      b.cx0++;
    if (x > b.x1)
      b.x1 = x, b.cx1 = 1;
    else if (x == b.x1)
      b.cx1++;
    if (y < b.y0)
      b.y0 = y, b.cy0 = 1;
    else if (y == b.y0)
      b.cy0++;
    if (y > b.y1)
      b.y1 = y, b.cy1 = 1;
    else if (y == b.y1)
      b.cy1++;
  }
}

double Placer::net_cost(int n, const BB &b, const Worker *w) const {
  int h = (b.x1 - b.x0) + (b.y1 - b.y0);
  if (h == 0)
    return 0;
  double c = double(wfac[n]) * h;
  if (!wstar.empty() && wstar[n] > 0) {
    int d = pdrv[n];
    int dx = px[d], dy = py[d];
    if (w && w->par && owner[d] != w->id) // another worker's atom: the phase snapshot (as bb_full)
      dx = snx[d], dy = sny[d];
    int ex = std::max(dx - b.x0, b.x1 - dx), ey = std::max(dy - b.y0, b.y1 - dy);
    c += double(wstar[n]) * (ex + ey);
  }
  if (o.cong_weight > 0 && !pen_ps.empty()) {
    size_t H1 = size_t(m.H) + 1;
    auto P = [&](int x, int y) { return pen_ps[size_t(x) * H1 + y]; };
    double s = P(b.x1 + 1, b.y1 + 1) - P(b.x0, b.y1 + 1) - P(b.x1 + 1, b.y0) + P(b.x0, b.y0);
    double area = double(b.x1 - b.x0 + 1) * (b.y1 - b.y0 + 1);
    c *= 1.0 + o.cong_weight * s / area;
  }
  return c;
}

void Placer::recompute_all() {
  size_t nn = m.net_raw.size();
  wfac.resize(nn);
  for (size_t n = 0; n < nn; n++)
    wfac[n] = m.q[n] * float(1.0 + o.timing_weight * std::pow(double(crit[n]), cur_exp));
  if (o.star_weight > 0 && pdrv.size() == nn) {
    wstar.assign(nn, 0.f);
    for (size_t n = 0; n < nn; n++)
      if (pdrv[n] >= 0 && int(m.np_begin[n + 1] - m.np_begin[n]) >= o.star_fanout)
        wstar[n] = float(o.star_weight * o.timing_weight * std::pow(double(crit[n]), cur_exp));
  }
  total = 0;
  for (size_t n = 0; n < nn; n++) {
    ncost[n] = net_cost(int(n), bb[n]);
    total += ncost[n];
  }
}

void Placer::update_crit() {
  if (have_sta || o.timing_weight <= 0)
    return;
  res.est_delay = tim.update(m, px, py, loc, crit);
}

void Placer::update_penalty() {
  const Capacity &cap = capacity(m.dev);
  int W = m.W, H = m.H;
  size_t H1 = size_t(H) + 1;
  // Demand by 2-D difference arrays: a net spreads q*width H-wire tiles and
  // q*height V-wire tiles evenly over its box.
  std::vector<double> dh((size_t(W) + 1) * H1, 0.0), dv((size_t(W) + 1) * H1, 0.0);
  auto addrect = [&](std::vector<double> &d, int x0, int y0, int x1, int y1, double v) {
    d[size_t(x0) * H1 + y0] += v;
    d[size_t(x1 + 1) * H1 + y0] -= v;
    d[size_t(x0) * H1 + y1 + 1] -= v;
    d[size_t(x1 + 1) * H1 + y1 + 1] += v;
  };
  for (size_t n = 0; n < m.net_raw.size(); n++) {
    const BB &b = bb[n];
    int w = b.x1 - b.x0, h = b.y1 - b.y0;
    if (w + h == 0)
      continue;
    double area = double(w + 1) * (h + 1);
    if (w)
      addrect(dh, b.x0, b.y0, b.x1, b.y1, m.q[n] * w / area);
    if (h)
      addrect(dv, b.x0, b.y0, b.x1, b.y1, m.q[n] * h / area);
  }
  for (auto *d : {&dh, &dv}) {
    for (int x = 0; x <= W; x++)
      for (int y = 1; y <= H; y++)
        (*d)[size_t(x) * H1 + y] += (*d)[size_t(x) * H1 + y - 1];
    for (int x = 1; x <= W; x++)
      for (int y = 0; y <= H; y++)
        (*d)[size_t(x) * H1 + y] += (*d)[size_t(x - 1) * H1 + y];
  }
  pen_ps.assign((size_t(W) + 1) * H1, 0.0);
  cong_peak = 0;
  double tgt = o.cong_target;
  if (cap_floor_h <= 0) {
    // Capacity floor: a quarter of the median over LAB tiles, so tiles at the
    // edge of the HPS or the periphery with a handful of wires do not dominate.
    std::vector<float> vh, vv;
    for (const LabTile &t : m.labs) {
      vh.push_back(cap.h[size_t(t.x) * H + t.y]);
      vv.push_back(cap.v[size_t(t.x) * H + t.y]);
    }
    std::nth_element(vh.begin(), vh.begin() + vh.size() / 2, vh.end());
    std::nth_element(vv.begin(), vv.begin() + vv.size() / 2, vv.end());
    cap_floor_h = std::max(1.f, vh[vh.size() / 2] / 4);
    cap_floor_v = std::max(1.f, vv[vv.size() / 2] / 4);
  }
  // Utilisation of LAB tiles; the penalty applies to utilisation relative to
  // the mean (hotspots), because the absolute scale of this HPWL-based demand
  // against the wire count is not calibrated yet (docs/placer.md).
  std::vector<double> util(size_t(W) * H, 0.0);
  double usum = 0;
  int ucnt = 0;
  for (size_t l = 0; l < m.labs.size(); l++) {
    const LabTile &lt = m.labs[l];
    if (m.lab_at(lt.x, lt.y) != int(l)) // closed tile (unfit_pack)
      continue;
    size_t t = size_t(lt.x) * H + lt.y;
    double uh = dh[size_t(lt.x) * H1 + lt.y] / std::max(cap.h[t], cap_floor_h);
    double uv = dv[size_t(lt.x) * H1 + lt.y] / std::max(cap.v[t], cap_floor_v);
    util[t] = std::max(uh, uv);
    cong_peak = std::max(cong_peak, util[t]);
    if (nalm[l]) { // mean over occupied LABs (a region leaves the rest empty)
      usum += util[t];
      ucnt++;
    }
  }
  cong_mean = ucnt ? usum / ucnt : 0;
  cong_peak_rel = cong_mean > 0 ? cong_peak / cong_mean : 0;
  for (int x = 0; x < W; x++)
    for (int y = 0; y < H; y++) {
      size_t t = size_t(x) * H + y;
      double rel = cong_mean > 0 ? util[t] / cong_mean : 0;
      double p = (rel > tgt ? (rel - tgt) / tgt : 0.0) + (ext_pen.empty() ? 0.0 : ext_pen[t]);
      pen_ps[size_t(x + 1) * H1 + y + 1] = p;
    }
  for (int x = 0; x <= W; x++)
    for (int y = 1; y <= H; y++)
      pen_ps[size_t(x) * H1 + y] += pen_ps[size_t(x) * H1 + y - 1];
  for (int x = 1; x <= W; x++)
    for (int y = 0; y <= H; y++)
      pen_ps[size_t(x) * H1 + y] += pen_ps[size_t(x - 1) * H1 + y];
}

// w.mv has been applied (positions updated); w.old holds the previous ones.
double Placer::eval_delta(Worker &w) {
  if (w.par) {
    // Phase caches of nets not yet touched in this phase are filled from the
    // positions before the move: the moved atoms go back to their old places
    // for the fill (the move is already applied).
    bool need = false;
    for (const Mv &v : w.mv)
      for (uint32_t k = m.an_begin[v.a]; k < m.an_begin[v.a + 1] && !need; k++)
        need = w.lph[m.an[k]] != w.phase;
    if (need) {
      for (const Mv &v : w.old)
        px[v.a] = v.x, py[v.a] = v.y;
      for (const Mv &v : w.mv)
        for (uint32_t k = m.an_begin[v.a]; k < m.an_begin[v.a + 1]; k++) {
          int n = m.an[k];
          if (w.lph[n] != w.phase) {
            bb_full(n, w.lbb[n], &w);
            w.lcost[n] = net_cost(n, w.lbb[n], &w);
            w.lph[n] = w.phase;
          }
        }
      for (const Mv &v : w.mv)
        px[v.a] = v.x, py[v.a] = v.y;
    }
  }
  ++w.nstamp;
  w.touched.clear();
  for (size_t i = 0; i < w.mv.size(); i++) {
    int a = w.mv[i].a;
    int ox = w.old[i].x, oy = w.old[i].y, nx = w.mv[i].x, ny = w.mv[i].y;
    if (ox == nx && oy == ny)
      continue;
    for (uint32_t k = m.an_begin[a]; k < m.an_begin[a + 1]; k++) {
      int n = m.an[k];
      int t;
      if (w.net_stamp[n] != w.nstamp) {
        w.net_stamp[n] = w.nstamp;
        t = int(w.touched.size());
        w.net_tidx[n] = t;
        w.touched.push_back(n);
        if (w.tbb.size() <= size_t(t)) {
          w.tbb.resize(t + 1);
          w.tcost.resize(t + 1);
          w.tocost.resize(t + 1);
          w.tfull.resize(t + 1);
        }
        if (w.par) {
          if (w.lph[n] != w.phase) {
            bb_full(n, w.lbb[n], &w);
            w.lcost[n] = net_cost(n, w.lbb[n], &w);
            w.lph[n] = w.phase;
          }
          w.tbb[t] = w.lbb[n];
          w.tocost[t] = w.lcost[n];
        } else {
          w.tbb[t] = bb[n];
          w.tocost[t] = ncost[n];
        }
        w.tfull[t] = 0;
      } else {
        t = w.net_tidx[n];
      }
      if (w.tfull[t])
        continue;
      BB &b = w.tbb[t];
      // x
      if (nx < ox) {
        if (ox == b.x1) {
          if (b.cx1 == 1) {
            w.tfull[t] = 1;
            continue;
          }
          b.cx1--;
        }
        if (nx < b.x0)
          b.x0 = int16_t(nx), b.cx0 = 1;
        else if (nx == b.x0)
          b.cx0++;
      } else if (nx > ox) {
        if (ox == b.x0) {
          if (b.cx0 == 1) {
            w.tfull[t] = 1;
            continue;
          }
          b.cx0--;
        }
        if (nx > b.x1)
          b.x1 = int16_t(nx), b.cx1 = 1;
        else if (nx == b.x1)
          b.cx1++;
      }
      // y
      if (ny < oy) {
        if (oy == b.y1) {
          if (b.cy1 == 1) {
            w.tfull[t] = 1;
            continue;
          }
          b.cy1--;
        }
        if (ny < b.y0)
          b.y0 = int16_t(ny), b.cy0 = 1;
        else if (ny == b.y0)
          b.cy0++;
      } else if (ny > oy) {
        if (oy == b.y0) {
          if (b.cy0 == 1) {
            w.tfull[t] = 1;
            continue;
          }
          b.cy0--;
        }
        if (ny > b.y1)
          b.y1 = int16_t(ny), b.cy1 = 1;
        else if (ny == b.y1)
          b.cy1++;
      }
    }
  }
  double d = 0;
  for (size_t t = 0; t < w.touched.size(); t++) {
    int n = w.touched[t];
    if (w.tfull[t])
      bb_full(n, w.tbb[t], &w);
    w.tcost[t] = net_cost(n, w.tbb[t], &w);
    d += w.tcost[t] - w.tocost[t];
  }
  return d;
}

void Placer::commit_delta(Worker &w) {
  for (size_t t = 0; t < w.touched.size(); t++) {
    int n = w.touched[t];
    if (w.par) {
      w.lbb[n] = w.tbb[t];
      w.lcost[n] = w.tcost[t];
      continue;
    }
    bb[n] = w.tbb[t];
    total += w.tcost[t] - ncost[n];
    ncost[n] = w.tcost[t];
  }
}

// ------------------------------------------------------------------ moves

void Placer::swap_labs(int a, int b) {
  std::swap(sidx[a], sidx[b]);
  for (int z = 0; z < 10; z++)
    std::swap(slot[size_t(a) * 10 + z], slot[size_t(b) * 10 + z]);
  std::swap(nchain[a], nchain[b]);
  std::swap(nfree[a], nfree[b]);
  std::swap(nalm[a], nalm[b]);
  std::swap(nmem[a], nmem[b]);
}

bool Placer::apply(Worker &w) {
  w.old.clear();
  for (const Mv &v : w.mv)
    w.old.push_back({v.a, px[v.a], py[v.a], pz[v.a], loc[v.a]});
  if (w.span_mode) {
    // Whole LAB contents trade places: states move with them, so only the
    // tile-dependent rule (MLAB memory on MLAB tiles) can fail.
    for (auto &p : w.span_pairs)
      swap_labs(p.first, p.second);
    for (auto &p : w.span_pairs)
      if (!lab_ok(p.first) || !lab_ok(p.second)) {
        for (auto &q : w.span_pairs)
          swap_labs(q.first, q.second);
        return false;
      }
    for (const Mv &v : w.mv) {
      px[v.a] = v.x;
      py[v.a] = v.y;
      loc[v.a] = v.loc;
    }
    return true;
  }
  for (const Mv &v : w.mv)
    vacate(v.a);
  if (w.mc >= 0)
    cmode[w.mc] = w.mc_new; // before the LAB checks, which do not read it
  size_t done = 0;
  bool ok = true;
  for (; done < w.mv.size(); done++) {
    const Mv &v = w.mv[done];
    bool busy = m.at[v.a].kind == A_ALM ? slot[size_t(v.loc) * 10 + v.z] >= 0 : m.stypes[m.at[v.a].stype].occ[v.loc] >= 0;
    if (busy) {
      ok = false;
      break;
    }
    occupy(v.a, v.x, v.y, v.z, v.loc);
  }
  if (ok) {
    ++w.lstamp;
    w.touched_labs.clear();
    auto touch = [&](const Mv &v) {
      if (m.at[v.a].kind == A_ALM && w.lab_stamp[v.loc] != w.lstamp) {
        w.lab_stamp[v.loc] = w.lstamp;
        w.touched_labs.push_back(v.loc);
      }
    };
    for (size_t i = 0; i < w.mv.size(); i++) {
      touch(w.mv[i]);
      touch(w.old[i]);
    }
    for (int l : w.touched_labs)
      if (!lab_ok(l)) {
        ok = false;
        break;
      }
  }
  if (!ok) {
    for (size_t i = 0; i < done; i++)
      vacate(w.mv[i].a);
    for (const Mv &v : w.old)
      occupy(v.a, v.x, v.y, v.z, v.loc);
    if (w.mc >= 0)
      cmode[w.mc] = w.mc_old;
    return false;
  }
  return true;
}

void Placer::revert(Worker &w) {
  if (w.span_mode) {
    for (auto &p : w.span_pairs)
      swap_labs(p.first, p.second);
    for (const Mv &v : w.old) {
      px[v.a] = v.x;
      py[v.a] = v.y;
      loc[v.a] = v.loc;
    }
    return;
  }
  for (const Mv &v : w.mv)
    vacate(v.a);
  for (const Mv &v : w.old)
    occupy(v.a, v.x, v.y, v.z, v.loc);
  if (w.mc >= 0)
    cmode[w.mc] = w.mc_old;
}

bool Placer::pick_lab_tile(Worker &w, int a, int cx, int cy, int r, bool need_mlab, int &tx, int &ty) {
  int x0 = std::max(0, cx - r), x1 = std::min(m.W - 1, cx + r);
  int y0 = std::max(0, cy - r), y1 = std::min(m.H - 1, cy + r);
  int reg = m.at[a].region;
  if (reg >= 0) {
    const Rect &b = rbox[reg];
    x0 = std::max(x0, b.x0), x1 = std::min(x1, b.x1), y0 = std::max(y0, b.y0), y1 = std::min(y1, b.y1);
    if (x0 > x1 || y0 > y1) { // window misses the region: use the whole region
      x0 = b.x0, x1 = b.x1, y0 = b.y0, y1 = b.y1;
    }
  }
  x0 = std::max(x0, w.x0), x1 = std::min(x1, w.x1), y0 = std::max(y0, w.y0), y1 = std::min(y1, w.y1);
  if (x0 > x1 || y0 > y1)
    return false;
  for (int tries = 0; tries < 10; tries++) {
    int x = w.rng.range(x0, x1), y = w.rng.range(y0, y1);
    int l = m.lab_at(x, y);
    if (l < 0 || (need_mlab && !m.labs[l].mlab) || (x == cx && y == cy))
      continue;
    tx = x, ty = y;
    return true;
  }
  return false;
}

bool Placer::propose_alm(Worker &w, int a, int r) {
  int tx, ty;
  if (!pick_lab_tile(w, a, px[a], py[a], r, false, tx, ty))
    return false;
  if (!region_ok(a, tx, ty))
    return false;
  int l = m.lab_at(tx, ty);
  // From a random slot, the first that is empty or holds a swappable ALM
  // (chain and group members and fixed ALMs stay).
  int z0 = int(w.rng.below(10));
  for (int k = 0; k < 10; k++) {
    int z = (z0 + k) % 10;
    int b = slot[size_t(l) * 10 + z];
    if (b >= 0) {
      const Atom &B = m.at[b];
      if (!movable[b] || B.chain >= 0 || B.group >= 0 || !region_ok(b, px[a], py[a]))
        continue;
    }
    w.mv.clear();
    w.mv.push_back({a, int16_t(tx), int16_t(ty), int16_t(z), l});
    if (b >= 0)
      w.mv.push_back({b, px[a], py[a], pz[a], loc[a]});
    return true;
  }
  return false;
}

// Swaps the contents of a run of LAB tiles in one column (rows ylo..yhi,
// closed under chains) with the same run elsewhere.
bool Placer::propose_span(Worker &w, int a, int r, bool need_mlab) {
  int x = px[a];
  int ylo = py[a], yhi = py[a];
  // Parallel phase: a tile outside the worker's strip belongs to another
  // worker, which may be changing it. Neither run may reach one: not read
  // (the closure below decides whether the rng is drawn next), and not
  // swapped (an empty LAB outside the strip carries no atom, so try_move's
  // ownership check would not catch it; T1: the remaining 4-thread
  // nondeterminism of docs/timing.md 5.1, row bands only).
  auto inside = [&](int tx_, int ty_) {
    return !w.par || (tx_ >= w.x0 && tx_ <= w.x1 && ty_ >= w.y0 && ty_ <= w.y1);
  };
  // Closure under chains crossing the span.
  for (bool grow = true; grow;) {
    grow = false;
    for (int y = ylo; y <= yhi; y++) {
      if (!inside(x, y))
        return false;
      int l = m.lab_at(x, y);
      for (int z = 0; z < 10; z++) {
        int b = slot[size_t(l) * 10 + z];
        if (b < 0)
          continue;
        if (!movable[b])
          return false;
        int c = m.at[b].chain;
        if (c < 0)
          continue;
        int h = m.chains[c][0], t = m.chains[c].back();
        if (py[h] > yhi)
          yhi = py[h], grow = true;
        if (py[t] < ylo)
          ylo = py[t], grow = true;
      }
    }
  }
  int k = yhi - ylo;
  int tx, ty;
  if (!pick_lab_tile(w, a, x, yhi, r, need_mlab, tx, ty))
    return false;
  int dx = tx - x, dy = ty - yhi;
  if (dx == 0 && std::abs(dy) <= k)
    return false;
  w.mv.clear();
  w.span_pairs.clear();
  for (int y = ylo; y <= yhi; y++) {
    if (!inside(x + dx, y + dy))
      return false;
    int ls = m.lab_at(x, y), lt = m.lab_at(x + dx, y + dy);
    if (lt < 0)
      return false;
    w.span_pairs.emplace_back(ls, lt);
    for (int z = 0; z < 10; z++) {
      int b = slot[size_t(ls) * 10 + z];
      if (b >= 0) {
        if (!region_ok(b, x + dx, y + dy))
          return false;
        w.mv.push_back({b, int16_t(x + dx), int16_t(y + dy), int16_t(z), lt});
      }
      int c = slot[size_t(lt) * 10 + z];
      if (c >= 0) {
        const Atom &C = m.at[c];
        if (!movable[c] || !region_ok(c, x, y))
          return false;
        if (C.chain >= 0) { // the target's chains must lie inside the target run
          int h = m.chains[C.chain][0], t = m.chains[C.chain].back();
          if (px[h] != x + dx || py[h] > yhi + dy || py[t] < ylo + dy)
            return false;
        }
        w.mv.push_back({c, int16_t(x), int16_t(y), int16_t(z), ls});
      }
    }
  }
  if (w.mv.empty())
    return false;
  w.span_mode = true;
  return true;
}

// Moves a chain to new slots (one of its head and shape options); the
// ALMs it displaces take the slots it frees.
bool Placer::propose_chain_slots(Worker &w, int a, int r) {
  const auto &ch = m.chains[m.at[a].chain];
  int h = ch[0];
  int tx, ty;
  if (!pick_lab_tile(w, h, px[h], py[h], r, false, tx, ty))
    return false;
  int c = m.at[a].chain;
  const auto &ho = hopts[c];
  auto hz = ho[w.rng.below(uint32_t(ho.size()))];
  int z0 = hz.first, md = hz.second;
  int L = int(ch.size());
  std::vector<int> tslot(L), oslot(L);
  for (int i = 0; i < L; i++) {
    tslot[i] = chain_slot(tx, ty, z0, md, L, i);
    if (tslot[i] < 0)
      return false;
    if (w.par) { // a slot in another worker's strip is not read (see propose_span)
      const LabTile &t = m.labs[tslot[i] / 10];
      if (t.x < w.x0 || t.x > w.x1 || t.y < w.y0 || t.y > w.y1)
        return false;
    }
    int b = ch[i];
    oslot[i] = loc[b] * 10 + pz[b];
    const LabTile &t = m.labs[tslot[i] / 10];
    if (!region_ok(b, t.x, t.y))
      return false;
  }
  if (tslot == oslot)
    return false;
  std::vector<int> displaced, vacated;
  auto has = [](const std::vector<int> &v, int s) { return std::find(v.begin(), v.end(), s) != v.end(); };
  for (int i = 0; i < L; i++) {
    int s = tslot[i];
    int b = slot[size_t(s)];
    if (b >= 0 && m.at[b].chain != m.at[a].chain) {
      if (!movable[b] || m.at[b].chain >= 0 || m.at[b].group >= 0)
        return false;
      displaced.push_back(b);
    }
    if (!has(tslot, oslot[i]))
      vacated.push_back(oslot[i]);
  }
  if (displaced.size() > vacated.size())
    return false;
  w.mc = c, w.mc_new = uint8_t(md), w.mc_old = cmode[c];
  w.mv.clear();
  for (int i = 0; i < L; i++) {
    const LabTile &t = m.labs[tslot[i] / 10];
    w.mv.push_back({ch[i], t.x, t.y, int16_t(tslot[i] % 10), tslot[i] / 10});
  }
  for (size_t i = 0; i < displaced.size(); i++) {
    const LabTile &t = m.labs[vacated[i] / 10];
    if (!region_ok(displaced[i], t.x, t.y))
      return false;
    w.mv.push_back({displaced[i], t.x, t.y, int16_t(vacated[i] % 10), vacated[i] / 10});
  }
  return true;
}

// Two chains of the same length trade slots (ALM i of one takes the slot of
// ALM i of the other); the other ALMs of their LABs stay.
bool Placer::propose_chain_swap(Worker &w, int a, int r) {
  int c = m.at[a].chain;
  const auto &ca = m.chains[c];
  const auto &cand = chains_by_len[ca.size()];
  if (cand.size() < 2)
    return false;
  int ha = ca[0];
  for (int tries = 0; tries < 6; tries++) {
    int d = cand[w.rng.below(uint32_t(cand.size()))];
    if (d == c)
      continue;
    const auto &cb = m.chains[d];
    int hb = cb[0];
    // Parallel phase: another worker's chain is moving under us; its
    // position and shape must not be read (Q1: this made 4-thread placement
    // depend on thread timing).
    if (w.par && owner[hb] != w.id)
      continue;
    if (std::abs(px[hb] - px[ha]) > r || std::abs(py[hb] - py[ha]) > r || !movable[hb] ||
        pz[hb] != pz[ha] || cmode[d] != cmode[c] || cmode[c] == 3) // same head slot and shape: both stay legal
      continue;
    w.mv.clear();
    bool ok = true;
    for (size_t i = 0; i < ca.size() && ok; i++) {
      int x = ca[i], y = cb[i];
      ok = region_ok(x, px[y], py[y]) && region_ok(y, px[x], py[x]);
      w.mv.push_back({x, px[y], py[y], pz[y], loc[y]});
      w.mv.push_back({y, px[x], py[x], pz[x], loc[x]});
    }
    return ok;
  }
  return false;
}

bool Placer::propose_block(Worker &w, int a, int r) {
  SiteType &st = m.stypes[m.at[a].stype];
  int cx = px[a], cy = py[a];
  int reg = m.at[a].region;
  int x0 = cx - r, x1 = cx + r, y0 = cy - r, y1 = cy + r;
  if (reg >= 0) {
    const Rect &b = rbox[reg];
    x0 = std::max(x0, b.x0), x1 = std::min(x1, b.x1), y0 = std::max(y0, b.y0), y1 = std::min(y1, b.y1);
    if (x0 > x1 || y0 > y1)
      x0 = b.x0, x1 = b.x1, y0 = b.y0, y1 = b.y1;
  }
  x0 = std::max(x0, w.x0), x1 = std::min(x1, w.x1), y0 = std::max(y0, w.y0), y1 = std::min(y1, w.y1);
  if (x0 > x1 || y0 > y1)
    return false;
  auto lo = std::lower_bound(st.sites.begin(), st.sites.end(), Site{st.bt, x0, -1000, 0});
  auto hi = std::upper_bound(st.sites.begin(), st.sites.end(), Site{st.bt, x1, 1000, 0});
  if (hi <= lo)
    return false;
  for (int tries = 0; tries < 8; tries++) {
    int s = int(lo - st.sites.begin()) + int(w.rng.below(uint32_t(hi - lo)));
    const Site &S = st.sites[s];
    if (S.y < y0 || S.y > y1 || s == loc[a] || !region_ok(a, S.x, S.y) || !pad_ok(a, s))
      continue;
    w.mv.clear();
    w.mv.push_back({a, int16_t(S.x), int16_t(S.y), int16_t(S.z), s});
    int b = st.occ[s];
    if (b >= 0) {
      if (!movable[b] || !region_ok(b, cx, cy) || !pad_ok(b, loc[a]))
        return false;
      w.mv.push_back({b, int16_t(cx), int16_t(cy), pz[a], loc[a]});
    }
    return true;
  }
  return false;
}

bool Placer::propose(Worker &w, int r) {
  w.span_mode = false;
  w.mc = -1;
  if (w.movers.empty())
    return false;
  int a = w.movers[w.rng.below(uint32_t(w.movers.size()))];
  const Atom &A = m.at[a];
  if (A.kind == A_BLOCK)
    return propose_block(w, a, r);
  if (A.group >= 0)
    return propose_span(w, a, r, m.group_mlab[A.group]);
  if (o.e1)
    return propose_span(w, a, r, false);
  if (A.chain >= 0) {
    uint32_t k = w.rng.below(3);
    if (k == 0)
      return propose_chain_swap(w, a, r);
    if (k == 1 && (o.chain_fill || o.chain_mid || o.chain_bypass))
      return propose_chain_slots(w, a, r);
    return propose_span(w, a, r, false);
  }
  if (w.rng.uni() < o.lab_swap_prob)
    return propose_span(w, a, r, false);
  return propose_alm(w, a, r);
}

bool Placer::try_move(Worker &w, int r, double t) {
  if (!propose(w, r)) {
    w.no_prop++;
    return false;
  }
  if (w.par) // every atom the move touches is this worker's and stays in its strip
    for (const Mv &v : w.mv)
      if (owner[v.a] != w.id || v.x < w.x0 || v.x > w.x1 || v.y < w.y0 || v.y > w.y1) {
        w.outside++;
        return false;
      }
  if (!apply(w)) {
    w.illegal++;
    return false;
  }
  double d = eval_delta(w);
  w.rep_d = 0;
  if (n_relaxed && !w.span_mode)
    for (int l : w.touched_labs) {
      int s = sidx[l];
      if (rcap[s] >= 0)
        w.rep_d += REPAIR_W * (over_lim(s) - rover[s]);
    }
  d += w.rep_d;
  w.evaluated++;
  bool acc = d <= 0 || (t > 0 && w.rng.uni() < std::exp(-d / t));
  if (acc) {
    commit_delta(w);
    if (n_relaxed && !w.span_mode)
      for (int l : w.touched_labs)
        if (rcap[sidx[l]] >= 0) {
          rover[sidx[l]] = over_lim(sidx[l]);
          tighten(l);
        }
  } else {
    revert(w);
  }
  w.accepted += acc;
  return acc;
}

// ------------------------------------------------------------------ anneal

void Placer::anneal() {
  size_t N = n_movable;
  if (N == 0)
    return;
  // Largest useful range: the device, or the largest region if every mover has one.
  int rmax = 0;
  for (int32_t a : movers) {
    int rg = m.at[a].region;
    if (rg < 0) {
      rmax = std::max(m.W, m.H);
      break;
    }
    rmax = std::max(rmax, std::max(rbox[rg].x1 - rbox[rg].x0, rbox[rg].y1 - rbox[rg].y0) + 1);
  }
  double r = o.rlim0 > 0 ? o.rlim0 : rmax;
  // Initial temperature: spread of the cost change of trial moves (all rejected).
  size_t trials = std::min<size_t>(std::max<size_t>(N, 200), 20000);
  // Either t0_scale * stddev, or (t0_scale = 0) the temperature at which
  // the trial moves would be accepted at the rate t0_acc.
  update_crit();
  update_penalty();
  recompute_all();
  double s1 = 0, s2 = 0;
  std::vector<double> ds;
  Worker &w0 = wk[0];
  for (size_t i = 0; i < trials; i++) {
    if (!propose(w0, int(r)) || !apply(w0))
      continue;
    double d = eval_delta(w0);
    revert(w0);
    s1 += d;
    s2 += d * d;
    ds.push_back(d);
  }
  size_t got = ds.size();
  double sd = got > 1 ? std::sqrt(std::max(0.0, s2 / got - (s1 / got) * (s1 / got))) : 1.0;
  double t;
  if (o.t0_scale > 0) {
    t = o.t0_scale * sd;
  } else {
    auto rate = [&](double T) {
      double a = 0; // acceptance rate of the uphill trial moves
      size_t up = 0;
      for (double d : ds)
        if (d > 0)
          a += std::exp(-d / T), up++;
      return up ? a / double(up) : 1.0;
    };
    double lo = 1e-6 * (sd + 1e-9), hi = 10 * (sd + 1e-9);
    for (int k = 0; k < 60; k++) {
      double mid = std::sqrt(lo * hi);
      (rate(mid) < o.t0_acc ? lo : hi) = mid;
    }
    t = hi;
  }
  size_t per = size_t(std::max(100.0, o.inner * std::pow(double(N), 4.0 / 3.0)));
  size_t nn = std::max<size_t>(1, m.net_raw.size());
  Timer tm;
  int iter = 0;
  auto row = [&](double acc) {
    TempRow w{};
    w.iter = iter;
    w.t = t;
    w.rlim = r;
    w.acc = acc;
    w.cost = total;
    w.crit_exp = cur_exp;
    double hp_ = 0, wl = 0, tc = 0;
    for (size_t n = 0; n < m.net_raw.size(); n++) {
      double h = (bb[n].x1 - bb[n].x0) + (bb[n].y1 - bb[n].y0);
      hp_ += h;
      wl += m.q[n] * h;
      tc += (wfac[n] - m.q[n]) * h;
    }
    w.hpwl = hp_;
    w.wl = wl;
    w.tcost = tc;
    w.ccost = total - wl - tc;
    w.cong_peak = cong_peak;
    res.rows.push_back(w);
    if (o.verbose && (iter % 10 == 0 || acc < 0))
      printf("  t %-4d T %9.4f rlim %5.1f acc %.3f  cost %11.1f  wl %10.1f  hpwl %9.0f  timing %9.1f  cong %8.1f  "
             "peak %.2f  %.1fs\n",
             iter, t, r, acc < 0 ? 0 : acc, total, wl, hp_, tc, w.ccost, cong_peak, tm.secs());
  };
  while (!o.quench_only) {
    cur_exp = 1.0 + (o.crit_exp - 1.0) * (1.0 - (r - 1.0) / std::max(1.0, rmax - 1.0));
    update_crit();
    update_penalty();
    recompute_all();
    size_t acc = 0;
    uint64_t ev0 = 0, ev1 = 0;
    for (const Worker &w : wk)
      ev0 += w.evaluated;
    if (wk.size() > 1) {
      acc = run_phases(t, int(r + 0.5), per);
    } else {
      for (size_t i = 0; i < per; i++)
        acc += try_move(w0, int(r + 0.5), t);
    }
    for (const Worker &w : wk)
      ev1 += w.evaluated;
    res.moves += per;
    double ar = ev1 > ev0 ? double(acc) / double(ev1 - ev0) : 0.0;
    row(ar);
    iter++;
    double alpha = ar > 0.96 ? 0.5 : ar > 0.8 ? 0.9 : ar > 0.15 ? 0.95 : 0.8;
    t *= alpha;
    r = std::min(double(rmax), std::max(1.0, r * (1.0 - 0.44 + ar)));
    if (t < 0.005 * total / double(nn) || iter > 1000)
      break;
  }
  // Final quench at T = 0.
  cur_exp = o.crit_exp;
  update_crit();
  update_penalty();
  recompute_all();
  if (wk.size() > 1) {
    run_phases(0.0, int(r + 0.5), per);
  } else {
    for (size_t i = 0; i < per; i++)
      try_move(w0, int(r + 0.5), 0.0);
  }
  res.moves += per;
  t = 0;
  row(-1.0);
  for (const Worker &w : wk) {
    res.accepted += w.accepted;
    res.evaluated += w.evaluated;
    res.no_prop += w.no_prop;
    res.outside += w.outside;
    res.illegal += w.illegal;
  }
}

void Placer::init_worker(Worker &w) {
  w.lab_stamp.assign(m.labs.size(), 0);
  w.net_stamp.assign(m.net_raw.size(), 0);
  w.net_tidx.assign(m.net_raw.size(), 0);
}

// Parallel temperature step: two phases with column strips shifted by half a
// strip, each worker making its share of the moves in its strip. Afterwards
// every net box and cost is recomputed from the live positions.
size_t Placer::run_phases(double t, int r, size_t moves) {
  // Extent of the movers; strips of at least 8 columns or 6 rows and 1500 movers.
  int ex0 = m.W, ex1 = -1, ey0 = m.H, ey1 = -1;
  for (int32_t a : movers) {
    ex0 = std::min(ex0, int(px[a])), ex1 = std::max(ex1, int(px[a]));
    ey0 = std::min(ey0, int(py[a])), ey1 = std::max(ey1, int(py[a]));
  }
  int n = std::max(1, std::min({int(wk.size()), (ex1 - ex0 + 1) / 8, (ey1 - ey0 + 1) / 6,
                                int(n_movable / 1500)}));
  if (n == 1) { // too small to split: the serial loop
    Worker &w = wk[0];
    w.par = false;
    w.x0 = w.y0 = 0;
    w.x1 = m.W - 1;
    w.y1 = m.H - 1;
    w.movers = movers;
    size_t acc = 0;
    for (size_t i = 0; i < moves; i++)
      acc += try_move(w, r, t);
    return acc;
  }
  size_t acc = 0;
  // Phase 0: column strips (atoms move freely in y); phase 1: row bands (free in x).
  for (int ph = 0; ph < 2; ph++) {
    phase_ctr++;
    bool rows = ph == 1;
    int lo = rows ? ey0 : ex0, hi = rows ? ey1 : ex1, lim = rows ? m.H : m.W;
    int width = std::max(1, (hi - lo + 1) / n);
    int off = (phase_ctr / 2) % 2 ? width / 2 : 0; // shift boundaries every other temperature
    std::vector<int> b(n + 1);
    b[0] = 0;
    for (int k = 1; k < n; k++)
      b[k] = lo + k * width + off;
    b[n] = lim;
    std::vector<int> band(lim, 0);
    for (int k = 0; k < n; k++)
      for (int v = std::max(0, b[k]); v < std::min(lim, b[k + 1]); v++)
        band[v] = k;
    snx = px;
    sny = py;
    owner.assign(m.at.size(), -1);
    for (size_t a = 0; a < m.at.size(); a++)
      if (loc[a] >= 0)
        owner[a] = int16_t(band[rows ? py[a] : px[a]]);
    // A chain or group split over two strips belongs to neither this phase.
    for (auto *set : {&m.chains, &m.groups})
      for (auto &v : *set) {
        bool same = true;
        for (int32_t a : v)
          same &= owner[a] == owner[v[0]];
        if (!same)
          for (int32_t a : v)
            owner[a] = -1;
      }
    for (int k = 0; k < n; k++) {
      Worker &w = wk[k];
      w.par = true;
      w.id = k;
      w.x0 = rows ? 0 : b[k];
      w.x1 = rows ? m.W - 1 : b[k + 1] - 1;
      w.y0 = rows ? b[k] : 0;
      w.y1 = rows ? b[k + 1] - 1 : m.H - 1;
      w.phase = phase_ctr;
      w.rng = Rng(o.seed * 0x9e3779b97f4a7c15ull + uint64_t(phase_ctr) * 1000003ull + uint64_t(k));
      w.movers.clear();
      for (int32_t a : movers)
        if (owner[a] == k)
          w.movers.push_back(a);
    }
    std::vector<size_t> got(n, 0);
    size_t share = std::max<size_t>(1, moves / size_t(2 * n));
    std::vector<std::thread> th;
    for (int k = 0; k < n; k++)
      th.emplace_back([&, k] {
        for (size_t i = 0; i < share; i++)
          got[k] += try_move(wk[k], r, t);
      });
    for (auto &x : th)
      x.join();
    for (size_t g : got)
      acc += g;
    for (size_t nn = 0; nn < m.net_raw.size(); nn++)
      bb_full(int(nn), bb[nn]);
  }
  for (Worker &w : wk)
    w.par = false;
  recompute_all();
  return acc;
}

// ------------------------------------------------------------------ run

Result Placer::run() {
  Timer tall;
  size_t na = m.at.size();
  px.assign(na, 0);
  py.assign(na, 0);
  pz.assign(na, 0);
  loc.assign(na, -1);
  slot.assign(m.labs.size() * 10, -1);
  lst.clear();
  lst.reserve(m.labs.size());
  sidx.resize(m.labs.size());
  for (size_t l = 0; l < m.labs.size(); l++) {
    lst.emplace_back(true);
    sidx[l] = int32_t(l);
  }
  nmem.assign(m.labs.size(), 0);
  rcap.assign(m.labs.size(), -1);
  rover.assign(m.labs.size(), 0);
  ext_lim = alm::LabLimits().ext_inputs;
  nchain.assign(m.labs.size(), 0);
  nfree.assign(m.labs.size(), 0);
  nalm.assign(m.labs.size(), 0);
  make_hopts();
  setup_constraints();

  // Input placement.
  keep_site.assign(na, -1);
  if (in.init) {
    std::unordered_map<std::string, int32_t> idx;
    for (size_t a = 0; a < na; a++)
      idx[m.atom_name(int(a))] = int32_t(a);
    for (const Placement &p : in.init->objs) {
      if (!p.placed)
        continue;
      auto it = idx.find(in.init->header.full_name(p.obj));
      if (it == idx.end())
        continue; // filtered out by --only, or not in this pack
      int a = it->second;
      const Atom &A = m.at[a];
      if (A.kind == A_ALM) {
        int l = m.lab_at(p.site.x, p.site.y);
        if (l < 0 || p.site.z < 0 || p.site.z > 9 || p.site.bt != (m.labs[l].mlab ? CV::MLAB : CV::LAB))
          fail("place: " + p.obj + ": " + site_name(p.site) + " is not an ALM site");
        keep_site[a] = l * 10 + p.site.z;
      } else {
        if (p.site.bt != m.stypes[A.stype].bt)
          fail("place: " + p.obj + ": site type does not match block type");
        int s = m.find_site(A.stype, p.site);
        if (s < 0)
          fail("place: " + p.obj + ": no such site " + site_name(p.site));
        keep_site[a] = s;
      }
      if (p.locked || !o.refine)
        m.at[a].locked = true;
    }
  }
  setup_pads();
  // Chains and groups move as a whole: one locked member locks all.
  for (auto *set : {&m.chains, &m.groups})
    for (auto &v : *set) {
      bool lk = false, placed = false, unplaced = false;
      for (int32_t a : v) {
        lk |= m.at[a].locked;
        (keep_site[a] >= 0 ? placed : unplaced) = true;
      }
      if (placed && unplaced)
        fail("place: chain or lab group " + m.atom_name(v[0]) + " is partly placed in the input");
      for (int32_t a : v)
        m.at[a].locked = lk;
    }
  read_caps();
  place_kept();

  // Nets and cost state.
  size_t nn = m.net_raw.size();
  bb.assign(nn, BB{});
  ncost.assign(nn, 0);
  crit.assign(nn, 0.f);
  wfac.assign(nn, 1.f);
  pdrv.assign(nn, -1);
  for (size_t n = 0; n < nn; n++) {
    const qcv::Net &N = m.nl.nets[size_t(m.net_raw[n])];
    if (N.dkind == DriverKind::CELL)
      pdrv[n] = m.cell_atom[m.nl.pins[N.driver].cell];
  }
  if (in.sta) {
    have_sta = true;
    for (const StaNet &s : in.sta->nets) {
      int32_t r = m.nl.find_net(in.sta->header.full_name(s.name));
      if (r >= 0 && m.raw_pnet[r] >= 0)
        crit[m.raw_pnet[r]] = std::max(crit[m.raw_pnet[r]], s.crit);
    }
  } else if (o.timing_weight > 0) {
    tim.build(m);
  }
  if (!in.cong_file.empty()) {
    ext_pen.assign(size_t(m.W) * m.H, 0.f);
    std::string txt = read_file(in.cong_file);
    LineReader lr(txt, in.cong_file);
    while (lr.next()) {
      auto &t = lr.tok();
      if (t[0] == "tile" && t.size() >= 4) {
        int x = int(to_int(lr, t[1])), y = int(to_int(lr, t[2]));
        if (x >= 0 && y >= 0 && x < m.W && y < m.H)
          ext_pen[size_t(x) * m.H + y] += float(to_double(lr, t[3]));
      } else if (t[0] == "node" && t.size() >= 2) {
        rnode_t rn = 0;
        if (!parse_rnode(t[1], rn))
          lr.error("unknown routing node " + std::string(t[1]));
        double v = t.size() >= 3 ? to_double(lr, t[2]) : 1.0;
        int x = int(CV::rn2x(rn)), y = int(CV::rn2y(rn));
        for (int dx = -1; dx <= 1; dx++)
          for (int dy = -1; dy <= 1; dy++) {
            int xx = x + dx, yy = y + dy;
            if (xx >= 0 && yy >= 0 && xx < m.W && yy < m.H)
              ext_pen[size_t(xx) * m.H + yy] += float((dx || dy) ? v / 2 : v);
          }
      } else if (t[0] == "lab") {
        // per-tile caps: read_caps()
      } else {
        lr.error("expected 'tile X Y V', 'node NAME [V]' or 'lab X Y inputs|alms|dinputs|dalms N'");
      }
    }
  }

  // Initial placement of everything not kept: with --global best (default),
  // both the min-cut and the quadratic start, keeping the one with the lower
  // HPWL after legalisation.
  auto placed_hpwl = [&]() {
    double h = 0;
    BB b;
    for (size_t n = 0; n < nn; n++) {
      bb_full(int(n), b);
      h += (b.x1 - b.x0) + (b.y1 - b.y0);
    }
    return h;
  };
  // Fill of the ALMs' region: the min-cut start is for dense designs; sparse
  // ones (and E1, whose LABs are clustered before placement) start quadratic.
  double fill = 0;
  {
    size_t alms = 0, cap = 0;
    int rg = -2;
    for (size_t a = 0; a < na; a++)
      if (m.at[a].kind == A_ALM) {
        alms++;
        rg = rg == -2 ? m.at[a].region : (rg == m.at[a].region ? rg : -1);
      }
    for (size_t l = 0; l < m.labs.size(); l++)
      if (m.lab_at(m.labs[l].x, m.labs[l].y) == int(l) && (rg < 0 || m.regions[rg].contains(m.labs[l].x, m.labs[l].y)))
        cap += 10;
    fill = cap ? double(alms) / double(cap) : 0;
  }
  if (o.global == 2 && (o.e1 || fill < o.gp_auto_fill)) {
    res.start = initial(false) ? "min-cut" : "quadratic";
  } else if (o.global == 2) {
    bool used_mc = initial(true);
    if (used_mc) {
      double ha = placed_hpwl();
      struct P {
        int32_t a;
        int16_t x, y, z;
        int32_t l;
      };
      // Snapshot every unlocked atom: the legaliser may also have ejected
      // a kept (--refine) ALM from its starting slot to re-home another.
      std::vector<P> snap;
      for (size_t a = 0; a < na; a++)
        if (loc[a] >= 0 && !m.at[a].locked)
          snap.push_back({int32_t(a), px[a], py[a], pz[a], loc[a]});
      for (const P &p : snap)
        vacate(p.a);
      for (const P &p : snap) // kept atoms back to their input positions
        if (keep_site[p.a] >= 0) {
          const Atom &A = m.at[p.a];
          if (A.kind == A_BLOCK) {
            const Site &st = m.stypes[A.stype].sites[keep_site[p.a]];
            occupy(p.a, st.x, st.y, st.z, keep_site[p.a]);
          } else {
            int l = keep_site[p.a] / 10;
            occupy(p.a, m.labs[l].x, m.labs[l].y, keep_site[p.a] % 10, l);
          }
        }
      Timer tq;
      initial(false);
      double hb = placed_hpwl();
      if (o.verbose)
        printf("  starts: min-cut hpwl %.0f, quadratic hpwl %.0f (%.2f s): %s\n", ha, hb, tq.secs(),
               ha <= hb ? "min-cut" : "quadratic");
      res.start_hpwl_mincut = ha;
      res.start_hpwl_qp = hb;
      if (ha <= hb) {
        for (size_t a = 0; a < na; a++)
          if (loc[a] >= 0 && !m.at[a].locked)
            vacate(int(a));
        for (const P &p : snap)
          occupy(p.a, p.x, p.y, p.z, p.l);
      }
      res.start = ha <= hb ? "min-cut" : "quadratic";
    } else {
      res.start = "quadratic";
    }
  } else {
    res.start = initial(o.global == 1) ? "min-cut" : "quadratic";
  }
  for (size_t c = 0; c < m.chains.size(); c++)
    cmode[c] = uint8_t(chain_mode_of(int(c)));
  movable.assign(na, 0);
  movers.clear();
  n_movable = 0;
  for (size_t a = 0; a < na; a++)
    if (!m.at[a].locked) {
      movable[a] = 1;
      n_movable++;
      // Chains and groups are picked once per object, by their first ALM.
      const Atom &A = m.at[a];
      if ((A.chain >= 0 && m.chains[A.chain][0] != int32_t(a)) || (A.group >= 0 && m.groups[A.group][0] != int32_t(a)))
        continue;
      movers.push_back(int32_t(a));
    }
  chains_by_len.assign(1, {});
  for (size_t c = 0; c < m.chains.size(); c++) {
    size_t L = m.chains[c].size();
    if (chains_by_len.size() <= L)
      chains_by_len.resize(L + 1);
    chains_by_len[L].push_back(int32_t(c));
  }
  for (size_t n = 0; n < nn; n++)
    bb_full(int(n), bb[n]);
  {
    double h0 = 0;
    for (size_t n = 0; n < nn; n++)
      h0 += (bb[n].x1 - bb[n].x0) + (bb[n].y1 - bb[n].y0);
    res.hpwl_start = h0;
    if (o.verbose)
      printf("  start: hpwl %.0f after %.2f s\n", h0, tall.secs());
  }
  int nth = std::max(1, o.threads);
  wk.assign(size_t(nth), Worker{});
  for (int k = 0; k < nth; k++) {
    init_worker(wk[k]);
    if (nth > 1) {
      wk[k].lbb.assign(nn, BB{});
      wk[k].lcost.assign(nn, 0.0);
      wk[k].lph.assign(nn, 0);
    }
  }
  wk[0].rng = rng;
  wk[0].movers = movers;
  wk[0].x0 = wk[0].y0 = 0;
  wk[0].x1 = m.W - 1;
  wk[0].y1 = m.H - 1;
  res.secs_init = tall.secs();
  Timer ta;
  anneal();
  res.secs_anneal = ta.secs();
  finish();
  res.secs_total = tall.secs();
  res.moves_per_sec = res.secs_anneal > 0 ? double(res.moves) / res.secs_anneal : 0;
  return std::move(res);
}

void Placer::finish() {
  update_penalty();
  recompute_all();
  res.cost = total;
  res.cong_peak = cong_peak;
  res.cong_mean = cong_mean;
  res.cong_peak_rel = cong_peak_rel;
  res.nets = int(m.net_raw.size());
  res.hpwl = res.wl = 0;
  res.hpwl_by_fanout.assign(4, 0.0);
  res.nets_by_fanout.assign(4, 0);
  for (size_t n = 0; n < m.net_raw.size(); n++) {
    double h = (bb[n].x1 - bb[n].x0) + (bb[n].y1 - bb[n].y0);
    res.hpwl += h;
    res.wl += m.q[n] * h;
    uint32_t pins = m.np_begin[n + 1] - m.np_begin[n];
    int c = pins <= 3 ? 0 : pins <= 16 ? 1 : pins <= 64 ? 2 : 3;
    res.hpwl_by_fanout[c] += h;
    res.nets_by_fanout[c]++;
  }
  res.alms_per_lab.assign(11, 0);
  for (size_t l = 0; l < m.labs.size(); l++)
    if (nalm[l]) {
      res.labs_used++;
      res.alms_per_lab[nalm[l]]++;
    }
  res.chains = m.chains.size();
  res.unconstrained_alms = m.reqs.bad.size();
  res.trusted_alms = m.reqs.trusted.size();
  for (size_t l = 0; l < m.labs.size(); l++)
    if (rcap[sidx[l]] >= 0 && lst[sidx[l]].ext_inputs() > ext_lim)
      res.relaxed_over++;
  {
    // If every ALM shares one region: its LAB capacity and the fill.
    int rg = -2;
    for (size_t a = 0; a < m.at.size(); a++)
      if (m.at[a].kind == A_ALM)
        rg = rg == -2 ? m.at[a].region : (rg == m.at[a].region ? rg : -3);
    if (rg >= 0) {
      for (size_t l = 0; l < m.labs.size(); l++)
        res.region_labs += m.lab_at(m.labs[l].x, m.labs[l].y) == int(l) && m.regions[rg].contains(m.labs[l].x, m.labs[l].y);
      res.region_name = m.regions[rg].name;
    }
  }
  res.groups = m.groups.size();
  PlaceFile &pf = res.place;
  pf.header.kind = "place";
  pf.header.netlist = m.pk.header.netlist;
  pf.header.device = m.dev.model();
  pf.constraints.regions = m.regions;
  if (in.init) {
    pf.constraints.default_region = in.init->constraints.default_region;
    pf.constraints.bpins = in.init->constraints.bpins;
  }
  char buf[160];
  snprintf(buf, sizeof buf, "seed=%llu mode=%s chain-head=%s chain-spare=%s chain-bypass=%s", (unsigned long long)o.seed,
           o.e1 ? "e1" : "e2", o.chain_any ? "any" : o.chain_mid ? "0,5" : "0", o.chain_fill ? "fill" : "empty", o.chain_bypass ? "on" : "off");
  pf.header.meta.push_back({"options", buf});
  std::unordered_map<std::string, const Placement *> pidx;
  if (in.init)
    for (const Placement &p : in.init->objs)
      pidx[in.init->header.full_name(p.obj)] = &p;
  auto emit = [&](int a) {
    Placement p;
    p.obj = m.atom_name(a);
    p.placed = true;
    const Atom &A = m.at[a];
    if (A.kind == A_ALM) {
      const LabTile &t = m.labs[loc[a]];
      p.site = {t.mlab ? CV::MLAB : CV::LAB, t.x, t.y, pz[a]};
      res.alms++;
    } else {
      p.site = m.stypes[A.stype].sites[loc[a]];
      res.blocks++;
    }
    auto it = pidx.find(p.obj);
    p.locked = it != pidx.end() ? it->second->locked : (A.locked && A.pad);
    if (A.locked)
      res.fixed++;
    if (A.region >= 0 && !(it == pidx.end() && m.regions[A.region].name == pf.constraints.default_region))
      p.region = m.regions[A.region].name;
    pf.objs.push_back(std::move(p));
  };
  for (size_t i = 0; i < m.pk.alms.size(); i++)
    if (m.alm_atom[i] >= 0)
      emit(m.alm_atom[i]);
  for (size_t i = 0; i < m.pk.blocks.size(); i++)
    if (m.blk_atom[i] >= 0)
      emit(m.blk_atom[i]);
}

} // namespace

std::string Result::text() const {
  std::string s;
  char b[512];
  snprintf(b, sizeof b, "placed    %zu ALMs (%zu chains, %zu lab groups), %zu blocks, %zu fixed; %d nets\n", alms, chains,
           groups, blocks, fixed, nets);
  s += b;
  if (relaxed_labs) {
    snprintf(b, sizeof b, "repair    %zu LABs over the input limit from the kept input alone; %zu still over it\n",
             relaxed_labs, relaxed_over);
    s += b;
  }
  if (trusted_alms) {
    snprintf(b, sizeof b, "note      %zu decoded ALMs in modes the pack cannot describe: LAB rules with every net they read as an input\n",
             trusted_alms);
    s += b;
  }
  if (unconstrained_alms) {
    snprintf(b, sizeof b, "note      %zu ALMs the legality model rejects were placed without LAB constraints\n",
             unconstrained_alms);
    s += b;
  }
  snprintf(b, sizeof b, "LABs      %zu used; ALMs per LAB:", labs_used);
  s += b;
  std::string reg;
  if (region_labs) {
    snprintf(b, sizeof b, "region    %s: %zu LAB tiles, %zu ALM sites; ALM fill %.1f%%, LAB fill %.1f%%\n",
             region_name.c_str(), region_labs, region_labs * 10, 100.0 * double(alms) / double(region_labs * 10),
             100.0 * double(labs_used) / double(region_labs));
    reg = b;
  }
  for (size_t i = 1; i < alms_per_lab.size(); i++) {
    snprintf(b, sizeof b, " %zu:%d", i, alms_per_lab[i]);
    s += b;
  }
  s += "\n" + reg;
  snprintf(b, sizeof b,
           "wire      hpwl %.0f, fanout-corrected %.1f; cost %.1f\n"
           "congest   estimated utilisation of LAB tiles: peak %.2f, mean %.2f, peak/mean %.2f (uncalibrated scale)\n",
           hpwl, wl, cost, cong_peak, cong_mean, cong_peak_rel);
  s += b;
  if (est_delay > 0) {
    snprintf(b, sizeof b, "timing    built-in estimate (K5 delays, one clock): longest path %.2f ns\n", est_delay / 1000);
    s += b;
  }
  if (hpwl_by_fanout.size() == 4) {
    snprintf(b, sizeof b, "hpwl      by pins: 2-3 %.0f (%d nets), 4-16 %.0f (%d), 17-64 %.0f (%d), 65+ %.0f (%d)\n",
             hpwl_by_fanout[0], nets_by_fanout[0], hpwl_by_fanout[1], nets_by_fanout[1], hpwl_by_fanout[2],
             nets_by_fanout[2], hpwl_by_fanout[3], nets_by_fanout[3]);
    s += b;
  }
  snprintf(b, sizeof b, "anneal    %zu temperatures, %llu moves (%llu legal and costed, %llu accepted), %.2f M moves/s\n",
           rows.empty() ? size_t(0) : rows.size() - 1, (unsigned long long)moves, (unsigned long long)evaluated,
           (unsigned long long)accepted, moves_per_sec / 1e6);
  s += b;
  snprintf(b, sizeof b, "moves     not made: %llu no proposal (occupant fixed or in a chain, no site in range), %llu "
           "outside the thread's strip, %llu LAB illegal\n",
           (unsigned long long)no_prop, (unsigned long long)outside, (unsigned long long)illegal);
  s += b;
  snprintf(b, sizeof b, "start     %s, hpwl %.0f", start.c_str(), hpwl_start);
  s += b;
  if (start_hpwl_qp > 0) {
    snprintf(b, sizeof b, " (min-cut %.0f, quadratic %.0f)", start_hpwl_mincut, start_hpwl_qp);
    s += b;
  }
  if (gp_secs > 0) {
    snprintf(b, sizeof b, "; min-cut %.2f s, %d leaves, hpwl at leaf centres %.0f", gp_secs, gp_leaves, gp_hpwl);
    s += b;
  }
  s += "\n";
  snprintf(b, sizeof b, "time      init %.2f s, anneal %.2f s, total %.2f s\n", secs_init, secs_anneal, secs_total);
  s += b;
  return s;
}

Result run(Device &dev, const Netlist &nl, const PackedNetlist &pack, const Inputs &in, const Options &opt) {
  std::string e = check_netlist_hash(pack.header, nl.hash);
  if (!e.empty())
    fail("place: .pack: " + e);
  Model m(dev, nl, pack);
  m.build_device();
  m.strict = !opt.unfit_pack;
  m.derive_chains = opt.unfit_pack;
  m.build_atoms(in.only, in.skip_types, in.exclude);
  if (opt.unfit_pack) {
    // Opaque LAB/MLAB blocks must be fixed (by --fixed); their tiles are closed to ALMs.
    for (size_t i = 0; i < pack.blocks.size(); i++) {
      const PackedBlock &b = pack.blocks[i];
      if ((b.type != "LAB" && b.type != "MLAB") || m.blk_atom[i] < 0)
        continue;
      const Placement *p = in.init ? in.init->find(b.name) : nullptr;
      if (!p || !p->placed)
        fail("place: --unfit-pack: opaque block " + b.name + " needs a fixed position (--fixed)");
      m.tile_lab[size_t(p->site.x) * m.H + p->site.y] = -1;
    }
  }
  m.build_nets();
  Placer p(m, in, opt);
  Result r = p.run();
  r.caps = p.caps_text();
  if (!opt.report.empty()) {
    std::string t = r.text();
    t += "\n# iter T rlim acc cost wl hpwl timing cong peak crit_exp\n";
    char b[256];
    for (const TempRow &w : r.rows) {
      snprintf(b, sizeof b, "%d %.5g %.2f %.4f %.1f %.1f %.0f %.1f %.1f %.3f %.2f\n", w.iter, w.t, w.rlim, w.acc,
               w.cost, w.wl, w.hpwl, w.tcost, w.ccost, w.cong_peak, w.crit_exp);
      t += b;
    }
    write_file(opt.report, t);
  }
  return r;
}

std::vector<std::pair<std::string, std::string>> read_quartus_pin(const std::string &path) {
  // Lines "name : PIN : dir : standard : ...", e.g. "q_out[8]  : AA18 : output : 3.3-V LVTTL : ..."
  std::vector<std::pair<std::string, std::string>> v;
  std::string txt = read_file(path);
  size_t p = 0;
  while (p < txt.size()) {
    size_t e = txt.find('\n', p);
    if (e == std::string::npos)
      e = txt.size();
    std::string line = txt.substr(p, e - p);
    p = e + 1;
    auto f = split(line, ':');
    if (f.size() < 4)
      continue;
    auto trim = [](std::string_view s) {
      while (!s.empty() && (s.front() == ' ' || s.front() == '\t'))
        s.remove_prefix(1);
      while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r'))
        s.remove_suffix(1);
      return std::string(s);
    };
    std::string name = trim(f[0]), pin = trim(f[1]), dir = trim(f[2]);
    if (name.empty() || name[0] == '-' || (dir != "input" && dir != "output" && dir != "bidir"))
      continue;
    v.emplace_back(name, "PIN_" + pin);
  }
  return v;
}

} // namespace qcv::place
