// Global placement by recursive min-cut bisection with several resources
// (docs/placer.md 5). The placer turns its units into GpNodes, this file
// returns a target per node; the legaliser and the annealer do the rest.
//
// Why min-cut: the full design is 32 identical engines with few connections
// between them. A quadratic placement solves them to one spot and spreading
// interleaves them; a min-cut bisection keeps weakly connected parts whole
// (16 engines per half, 8, ...) and, because each half must also fit the DSP
// and M10K sites it contains, takes the hard blocks along with their logic.
#include "place/model.h"

#include "util/text.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <queue>
#include <thread>

namespace qcv::place {

namespace {

struct Rng {
  uint64_t s;
  explicit Rng(uint64_t seed) : s(seed * 0x9e3779b97f4a7c15ull + 0x632be59bd9b4e019ull) {}
  uint64_t next() { // splitmix64
    uint64_t z = (s += 0x9e3779b97f4a7c15ull);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
    return z ^ (z >> 31);
  }
  uint32_t below(uint32_t n) { return uint32_t(((next() >> 32) * uint64_t(n)) >> 32); }
};

using W4 = std::array<int64_t, GP_NRES>;

// Hypergraph of one bisection: nodes with resource weights, nets with a
// weight and terminal bits (1: a fixed pin on side 0, 2: on side 1).
struct HG {
  int n = 0;
  std::vector<W4> w;
  std::vector<uint32_t> eb{0};
  std::vector<int32_t> ep;
  std::vector<int32_t> ew;
  std::vector<uint8_t> et;
  std::vector<uint32_t> nb;
  std::vector<int32_t> ne;
  int nets() const { return int(ew.size()); }
  void add_net(const std::vector<int32_t> &pins, int32_t weight, uint8_t term) {
    ep.insert(ep.end(), pins.begin(), pins.end());
    eb.push_back(uint32_t(ep.size()));
    ew.push_back(weight);
    et.push_back(term);
  }
  void build_incidence() {
    nb.assign(size_t(n) + 1, 0);
    for (int32_t v : ep)
      nb[size_t(v) + 1]++;
    for (int i = 0; i < n; i++)
      nb[size_t(i) + 1] += nb[size_t(i)];
    ne.assign(ep.size(), 0);
    std::vector<uint32_t> f(nb.begin(), nb.end() - 1);
    for (int e = 0; e < nets(); e++)
      for (uint32_t k = eb[size_t(e)]; k < eb[size_t(e) + 1]; k++)
        ne[f[size_t(ep[k])]++] = e;
  }
};

// Two-way partition with resource limits: multilevel coarsening by heavy-edge
// matching, a best-of-several greedy start on the coarsest graph, FM
// refinement at each level.
class Bisect {
public:
  Bisect(const HG &g, const W4 lim[2], Rng &rng) : g0(g), rng(rng) {
    L[0] = lim[0];
    L[1] = lim[1];
  }
  std::vector<uint8_t> run(double &cut_out);

private:
  const HG &g0;
  Rng &rng;
  W4 L[2];
  // FM state for the current level.
  const HG *g = nullptr;
  std::vector<uint8_t> side, locked;
  std::vector<int32_t> cnt;   // 2 per net
  std::vector<int64_t> gain;
  std::vector<uint32_t> ver, tie;
  W4 load[2];
  int64_t cut = 0;

  double viol() const {
    double v = 0;
    for (int s = 0; s < 2; s++)
      for (int r = 0; r < GP_NRES; r++)
        if (load[s][r] > L[s][r])
          v += double(load[s][r] - L[s][r]) / double(std::max<int64_t>(1, L[s][r]));
    return v;
  }
  void init_state(const HG &h, const std::vector<uint8_t> &sd) {
    g = &h;
    side = sd;
    cnt.assign(size_t(h.nets()) * 2, 0);
    load[0].fill(0);
    load[1].fill(0);
    for (int v = 0; v < h.n; v++)
      for (int r = 0; r < GP_NRES; r++)
        load[side[size_t(v)]][r] += h.w[size_t(v)][r];
    cut = 0;
    for (int e = 0; e < h.nets(); e++) {
      int32_t *c = &cnt[size_t(e) * 2];
      c[0] = h.et[size_t(e)] & 1;
      c[1] = (h.et[size_t(e)] >> 1) & 1;
      for (uint32_t k = h.eb[size_t(e)]; k < h.eb[size_t(e) + 1]; k++)
        c[side[size_t(h.ep[k])]]++;
      if (c[0] && c[1])
        cut += h.ew[size_t(e)];
    }
  }
  int64_t node_gain(int v) const {
    int s = side[size_t(v)], t = 1 - s;
    int64_t gsum = 0;
    for (uint32_t k = g->nb[size_t(v)]; k < g->nb[size_t(v) + 1]; k++) {
      int e = g->ne[k];
      const int32_t *c = &cnt[size_t(e) * 2];
      gsum += g->ew[size_t(e)] * ((c[t] > 0 ? 1 : 0) - (c[s] > 1 ? 1 : 0));
    }
    return gsum;
  }
  void move(int v) {
    int s = side[size_t(v)], t = 1 - s;
    for (int r = 0; r < GP_NRES; r++) {
      load[s][r] -= g->w[size_t(v)][r];
      load[t][r] += g->w[size_t(v)][r];
    }
    for (uint32_t k = g->nb[size_t(v)]; k < g->nb[size_t(v) + 1]; k++) {
      int e = g->ne[k];
      int32_t *c = &cnt[size_t(e) * 2];
      bool was = c[0] && c[1];
      c[s]--;
      c[t]++;
      bool now = c[0] && c[1];
      cut += g->ew[size_t(e)] * (int64_t(now) - int64_t(was));
    }
    side[size_t(v)] = uint8_t(t);
  }
  bool fits(int v) const {
    int s = side[size_t(v)], t = 1 - s;
    bool over_before = false, worse = false;
    for (int r = 0; r < GP_NRES; r++) {
      int64_t wv = g->w[size_t(v)][r];
      if (!wv)
        continue;
      if (load[t][r] + wv > L[t][r]) {
        // allowed only if it strictly reduces the overload of the source in r
        int64_t before = std::max<int64_t>(0, load[s][r] - L[s][r]) + std::max<int64_t>(0, load[t][r] - L[t][r]);
        int64_t after =
            std::max<int64_t>(0, load[s][r] - wv - L[s][r]) + std::max<int64_t>(0, load[t][r] + wv - L[t][r]);
        if (after >= before)
          worse = true;
        over_before = true;
      }
    }
    (void)over_before;
    return !worse;
  }
  void fm(int passes);
  void greedy_start(std::vector<uint8_t> &sd);
};

void Bisect::fm(int passes) {
  const HG &h = *g;
  using QE = std::pair<std::pair<int64_t, uint32_t>, int32_t>; // ((gain, tie), node)
  for (int pass = 0; pass < passes; pass++) {
    locked.assign(size_t(h.n), 0);
    gain.assign(size_t(h.n), 0);
    ver.assign(size_t(h.n), 0);
    std::priority_queue<QE> pq;
    std::vector<uint32_t> qv(size_t(h.n), 0);
    for (int v = 0; v < h.n; v++) {
      gain[size_t(v)] = node_gain(v);
      pq.push({{gain[size_t(v)], tie[size_t(v)]}, v});
    }
    double v0 = viol();
    double best_v = v0;
    int64_t best_cut = cut;
    std::vector<int32_t> log;
    size_t best_len = 0;
    std::vector<int32_t> deferred;
    int since = 0;
    int limit = std::max(50, h.n / 20);
    auto push = [&](int u) {
      if (locked[size_t(u)])
        return;
      gain[size_t(u)] = node_gain(u);
      pq.push({{gain[size_t(u)], tie[size_t(u)]}, u});
    };
    std::vector<int32_t> touch;
    while (!pq.empty() && since < limit) {
      QE top = pq.top();
      pq.pop();
      int v = top.second;
      if (locked[size_t(v)] || top.first.first != gain[size_t(v)])
        continue;
      if (!fits(v)) {
        deferred.push_back(v);
        if (deferred.size() > size_t(4 * limit))
          break;
        continue;
      }
      move(v);
      locked[size_t(v)] = 1;
      log.push_back(v);
      // Neighbours on nets whose counts crossed 0/1/2 get new gains.
      touch.clear();
      for (uint32_t k = h.nb[size_t(v)]; k < h.nb[size_t(v) + 1]; k++) {
        int e = h.ne[k];
        const int32_t *c = &cnt[size_t(e) * 2];
        if (c[0] <= 2 || c[1] <= 2)
          for (uint32_t j = h.eb[size_t(e)]; j < h.eb[size_t(e) + 1]; j++)
            if (!locked[size_t(h.ep[j])])
              touch.push_back(h.ep[j]);
      }
      std::sort(touch.begin(), touch.end());
      touch.erase(std::unique(touch.begin(), touch.end()), touch.end());
      for (int u : touch)
        push(u);
      if (!deferred.empty()) {
        for (int u : deferred)
          push(u);
        deferred.clear();
      }
      double vv = viol();
      if (vv < best_v - 1e-12 || (vv <= best_v + 1e-12 && cut < best_cut)) {
        best_v = vv;
        best_cut = cut;
        best_len = log.size();
        since = 0;
      } else {
        since++;
      }
    }
    for (size_t i = log.size(); i > best_len; i--)
      move(log[i - 1]);
    if (best_len == 0)
      break;
  }
}

// All on side 0, then the best-gain nodes go to side 1 until side 1 holds its
// share of the ALM demand (or of the largest demand if there are no ALMs).
void Bisect::greedy_start(std::vector<uint8_t> &sd) {
  const HG &h = *g;
  sd.assign(size_t(h.n), 0);
  init_state(h, sd);
  int rk = GP_ALM;
  int64_t tot = load[0][GP_ALM];
  if (tot == 0)
    for (int r = 0; r < GP_NRES; r++)
      if (load[0][r] > tot)
        tot = load[0][r], rk = r;
  double share = double(L[1][rk]) / double(std::max<int64_t>(1, L[0][rk] + L[1][rk]));
  int64_t want = int64_t(share * double(tot));
  locked.assign(size_t(h.n), 0);
  using QE = std::pair<std::pair<int64_t, uint32_t>, int32_t>;
  std::priority_queue<QE> pq;
  gain.assign(size_t(h.n), 0);
  int seed = int(rng.below(uint32_t(h.n)));
  gain[size_t(seed)] = 1 << 30;
  pq.push({{gain[size_t(seed)], tie[size_t(seed)]}, seed});
  std::vector<uint8_t> inq(size_t(h.n), 0);
  inq[size_t(seed)] = 1;
  int added = 0;
  while (load[1][rk] < want) {
    int v = -1;
    while (!pq.empty()) {
      QE t = pq.top();
      pq.pop();
      if (!locked[size_t(t.second)] && t.first.first == gain[size_t(t.second)]) {
        v = t.second;
        break;
      }
    }
    if (v < 0) { // disconnected: any free node
      for (int k = 0; k < h.n && v < 0; k++) {
        int u = int(rng.below(uint32_t(h.n)));
        if (!locked[size_t(u)])
          v = u;
      }
      if (v < 0)
        break;
    }
    locked[size_t(v)] = 1;
    bool ok = true;
    for (int r = 0; r < GP_NRES; r++)
      if (h.w[size_t(v)][r] && load[1][r] + h.w[size_t(v)][r] > L[1][r])
        ok = false;
    if (!ok)
      continue;
    move(v);
    if (++added > h.n)
      break;
    for (uint32_t k = h.nb[size_t(v)]; k < h.nb[size_t(v) + 1]; k++) {
      int e = h.ne[k];
      for (uint32_t j = h.eb[size_t(e)]; j < h.eb[size_t(e) + 1]; j++) {
        int u = h.ep[j];
        if (locked[size_t(u)])
          continue;
        gain[size_t(u)] = node_gain(u);
        pq.push({{gain[size_t(u)], tie[size_t(u)]}, u});
      }
    }
  }
  sd = side;
}

std::vector<uint8_t> Bisect::run(double &cut_out) {
  // Coarsening.
  std::vector<HG> lev;
  std::vector<std::vector<int32_t>> up; // fine node -> coarse node, per level
  lev.push_back(g0);
  W4 cap_all;
  for (int r = 0; r < GP_NRES; r++)
    cap_all[r] = L[0][r] + L[1][r];
  while (lev.back().n > 160 && lev.size() < 30) {
    const HG &f = lev.back();
    std::vector<int32_t> match(size_t(f.n), -1), order(size_t(f.n));
    for (int i = 0; i < f.n; i++)
      order[size_t(i)] = i;
    for (int i = f.n - 1; i > 0; i--)
      std::swap(order[size_t(i)], order[rng.below(uint32_t(i + 1))]);
    std::vector<double> score(size_t(f.n), 0.0);
    std::vector<int32_t> cand;
    int nc = 0;
    std::vector<int32_t> cmap(size_t(f.n), -1);
    for (int v : order) {
      if (cmap[size_t(v)] >= 0)
        continue;
      cand.clear();
      for (uint32_t k = f.nb[size_t(v)]; k < f.nb[size_t(v) + 1]; k++) {
        int e = f.ne[k];
        uint32_t sz = f.eb[size_t(e) + 1] - f.eb[size_t(e)];
        if (sz < 2 || sz > 40)
          continue;
        double s = double(f.ew[size_t(e)]) / double(sz - 1);
        for (uint32_t j = f.eb[size_t(e)]; j < f.eb[size_t(e) + 1]; j++) {
          int u = f.ep[j];
          if (u == v || cmap[size_t(u)] >= 0)
            continue;
          if (score[size_t(u)] == 0.0)
            cand.push_back(u);
          score[size_t(u)] += s;
        }
      }
      int best = -1;
      double bs = 0;
      for (int u : cand) {
        bool ok = true;
        for (int r = 0; r < GP_NRES; r++) {
          int64_t lim = std::max<int64_t>(1, cap_all[r] / 24);
          if (f.w[size_t(u)][r] + f.w[size_t(v)][r] > std::max<int64_t>(lim, std::max(f.w[size_t(u)][r], f.w[size_t(v)][r])))
            ok = false;
        }
        // Mild preference for light partners keeps clusters even.
        double s = score[size_t(u)] / std::sqrt(1.0 + double(f.w[size_t(u)][GP_ALM] + f.w[size_t(v)][GP_ALM]));
        if (ok && (s > bs || (s == bs && u < best)))
          bs = s, best = u;
      }
      for (int u : cand)
        score[size_t(u)] = 0.0;
      cmap[size_t(v)] = nc;
      if (best >= 0)
        cmap[size_t(best)] = nc;
      nc++;
    }
    if (nc > f.n * 0.92)
      break;
    HG c;
    c.n = nc;
    c.w.assign(size_t(nc), W4{});
    for (int v = 0; v < f.n; v++)
      for (int r = 0; r < GP_NRES; r++)
        c.w[size_t(cmap[size_t(v)])][r] += f.w[size_t(v)][r];
    std::vector<int32_t> pins;
    std::vector<int32_t> stamp(size_t(nc), -1);
    for (int e = 0; e < f.nets(); e++) {
      pins.clear();
      for (uint32_t k = f.eb[size_t(e)]; k < f.eb[size_t(e) + 1]; k++) {
        int u = cmap[size_t(f.ep[k])];
        if (stamp[size_t(u)] != e) {
          stamp[size_t(u)] = e;
          pins.push_back(u);
        }
      }
      if (pins.size() >= 2 || (pins.size() == 1 && f.et[size_t(e)]))
        c.add_net(pins, f.ew[size_t(e)], f.et[size_t(e)]);
    }
    c.build_incidence();
    up.push_back(std::move(cmap));
    lev.push_back(std::move(c));
  }
  // Initial partitions on the coarsest graph.
  const HG &cg = lev.back();
  tie.resize(size_t(cg.n));
  std::vector<uint8_t> best_sd;
  double best_v = 1e300;
  int64_t best_cut = INT64_MAX;
  for (int t = 0; t < 8; t++) {
    for (auto &x : tie)
      x = uint32_t(rng.next());
    std::vector<uint8_t> sd;
    g = &cg;
    greedy_start(sd);
    init_state(cg, sd);
    fm(8);
    double v = viol();
    if (v < best_v - 1e-12 || (v <= best_v + 1e-12 && cut < best_cut))
      best_v = v, best_cut = cut, best_sd = side;
  }
  // Uncoarsening with refinement.
  std::vector<uint8_t> sd = best_sd;
  for (size_t l = lev.size() - 1; l-- > 0;) {
    const HG &f = lev[l];
    std::vector<uint8_t> fs(size_t(f.n));
    for (int v = 0; v < f.n; v++)
      fs[size_t(v)] = sd[size_t(up[l][size_t(v)])];
    tie.resize(size_t(f.n));
    for (auto &x : tie)
      x = uint32_t(rng.next());
    init_state(f, fs);
    fm(l == 0 ? 4 : 3);
    sd = side;
  }
  if (lev.size() == 1)
    sd = best_sd;
  init_state(g0, sd);
  cut_out = double(cut);
  return sd;
}

struct Reg {
  int x0, y0, x1, y1;
  std::vector<int32_t> nodes;
};

} // namespace

GpResult mincut_place(const Model &m, const std::vector<GpNode> &nodes, const std::vector<int32_t> &fixed_xy,
                      const std::array<std::vector<float>, GP_NRES> &cap, const Rect &root, const GpParams &p) {
  GpResult res;
  size_t nn = nodes.size();
  res.x.assign(nn, (root.x0 + root.x1) / 2.0);
  res.y.assign(nn, (root.y0 + root.y1) / 2.0);
  res.leaf.assign(nn, 0);
  if (!nn)
    return res;
  int W = m.W, H = m.H;
  // Capacity prefix sums per resource.
  size_t H1 = size_t(H) + 1;
  std::array<std::vector<double>, GP_NRES> ps;
  for (int r = 0; r < GP_NRES; r++) {
    ps[r].assign((size_t(W) + 1) * H1, 0.0);
    for (int x = 0; x < W; x++)
      for (int y = 0; y < H; y++)
        ps[r][size_t(x + 1) * H1 + y + 1] = cap[r][size_t(x) * H + y] + ps[r][size_t(x) * H1 + y + 1] +
                                            ps[r][size_t(x + 1) * H1 + y] - ps[r][size_t(x) * H1 + y];
  }
  auto capr = [&](int r, int x0, int y0, int x1, int y1) {
    if (x1 < x0 || y1 < y0)
      return 0.0;
    return ps[r][size_t(x1 + 1) * H1 + y1 + 1] - ps[r][size_t(x0) * H1 + y1 + 1] - ps[r][size_t(x1 + 1) * H1 + y0] +
           ps[r][size_t(x0) * H1 + y0];
  };
  // Node-level nets: nodes and fixed positions per placement net.
  std::vector<int32_t> node_of(m.at.size(), -1);
  for (size_t i = 0; i < nn; i++)
    for (int32_t a : nodes[i].atoms)
      node_of[size_t(a)] = int32_t(i);
  std::vector<uint32_t> eb{0}, fb{0};
  std::vector<int32_t> enode, efix;
  std::vector<int32_t> stamp(nn, -1);
  int ne_ = 0;
  for (size_t n = 0; n + 1 < m.np_begin.size(); n++) {
    uint32_t k0 = m.np_begin[n], k1 = m.np_begin[n + 1];
    if (k1 - k0 > 1000)
      continue;
    size_t s0 = enode.size(), f0 = efix.size();
    for (uint32_t k = k0; k < k1; k++) {
      int a = m.np[k];
      int v = node_of[size_t(a)];
      if (v >= 0) {
        if (stamp[size_t(v)] != ne_) {
          stamp[size_t(v)] = ne_;
          enode.push_back(v);
        }
      } else if (fixed_xy[size_t(a)] >= 0) {
        efix.push_back(fixed_xy[size_t(a)]);
      }
    }
    size_t nnode = enode.size() - s0, nfix = efix.size() - f0;
    if (nnode == 0 || nnode + nfix < 2) {
      enode.resize(s0);
      efix.resize(f0);
      continue;
    }
    eb.push_back(uint32_t(enode.size()));
    fb.push_back(uint32_t(efix.size()));
    ne_++;
  }
  std::vector<uint32_t> vb(nn + 1, 0);
  for (int32_t v : enode)
    vb[size_t(v) + 1]++;
  for (size_t i = 0; i < nn; i++)
    vb[i + 1] += vb[i];
  std::vector<int32_t> ve(enode.size());
  {
    std::vector<uint32_t> f(vb.begin(), vb.end() - 1);
    for (int e = 0; e < ne_; e++)
      for (uint32_t k = eb[size_t(e)]; k < eb[size_t(e) + 1]; k++)
        ve[f[size_t(enode[k])]++] = e;
  }
  // Global fill bound.
  double dem_alm = 0;
  for (auto &nd : nodes)
    dem_alm += nd.w[GP_ALM];
  double U0 = dem_alm / std::max(1.0, capr(GP_ALM, root.x0, root.y0, root.x1, root.y1));
  double fmax = std::max(p.fill_max, std::min(0.99, U0 + 0.02));

  std::vector<Reg> cur(1);
  cur[0] = {root.x0, root.y0, root.x1, root.y1, {}};
  for (size_t i = 0; i < nn; i++)
    cur[0].nodes.push_back(int32_t(i));
  std::vector<int32_t> reg_of(nn, 0);
  std::vector<double> px(nn), py(nn);
  for (size_t i = 0; i < nn; i++)
    px[i] = (root.x0 + root.x1) / 2.0, py[i] = (root.y0 + root.y1) / 2.0;
  std::vector<Reg> leaves;
  int level = 0;
  std::atomic<double> cut_total{0};
  while (!cur.empty()) {
    std::vector<Reg> next(cur.size() * 2);
    std::vector<uint8_t> split(cur.size(), 0);
    std::atomic<size_t> work{0};
    auto job = [&]() {
      std::vector<int32_t> lidx(nn, -1), estamp(size_t(ne_), -1); // estamp: region*8 + candidate
      for (;;) {
        size_t ri = work.fetch_add(1);
        if (ri >= cur.size())
          break;
        Reg &R = cur[ri];
        int wdt = R.x1 - R.x0 + 1, hgt = R.y1 - R.y0 + 1;
        if (R.nodes.size() <= 1 || wdt * hgt <= p.leaf_area || (wdt == 1 && hgt == 1))
          continue;
        double C = capr(GP_ALM, R.x0, R.y0, R.x1, R.y1);
        W4 dem{};
        for (int v : R.nodes)
          for (int r = 0; r < GP_NRES; r++)
            dem[r] += nodes[size_t(v)].w[r];
        // Cut candidates: the line splitting the ALM capacity in half along the
        // longer side; for large regions also off-centre lines and the other
        // direction (the DSP and M10K columns are not spread evenly).
        struct Cand {
          bool vert;
          int cutp;
        };
        std::vector<Cand> cands;
        auto line_at = [&](bool vert, double frac) {
          int lo = vert ? R.x0 : R.y0, hi = vert ? R.x1 : R.y1;
          int best = -1;
          double bd = 1e300;
          for (int c = lo; c < hi; c++) {
            double cl = vert ? capr(GP_ALM, R.x0, R.y0, c, R.y1) : capr(GP_ALM, R.x0, R.y0, R.x1, c);
            double d = std::fabs(cl - C * frac);
            if (d < bd)
              bd = d, best = c;
          }
          if (best >= 0)
            for (const Cand &c : cands)
              if (c.vert == vert && c.cutp == best)
                return;
          if (best >= 0)
            cands.push_back({vert, best});
        };
        bool longv = wdt >= hgt;
        line_at(longv, 0.5);
        if (int(R.nodes.size()) >= p.multi_cut_nodes) {
          for (double f : {0.42, 0.58, 0.34, 0.66})
            line_at(longv, f);
          line_at(!longv, 0.5);
        }
        if (cands.empty())
          continue;
        std::vector<uint8_t> best_sd;
        double best_v = 1e300, best_cut = 1e300, cutw = 0;
        Rect best_sub[2];
        for (size_t ci = 0; ci < cands.size(); ci++) {
          bool vert = cands[ci].vert;
          int cutp = cands[ci].cutp;
          Rect sub[2];
          if (vert) {
            sub[0] = {R.x0, R.y0, cutp, R.y1};
            sub[1] = {cutp + 1, R.y0, R.x1, R.y1};
          } else {
            sub[0] = {R.x0, R.y0, R.x1, cutp};
            sub[1] = {R.x0, cutp + 1, R.x1, R.y1};
          }
          double line = cutp + 0.5;
          double span = vert ? wdt : hgt;
          double thr = std::max(0.5, 0.1 * span);
          HG h;
          h.n = int(R.nodes.size());
          h.w.resize(size_t(h.n));
          for (int i = 0; i < h.n; i++) {
            int v = R.nodes[size_t(i)];
            lidx[size_t(v)] = i;
            for (int r = 0; r < GP_NRES; r++)
              h.w[size_t(i)][r] = nodes[size_t(v)].w[r];
          }
          std::vector<int32_t> pins;
          int stamp_id = int32_t(ri * 8 + ci);
          for (int v : R.nodes)
            for (uint32_t k = vb[size_t(v)]; k < vb[size_t(v) + 1]; k++) {
              int e = ve[k];
              if (estamp[size_t(e)] == stamp_id)
                continue;
              estamp[size_t(e)] = stamp_id;
              pins.clear();
              uint8_t term = 0;
              auto ext = [&](double x, double y) {
                double c = vert ? x : y;
                if (c < line - thr)
                  term |= 1;
                else if (c > line + thr)
                  term |= 2;
              };
              for (uint32_t j = eb[size_t(e)]; j < eb[size_t(e) + 1]; j++) {
                int u = enode[j];
                if (reg_of[size_t(u)] == int32_t(ri))
                  pins.push_back(lidx[size_t(u)]);
                else
                  ext(px[size_t(u)], py[size_t(u)]);
              }
              for (uint32_t j = fb[size_t(e)]; j < fb[size_t(e) + 1]; j++)
                ext(efix[j] / 1024, efix[j] % 1024);
              if (term == 3 || pins.empty() || (pins.size() < 2 && !term))
                continue; // cut whatever we do, or nothing to decide
              h.add_net(pins, 1, term);
            }
          h.build_incidence();
          // Limits per half: the ALM fill may exceed the region's by a margin
          // (more when the region is sparse); hard blocks up to their sites.
          W4 lim[2];
          double U = dem[GP_ALM] / std::max(1.0, C);
          double fill = std::min(fmax, std::max({U + p.fill_slack, U * p.fill_ratio, p.fill_min}));
          for (int s2 = 0; s2 < 2; s2++)
            for (int r = 0; r < GP_NRES; r++) {
              double c = capr(r, sub[s2].x0, sub[s2].y0, sub[s2].x1, sub[s2].y1);
              lim[s2][r] = r == GP_ALM ? int64_t(std::floor(c * fill)) : int64_t(std::floor(c + 1e-6));
          if (getenv("QCV_GP_NOBLOCKS"))
            for (int s2 = 0; s2 < 2; s2++)
              for (int r = 1; r < GP_NRES; r++)
                lim[s2][r] = 1 << 30;
            }
          Rng rng(p.seed * 1000003ull + uint64_t(level) * 7919ull + uint64_t(ri) * 13ull + ci);
          Bisect b(h, lim, rng);
          double cw = 0;
          std::vector<uint8_t> sd = b.run(cw);
          W4 ld[2] = {W4{}, W4{}};
          for (int i = 0; i < h.n; i++)
            for (int r = 0; r < GP_NRES; r++)
              ld[sd[size_t(i)]][r] += h.w[size_t(i)][r];
          double vio = 0;
          for (int s2 = 0; s2 < 2; s2++)
            for (int r = 0; r < GP_NRES; r++)
              if (ld[s2][r] > lim[s2][r])
                vio += double(ld[s2][r] - lim[s2][r]) / double(std::max<int64_t>(1, lim[s2][r]));
          if (vio < best_v - 1e-12 || (vio <= best_v + 1e-12 && cw < best_cut)) {
            best_v = vio, best_cut = cw, best_sd = std::move(sd);
            best_sub[0] = sub[0], best_sub[1] = sub[1];
          }
        }
        cutw = best_cut;
        Rect *sub = best_sub;
        std::vector<uint8_t> &sd = best_sd;
        double old = cut_total.load();
        while (!cut_total.compare_exchange_weak(old, old + cutw)) {
        }
        for (int s = 0; s < 2; s++) {
          Reg &c = next[ri * 2 + size_t(s)];
          c.x0 = sub[s].x0, c.y0 = sub[s].y0, c.x1 = sub[s].x1, c.y1 = sub[s].y1;
          c.nodes.clear();
        }
        for (size_t i = 0; i < R.nodes.size(); i++)
          next[ri * 2 + sd[i]].nodes.push_back(R.nodes[i]);
        split[ri] = 1;
      }
    };
    int nt = std::max(1, std::min(p.threads, int(cur.size())));
    std::vector<std::thread> th;
    for (int t = 1; t < nt; t++)
      th.emplace_back(job);
    job();
    for (auto &t : th)
      t.join();
    std::vector<Reg> nxt;
    for (size_t ri = 0; ri < cur.size(); ri++) {
      if (!split[ri]) {
        for (int v : cur[ri].nodes)
          reg_of[size_t(v)] = -1; // settled: an outside pin at its leaf centre from now on
        leaves.push_back(std::move(cur[ri]));
        continue;
      }
      for (int s = 0; s < 2; s++)
        if (!next[ri * 2 + size_t(s)].nodes.empty())
          nxt.push_back(std::move(next[ri * 2 + size_t(s)]));
    }
    for (size_t ri = 0; ri < nxt.size(); ri++)
      for (int v : nxt[ri].nodes) {
        reg_of[size_t(v)] = int32_t(ri);
        px[size_t(v)] = (nxt[ri].x0 + nxt[ri].x1) / 2.0;
        py[size_t(v)] = (nxt[ri].y0 + nxt[ri].y1) / 2.0;
      }
    cur = std::move(nxt);
    level++;
    if (p.verbose)
      printf("  mincut level %d: %zu regions, %zu leaves, cut %.0f\n", level, cur.size(), leaves.size(),
             cut_total.load());
  }
  for (size_t li = 0; li < leaves.size(); li++)
    for (int v : leaves[li].nodes) {
      res.leaf[size_t(v)] = int32_t(li);
      res.x[size_t(v)] = (leaves[li].x0 + leaves[li].x1) / 2.0;
      res.y[size_t(v)] = (leaves[li].y0 + leaves[li].y1) / 2.0;
    }
  res.levels = level;
  res.leaves = int(leaves.size());
  res.cut_weight = cut_total.load();
  return res;
}

} // namespace qcv::place
