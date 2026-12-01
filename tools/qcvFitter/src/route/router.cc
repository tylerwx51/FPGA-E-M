#include "route/router.h"

#include "util/text.h"

#include <algorithm>
#include <map>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <unordered_map>

namespace qcv::route {

// ---------------------------------------------------------------- context --

Context::Context(const CV &cv_, const std::string &model, int threads, bool verbose) : cv(cv_), g(cv_) {
  base_cost.assign(Lookahead::NTYPES, 1.0f);
  delay = default_delay_model();
  // Cache key: graph shape and the cost table (the lookahead depends on both).
  Hasher hsh;
  hsh.add_u64(g.size());
  hsh.add_u64(g.edges());
  for (float c : base_cost)
    hsh.add_u64(uint64_t(c * 1000));
  hsh.add_u64(2); // lookahead algorithm version
  std::string path = lookahead_cache_path(model);
  bool cached = la.load(path, hsh.h);
  if (!cached) {
    la.build(g, base_cost, threads);
    la.save(path, hsh.h);
  }
  if (verbose)
    printf("route: graph %u nodes, %zu edges (%.2f s); lookahead %s (%.2f s, %d samples)\n", g.size(), g.edges(),
           g.build_secs, cached ? "from cache" : "built", la.build_secs, la.samples);
}

void Context::enable_timing(std::unique_ptr<DelayModel> d, const std::string &model, int threads) {
  delay = std::move(d);
  // Per type: the smallest delay of a node of that type (a lower bound for the lookahead).
  type_delay.assign(Lookahead::NTYPES, INFINITY);
  for (uint32_t i = 0; i < g.size(); i++) {
    float v = delay->node_delay_ps(g, i);
    float &t = type_delay[g.type(i)];
    t = std::min(t, v);
  }
  for (float &t : type_delay)
    if (t == INFINITY)
      t = 0;
  Hasher hsh;
  hsh.add_u64(g.size());
  hsh.add_u64(g.edges());
  for (float c : type_delay)
    hsh.add_u64(uint64_t(c * 1000));
  hsh.add_u64(3); // delay lookahead, version
  std::string path = lookahead_cache_path(model);
  if (!path.empty())
    path = path.substr(0, path.size() - 4) + "-delay.bin";
  bool cached = la_delay.load(path, hsh.h);
  if (!cached) {
    la_delay.build(g, type_delay, threads);
    la_delay.save(path, hsh.h);
  }
  const int D = Lookahead::DIM;
  la2.assign(size_t(Lookahead::NTYPES) * D * D, LA2{0, 0});
  for (int t = 0; t < Lookahead::NTYPES; t++)
    for (int dx = -Lookahead::OFF; dx < D - Lookahead::OFF; dx++)
      for (int dy = -Lookahead::OFF; dy < D - Lookahead::OFF; dy++) {
        LA2 &e = la2[(size_t(t) * D + size_t(dx + Lookahead::OFF)) * D + size_t(dy + Lookahead::OFF)];
        e.c = la.h(CV::rnode_type_t(t), dx, dy);
        e.d = la_delay.h(CV::rnode_type_t(t), dx, dy);
      }
  printf("route: timing-driven: node delays %s; delay lookahead %s (%.2f s)\n", delay->name(),
         cached ? "from cache" : "built", la_delay.build_secs);
}

// ----------------------------------------------------------------- router --

namespace {

struct BB {
  int x0, y0, x1, y1;
  bool has(int x, int y) const { return x >= x0 && x <= x1 && y >= y0 && y <= y1; }
  bool inside(const BB &o) const { return x0 >= o.x0 && y0 >= o.y0 && x1 <= o.x1 && y1 <= o.y1; }
  BB grow(int m) const { return {std::max(0, x0 - m), std::max(0, y0 - m), std::min(127, x1 + m), std::min(127, y1 + m)}; }
  BB clip(const BB &o) const { return {std::max(x0, o.x0), std::max(y0, o.y0), std::min(x1, o.x1), std::min(y1, o.y1)}; }
  void add(int x, int y) { x0 = std::min(x0, x), y0 = std::min(y0, y), x1 = std::max(x1, x), y1 = std::max(y1, y); }
};
const BB kAll{0, 0, 127, 127};
const BB kEmpty{127, 127, 0, 0};

struct TreeEnt {
  uint32_t parent; // NO_ID for a root
  int32_t ref;     // connections whose path passes through this node
  float delay;     // estimated ps from the root
};

struct Conn {
  uint32_t net;
  uint32_t idx;              // index of the sink within its net
  std::vector<uint32_t> cands;
  uint32_t sink = NO_ID;     // chosen node, NO_ID while unrouted
  float crit = 0;
  bool force = false;        // ripped up for timing at the next opportunity
  BB core;                   // roots and candidates, no margin
  int margin;
  BB bb;
};

struct Net {
  std::vector<uint32_t> roots;
  std::vector<uint32_t> conns;
  std::unordered_map<uint32_t, TreeEnt> tree;
  std::vector<uint32_t> tlist; // the tree's nodes as a list (big trees only; rebuilt after rip-up)
  BB bb = kEmpty;
  int region = -1;
  BB region_bb = kAll;
  bool locked = false, clock = false;
};

// Flags in the low bits of Searcher::mark (stamp << 3 | flags).
constexpr uint32_t F_TREE = 1, F_TARGET = 2, F_SRC = 4;

struct Searcher {
  struct NS {
    float g;
    uint32_t from;
    uint32_t vis;  // stamp: g/from valid
    uint32_t mark; // stamp << 3 | flags
  };
  std::vector<NS> s;
  uint32_t cur = 0;
  struct QE {
    float f, g;
    uint32_t k;
    bool operator<(const QE &o) const { return f > o.f; }
  };
  std::vector<QE> heap;
  explicit Searcher(size_t n) : s(n, NS{0, 0, 0, 0}) {}
  void next() {
    if (++cur >= (1u << 28)) { // stamp wrap: clear
      for (auto &e : s)
        e.vis = e.mark = 0;
      cur = 1;
    }
  }
  uint32_t flags(uint32_t k) const { return (s[k].mark >> 3) == cur ? (s[k].mark & 7) : 0; }
  void set_flag(uint32_t k, uint32_t f) {
    if ((s[k].mark >> 3) != cur)
      s[k].mark = cur << 3;
    s[k].mark |= f;
  }
};

// Persistent worker threads: run(n, f) calls f(thread, i) for i < n and returns when all are done.
class Pool {
public:
  explicit Pool(int n) : n_(n) {
    for (int t = 1; t < n_; t++)
      th_.emplace_back([this, t] { loop(t); });
  }
  ~Pool() {
    {
      std::lock_guard<std::mutex> lk(mu_);
      quit_ = true;
      gen_++;
    }
    cv_.notify_all();
    for (auto &x : th_)
      x.join();
  }
  void run(size_t n, const std::function<void(int, size_t)> &f) {
    if (n == 0)
      return;
    if (n == 1 || n_ == 1) {
      for (size_t i = 0; i < n; i++)
        f(0, i);
      return;
    }
    {
      std::lock_guard<std::mutex> lk(mu_);
      f_ = &f;
      count_ = n;
      next_ = 0;
      busy_ = n_ - 1;
      gen_++;
    }
    cv_.notify_all();
    work(0);
    std::unique_lock<std::mutex> lk(mu_);
    done_.wait(lk, [&] { return busy_ == 0; });
    f_ = nullptr;
  }

private:
  void work(int t) {
    for (;;) {
      size_t i = next_.fetch_add(1);
      if (i >= count_)
        break;
      (*f_)(t, i);
    }
  }
  void loop(int t) {
    uint64_t seen = 0;
    for (;;) {
      {
        std::unique_lock<std::mutex> lk(mu_);
        cv_.wait(lk, [&] { return gen_ != seen; });
        seen = gen_;
        if (quit_)
          return;
      }
      work(t);
      std::lock_guard<std::mutex> lk(mu_);
      if (--busy_ == 0)
        done_.notify_one();
    }
  }
  int n_;
  std::vector<std::thread> th_;
  std::mutex mu_;
  std::condition_variable cv_, done_;
  const std::function<void(int, size_t)> *f_ = nullptr;
  size_t count_ = 0;
  std::atomic<size_t> next_{0};
  int busy_ = 0;
  uint64_t gen_ = 0;
  bool quit_ = false;
};

class Router {
public:
  Router(Context &c, const Problem &p, const Options &o) : ctx(c), g(c.g), P(p), O(o) {}
  Result run();

private:
  bool setup(Result &res);
  void import_tree(uint32_t ni, const NetSpec &ns);
  void rip(Conn &c);
  int route_conn(Conn &c, Searcher &S, const BB &limit);
  bool congested(const Conn &c) const;
  void export_net(uint32_t ni, NetResult &nr);
  size_t timing_update(int it, double &secs);
  bool polish_conn(Conn &c, Searcher &S);
  size_t polish(int it);
  // route_conn modes for polish: 1 = nodes used by other nets are off limits;
  // 2 = a node used by one non-critical net (victim_ok) may be taken at a
  // cost of polish_pen, its users then rerouted in mode 1.
  int strict = 0;
  std::vector<uint32_t> own;      // polish: the net on each used node (valid where occ == 1)
  std::vector<float> net_crit;    // polish: per net, its largest connection criticality
  bool victim_ok(uint32_t v) const {
    if (occ[v] != 1)
      return false;
    uint32_t u = own[v];
    return u != NO_ID && !nets[u].clock && !nets[u].locked && net_crit[u] <= O.polish_victim;
  }
  struct NetSnap {
    uint32_t net;
    std::unordered_map<uint32_t, TreeEnt> tree;
    std::vector<uint32_t> sinks;
  };
  NetSnap snap_net(uint32_t ni) const;
  void restore_net(const NetSnap &s);
  void stamp_own(uint32_t ni) {
    for (auto &e : nets[ni].tree)
      own[e.first] = ni;
  }
  void route_nets(const std::vector<uint32_t> &nets, Searcher &S, const BB &limit, std::vector<uint32_t> &deferred,
                  std::mutex &mu, std::atomic<size_t> &routed);
  bool node_ok_region(const Net &n, uint32_t v) const {
    return n.region < 0 || P.regions[size_t(n.region)].contains(g.x(v), g.y(v));
  }
  float node_cost(uint32_t v, float crit) const {
    // Critical connections see a capped present-congestion factor in the end
    // game, so the non-critical users of a contested node are pushed off it
    // first (docs/timing.md 2).
    float pf = O.timing && crit >= O.pres_crit ? std::min(pres_fac, pres_crit_cap) : pres_fac;
    float cong = ctx.base_cost[g.type(v)] * (1.f + hist[v]) * (1.f + pf * float(occ[v]));
    if (!O.timing)
      return cong;
    if (strict)
      return delay[v] * O.delay_norm + (occ[v] ? O.polish_pen : 0.f);
    return (1.f - crit) * cong + crit * delay[v] * O.delay_norm;
  }

  Context &ctx;
  const Graph &g;
  const Problem &P;
  const Options &O;
  std::vector<Net> nets;
  std::vector<Conn> conns;
  std::vector<uint16_t> occ;    // nets using each node (unlocked nets)
  std::vector<uint8_t> blocked; // used by a locked net
  std::vector<float> hist, delay;
  std::vector<uint8_t> prev_over; // debug: overused in the previous iteration
  std::vector<uint8_t> hot;     // tiles near overused nodes (128 x 128), empty when not in use
  float pres_fac = 0;
  static constexpr int kCells = 32; // claim grid: 4x4-tile cells
  std::vector<uint32_t> claim;
  std::vector<BB> tiles;            // fixed 4x4 split of the die at net-centre quantiles
  uint32_t round_stamp = 0;
  std::unique_ptr<Pool> pool;
  std::vector<std::unique_ptr<Searcher>> searchers;
  std::mutex problems_mu;
  std::vector<std::string> failed_msgs;
  std::vector<uint8_t> dirty;     // per net: tree changed since the last timing update
  std::vector<NetResult> snap;    // per net: the trees given to the timing hook
  bool hook_called = false;
  int cur_iter = 0;
  float pres_crit_cap = 1e30f;
  void clear_force() {
    for (Conn &c : conns)
      c.force = false;
  }
};

void Router::import_tree(uint32_t ni, const NetSpec &ns) {
  // Starting route for an unlocked net: keep the edges that exist in the
  // graph, from the roots down, then credit each sink it reaches.
  Net &n = nets[ni];
  std::unordered_map<uint32_t, uint32_t> par;
  for (auto &e : ns.tree) {
    uint32_t v = g.id(e.first);
    if (v == NO_ID)
      continue;
    uint32_t p = e.second ? g.id(e.second) : NO_ID;
    par[v] = p;
  }
  // Add nodes whose chain to a root is complete and real.
  std::vector<uint32_t> order;
  for (auto &e : ns.tree) {
    uint32_t v = g.id(e.first);
    if (v == NO_ID || n.tree.count(v))
      continue;
    std::vector<uint32_t> chain;
    uint32_t x = v;
    bool ok = false;
    while (true) {
      if (n.tree.count(x)) {
        ok = true;
        break;
      }
      auto it = par.find(x);
      if (it == par.end() || it->second == NO_ID || blocked[x])
        break;
      bool edge = false;
      for (const uint32_t *q = g.fi_begin(x); q != g.fi_end(x); q++)
        edge |= *q == it->second;
      if (!edge || !node_ok_region(n, x))
        break;
      chain.push_back(x);
      x = it->second;
      if (chain.size() > 100000)
        break;
    }
    if (!ok)
      continue;
    for (size_t k = chain.size(); k-- > 0;) {
      uint32_t c = chain[k], p = par[c];
      n.tree[c] = {p, 0, n.tree[p].delay + delay[c]};
      occ[c]++;
    }
  }
  for (uint32_t ci : n.conns) {
    Conn &c = conns[ci];
    for (uint32_t t : c.cands) {
      auto it = n.tree.find(t);
      if (it == n.tree.end() || it->second.ref > 0)
        continue;
      c.sink = t;
      for (uint32_t x = t; x != NO_ID; x = n.tree[x].parent)
        n.tree[x].ref++;
      break;
    }
  }
  // Drop what no sink uses.
  for (auto it = n.tree.begin(); it != n.tree.end();) {
    if (it->second.ref == 0 && it->second.parent != NO_ID) {
      occ[it->first]--;
      it = n.tree.erase(it);
    } else
      ++it;
  }
}

bool Router::setup(Result &res) {
  size_t N = g.size();
  occ.assign(N, 0);
  blocked.assign(N, 0);
  hist.assign(N, 0);
  delay.resize(N);
  for (uint32_t i = 0; i < N; i++)
    delay[i] = ctx.delay->node_delay_ps(g, i);
  nets.resize(P.nets.size());
  bool ok = true;
  auto err = [&](const std::string &m) {
    if (res.problems.size() < 200)
      res.problems.push_back(m);
    ok = false;
  };
  // Locked nets first: their nodes are off limits to everyone else.
  for (size_t i = 0; i < P.nets.size(); i++) {
    const NetSpec &ns = P.nets[i];
    if (!ns.locked)
      continue;
    nets[i].locked = true;
    for (auto &e : ns.tree) {
      uint32_t v = g.id(e.first);
      if (v == NO_ID) {
        err("net " + ns.name + ": no routing node " + rnode_name(e.first));
        continue;
      }
      if (blocked[v])
        err("node " + rnode_name(e.first) + " is in two locked nets (" + ns.name + ")");
      blocked[v] = 1;
    }
  }
  for (size_t i = 0; i < P.nets.size(); i++) {
    const NetSpec &ns = P.nets[i];
    Net &n = nets[i];
    n.clock = ns.clock;
    n.region = ns.region;
    if (ns.region >= 0) {
      BB rb = kEmpty;
      for (const Rect &r : P.regions[size_t(ns.region)].rects)
        rb.add(r.x0, r.y0), rb.add(r.x1, r.y1);
      n.region_bb = rb;
    }
    if (ns.locked)
      continue;
    BB core = kEmpty;
    for (rnode_t r : ns.roots) {
      uint32_t v = g.id(r);
      if (v == NO_ID) {
        err("net " + ns.name + ": no routing node " + rnode_name(r));
        continue;
      }
      if (n.tree.count(v))
        continue;
      if (blocked[v] || occ[v])
        err("net " + ns.name + ": source " + rnode_name(r) + " is used by another net");
      n.roots.push_back(v);
      n.tree[v] = {NO_ID, 0, 0};
      occ[v]++;
      core.add(g.x(v), g.y(v));
    }
    if (n.roots.empty() && !ns.sinks.empty())
      err("net " + ns.name + ": no source node");
    for (size_t k = 0; k < ns.sinks.size(); k++) {
      Conn c;
      c.net = uint32_t(i);
      c.idx = uint32_t(k);
      c.crit = O.timing ? std::clamp(ns.sinks[k].crit, 0.f, 1.f) : 0.f;
      BB cb = core;
      for (rnode_t r : ns.sinks[k].cands) {
        uint32_t v = g.id(r);
        if (v == NO_ID) {
          err("net " + ns.name + ": no routing node " + rnode_name(r));
          continue;
        }
        if (blocked[v])
          continue; // taken by a locked net: not a choice
        c.cands.push_back(v);
        cb.add(g.x(v), g.y(v));
      }
      if (c.cands.empty()) {
        err("net " + ns.name + ": sink " + std::to_string(k) + " has no usable node");
        continue;
      }
      // A sink that is also a root needs no routing, but keep it simple: skip.
      c.core = cb;
      c.margin = O.bb_margin;
      c.bb = ns.clock ? kAll : cb.grow(c.margin).clip(n.region_bb);
      n.bb.add(c.bb.x0, c.bb.y0), n.bb.add(c.bb.x1, c.bb.y1);
      n.conns.push_back(uint32_t(conns.size()));
      conns.push_back(std::move(c));
    }
  }
  if (!ok)
    return false;
  for (size_t i = 0; i < P.nets.size(); i++)
    if (!P.nets[i].locked && !P.nets[i].tree.empty())
      import_tree(uint32_t(i), P.nets[i]);
  return true;
}

void Router::rip(Conn &c) {
  if (c.sink == NO_ID)
    return;
  Net &n = nets[c.net];
  uint32_t v = c.sink;
  while (v != NO_ID) {
    auto it = n.tree.find(v);
    TreeEnt &e = it->second;
    uint32_t p = e.parent;
    if (--e.ref <= 0 && p != NO_ID) {
      occ[v]--;
      n.tree.erase(it);
    }
    v = p;
  }
  c.sink = NO_ID;
}

bool Router::congested(const Conn &c) const {
  if (c.sink == NO_ID || c.force)
    return true;
  const Net &n = nets[c.net];
  // Critical connections are not ripped up for being near congestion, only
  // for using an overused node: rerouted at high present cost they come back
  // on detours (8703173: -6.2 -> -16.8 ns in 8 iterations).
  bool hot_ok = !hot.empty() && !(O.timing && c.crit >= O.hot_crit);
  if (hot_ok && O.hot_frac < 1.f) {
    // Deterministic subset: a hash of the connection and the iteration.
    uint64_t h = (uint64_t(&c - conns.data()) + 1) * 0x9E3779B97F4A7C15ull ^ (uint64_t(cur_iter) * 0xC2B2AE3D27D4EB4Full);
    h ^= h >> 29;
    hot_ok = double(h % 1000000) < O.hot_frac * 1e6;
  }
  for (uint32_t v = c.sink; v != NO_ID; v = n.tree.at(v).parent)
    if (occ[v] > 1 || (hot_ok && hot[size_t(g.x(v)) * 128 + size_t(g.y(v))]))
      return true;
  return false;
}

// 1 routed, 0 no path within the box.
int Router::route_conn(Conn &c, Searcher &S, const BB &limit) {
  Net &n = nets[c.net];
  S.next();
  // Big trees (clock nets, wide fanout) are not flagged node by node: the
  // search starts from the tree nodes nearest the sink and any other tree
  // node it reaches becomes a start too (looked up in the tree map).
  const bool big = n.tree.size() > size_t(O.big_tree);
  auto in_tree = [&](uint32_t v) { return big ? n.tree.count(v) != 0 : (S.flags(v) & F_TREE) != 0; };
  if (!big)
    for (auto &e : n.tree)
      S.set_flag(e.first, F_TREE);
  int ntarg = 0;
  for (uint32_t t : c.cands) {
    if (in_tree(t)) {
      // D3 (docs/tiles.md 3): a node sink with one candidate that is not a
      // block input (a tile's boundary pin) that the net's tree already
      // passes through is reached; count it like a routed path so rip-up
      // stays consistent.
      if (c.cands.size() == 1 && !g.is_leaf(t)) {
        for (uint32_t x = t; x != NO_ID;) {
          TreeEnt &te = n.tree[x];
          te.ref++;
          x = te.parent;
        }
        c.sink = t;
        return 1;
      }
      continue; // taken by another sink of this net
    }
    S.set_flag(t, F_TARGET);
    for (const uint32_t *q = g.fi_begin(t); q != g.fi_end(t); q++)
      S.set_flag(*q, F_SRC);
    ntarg++;
  }
  if (!ntarg)
    return 0;
  uint32_t t0 = c.cands[0];
  int tx = g.x(t0), ty = g.y(t0);
  bool use_la = g.type(t0) == CV::GOUT;
  const bool la_d = O.timing && !ctx.la_delay.empty();
  float hk = O.astar_fac * (O.timing ? (la_d ? 1.f - c.crit : (1.f - c.crit) + c.crit * 0.5f) : 1.f);
  float hd = la_d ? O.astar_fac * c.crit * O.delay_norm : 0.f;
  BB bb = c.bb.clip(limit);
  auto h = [&](uint32_t v) -> float {
    // Other targets (TCLK, node sinks): a weak Manhattan estimate; clock
    // lines span 10-15 tiles per node, so 0.1 per tile stays low.
    if (!use_la)
      return O.other_h * float(std::abs(tx - g.x(v)) + std::abs(ty - g.y(v)));
    int dx = tx - g.x(v), dy = ty - g.y(v);
    if (la_d) {
      const Context::LA2 &e = ctx.h2(g.type(v), dx, dy);
      return hk * e.c + hd * e.d;
    }
    return hk * ctx.la.h(g.type(v), dx, dy);
  };
  auto &H = S.heap;
  H.clear();
  float dw = O.timing ? c.crit * O.delay_norm : 0.f;
  auto seed = [&](uint32_t v, float g0) {
    auto &s = S.s[v];
    if (s.vis == S.cur && s.g <= g0)
      return false;
    s.vis = S.cur;
    s.g = g0;
    s.from = NO_ID;
    H.push_back({g0 + h(v), g0, v});
    return true;
  };
  if (!big) {
    for (auto &e : n.tree) {
      uint32_t v = e.first;
      if (e.second.parent != NO_ID && !bb.has(g.x(v), g.y(v)))
        continue;
      if (g.is_leaf(v))
        continue;
      seed(v, dw * e.second.delay);
    }
  } else {
    BB cb = kEmpty;
    for (uint32_t t : c.cands)
      cb.add(g.x(t), g.y(t));
    auto cheb = [&](uint32_t v) {
      int x = g.x(v), y = g.y(v);
      return std::max({cb.x0 - x, x - cb.x1, cb.y0 - y, y - cb.y1, 0});
    };
    int dmin = 1 << 20;
    for (uint32_t v : n.tlist)
      if (!g.is_leaf(v))
        dmin = std::min(dmin, cheb(v));
    // A critical connection may branch off anywhere in its box where the
    // tree is early enough (timing-driven); others near the sink.
    const bool wide = O.timing && c.crit >= 0.5f;
    for (uint32_t v : n.tlist)
      if (!g.is_leaf(v) && (cheb(v) <= dmin + 2 || (wide && bb.has(g.x(v), g.y(v)))))
        seed(v, dw * n.tree[v].delay);
    for (uint32_t r : n.roots)
      seed(r, 0);
  }
  std::make_heap(H.begin(), H.end());
  long expanded = 0;
  uint32_t found = NO_ID;
  const bool timing = O.timing;
  auto relax = [&](uint32_t u, float gu, uint32_t v) {
    float gv = gu + node_cost(v, timing ? c.crit : 0.f);
    auto &s = S.s[v];
    if (s.vis == S.cur && s.g <= gv)
      return;
    s.vis = S.cur;
    s.g = gv;
    s.from = u;
    H.push_back({gv + h(v), gv, v});
    std::push_heap(H.begin(), H.end());
  };
  while (!H.empty()) {
    std::pop_heap(H.begin(), H.end());
    Searcher::QE e = H.back();
    H.pop_back();
    uint32_t u = e.k;
    if (e.g > S.s[u].g)
      continue;
    uint32_t fl = S.flags(u);
    if (fl & F_TARGET) {
      found = u;
      break;
    }
    if (++expanded > O.max_expand)
      break;
    if (fl & F_SRC)
      for (const uint32_t *q = g.fo_leaf(u); q != g.fo_end(u); q++)
        if ((S.flags(*q) & F_TARGET) && !(strict && occ[*q]))
          relax(u, e.g, *q);
    for (const uint32_t *q = g.fo_begin(u); q != g.fo_leaf(u); q++) {
      uint32_t v = *q;
      if (blocked[v] || (strict && occ[v] && (strict == 1 || !victim_ok(v))))
        continue;
      uint32_t fv = S.flags(v);
      if (fv & F_TREE)
        continue;
      if (!(fv & F_TARGET) && (!bb.has(g.x(v), g.y(v)) || !node_ok_region(n, v)))
        continue;
      if (big) {
        auto it = n.tree.find(v);
        if (it != n.tree.end()) {
          if (seed(v, dw * it->second.delay))
            std::push_heap(H.begin(), H.end());
          continue;
        }
      }
      relax(u, e.g, v);
    }
  }
  if (found == NO_ID)
    return 0;
  // Path back to the tree.
  std::vector<uint32_t> path;
  uint32_t v = found;
  while (S.s[v].from != NO_ID && !in_tree(v)) {
    path.push_back(v);
    v = S.s[v].from;
  }
  uint32_t up = v;
  for (size_t k = path.size(); k-- > 0;) {
    uint32_t w = path[k];
    n.tree[w] = {up, 0, n.tree[up].delay + delay[w]};
    n.tlist.push_back(w);
    occ[w]++;
    up = w;
  }
  for (uint32_t x = found; x != NO_ID;) {
    TreeEnt &te = n.tree[x];
    te.ref++;
    x = te.parent;
  }
  c.sink = found;
  c.force = false;
  return 1;
}

void Router::route_nets(const std::vector<uint32_t> &list, Searcher &S, const BB &limit,
                        std::vector<uint32_t> &deferred, std::mutex &mu, std::atomic<size_t> &routed) {
  std::vector<uint32_t> todo;
  size_t nrouted = 0;
  const bool debug = getenv("QCV_ROUTE_DEBUG") != nullptr;
  for (uint32_t ni : list) {
    Net &n = nets[ni];
    Timer tn;
    todo.clear();
    for (uint32_t ci : n.conns)
      if (conns[ci].sink == NO_ID || congested(conns[ci]))
        todo.push_back(ci);
    for (uint32_t ci : todo)
      rip(conns[ci]);
    if (!todo.empty())
      dirty[ni] = 1;
    n.tlist.clear();
    for (auto &e : n.tree)
      n.tlist.push_back(e.first);
    // Most critical first, then nearest first (grows the tree like Prim).
    auto dist = [&](uint32_t ci) {
      const Conn &c = conns[ci];
      return std::abs((c.core.x1 - c.core.x0)) + std::abs(c.core.y1 - c.core.y0);
    };
    std::sort(todo.begin(), todo.end(), [&](uint32_t a, uint32_t b) {
      if (conns[a].crit != conns[b].crit)
        return conns[a].crit > conns[b].crit;
      int da = dist(a), db = dist(b);
      return da != db ? da < db : a < b;
    });
    for (uint32_t ci : todo) {
      Conn &c = conns[ci];
      int r = route_conn(c, S, limit);
      for (int tries = 0; !r && tries < 3; tries++) {
        BB nb = c.core.grow(c.margin * 2 + 2).clip(n.region_bb).clip(limit);
        if (nb.inside(c.bb) && c.bb.inside(nb))
          break; // cannot grow inside this partition
        c.margin = c.margin * 2 + 2;
        c.bb = nb;
        n.bb.add(nb.x0, nb.y0), n.bb.add(nb.x1, nb.y1);
        r = route_conn(c, S, limit);
      }
      if (r)
        nrouted++;
      else {
        std::lock_guard<std::mutex> lk(mu);
        deferred.push_back(ci);
      }
    }
    if (debug && tn.secs() > 0.05)
      printf("route: debug:     net %s: %zu conns routed in %.2f s, tree %zu\n", P.nets[ni].name.c_str(), todo.size(),
             tn.secs(), n.tree.size());
  }
  routed += nrouted;
}

void Router::export_net(uint32_t i, NetResult &nr) {
  nr.tree.clear();
  const NetSpec &ns = P.nets[i];
  if (ns.locked) {
    nr.tree = ns.tree;
    nr.sink_nodes.clear();
    return;
  }
  Net &n = nets[i];
  std::unordered_map<uint32_t, std::vector<uint32_t>> kids;
  for (auto &e : n.tree)
    if (e.second.parent != NO_ID)
      kids[e.second.parent].push_back(e.first);
  std::vector<uint32_t> st;
  for (uint32_t r : n.roots) {
    st.push_back(r);
    while (!st.empty()) {
      uint32_t v = st.back();
      st.pop_back();
      uint32_t p = n.tree[v].parent;
      nr.tree.push_back({g.rnode(v), p == NO_ID ? 0 : g.rnode(p)});
      auto it = kids.find(v);
      if (it != kids.end()) {
        std::sort(it->second.begin(), it->second.end(), std::greater<uint32_t>());
        for (uint32_t k : it->second)
          st.push_back(k);
      }
    }
  }
  nr.sink_nodes.assign(ns.sinks.size(), 0);
  for (uint32_t ci : n.conns)
    if (conns[ci].sink != NO_ID)
      nr.sink_nodes[conns[ci].idx] = g.rnode(conns[ci].sink);
}

// Exports the trees that changed, asks the hook for criticalities, and marks
// critical connections whose routed delay is well above the delay lookahead's
// estimate for rerouting. Returns the number marked.
size_t Router::timing_update(int it, double &secs) {
  Timer t;
  std::vector<uint32_t> changed;
  if (snap.size() != nets.size())
    snap.resize(nets.size());
  for (uint32_t i = 0; i < nets.size(); i++)
    if (!hook_called || dirty[i]) {
      export_net(i, snap[i]);
      changed.push_back(i);
      dirty[i] = 0;
    }
  hook_called = true;
  std::vector<std::vector<float>> crit;
  size_t marked = 0;
  if (O.hook->update(it, snap, changed, crit)) {
    for (Conn &c : conns) {
      if (c.net >= crit.size() || c.idx >= crit[c.net].size())
        continue;
      c.crit = std::min(it > O.timing_dense ? O.crit_max_tail : O.crit_max, std::max(0.f, crit[c.net][c.idx]));
      if (it == 0 || c.sink == NO_ID || c.crit < O.crit_reroute || ctx.la_delay.empty() || g.type(c.sink) != CV::GOUT)
        continue;
      const Net &n = nets[c.net];
      auto ts = n.tree.find(c.sink);
      if (ts == n.tree.end())
        continue;
      float best = INFINITY;
      for (uint32_t r : n.roots)
        best = std::min(best, ctx.la_delay.h(g.type(r), g.x(c.sink) - g.x(r), g.y(c.sink) - g.y(r)));
      if (ts->second.delay > O.slack_reroute * best + 100.f) {
        c.force = true;
        marked++;
      }
    }
  }
  secs = t.secs();
  return marked;
}

Router::NetSnap Router::snap_net(uint32_t ni) const {
  NetSnap s;
  s.net = ni;
  s.tree = nets[ni].tree;
  for (uint32_t ci : nets[ni].conns)
    s.sinks.push_back(conns[ci].sink);
  return s;
}

void Router::restore_net(const NetSnap &s) {
  Net &n = nets[s.net];
  for (auto &e : n.tree)
    if (e.second.parent != NO_ID)
      occ[e.first]--;
  n.tree = s.tree;
  for (auto &e : n.tree)
    if (e.second.parent != NO_ID) {
      occ[e.first]++;
      own[e.first] = s.net;
    }
  for (size_t k = 0; k < n.conns.size(); k++) {
    conns[n.conns[k]].sink = s.sinks[k];
    conns[n.conns[k]].force = false;
  }
}

// One critical connection, rerouted by delay (crit 1): on free nodes, or
// (mode 2) also through nodes of one non-critical net each, whose
// connections through them are then rerouted on free nodes. Kept if the
// connection's delay from the root falls by at least 50 ps and every
// displaced connection found a free path; otherwise every net involved is
// put back exactly. The routing stays legal either way.
bool Router::polish_conn(Conn &c, Searcher &S) {
  Net &n = nets[c.net];
  if (c.sink == NO_ID)
    return false;
  float old_d = n.tree.at(c.sink).delay;
  std::vector<NetSnap> snaps;
  snaps.push_back(snap_net(c.net));
  auto undo = [&]() {
    // Newest state off first (every net involved), then the snapshots back.
    for (auto it = snaps.rbegin(); it != snaps.rend(); ++it) {
      Net &m = nets[it->net];
      for (auto &e : m.tree)
        if (e.second.parent != NO_ID)
          occ[e.first]--;
      m.tree.clear();
    }
    for (auto it = snaps.rbegin(); it != snaps.rend(); ++it) {
      Net &m = nets[it->net];
      for (auto &e : it->tree)
        if (e.second.parent != NO_ID)
          occ[e.first]++;
      m.tree = it->tree;
      for (size_t k = 0; k < m.conns.size(); k++) {
        conns[m.conns[k]].sink = it->sinks[k];
        conns[m.conns[k]].force = false;
      }
      for (auto &e : m.tree)
        own[e.first] = it->net;
    }
  };
  for (int mode = 1; mode <= 2; mode++) {
    rip(c);
    n.tlist.clear();
    for (auto &e : n.tree)
      n.tlist.push_back(e.first);
    float crit0 = c.crit;
    c.crit = 1.f;
    strict = mode;
    int r = route_conn(c, S, kAll);
    strict = 0;
    c.crit = crit0;
    if (!r || c.sink == NO_ID || n.tree.at(c.sink).delay >= old_d - 50.f) {
      undo();
      snaps.resize(1);
      continue;
    }
    if (mode == 1) {
      stamp_own(c.net);
      return true;
    }
    // Mode 2: the nodes of the new path that another net also uses.
    std::vector<uint32_t> taken;
    for (uint32_t v = c.sink; v != NO_ID; v = n.tree.at(v).parent)
      if (occ[v] > 1)
        taken.push_back(v);
    std::vector<uint32_t> victims; // connections to reroute
    for (uint32_t v : taken) {
      uint32_t u = own[v];
      bool have = false;
      for (const NetSnap &sn : snaps)
        have |= sn.net == u;
      if (!have)
        snaps.push_back(snap_net(u));
      for (uint32_t ci : nets[u].conns) {
        const Conn &x = conns[ci];
        if (x.sink == NO_ID)
          continue;
        for (uint32_t w = x.sink; w != NO_ID; w = nets[u].tree.at(w).parent)
          if (w == v) {
            victims.push_back(ci);
            break;
          }
      }
    }
    std::sort(victims.begin(), victims.end());
    victims.erase(std::unique(victims.begin(), victims.end()), victims.end());
    // A displaced connection may get slower by at most polish_budget *
    // (1 - sqrt(crit)) ps (router delays): criticality 0.5 -> 0.29 of the
    // budget, 0.8 -> 0.11, so the less slack it has the less it may lose.
    std::vector<float> vmax(victims.size());
    for (size_t k = 0; k < victims.size(); k++) {
      const Conn &x = conns[victims[k]];
      vmax[k] = nets[x.net].tree.at(x.sink).delay + O.polish_budget * (1.f - std::sqrt(std::max(0.f, x.crit)));
    }
    for (uint32_t ci : victims)
      rip(conns[ci]);
    bool ok = true;
    for (uint32_t v : taken)
      ok &= occ[v] == 1;
    for (size_t k = 0; k < victims.size() && ok; k++) {
      Conn &x = conns[victims[k]];
      Net &m = nets[x.net];
      m.tlist.clear();
      for (auto &e : m.tree)
        m.tlist.push_back(e.first);
      strict = 1;
      ok = route_conn(x, S, kAll) != 0 && m.tree.at(x.sink).delay <= vmax[k];
      strict = 0;
    }
    if (ok) {
      for (const NetSnap &sn : snaps) {
        stamp_own(sn.net);
        dirty[sn.net] = 1;
      }
      return true;
    }
    undo();
    snaps.resize(1);
  }
  return false;
}

// Rounds of polish_conn on the critical connections that are well above
// their delay lookahead (timing_update's test), worst first, serially (so
// the result does not depend on threads). A new timing analysis before each
// round after the first. Returns the connections improved.
size_t Router::polish(int it) {
  size_t total = 0;
  own.assign(g.size(), NO_ID);
  for (uint32_t ni = 0; ni < nets.size(); ni++)
    if (!nets[ni].locked)
      stamp_own(ni);
  for (int round = 0; round < O.polish_rounds; round++) {
    Timer t;
    double tsecs = 0;
    if (round > 0) {
      timing_update(it + round, tsecs);
      clear_force();
    }
    net_crit.assign(nets.size(), 0.f);
    for (const Conn &c : conns)
      net_crit[c.net] = std::max(net_crit[c.net], c.crit);
    std::vector<uint32_t> cand;
    for (uint32_t ci = 0; ci < conns.size(); ci++) {
      Conn &c = conns[ci];
      if (c.sink == NO_ID || c.crit < O.polish_crit || g.type(c.sink) != CV::GOUT || nets[c.net].clock)
        continue;
      const Net &n = nets[c.net];
      float best = INFINITY;
      for (uint32_t r : n.roots)
        best = std::min(best, ctx.la_delay.h(g.type(r), g.x(c.sink) - g.x(r), g.y(c.sink) - g.y(r)));
      if (n.tree.at(c.sink).delay > O.slack_reroute * best + 100.f)
        cand.push_back(ci);
    }
    std::stable_sort(cand.begin(), cand.end(), [&](uint32_t a, uint32_t b) { return conns[a].crit > conns[b].crit; });
    size_t better = 0;
    for (uint32_t ci : cand)
      if (polish_conn(conns[ci], *searchers[0])) {
        better++;
        dirty[conns[ci].net] = 1;
      }
    total += better;
    if (O.verbose) {
      printf("route: polish %d: %zu critical connections above their delay estimate, %zu rerouted faster "
             "(%.2f s, timing %.2f s)\n", round + 1, cand.size(), better, t.secs(), tsecs);
      fflush(stdout);
    }
    if (!better)
      break;
  }
  return total;
}

Result Router::run() {
  Timer total;
  Result res;
  res.nets.resize(P.nets.size());
  if (!setup(res)) {
    res.secs = total.secs();
    return res;
  }
  res.connections = conns.size();
  int nthreads = std::max(1, O.threads);
  pool = std::make_unique<Pool>(nthreads);
  claim.assign(size_t(kCells) * kCells, 0);
  {
    // 4 columns at x quantiles of the net centres, each cut into 4 rows at y quantiles.
    std::vector<std::pair<int, int>> c;
    for (const Net &n : nets)
      if (!n.locked && !n.conns.empty())
        c.push_back({(n.bb.x0 + n.bb.x1) / 2, (n.bb.y0 + n.bb.y1) / 2});
    const int K = 4;
    if (c.size() >= 64) {
      std::sort(c.begin(), c.end());
      int x_lo = 0;
      for (int i = 0; i < K; i++) {
        size_t e = (i + 1) * c.size() / K;
        int x_hi = i == K - 1 ? 127 : c[e - 1].first;
        if (x_hi < x_lo)
          continue;
        std::vector<int> ys;
        for (auto &p : c)
          if (p.first >= x_lo && p.first <= x_hi)
            ys.push_back(p.second);
        std::sort(ys.begin(), ys.end());
        int y_lo = 0;
        for (int j = 0; j < K && !ys.empty(); j++) {
          int y_hi = j == K - 1 ? 127 : ys[(j + 1) * ys.size() / K - 1];
          if (y_hi >= y_lo)
            tiles.push_back({x_lo, y_lo, x_hi, y_hi});
          y_lo = std::max(y_lo, y_hi + 1);
        }
        x_lo = x_hi + 1;
      }
    }
  }
  for (int i = 0; i < nthreads; i++)
    searchers.push_back(std::make_unique<Searcher>(g.size()));
  size_t locked_nodes = 0;
  for (uint8_t b : blocked)
    locked_nodes += b;

  dirty.assign(nets.size(), 1);
  pres_fac = O.pres_fac0;
  const bool use_hook = O.timing && O.hook;
  size_t forced = 0;
  double tsecs = 0;
  if (use_hook) {
    timing_update(0, tsecs);
    if (O.verbose)
      printf("route: timing update before iteration 1: %.2f s\n", tsecs);
  }
  bool hot_on = false;
  int legal_rounds = 0;
  size_t prev_over_count = 0;
  if (O.verbose)
    printf("route: %zu nets (%zu locked), %zu connections, %d threads\n", nets.size(),
           size_t(std::count_if(nets.begin(), nets.end(), [](const Net &n) { return n.locked; })), conns.size(),
           nthreads);
  bool success = false;
  for (int it = 1; it <= O.max_iters; it++) {
    Timer ti;
    cur_iter = it;
    // Nets with something to do, biggest first.
    std::vector<uint32_t> work;
    for (uint32_t ni = 0; ni < nets.size(); ni++) {
      Net &n = nets[ni];
      if (n.locked || n.conns.empty())
        continue;
      bool w = false;
      for (uint32_t ci : n.conns) {
        Conn &c = conns[ci];
        if (c.sink != NO_ID && !congested(c))
          continue;
        w = true;
        // Rerouted for congestion: widen its box by a tile each time.
        // In the end game (a handful of overused nodes left) boxes may keep
        // growing: a few connections must detour further than the margin
        // limit allows (8703173: two TD nodes stuck for 300 iterations).
        int mmax = prev_over_count > 0 && prev_over_count <= 20 ? std::max(O.bb_margin_max, 30) : O.bb_margin_max;
        if (c.sink != NO_ID && !c.force && c.margin < mmax && !n.clock) {
          c.margin++;
          c.bb = c.core.grow(c.margin).clip(n.region_bb);
          n.bb.add(c.bb.x0, c.bb.y0), n.bb.add(c.bb.x1, c.bb.y1);
        }
      }
      if (w)
        work.push_back(ni);
    }
    // Big boxes first (by size class), and within a class spread over the
    // die (bit-reversed Morton code of the box centre), so that a short
    // window of the list holds many nets with disjoint boxes.
    auto key = [&](uint32_t ni) {
      const BB &b = nets[ni].bb;
      uint32_t area = uint32_t(b.x1 - b.x0 + 1) * uint32_t(b.y1 - b.y0 + 1);
      uint32_t cls = 31 - uint32_t(__builtin_clz(area | 1));
      uint32_t cx = uint32_t((b.x0 + b.x1) / 2), cy = uint32_t((b.y0 + b.y1) / 2), m = 0;
      for (int k = 0; k < 7; k++)
        m |= ((cx >> k) & 1) << (2 * k) | ((cy >> k) & 1) << (2 * k + 1);
      uint32_t r = 0;
      for (int k = 0; k < 14; k++)
        r |= ((m >> k) & 1) << (13 - k);
      return (uint64_t(31 - cls) << 40) | (uint64_t(r) << 20) | ni;
    };
    std::sort(work.begin(), work.end(), [&](uint32_t a, uint32_t b) { return key(a) < key(b); });
    // Nets whose box lies inside one of the fixed tiles are routed per tile,
    // one task per tile, after the rest.
    std::vector<std::vector<uint32_t>> in_tile(tiles.size());
    {
      std::vector<uint32_t> straddle;
      for (uint32_t ni : work) {
        int k = -1;
        for (size_t t = 0; t < tiles.size() && k < 0; t++)
          if (nets[ni].bb.inside(tiles[t]))
            k = int(t);
        (k < 0 ? straddle : in_tile[size_t(k)]).push_back(ni);
      }
      work.swap(straddle);
    }
    std::atomic<size_t> routed{0};
    const bool debug = getenv("QCV_ROUTE_DEBUG") != nullptr;
    std::vector<uint32_t> deferred;
    std::mutex mu;
    // Rounds: take nets in order whose boxes (on a grid of 4x4-tile cells)
    // overlap no box already taken this round, route those in parallel,
    // repeat with the rest. Nets of one round touch disjoint nodes (a search
    // stays inside its net's box), so the result does not depend on thread
    // timing. A net that cannot get a slot keeps its place for the next round.
    Timer tr;
    size_t rounds = 0;
    std::vector<size_t> batch_hist(17, 0);
    std::vector<uint32_t> batch, rest;
    while (!work.empty()) {
      rounds++;
      round_stamp++;
      batch.clear();
      rest.clear();
      size_t cells_free = size_t(kCells) * kCells;
      // Scan a bounded window of the list per round: enough nets to keep the
      // threads busy, without rescanning the whole list every round.
      const size_t want = size_t(nthreads) * 32, window = size_t(nthreads) * 256;
      size_t scanned = 0;
      for (uint32_t ni : work) {
        if (batch.size() >= want || scanned++ >= window) {
          rest.push_back(ni);
          continue;
        }
        const BB &b = nets[ni].bb;
        int cx0 = b.x0 / 4, cy0 = b.y0 / 4, cx1 = b.x1 / 4, cy1 = b.y1 / 4;
        bool ok = cells_free > 0;
        for (int cx = cx0; ok && cx <= cx1; cx++)
          for (int cy = cy0; ok && cy <= cy1; cy++)
            ok = claim[size_t(cx) * kCells + size_t(cy)] != round_stamp;
        if (!ok) {
          rest.push_back(ni);
          continue;
        }
        for (int cx = cx0; cx <= cx1; cx++)
          for (int cy = cy0; cy <= cy1; cy++)
            claim[size_t(cx) * kCells + size_t(cy)] = round_stamp;
        cells_free -= size_t(cx1 - cx0 + 1) * size_t(cy1 - cy0 + 1);
        batch.push_back(ni);
      }
      batch_hist[std::min<size_t>(batch.size(), 16)]++;
      pool->run(batch.size(), [&](int t, size_t j) {
        uint32_t ni = batch[j];
        BB lim = nets[ni].bb;
        route_nets({ni}, *searchers[size_t(t)], lim, deferred, mu, routed);
      });
      work.swap(rest);
    }
    double t_rounds = tr.secs();
    pool->run(tiles.size(), [&](int t, size_t k) {
      route_nets(in_tile[k], *searchers[size_t(t)], tiles[k], deferred, mu, routed);
    });
    if (debug)
    {
      size_t nt = 0;
      for (auto &l : in_tile)
        nt += l.size();
      printf("route: debug:   %zu nets in tiles, %.2f s; %zu rounds, %.2f s; batch sizes:", nt, tr.secs() - t_rounds,
             rounds, t_rounds);
      for (size_t k = 0; k <= 16; k++)
        printf(" %zu:%zu", k, batch_hist[k]);
      printf("\n");
    }
    // Connections that found no path inside their partition: whole die, serially.
    std::sort(deferred.begin(), deferred.end());
    size_t unrouted = 0;
    for (uint32_t ci : deferred) {
      Conn &c = conns[ci];
      Net &n = nets[c.net];
      c.bb = kAll.clip(n.region_bb);
      c.margin = 128;
      n.bb.add(c.bb.x0, c.bb.y0), n.bb.add(c.bb.x1, c.bb.y1);
      dirty[c.net] = 1;
      if (route_conn(c, *searchers[0], kAll))
        routed++;
      else
        unrouted++;
    }
    size_t over = 0, used = locked_nodes, same = 0;
    if (debug && prev_over.empty())
      prev_over.resize(g.size());
    for (uint32_t v = 0; v < g.size(); v++) {
      if (!prev_over.empty()) {
        same += occ[v] > 1 && prev_over[v];
        prev_over[v] = occ[v] > 1;
      }
      if (occ[v] > 1) {
        over++;
        hist[v] += O.hist_fac * float(occ[v] - 1);
      }
      used += occ[v] ? 1 : 0;
    }
    IterStat ist{it, routed.load(), over, used, unrouted, 0, pres_fac};
    ist.timing_rerouted = forced;
    // Timing feedback: after every timing_every-th iteration, and once more
    // whenever the routing is legal (critical connections far above their
    // best delay are then rerouted, up to 3 such rounds).
    bool legal = over == 0 && unrouted == 0;
    forced = 0;
    tsecs = 0;
    bool due = it <= O.timing_dense || it % std::max(1, O.timing_every) == 0;
    if (use_hook && ((due && it <= O.timing_until) || legal)) {
      forced = timing_update(it, tsecs);
      // With the capped present cost for critical connections (node_cost)
      // they may be rerouted in the end game too; once legal, at most three
      // such rounds.
      // Without force_tail only in the dense phase: later a ripped critical
      // connection comes back on a detour at the high present cost (8703173:
      // -8.3 -> -15.2 ns from three rounds after convergence).
      if ((!O.force_tail && (legal || it > O.timing_dense)) || (legal && ++legal_rounds > 3))
        forced = 0, clear_force();
    }
    ist.timing_secs = tsecs;
    ist.secs = ti.secs();
    res.iters.push_back(ist);
    if (!prev_over.empty())
      printf("route: debug: %zu of the overused nodes were overused in the previous iteration\n", same);
    if (O.verbose) {
      printf("route: iter %3d  routed %8zu  overused %7zu  unrouted %zu  nodes %8zu  pres %.3g  %.2f s", it,
             routed.load(), over, unrouted, used, pres_fac, ist.secs);
      if (use_hook)
        printf("  (timing %.2f s, %zu critical connections to reroute)", tsecs, forced);
      printf("\n");
      fflush(stdout);
    }
    if (legal && forced == 0) {
      success = true;
      break;
    }
    // Hot tiles: around each overused node, so that the settled nets there
    // are ripped up too and renegotiate (not only the ones on the node).
    hot.clear();
    if (O.hot_after < 0 && !hot_on && prev_over_count > 0 &&
        double(over) > (1.0 - double(O.hot_stall)) * double(prev_over_count))
      hot_on = true;
    prev_over_count = over;
    if (O.hot_radius >= 0 && (O.hot_after < 0 ? hot_on : it >= O.hot_after)) {
      hot.assign(128 * 128, 0);
      int R = O.hot_radius;
      for (uint32_t v = 0; v < g.size(); v++)
        if (occ[v] > 1)
          for (int dx = -R; dx <= R; dx++)
            for (int dy = -R; dy <= R; dy++) {
              int x = g.x(v) + dx, y = g.y(v) + dy;
              if (x >= 0 && x < 128 && y >= 0 && y < 128)
                hot[size_t(x) * 128 + size_t(y)] = 1;
            }
    }
    if (use_hook && it == O.timing_dense && O.crit_max_tail < O.crit_max)
      for (Conn &c : conns)
        c.crit = std::min(c.crit, O.crit_max_tail);
    pres_fac = std::min(O.pres_max, pres_fac * O.pres_mult);
    if (use_hook)
      pres_crit_cap = it < O.timing_dense ? 1e30f
                      : (it == O.timing_dense ? O.pres_crit_cap0 : pres_crit_cap * O.pres_crit_growth);
  }

  if (success && use_hook && O.polish_rounds > 0 && !ctx.la_delay.empty())
    polish(cur_iter + 1);

  // Results.
  size_t used = locked_nodes;
  for (uint32_t v = 0; v < g.size(); v++)
    used += occ[v] ? 1 : 0;
  res.nodes_used = used;
  for (size_t i = 0; i < nets.size(); i++)
    export_net(uint32_t(i), res.nets[i]);
  size_t over = 0;
  std::unordered_map<uint32_t, std::vector<uint32_t>> who;
  for (uint32_t v = 0; v < g.size(); v++)
    if (occ[v] > 1)
      over++, who[v];
  res.overused = over;
  for (uint32_t v = 0; v < g.size(); v++)
    if (hist[v] > 0 || occ[v] > 1)
      res.cong.push_back({g.rnode(v), hist[v], uint16_t(occ[v] > 1 ? occ[v] - 1 : 0)});
  if (!success) {
    for (uint32_t ni = 0; ni < nets.size(); ni++)
      for (auto &e : nets[ni].tree) {
        auto it = who.find(e.first);
        if (it != who.end())
          it->second.push_back(ni);
      }
    std::vector<uint32_t> keys;
    for (auto &kv : who)
      keys.push_back(kv.first);
    std::sort(keys.begin(), keys.end());
    {
      // Where the overuse is: per node type, nodes and excess users (F2a).
      std::map<std::string, std::pair<size_t, size_t>> by;
      for (uint32_t v : keys) {
        std::string n = rnode_name(g.rnode(v));
        auto &e = by[n.substr(0, n.find('.'))];
        e.first++;
        e.second += size_t(occ[v] - 1);
      }
      std::string m = "overused by node type (nodes / excess users):";
      for (auto &e : by)
        m += " " + e.first + " " + std::to_string(e.second.first) + "/" + std::to_string(e.second.second);
      res.problems.push_back(m);
      // ... and by tile column x (where in the device).
      std::map<int, size_t> col;
      for (uint32_t v : keys)
        col[int(CV::rn2x(g.rnode(v)))]++;
      m = "overused by tile column (x: nodes):";
      for (auto &e : col)
        m += " " + std::to_string(e.first) + ":" + std::to_string(e.second);
      res.problems.push_back(m);
    }
    for (size_t k = 0; k < keys.size() && int(k) < O.report_max; k++) {
      std::string m = "overused " + rnode_name(g.rnode(keys[k])) + ":";
      for (uint32_t ni : who[keys[k]])
        m += " " + P.nets[ni].name;
      res.problems.push_back(m);
    }
    for (const Conn &c : conns)
      if (c.sink == NO_ID && res.problems.size() < size_t(O.report_max) * 2)
        res.problems.push_back("unrouted: net " + P.nets[c.net].name + " sink " +
                               rnode_name(g.rnode(c.cands[0])));
  }
  res.ok = success;
  res.secs = total.secs();
  return res;
}

} // namespace

Result route(Context &ctx, const Problem &p, const Options &o) {
  Router r(ctx, p, o);
  return r.run();
}

} // namespace qcv::route
