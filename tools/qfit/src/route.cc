#include "route.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <queue>

namespace qfit {

Router::Router(CV &cv_, const PhysNetlist &pn) : cv(cv_) {
  // Dense ids for every wire, then the fanout lists (reverse of the muxes).
  size_t n = 0;
  for (const auto &r : cv.rnodes()) {
    (void)r;
    n++;
  }
  node.reserve(n);
  ids.reserve(n * 2);
  for (const auto &r : cv.rnodes()) {
    ids[r.id()] = node.size();
    node.push_back(r.id());
  }
  std::vector<uint32_t> cnt(n + 1, 0);
  fixed_src.assign(n, -1);
  auto src_id = [&](rnode_t s) {
    auto it = ids.find(s);
    return it == ids.end() ? -1 : it->second;
  };
  for (const auto &r : cv.rnodes()) {
    if (r.pattern() == 0xff)
      continue;
    int d = ids[r.id()];
    if (r.pattern() == 0xfe) {
      int s = src_id(*r.sources().begin());
      if (s >= 0) {
        cnt[s]++;
        fixed_src[d] = s;
      }
      continue;
    }
    for (rnode_t s : r.sources()) {
      int si = src_id(s);
      if (si >= 0)
        cnt[si]++;
    }
  }
  fo_start.assign(n + 1, 0);
  for (size_t i = 0; i < n; i++)
    fo_start[i + 1] = fo_start[i] + cnt[i];
  fo.assign(fo_start[n], 0);
  std::vector<uint32_t> fill(fo_start.begin(), fo_start.end() - 1);
  for (const auto &r : cv.rnodes()) {
    if (r.pattern() == 0xff)
      continue;
    int d = ids[r.id()];
    if (r.pattern() == 0xfe) {
      if (fixed_src[d] >= 0)
        fo[fill[fixed_src[d]]++] = d;
      continue;
    }
    for (rnode_t s : r.sources()) {
      int si = src_id(s);
      if (si >= 0)
        fo[fill[si]++] = d;
    }
  }

  // Ownership and trees of the base nets.
  own.assign(n, -1);
  parent.assign(n, -1);
  nchild.assign(n, 0);
  net_wires.resize(pn.nets.size());
  for (const auto &l : cv.route_all_active_links()) {
    int s = src_id(l.first), d = src_id(l.second);
    if (s < 0 || d < 0)
      continue;
    parent[d] = s;
    nchild[s]++;
  }
  for (size_t i = 0; i < pn.nets.size(); i++)
    for (rnode_t w : pn.nets[i].wires) {
      int k = src_id(w);
      if (k >= 0) {
        own[k] = i;
        net_wires[i].push_back(k);
      }
    }
  nets_base = pn.nets.size();
}

int Router::id(rnode_t r) const {
  auto it = ids.find(r);
  return it == ids.end() ? -1 : it->second;
}

int Router::owner(rnode_t w) const {
  int k = id(w);
  return k < 0 ? -1 : own[k];
}

int Router::new_net(const std::vector<rnode_t> &roots) {
  int net = net_wires.size();
  net_wires.emplace_back();
  for (rnode_t r : roots) {
    int k = id(r);
    if (k < 0) {
      fprintf(stderr, "qfit: no wire %s\n", CV::rn2s(r).c_str());
      exit(2);
    }
    if (own[k] >= 0 && own[k] != net) {
      fprintf(stderr, "qfit: root %s already used by net %d\n", CV::rn2s(r).c_str(), own[k]);
      exit(2);
    }
    own[k] = net;
    net_wires[net].push_back(k);
  }
  return net;
}

void Router::rip_sink(rnode_t t) {
  // Free the sink wire and every wire above it that only led to it. Mistral
  // cannot reset a mux to its default (rnode_unlink is declared but not
  // implemented), so freed wires keep their old setting: still driven by the
  // old net but leading nowhere, until a new route takes one over and
  // rewrites its mux.
  int k = id(t);
  if (k < 0 || own[k] < 0)
    return;
  while (k >= 0 && nchild[k] == 0) {
    int p = parent[k];
    if (p < 0)
      break; // never free a root
    own[k] = -1;
    parent[k] = -1;
    nchild[p]--;
    wires_removed++;
    k = p;
  }
}

// Delay of leaving a wire of this type (nextpnr-mistral delay.cc, worst of
// the rise/fall values, slow 100 C corner), in ps.
static int wire_delay(CV::rnode_type_t t) {
  switch (t) {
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

int Router::path_delay(rnode_t t) const {
  int k = id(t), d = 0;
  for (int guard = 0; k >= 0 && parent[k] >= 0 && guard < 10000; guard++) {
    int p = parent[k];
    d += wire_delay(CV::rn2t(node[p]));
    k = p;
  }
  return d;
}

void Router::protect(int net) {
  if (net >= int(protected_.size()))
    protected_.resize(net + 1, 0);
  protected_[net] = 1;
}

bool Router::route(int net, rnode_t t, std::string *err) { return route_r(net, t, err, 8); }

// A* from every wire of `net` to wire tk. With steal, wires of other
// (unprotected) nets are allowed at a high cost; their sinks are re-routed.
bool Router::search(int net, int tk, bool steal, std::vector<int> &path, int &expanded) {
  int tx = CV::rn2x(node[tk]), ty = CV::rn2y(node[tk]);
  auto h = [&](int k) {
    int dx = abs(int(CV::rn2x(node[k])) - tx), dy = abs(int(CV::rn2y(node[k])) - ty);
    return float(dx + dy) * 0.35f;
  };
  auto is_prot = [&](int n) { return n < int(protected_.size()) && protected_[n]; };
  // Cost of entering wire k, or < 0 when it cannot be used.
  auto cost = [&](int k) -> float {
    int o = own[k];
    if (o < 0) {
      int fs = fixed_src[k];
      if (fs >= 0 && own[fs] >= 0 && own[fs] != net)
        return -1;
      return 1.0f;
    }
    if (o == net)
      return -1;
    if (!steal || is_prot(o) || parent[k] < 0 || fixed_src[k] >= 0)
      return -1;
    // Taking a wire displaces everything below it: cheaper near the leaves.
    return 30.0f + 20.0f * nchild[k];
  };
  struct QE {
    float f;
    float g;
    int k;
    bool operator<(const QE &o) const { return f > o.f; }
  };
  std::priority_queue<QE> q;
  std::unordered_map<int, int> from;
  std::unordered_map<int, float> best;
  from.reserve(1 << 16);
  for (int k : net_wires[net]) {
    if (own[k] != net)
      continue;
    best[k] = 0;
    from[k] = -1;
    q.push({h(k), 0, k});
  }
  expanded = 0;
  bool found = false;
  while (!q.empty()) {
    QE e = q.top();
    q.pop();
    auto bi = best.find(e.k);
    if (bi != best.end() && e.g > bi->second)
      continue;
    if (e.k == tk) {
      found = true;
      break;
    }
    if (++expanded > max_nodes)
      break;
    for (uint32_t i = fo_start[e.k]; i < fo_start[e.k + 1]; i++) {
      int d = fo[i];
      float c = d == tk ? 1.0f : cost(d);
      if (c < 0)
        continue;
      float g = e.g + c;
      auto it = best.find(d);
      if (it != best.end() && it->second <= g)
        continue;
      best[d] = g;
      from[d] = e.k;
      q.push({g + h(d), g, d});
    }
  }
  if (!found)
    return false;
  path.clear();
  for (int k = tk; k >= 0 && own[k] != net; k = from[k])
    path.push_back(k);
  path.push_back(from[path.back()]); // the net's own wire it branches from
  return true;
}

bool Router::route_r(int net, rnode_t t, std::string *err, int depth) {
  int tk = id(t);
  if (tk < 0) {
    if (err)
      *err = "no such wire " + CV::rn2s(t);
    return false;
  }
  if (own[tk] == net)
    return true;
  if (own[tk] >= 0) {
    if (err)
      *err = CV::rn2s(t) + " is used by another net";
    return false;
  }
  std::vector<int> path;
  int expanded = 0;
  bool ok = search(net, tk, false, path, expanded);
  if (!ok && depth > 0)
    ok = search(net, tk, true, path, expanded);
  if (!ok) {
    if (err) {
      *err = "no path to " + CV::rn2s(t) + " (" + std::to_string(expanded) + " wires searched) from net " +
             std::to_string(net) + ":";
      int k = 0;
      for (int w : net_wires[net])
        if (own[w] == net && k++ < 6)
          *err += " " + CV::rn2s(node[w]);
    }
    return false;
  }
  // Wires taken from other nets: detach the subtree below each, and remember
  // its sinks to route again from their own net.
  std::vector<std::pair<int, rnode_t>> victims;
  for (size_t i = 0; i + 1 < path.size(); i++) {
    int w = path[i];
    int o = own[w];
    if (o < 0 || o == net)
      continue;
    std::vector<int> sub;
    for (int x : net_wires[o]) {
      if (own[x] != o)
        continue;
      for (int y = x; y >= 0; y = parent[y])
        if (y == w) {
          sub.push_back(x);
          break;
        }
    }
    for (int x : sub)
      if (x != w && nchild[x] == 0 && cv.rnode_to_pnode(node[x]))
        victims.push_back({o, node[x]}); // a block input that lost its driver
    int p = parent[w];
    if (p >= 0)
      nchild[p]--;
    for (int x : sub) {
      own[x] = -1;
      parent[x] = -1;
      nchild[x] = 0;
    }
    ripups++;
  }
  // Commit: path[back] is the net's wire, path[0] the target.
  int up = path.back();
  for (size_t i = path.size() - 1; i-- > 0;) {
    int k = path[i];
    if (fixed_src[k] < 0)
      cv.rnode_link(node[up], node[k]);
    own[k] = net;
    parent[k] = up;
    nchild[up]++;
    net_wires[net].push_back(k);
    wires_added++;
    up = k;
  }
  for (auto &v : victims)
    if (!route_r(v.first, v.second, err, depth - 1)) {
      if (err)
        *err = "re-routing a displaced sink: " + *err;
      return false;
    }
  return true;
}

} // namespace qfit
