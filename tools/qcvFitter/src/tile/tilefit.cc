// D3: fit one kept module inside its region (tile.h, docs/tiles.md 3).
#include "tile/tile.h"

#include "alm/alm.h"
#include "blocks/dsp/dsp.h"
#include "constraints/constraints.h"
#include "flow/physmap.h"
#include "place/placer.h"
#include "route/check.h"
#include "route/frontend.h"
#include "route/router.h"
#include "sta/sta.h"
#include "util/text.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <sys/stat.h>
#include <unordered_map>
#include <unordered_set>

namespace qcv::tile {

namespace {

bool general_wire(CV::rnode_type_t t) {
  return t == CV::H3 || t == CV::H6 || t == CV::H14 || t == CV::V2 || t == CV::V4 || t == CV::V12;
}
int type_rank(CV::rnode_type_t t) { // preferred boundary-pin types first
  switch (t) {
  case CV::V4: return 0;
  case CV::H6: return 1;
  case CV::H3: return 2;
  case CV::V2: return 3;
  case CV::H14: return 4;
  case CV::V12: return 5;
  default: return 9;
  }
}

std::string rect_s(const Rect &r) {
  char b[64];
  snprintf(b, sizeof b, "%d %d %d %d", r.x0, r.y0, r.x1, r.y1);
  return b;
}

} // namespace

std::string TileFitOptions::key() const {
  char b[160];
  snprintf(b, sizeof b, "seed=%d lab_inputs=%d max_iters=%d", seed, lab_inputs, max_iters);
  return b;
}

std::string tile_key(uint64_t module_hash, const Rect &rep, const std::vector<int> &members_dy,
                     const std::string &layout_key, const TileFitOptions &o) {
  Hasher h;
  h.add(KERNEL_VERSION);
  h.add_u64(module_hash);
  h.add(rect_s(rep));
  for (int d : members_dy)
    h.add(std::to_string(d));
  h.add(layout_key);
  h.add(o.key());
  return fmt_hex64(h.h);
}

TileResult fit_tile(Device &dev, route::Context &ctx, const Netlist &def, const PackedNetlist &mpack_in, const Rect &rect,
                    const std::vector<int> &members_dy, const std::vector<Rect> &others, const TileFitOptions &o) {
  TileResult T;
  // The stages check a file's netlist hash against the netlist they get: the
  // definition read as a netlist of its own (its hash is not the module hash).
  PackedNetlist mpack = mpack_in;
  mpack.header.netlist = fmt_hex64(def.hash);
  T.rect = rect;
  T.module_hash = def.hash;
  const CV &cv = dev.cv();
  const route::Graph &g = ctx.g;
  Timer total;
  if (o.lab_inputs > 0)
    alm::set_default_ext_inputs(o.lab_inputs);
  alm::set_local_drives_only(true);

  // 1. Place inside the region.
  place::Options po;
  po.seed = uint64_t(o.seed);
  po.chain_fill = po.chain_mid = po.chain_bypass = true;
  po.timing_weight = 4.0;
  po.threads = o.threads;
  po.verbose = false;
  place::Inputs in;
  in.region = {rect};
  Timer tp;
  place::Result pr;
  try {
    pr = place::run(dev, def, mpack, in, po);
  } catch (const Error &e) {
    T.error = std::string("place: ") + e.what();
    T.info["place_s"] = std::to_string(tp.secs());
    return T;
  }
  T.info["place_s"] = std::to_string(tp.secs());
  T.info["hpwl"] = std::to_string(int64_t(pr.hpwl));
  T.info["labs_used"] = std::to_string(pr.labs_used);
  T.info["alms"] = std::to_string(pr.alms);
  {
    place::CheckOptions co;
    co.chain_mid = co.chain_bypass = true;
    co.region = in.region;
    place::CheckReport cr = place::check(dev, def, mpack, pr.place, co);
    if (!cr.errors.empty()) {
      T.error = "place check: " + cr.errors[0];
      return T;
    }
  }
  PlaceFile &pl = pr.place;

  // 2. Physical endpoints; port and clock nets.
  flow::PhysResult ph = flow::physical_endpoints(dev, def, mpack, pl);
  if (!ph.errors.empty()) {
    T.error = "physmap: " + ph.errors[0];
    return T;
  }
  std::vector<uint8_t> is_out(def.nets.size(), 0);
  for (const TopPort &tp2 : def.ports)
    if (tp2.dir == PinDir::OUT || tp2.dir == PinDir::INOUT)
      for (int32_t n : tp2.nets)
        if (n >= 0)
          is_out[size_t(n)] = 1;
  RouteFile sk = std::move(ph.endpoints);
  sk.header.netlist = fmt_hex64(def.hash);
  std::vector<RoutedNet> clocks;
  struct PortNet {
    size_t idx;      // in sk.nets
    bool in;
    double cx, cy;   // centroid of the tile-side ends
  };
  std::vector<PortNet> ports;
  {
    std::vector<RoutedNet> keep;
    for (RoutedNet &n : sk.nets) {
      int32_t ni = def.find_net(n.name);
      bool port_in = ni >= 0 && def.nets[size_t(ni)].dkind == DriverKind::PORT;
      bool port_out = ni >= 0 && !port_in && is_out[size_t(ni)];
      if (port_in) {
        size_t clk = 0, dat = 0;
        for (const PortNode &p : n.pins) {
          rnode_t r = cv.pnode_to_rnode(p.pnode());
          if (r && route::is_clock_type(CV::rn2t(r)))
            clk++;
          else
            dat++;
        }
        if (clk && dat) {
          T.error = "net " + n.name + ": a module input used both as a clock and as data (not stampable)";
          return T;
        }
        if (clk) {
          clocks.push_back(n);
          T.clock_nets.push_back(n.name);
          continue;
        }
      }
      if (port_in || port_out) {
        PortNet pn{keep.size(), port_in, 0, 0};
        double sx = 0, sy = 0, k = 0;
        if (port_in)
          for (const PortNode &p : n.pins) {
            sx += p.x;
            sy += p.y;
            k++;
          }
        else
          for (size_t q = 0; q < n.nodes.size(); q++)
            if (n.parent[q] < 0) {
              sx += n.nodes[q].x;
              sy += n.nodes[q].y;
              k++;
            }
        pn.cx = k ? sx / k : (rect.x0 + rect.x1) / 2.0;
        pn.cy = k ? sy / k : (rect.y0 + rect.y1) / 2.0;
        if (port_in && n.pins.empty())
          ; // an input port nothing reads: nothing to route
        else
          ports.push_back(pn);
      }
      keep.push_back(std::move(n));
    }
    sk.nets = std::move(keep);
  }

  // 3. Boundary pins: a general wire owned in the region with a source (in)
  //    or a fanout (out) owned outside it, whose translate exists for every
  //    member and avoids the other tiles' regions; nearest the net's
  //    tile-side ends.
  struct Cand {
    uint32_t id;
    int x, y, rank;
    bool in_ok, out_ok;
    bool in_open, out_open; // the glue reaches it without crossing other tiles
  };
  std::vector<Cand> cands;
  // The glue's side of a candidate: at every member's position, a search
  // from the translated node (backwards for an input pin, forwards for an
  // output pin) through nodes outside the member's own region, within 8
  // tiles, must reach 8 general wires 3 or more tiles away, so the glue
  // router can reach the pin (or leave it). "Open" pins reach them without
  // crossing other tiles too, and are preferred; tiles that abut on every
  // side (d204602) have few, and the glue may use other tiles' free nodes.
  auto in_any_tile = [&](int x, int y) {
    for (const Rect &q : others)
      if (q.contains(x, y))
        return true;
    return false;
  };
  std::vector<uint32_t> seen(g.size(), 0);
  uint32_t seen_gen = 0;
  std::vector<uint32_t> bq;
  Rect own_cur = rect;
  bool strict_cur = true;
  auto glue_reach = [&](uint32_t start, bool in) {
    seen_gen++;
    bq.clear();
    bq.push_back(start);
    seen[start] = seen_gen;
    int far = 0, x0 = g.x(start), y0 = g.y(start);
    for (size_t h = 0; h < bq.size() && far < 8 && bq.size() < 4000; h++) {
      uint32_t v = bq[h];
      const uint32_t *b = in ? g.fi_begin(v) : g.fo_begin(v), *e = in ? g.fi_end(v) : g.fo_end(v);
      for (const uint32_t *p = b; p != e; p++) {
        uint32_t u = *p;
        int d = std::abs(g.x(u) - x0) + std::abs(g.y(u) - y0);
        // within the router's reach (its search box is the net's box plus a margin)
        if (seen[u] == seen_gen || d > 8 || route::is_clock_type(g.type(u)) ||
            (strict_cur ? in_any_tile(g.x(u), g.y(u)) : own_cur.contains(g.x(u), g.y(u))))
          continue;
        seen[u] = seen_gen;
        bq.push_back(u);
        far += general_wire(g.type(u)) && d >= 3;
      }
    }
    return far >= 8;
  };
  auto glue_ok = [&](uint32_t i, bool in, bool strict) {
    rnode_t r = g.rnode(i);
    strict_cur = strict;
    for (int dy : members_dy) {
      int y = g.y(i) + dy;
      if (y < 0 || y > 127)
        return false;
      uint32_t t = g.id(CV::rnode(CV::rn2t(r), uint32_t(g.x(i)), uint32_t(y), CV::rn2z(r)));
      own_cur = Rect{rect.x0, rect.y0 + dy, rect.x1, rect.y1 + dy};
      if (t == route::NO_ID || !glue_reach(t, in))
        return false;
    }
    return true;
  };
  for (uint32_t i = 0; i < g.size(); i++) {
    if (!rect.contains(g.x(i), g.y(i)) || !general_wire(g.type(i)))
      continue;
    Cand c{i, g.x(i), g.y(i), type_rank(g.type(i)), false, false, false, false};
    // in: a source outside (the glue's side) and a fanout inside (the
    // tile's side); out: the reverse.
    bool fi_in = false, fo_in = false;
    for (const uint32_t *p = g.fi_begin(i); p != g.fi_end(i); p++)
      fi_in |= rect.contains(g.x(*p), g.y(*p)) && !route::is_clock_type(g.type(*p));
    for (const uint32_t *p = g.fo_begin(i); p != g.fo_end(i); p++)
      fo_in |= rect.contains(g.x(*p), g.y(*p)) && !route::is_clock_type(g.type(*p));
    c.in_ok = fo_in && glue_ok(i, true, false);
    c.out_ok = fi_in && glue_ok(i, false, false);
    c.in_open = c.in_ok && glue_ok(i, true, true);
    c.out_open = c.out_ok && glue_ok(i, false, true);
    if (c.in_ok || c.out_ok)
      cands.push_back(c);
  }
  std::sort(ports.begin(), ports.end(), [&](const PortNet &a, const PortNet &b) { return sk.nets[a.idx].name < sk.nets[b.idx].name; });
  std::vector<uint8_t> taken(cands.size(), 0);
  // Nodes the physical endpoints already use (roots) are not boundary pins.
  std::unordered_set<rnode_t> busy;
  for (const RoutedNet &n : sk.nets)
    for (const Node &x : n.nodes)
      busy.insert(x.rnode());
  size_t n_in = 0, n_out = 0;
  // Pins taken per tile: spread them, so they do not all compete for the
  // same few LAB inputs near the logic.
  std::map<std::pair<int, int>, int> per_tile;
  // Reachability inside the region: an output's pin must be reachable from
  // its drivers, an input's pin must reach its sinks (up to 24 sampled).
  std::unordered_map<uint32_t, uint32_t> loc;
  std::vector<uint32_t> locid;
  for (uint32_t i = 0; i < g.size(); i++)
    if (rect.contains(g.x(i), g.y(i)) && !route::is_clock_type(g.type(i))) {
      loc[i] = uint32_t(locid.size());
      locid.push_back(i);
    }
  // Nodes the router cannot pass through for a given net: other nets'
  // sources (block outputs, input pins) and the boundary pins already given.
  std::vector<uint8_t> fixed(locid.size(), 0);
  for (const RoutedNet &n : sk.nets)
    for (size_t k = 0; k < n.nodes.size(); k++)
      if (n.parent[k] < 0) {
        auto it = loc.find(g.id(n.nodes[k].rnode()));
        if (it != loc.end())
          fixed[it->second] = 1;
      }
  std::vector<uint16_t> cnt(locid.size());
  std::vector<uint32_t> stamp(locid.size(), 0), q;
  uint32_t gen = 0;
  // From `starts` (one search, or one per start with `each`), forwards or
  // backwards, avoiding fixed nodes; cnt counts how many searches reached a node.
  auto search = [&](const std::vector<uint32_t> &starts, bool forward, bool each) {
    std::fill(cnt.begin(), cnt.end(), 0);
    for (size_t s0 = 0; s0 < starts.size(); s0++) {
      if (each || s0 == 0) {
        gen++;
        q.clear();
      }
      auto it = loc.find(starts[s0]);
      if (it != loc.end() && stamp[it->second] != gen) {
        stamp[it->second] = gen;
        q.push_back(it->second);
      }
      if (!each && s0 + 1 < starts.size())
        continue;
      for (size_t h = 0; h < q.size(); h++) {
        uint32_t v = locid[q[h]];
        cnt[q[h]]++;
        const uint32_t *b = forward ? g.fo_begin(v) : g.fi_begin(v), *e = forward ? g.fo_end(v) : g.fi_end(v);
        for (const uint32_t *p = b; p != e; p++) {
          auto jt = loc.find(*p);
          if (jt == loc.end() || stamp[jt->second] == gen)
            continue;
          stamp[jt->second] = gen;
          if (fixed[jt->second])
            continue; // reached (it may be this net's own pin) but not passed through
          q.push_back(jt->second);
        }
      }
    }
  };
  // Inputs: their pin must reach every sampled sink; outputs: be reached from the drivers.
  auto reach = [&](const PortNet &pn) -> uint16_t {
    const RoutedNet &rn = sk.nets[pn.idx];
    std::vector<uint32_t> st;
    if (pn.in) {
      size_t n = rn.pins.size(), step = std::max<size_t>(1, (n + 23) / 24);
      for (size_t k = 0; k < n; k += step)
        if (rnode_t r = cv.pnode_to_rnode(rn.pins[k].pnode()))
          st.push_back(g.id(r));
      search(st, false, true);
      return uint16_t(st.size());
    }
    for (size_t k = 0; k < rn.nodes.size(); k++)
      if (rn.parent[k] < 0) {
        st.push_back(g.id(rn.nodes[k].rnode()));
        auto it = loc.find(st.back());
        if (it != loc.end())
          fixed[it->second] = 0; // its own sources
      }
    search(st, true, false);
    for (uint32_t x : st) {
      auto it = loc.find(x);
      if (it != loc.end())
        fixed[it->second] = 1;
    }
    return 1;
  };
  std::vector<int> assign(ports.size(), -1);
  auto set_fixed = [&](int k, uint8_t v) {
    auto it = loc.find(cands[size_t(k)].id);
    if (it != loc.end())
      fixed[it->second] = v;
  };
  int rounds = 0;
  for (; rounds < 4; rounds++) {
    for (size_t pi = 0; pi < ports.size(); pi++) {
      if (assign[pi] >= 0)
        continue;
      const PortNet &pn = ports[pi];
      uint16_t need = reach(pn);
      int best = -1;
      double bd = 1e18;
      for (size_t k = 0; k < cands.size(); k++) {
        const Cand &c = cands[k];
        if (taken[k] || !(pn.in ? c.in_ok : c.out_ok) || busy.count(g.rnode(c.id)))
          continue;
        auto lt = loc.find(c.id);
        if (lt == loc.end() || cnt[lt->second] < need)
          continue;
        auto pt = per_tile.find({c.x, c.y});
        double d = std::fabs(c.x - pn.cx) + std::fabs(c.y - pn.cy) + 0.01 * c.rank +
                   ((pn.in ? c.in_open : c.out_open) ? 0.0 : 4.0) +
                   0.5 * (pt == per_tile.end() ? 0 : pt->second);
        if (d < bd) {
          bd = d;
          best = int(k);
        }
      }
      if (best < 0) {
        T.error = "no boundary pin left for net " + sk.nets[pn.idx].name + " (none reachable inside the region)";
        return T;
      }
      assign[pi] = best;
      taken[size_t(best)] = 1;
      set_fixed(best, 1);
      per_tile[{cands[size_t(best)].x, cands[size_t(best)].y}]++;
    }
    // Later pins may have cut earlier nets' paths: check all, give back the broken ones.
    size_t broken = 0;
    for (size_t pi = 0; pi < ports.size(); pi++) {
      int k = assign[pi];
      set_fixed(k, 0);
      uint16_t need = reach(ports[pi]);
      auto lt = loc.find(cands[size_t(k)].id);
      bool ok = lt != loc.end() && cnt[lt->second] >= need;
      if (ok) {
        set_fixed(k, 1);
        continue;
      }
      taken[size_t(k)] = 0;
      per_tile[{cands[size_t(k)].x, cands[size_t(k)].y}]--;
      assign[pi] = -1;
      broken++;
    }
    if (!broken)
      break;
  }
  for (size_t pi = 0; pi < ports.size(); pi++) {
    if (assign[pi] < 0) {
      T.error = "boundary pins: net " + sk.nets[ports[pi].idx].name + " has no reachable pin after 4 rounds";
      return T;
    }
    const PortNet &pn = ports[pi];
    sk.constraints.bpins.push_back(
        {sk.nets[pn.idx].name, Node::from(g.rnode(cands[size_t(assign[pi])].id)), !pn.in, true});
    (pn.in ? n_in : n_out)++;
  }
  T.info["bpin_rounds"] = std::to_string(rounds + 1);
  T.info["bpins_in"] = std::to_string(n_in);
  T.info["bpins_out"] = std::to_string(n_out);
  T.info["bpin_candidates"] = std::to_string(cands.size());

  // 4. Route inside the region.
  Region reg;
  reg.name = "tile";
  reg.rects = {rect};
  sk.constraints.regions = {reg};
  sk.constraints.default_region = "tile";
  route::FrontOptions fo;
  route::Mapping map;
  route::Problem prob = route::from_route_file(cv, sk, fo, map);
  for (route::NetSpec &ns : prob.nets) // exchangeable ALM input pins, as the netlist front end does
    for (route::Sink &s : ns.sinks) {
      if (s.cands.size() != 1)
        continue;
      auto it = ph.groups.find(dsp::rnode_to_pnode(cv, s.cands[0]));
      if (it == ph.groups.end())
        continue;
      std::vector<rnode_t> c;
      for (pnode_t p : it->second)
        if (rnode_t r = cv.pnode_to_rnode(p))
          c.push_back(r);
      s.cands = c;
    }
  route::Options ro;
  ro.threads = o.threads;
  ro.max_iters = o.max_iters;
  ro.hot_radius = 1;
  ro.verbose = o.verbose;
  Timer tr;
  route::Result rr = route::route(ctx, prob, ro);
  T.info["route_s"] = std::to_string(tr.secs());
  T.info["route_iters"] = std::to_string(rr.iters.size());
  T.info["route_nodes"] = std::to_string(rr.nodes_used);
  T.info["route_overused"] = std::to_string(rr.overused);
  T.info["connections"] = std::to_string(rr.connections);
  RouteFile out = route::to_route_file(cv, sk, prob, map, rr);
  for (size_t i = 0; i < rr.problems.size() && i < 12; i++)
    printf("  route problem: %s\n", rr.problems[i].c_str());
  if (!rr.ok) {
    T.error = "route: " + std::to_string(rr.overused) + " overused nodes after " + std::to_string(rr.iters.size()) +
              " iterations" + (rr.problems.empty() ? "" : ": " + rr.problems[0]);
    return T;
  }
  {
    route::CheckOptions co;
    co.permute_alm = true;
    route::CheckReport rep = route::check_route(cv, sk, out, co);
    T.info["route_check"] = rep.ok ? "ok" : "FAIL";
    if (!rep.ok) {
      T.error = "route check: " + (rep.errors.empty() ? std::string("failed") : rep.errors[0]);
      return T;
    }
  }

  // 5. Timing inside the tile: the module's clock ports at the given period,
  //    the outside gets `budget` of it at every boundary.
  {
    std::string sdc;
    char b[256];
    std::vector<std::string> cnames;
    for (const RoutedNet &c : clocks) {
      int32_t ni = def.find_net(c.name);
      for (const TopPort &tp2 : def.ports)
        for (size_t k = 0; k < tp2.nets.size(); k++)
          if (tp2.nets[k] == ni) {
            std::string port = tp2.nets.size() > 1 ? tp2.name + "[" + std::to_string(k) + "]" : tp2.name;
            std::string cn = "tclk" + std::to_string(cnames.size());
            snprintf(b, sizeof b, "create_clock -name %s -period %.3f [get_ports {%s}]\n", cn.c_str(), o.period_ps / 1000,
                     port.c_str());
            sdc += b;
            cnames.push_back(cn);
          }
    }
    if (!cnames.empty()) {
      std::set<std::string> clk_ports;
      for (const RoutedNet &c : clocks)
        clk_ports.insert(c.name);
      for (const TopPort &tp2 : def.ports) {
        bool is_clk = false;
        for (int32_t n : tp2.nets)
          is_clk |= n >= 0 && clk_ports.count(def.nets[size_t(n)].name);
        if (is_clk)
          continue;
        std::string pat = tp2.nets.size() > 1 ? tp2.name + "[*]" : tp2.name;
        snprintf(b, sizeof b, "set_%s_delay -clock %s %.3f [get_ports {%s}]\n", tp2.dir == PinDir::IN ? "input" : "output",
                 cnames[0].c_str(), o.period_ps * o.budget / 1000, pat.c_str());
        sdc += b;
      }
      try {
        Sdc s = parse_sdc(sdc, "tile.sdc");
        sta::StaOptions so;
        so.threads = o.threads;
        sta::DelayModel model(cv);
        std::string cache = sta::DelayModel::default_cache_path(dev.model());
        if (!cache.empty())
          model.load_cache(cache);
        sta::Sta st(def, mpack, pl, &out, s, dev, so);
        st.build(model);
        st.analyse();
        int64_t wns = INT64_MAX, tns = 0, fail = 0, eps = 0;
        for (const auto &cs : st.summaries()) {
          wns = std::min(wns, cs.wns);
          tns += cs.tns;
          fail += cs.failing;
          eps += cs.endpoints;
        }
        T.info["sta_wns_ps"] = wns == INT64_MAX ? "inf" : std::to_string(wns);
        T.info["sta_tns_ps"] = std::to_string(tns);
        T.info["sta_failing"] = std::to_string(fail) + "/" + std::to_string(eps);
        T.info["sta_period_ps"] = std::to_string(int64_t(o.period_ps));
      } catch (const std::exception &e) {
        T.info["sta"] = std::string("not run: ") + e.what();
      }
    }
  }

  // 6. Relative to the region, clock pins kept.
  T.place = pl;
  T.place.header.netlist = fmt_hex64(def.hash);
  T.place.translate(-rect.x0, -rect.y0);
  T.place.header.relative = true;
  T.place.header.has_anchor = true;
  T.place.header.anchor_x = rect.x0;
  T.place.header.anchor_y = rect.y0;
  for (RoutedNet &c : clocks) {
    c.nodes.clear();
    c.parent.clear();
    out.nets.push_back(c);
  }
  out.constraints.regions.clear();
  out.constraints.default_region.clear();
  for (RoutedNet &n : out.nets)
    n.region.clear();
  out.translate(-rect.x0, -rect.y0);
  out.header.relative = true;
  out.header.has_anchor = true;
  out.header.anchor_x = rect.x0;
  out.header.anchor_y = rect.y0;
  out.header.netlist = fmt_hex64(def.hash);
  T.route = std::move(out);
  T.info["total_s"] = std::to_string(total.secs());
  T.ok = true;
  return T;
}

void write_tile(const std::string &dir, const TileResult &t) {
  mkdir(dir.c_str(), 0755);
  PlaceFile p = t.place;
  p.header.meta.push_back({"module", escape_name(t.module)});
  write_file(dir + "/tile.place", write_place(p));
  RouteFile r = t.route;
  write_file(dir + "/tile.route", write_route(r));
  std::string o = "qcv-tile 1\nmodule " + escape_name(t.module) + " " + fmt_hex64(t.module_hash) + "\nkey " + t.key +
                  "\nclass " + std::to_string(t.cls) + "\nrect " + rect_s(t.rect) + "\nok " + (t.ok ? "1" : "0") + "\n";
  for (const auto &c : t.clock_nets)
    o += "clock " + escape_name(c) + "\n";
  for (const auto &kv : t.info)
    o += "info " + kv.first + " " + escape_name(kv.second) + "\n";
  if (!t.error.empty())
    o += "error " + escape_name(t.error) + "\n";
  write_file(dir + "/tile.info", o); // last: its presence marks a complete entry
}

TileResult read_tile(const std::string &dir) {
  TileResult t;
  std::string s = read_file(dir + "/tile.info");
  LineReader lr(s, dir + "/tile.info");
  while (lr.next()) {
    const auto &k = lr.tok();
    if (k[0] == "module" && k.size() >= 3) {
      t.module = unescape_name(k[1]);
      t.module_hash = std::stoull(std::string(k[2]), nullptr, 16);
    } else if (k[0] == "key" && k.size() >= 2)
      t.key = std::string(k[1]);
    else if (k[0] == "class" && k.size() >= 2)
      t.cls = int(to_int(lr, k[1]));
    else if (k[0] == "rect" && k.size() >= 5)
      t.rect = Rect{int(to_int(lr, k[1])), int(to_int(lr, k[2])), int(to_int(lr, k[3])), int(to_int(lr, k[4]))};
    else if (k[0] == "ok" && k.size() >= 2)
      t.ok = k[1] == "1";
    else if (k[0] == "clock" && k.size() >= 2)
      t.clock_nets.push_back(unescape_name(k[1]));
    else if (k[0] == "info" && k.size() >= 3)
      t.info[std::string(k[1])] = unescape_name(k[2]);
    else if (k[0] == "error" && k.size() >= 2)
      t.error = unescape_name(k[1]);
  }
  if (t.ok) {
    t.place = read_place(dir + "/tile.place");
    t.route = read_route(dir + "/tile.route");
  }
  return t;
}

} // namespace qcv::tile
