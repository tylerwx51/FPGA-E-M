// D4: stamping a fitted tile at an instance; the design pack; routing the
// glue around the stamps (tile.h, docs/tiles.md 4-5).
#include "tile/tile.h"

#include "blocks/dsp/dsp.h"
#include "flow/physmap.h"
#include "prepack/modpack.h"
#include "route/check.h"
#include "route/frontend.h"
#include "route/router.h"
#include "util/text.h"

#include <algorithm>
#include <map>
#include <set>
#include <unordered_map>
#include <unordered_set>

namespace qcv::tile {

Stamp stamp_tile(const Device &dev, const Netlist &nl, const Netlist &def, const TileResult &t, const FpInst &fi,
                 int fi_index, const route::Context &ctx) {
  Stamp S;
  S.inst = fi_index;
  const CV &cv = dev.cv();
  const route::Graph &g = ctx.g;
  const ModInstance &I = nl.modinsts[size_t(fi.modinst)];
  int ox = t.rect.x0, oy = t.rect.y0 + fi.dy; // relative -> this instance
  int rx = t.rect.x0, ry = t.rect.y0;          // relative -> the representative (where it was fitted)
  auto err = [&](const std::string &e) {
    if (S.rep.errors.size() < 50)
      S.rep.errors.push_back(fi.path + ": " + e);
  };

  for (const Placement &p : t.place.objs) {
    Placement q = p;
    q.obj = I.path + "." + p.obj;
    q.locked = true;
    q.region.clear();
    if (p.placed) {
      q.site.x += ox;
      q.site.y += oy;
      Site rep = p.site;
      rep.x += rx;
      rep.y += ry;
      if (!dev.site_exists(q.site) || !dev.site_exists(rep))
        err("site " + site_name(q.site) + " of " + q.obj + " does not exist");
      S.rep.sites++;
    }
    S.place.push_back(std::move(q));
    S.rep.objs++;
  }

  std::set<std::string> clocks(t.clock_nets.begin(), t.clock_nets.end());
  std::unordered_map<std::string, const BoundaryPin *> bp;
  for (const BoundaryPin &b : t.route.constraints.bpins)
    bp[b.net] = &b;
  std::vector<uint8_t> is_out(def.nets.size(), 0);
  for (const TopPort &tp : def.ports)
    if (tp.dir == PinDir::OUT || tp.dir == PinDir::INOUT)
      for (int32_t n : tp.nets)
        if (n >= 0)
          is_out[size_t(n)] = 1;
  for (const RoutedNet &n : t.route.nets) {
    int32_t li = def.find_net(n.name);
    if (li < 0) {
      err("net " + n.name + " is not in the module");
      continue;
    }
    int32_t gi = I.nets[size_t(li)];
    if (gi < NET_FIRST_REAL) {
      err("net " + n.name + " maps to no global net");
      continue;
    }
    StampedNet sn;
    sn.name = nl.nets[size_t(gi)].name;
    bool port_in = def.nets[size_t(li)].dkind == DriverKind::PORT;
    sn.role = clocks.count(n.name) ? PortRole::CLOCK
              : port_in            ? PortRole::IN
              : is_out[size_t(li)] ? PortRole::OUT
                                   : PortRole::INTERNAL;
    sn.net = n;
    sn.net.name = sn.name;
    sn.net.locked = true;
    sn.net.region.clear();
    for (size_t k = 0; k < sn.net.nodes.size(); k++) {
      Node &x = sn.net.nodes[k];
      x.x += ox;
      x.y += oy;
      rnode_t r = x.rnode();
      uint32_t id = r ? g.id(r) : route::NO_ID;
      if (id == route::NO_ID) {
        err("node " + node_name(x) + " of " + sn.name + " does not exist");
        sn.verified = false;
        continue;
      }
      S.rep.nodes++;
      if (sn.net.parent[k] >= 0) {
        rnode_t pr = sn.net.nodes[size_t(sn.net.parent[k])].rnode();
        uint32_t pid = pr ? g.id(pr) : route::NO_ID;
        bool edge = false;
        for (const uint32_t *f = g.fi_begin(id); f != g.fi_end(id) && !edge; f++)
          edge = *f == pid;
        if (!edge) {
          err("edge " + node_name(sn.net.nodes[size_t(sn.net.parent[k])]) + " -> " + node_name(x) + " of " + sn.name +
              " does not exist");
          sn.verified = false;
        }
        S.rep.edges++;
      }
    }
    for (PortNode &p : sn.net.pins) {
      PortNode rp = p;
      rp.x += rx;
      rp.y += ry;
      p.x += ox;
      p.y += oy;
      rnode_t a = cv.pnode_to_rnode(rp.pnode()), b = cv.pnode_to_rnode(p.pnode());
      if (!a && !b)
        continue; // dedicated connection
      if (!a || !b || CV::rn2t(a) != CV::rn2t(b) || CV::rn2z(a) != CV::rn2z(b) ||
          int(CV::rn2x(b)) - int(CV::rn2x(a)) != ox - rx || int(CV::rn2y(b)) - int(CV::rn2y(a)) != oy - ry) {
        err("pin " + portnode_name(p) + " of " + sn.name + " does not translate");
        sn.verified = false;
      }
      S.rep.pins++;
    }
    auto it = bp.find(n.name);
    if (sn.role == PortRole::IN || sn.role == PortRole::OUT) {
      if (it == bp.end()) {
        if (sn.role == PortRole::IN && sn.net.pins.empty())
          continue;
        err("port net " + n.name + " has no boundary pin");
        sn.verified = false;
      } else {
        sn.bpin = it->second->node;
        sn.bpin.x += ox;
        sn.bpin.y += oy;
      }
    }
    S.nets.push_back(std::move(sn));
    S.rep.nets++;
  }
  return S;
}

DesignPack pack_design(const Netlist &nl, const Qsf *qsf, bool glue_local, bool module_local) {
  DesignPack D;
  PrepackOptions og;
  og.qsf = qsf;
  og.local = glue_local;
  HierPack hp = prepack_modules(nl, og);
  D.text = hp.text();
  if (glue_local == module_local) {
    D.whole = std::move(hp.whole);
    for (ModulePack &mp : hp.modules)
      D.modules.push_back({mp.module, std::move(mp.pack)});
    return D;
  }
  // Glue as packed above; modules packed again with their own option.
  std::vector<std::string> prefixes;
  for (const ModInstance &I : nl.modinsts)
    if (I.parent < 0)
      prefixes.push_back(I.path + ".");
  auto in_module = [&](const std::string &obj) {
    for (const auto &p : prefixes)
      if (obj.compare(0, p.size(), p) == 0)
        return true;
    return false;
  };
  D.whole.header = hp.whole.header;
  for (auto &a : hp.whole.alms)
    if (!in_module(a.name))
      D.whole.alms.push_back(std::move(a));
  for (auto &c : hp.whole.chains)
    if (!in_module(c.name))
      D.whole.chains.push_back(std::move(c));
  for (auto &l : hp.whole.labs)
    if (!in_module(l.name))
      D.whole.labs.push_back(std::move(l));
  for (auto &b : hp.whole.blocks)
    if (!in_module(b.name))
      D.whole.blocks.push_back(std::move(b));
  PrepackOptions om;
  om.local = module_local;
  for (const ModulePack &mp : hp.modules) {
    PrepackStats st;
    PackedNetlist p = prepack(*nl.modules[size_t(mp.module)].def, om, st);
    p.header.netlist = fmt_hex64(nl.modules[size_t(mp.module)].hash);
    char b[256];
    snprintf(b, sizeof b, "  module %s packed again with --local %s: %zu ALMs\n", nl.modules[size_t(mp.module)].name.c_str(),
             module_local ? "on" : "off", p.alms.size());
    D.text += b;
    for (int32_t i : mp.instances) {
      PackedNetlist r = replicate_pack(nl, *nl.modules[size_t(mp.module)].def, p, i);
      for (auto &a : r.alms)
        D.whole.alms.push_back(std::move(a));
      for (auto &c : r.chains)
        D.whole.chains.push_back(std::move(c));
      for (auto &l : r.labs)
        D.whole.labs.push_back(std::move(l));
      for (auto &x : r.blocks)
        D.whole.blocks.push_back(std::move(x));
    }
    D.modules.push_back({mp.module, std::move(p)});
  }
  auto v = D.whole.validate();
  if (!v.empty())
    throw Error("pack_design: " + v[0]);
  return D;
}

namespace {
GlueResult route_glue_once(const Device &dev, route::Context &ctx, const Netlist &nl, const PackedNetlist &pk,
                           const PlaceFile &pl, const Floorplan &fp, std::vector<Stamp> &stamps, int threads,
                           int max_iters, bool verbose, std::set<std::string> &unrouted_nets);
}

GlueResult route_glue(const Device &dev, route::Context &ctx, const Netlist &nl, const PackedNetlist &pk,
                      const PlaceFile &pl, const Floorplan &fp, std::vector<Stamp> &stamps, int threads, int max_iters,
                      bool verbose) {
  // Repair (docs/tiles.md 4): a port net the glue cannot complete through
  // its boundary pins loses its stamped boundary parts and is routed whole by
  // the glue router (the tile's other nets stay as stamped). Two more passes
  // at most.
  GlueResult R;
  size_t repaired_parts = 0;
  for (int pass = 0; pass < 3; pass++) {
    std::set<std::string> bad;
    R = route_glue_once(dev, ctx, nl, pk, pl, fp, stamps, threads, max_iters, verbose, bad);
    if (R.ok || bad.empty() || pass == 2)
      break;
    size_t n = 0;
    for (Stamp &st : stamps)
      for (StampedNet &sn : st.nets)
        if (bad.count(sn.name) && sn.verified && (sn.role == PortRole::IN || sn.role == PortRole::OUT)) {
          sn.verified = false;
          n++;
        }
    if (!n)
      break;
    repaired_parts += n;
    std::string names;
    for (const auto &x : bad)
      if (names.size() < 300)
        names += " " + x;
    printf("route (tiles): repaired nets:%s\n", names.c_str());
    printf("route (tiles): pass %d: %zu nets not completed through their boundary pins; %zu stamped parts rerouted by "
           "the glue\n",
           pass + 1, bad.size(), n);
  }
  R.repaired = std::max(R.repaired, repaired_parts);
  return R;
}

namespace {
GlueResult route_glue_once(const Device &dev, route::Context &ctx, const Netlist &nl, const PackedNetlist &pk,
                           const PlaceFile &pl, const Floorplan &fp, std::vector<Stamp> &stamps, int threads,
                           int max_iters, bool verbose, std::set<std::string> &unrouted_nets) {
  GlueResult R;
  Timer timer;
  const CV &cv = dev.cv();
  flow::PhysResult ph = flow::physical_endpoints(dev, nl, pk, pl);
  if (!ph.errors.empty()) {
    for (size_t i = 0; i < ph.errors.size() && i < 20; i++)
      R.problems.push_back("physmap: " + ph.errors[i]);
    return R;
  }
  // Tile owner of each tile position (instance index into fp.insts), -1 = glue.
  std::vector<int> owner(size_t(dev.width()) * size_t(dev.height()), -1);
  auto own = [&](int x, int y) -> int {
    if (x < 0 || y < 0 || x >= dev.width() || y >= dev.height())
      return -1;
    return owner[size_t(x) * size_t(dev.height()) + size_t(y)];
  };
  for (size_t i = 0; i < fp.insts.size(); i++)
    if (fp.insts[i].cls >= 0)
      for (int x = fp.insts[i].rect.x0; x <= fp.insts[i].rect.x1; x++)
        for (int y = fp.insts[i].rect.y0; y <= fp.insts[i].rect.y1; y++)
          owner[size_t(x) * size_t(dev.height()) + size_t(y)] = int(i);
  // Stamped parts by global net name.
  struct Part {
    int stamp;
    size_t net;
  };
  std::unordered_map<std::string, std::vector<Part>> parts;
  for (size_t s = 0; s < stamps.size(); s++)
    for (size_t k = 0; k < stamps[s].nets.size(); k++)
      parts[stamps[s].nets[k].name].push_back({int(s), k});
  std::unordered_set<std::string> seen;

  RouteFile sk;
  sk.header = ph.endpoints.header;
  std::vector<RoutedNet> locked;
  struct Final {
    std::string name;
    size_t glue = SIZE_MAX;               // index into sk.nets, SIZE_MAX = no glue part
    std::vector<Part> parts;              // verified stamped parts
    std::vector<Node> roots;              // reference roots
    std::vector<PortNode> pins;           // reference pins
  };
  std::vector<Final> finals;
  for (RoutedNet &N : ph.endpoints.nets) {
    Final F;
    F.name = N.name;
    seen.insert(N.name);
    RoutedNet G;
    G.name = N.name;
    G.locked = N.locked;
    for (size_t k = 0; k < N.nodes.size(); k++)
      if (N.parent[k] < 0 && own(N.nodes[k].x, N.nodes[k].y) < 0) {
        G.add(N.nodes[k], -1);
        F.roots.push_back(N.nodes[k]);
      }
    std::set<int> tile_pins_at; // instances where physmap has pins of this net
    for (const PortNode &p : N.pins) {
      int o = own(p.x, p.y);
      if (o < 0) {
        G.pins.push_back(p);
        F.pins.push_back(p);
      } else
        tile_pins_at.insert(o);
    }
    std::set<int> covered;
    bool glue_needed = !G.pins.empty();
    for (const Part &pt : parts[N.name]) {
      StampedNet &sn = stamps[size_t(pt.stamp)].nets[pt.net];
      covered.insert(stamps[size_t(pt.stamp)].inst);
      for (const PortNode &p : sn.net.pins)
        F.pins.push_back(p);
      if (sn.role == PortRole::INTERNAL || sn.role == PortRole::OUT)
        for (size_t k = 0; k < sn.net.nodes.size(); k++)
          if (sn.net.parent[k] < 0)
            F.roots.push_back(sn.net.nodes[k]);
      if (!sn.verified) {
        // Repair: the glue router routes this part from the stamp's roots to its pins.
        R.repaired++;
        for (const PortNode &p : sn.net.pins)
          G.pins.push_back(p);
        if (sn.role == PortRole::INTERNAL || sn.role == PortRole::OUT)
          for (size_t k = 0; k < sn.net.nodes.size(); k++)
            if (sn.net.parent[k] < 0)
              G.add(sn.net.nodes[k], -1);
        glue_needed = true;
        continue;
      }
      F.parts.push_back(pt);
      switch (sn.role) {
      case PortRole::INTERNAL:
        break;
      case PortRole::CLOCK:
        for (const PortNode &p : sn.net.pins)
          G.pins.push_back(p);
        glue_needed = true;
        break;
      case PortRole::IN:
        sk.constraints.bpins.push_back({N.name, sn.bpin, true, true});
        glue_needed = true;
        break;
      case PortRole::OUT:
        sk.constraints.bpins.push_back({N.name, sn.bpin, false, true});
        break;
      }
    }
    for (int o : tile_pins_at)
      if (!covered.count(o))
        R.problems.push_back("net " + N.name + " has pins in tile " + fp.insts[size_t(o)].path + " that no stamp holds");
    // An OUT part with sinks outside its tile, or several tiles: glue needed.
    size_t outs = 0, ins = 0;
    for (const Part &pt : F.parts) {
      PortRole r = stamps[size_t(pt.stamp)].nets[pt.net].role;
      outs += r == PortRole::OUT;
      ins += r == PortRole::IN;
    }
    if (outs && !G.pins.empty())
      glue_needed = true;
    if (!glue_needed && outs && !ins)
      glue_needed = false; // an output nothing outside reads
    if (glue_needed && (!G.nodes.empty() || outs || !G.pins.empty())) {
      F.glue = sk.nets.size();
      sk.nets.push_back(std::move(G));
    }
    // The stamped trees block their nodes for every other net; a boundary
    // node goes to the glue's part of the net only when there is one (an
    // output nothing outside reads keeps its pin node in the tile's tree).
    for (const Part &pt : F.parts) {
      const StampedNet &sn = stamps[size_t(pt.stamp)].nets[pt.net];
      if (sn.role == PortRole::CLOCK)
        continue;
      RoutedNet L;
      L.name = N.name + "$tile:" + fp.insts[size_t(stamps[size_t(pt.stamp)].inst)].path;
      L.locked = true;
      rnode_t b = (sn.role == PortRole::INTERNAL || F.glue == SIZE_MAX) ? 0 : sn.bpin.rnode();
      std::vector<int32_t> map(sn.net.nodes.size(), -1);
      for (size_t k = 0; k < sn.net.nodes.size(); k++) {
        if (b && sn.net.nodes[k].rnode() == b)
          continue;
        int32_t p = sn.net.parent[k] >= 0 ? map[size_t(sn.net.parent[k])] : -1;
        map[k] = L.add(sn.net.nodes[k], p);
      }
      if (!L.nodes.empty())
        locked.push_back(std::move(L));
    }
    finals.push_back(std::move(F));
  }
  // Stamped nets the design's endpoints do not list: module outputs nothing
  // outside reads. Their stamped trees (to the boundary pin) are kept as
  // they are in every copy, locked, with no glue part.
  for (const auto &kv : parts) {
    if (seen.count(kv.first))
      continue;
    Final F;
    F.name = kv.first;
    for (const Part &pt : kv.second) {
      StampedNet &sn = stamps[size_t(pt.stamp)].nets[pt.net];
      if (sn.role != PortRole::OUT || !sn.verified || !sn.net.pins.empty()) {
        R.problems.push_back("stamped net " + kv.first + " is not in the design's physical endpoints");
        continue;
      }
      F.parts.push_back(pt);
      for (size_t k = 0; k < sn.net.nodes.size(); k++)
        if (sn.net.parent[k] < 0)
          F.roots.push_back(sn.net.nodes[k]);
      RoutedNet L = sn.net;
      L.name = kv.first + "$tile:" + fp.insts[size_t(stamps[size_t(pt.stamp)].inst)].path;
      L.locked = true;
      L.pins.clear();
      locked.push_back(std::move(L));
    }
    finals.push_back(std::move(F));
  }
  if (!R.problems.empty())
    return R;
  R.glue_nets = sk.nets.size();
  R.tile_nets = locked.size();
  for (RoutedNet &L : locked)
    sk.nets.push_back(std::move(L));
  // Bpins whose net has no glue part (an output nothing outside reads) are dropped.
  {
    std::unordered_set<std::string> have;
    for (const RoutedNet &n : sk.nets)
      have.insert(n.name);
    std::vector<BoundaryPin> b;
    for (const BoundaryPin &x : sk.constraints.bpins)
      if (have.count(x.net))
        b.push_back(x);
    sk.constraints.bpins = std::move(b);
    R.boundary_nets = sk.constraints.bpins.size();
  }

  route::FrontOptions fo;
  route::Mapping map;
  route::Problem prob = route::from_route_file(cv, sk, fo, map);
  for (route::NetSpec &ns : prob.nets) {
    if (ns.locked)
      continue;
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
  }
  route::Options ro;
  ro.threads = threads;
  ro.max_iters = max_iters;
  ro.hot_radius = 1;
  ro.verbose = verbose;
  route::Result rr = route::route(ctx, prob, ro);
  for (size_t i = 0; i < prob.nets.size() && i < rr.nets.size(); i++)
    for (rnode_t sn : rr.nets[i].sink_nodes)
      if (!sn) {
        unrouted_nets.insert(prob.nets[i].name);
        break;
      }
  R.iterations = int(rr.iters.size());
  R.glue_nodes = rr.nodes_used;
  RouteFile gout = route::to_route_file(cv, sk, prob, map, rr);
  if (!rr.ok) {
    R.problems.push_back("glue route: " + std::to_string(rr.overused) + " overused nodes after " +
                         std::to_string(rr.iters.size()) + " iterations");
    for (size_t i = 0; i < rr.problems.size() && i < 20; i++)
      R.problems.push_back(rr.problems[i]);
  }

  // Merge: per net, the stamped parts and the glue tree, joined at the boundary nodes.
  R.route.header = ph.endpoints.header;
  R.reference.header = ph.endpoints.header;
  for (const Final &F : finals) {
    RoutedNet out;
    out.name = F.name;
    std::unordered_map<rnode_t, int32_t> idx;
    auto add_tree = [&](const RoutedNet &t) {
      std::vector<int32_t> m(t.nodes.size(), -1);
      for (size_t k = 0; k < t.nodes.size(); k++) {
        rnode_t r = t.nodes[k].rnode();
        auto it = idx.find(r);
        if (it != idx.end()) {
          m[k] = it->second; // the boundary node, already in from the other side
          continue;
        }
        int32_t p = t.parent[k] >= 0 ? m[size_t(t.parent[k])] : -1;
        m[k] = out.add(t.nodes[k], p);
        idx[r] = m[k];
      }
    };
    // Order: trees driving the net first (stamped OUT/INTERNAL parts), then the glue, then IN parts.
    for (const Part &pt : F.parts) {
      const StampedNet &sn = stamps[size_t(pt.stamp)].nets[pt.net];
      if (sn.role == PortRole::OUT || sn.role == PortRole::INTERNAL)
        add_tree(sn.net);
    }
    bool dedicated_only = false;
    if (F.glue != SIZE_MAX) {
      const RoutedNet &g = gout.nets[F.glue];
      add_tree(g);
      for (const PortNode &p : g.pins)
        out.pins.push_back(p);
      out.locked = false;
      dedicated_only = g.locked;
    }
    for (const Part &pt : F.parts) {
      const StampedNet &sn = stamps[size_t(pt.stamp)].nets[pt.net];
      if (sn.role == PortRole::IN)
        add_tree(sn.net);
      if (sn.role != PortRole::CLOCK)
        for (const PortNode &p : sn.net.pins)
          out.pins.push_back(p);
    }
    out.locked = dedicated_only;
    R.nodes += out.nodes.size();
    RoutedNet ref;
    ref.name = F.name;
    ref.locked = out.locked;
    for (const Node &n : F.roots)
      ref.add(n, -1);
    ref.pins = F.pins;
    if (out.locked) { // dedicated connections (no nodes) are compared as they are
      ref = out;
    }
    R.route.nets.push_back(std::move(out));
    R.reference.nets.push_back(std::move(ref));
  }
  R.secs = timer.secs();
  R.ok = rr.ok;
  return R;
}
} // namespace

} // namespace qcv::tile
