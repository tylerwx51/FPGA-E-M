// Router (K4) unit test on qfit's calib_logic design (Quartus routing reduced
// to its endpoints, tests/data/route): route it, check it with the
// independent checker, then show that the checker catches each kind of
// broken result; LUT input permutation, locked nets and regions.
#include "check.h"
#include "device/device.h"
#include "formats/route.h"
#include "route/check.h"
#include "route/frontend.h"
#include "route/graph.h"
#include "route/router.h"

#include <random>

using namespace qcv;
using namespace qcv::route;

static bool has_error(const CheckReport &r, const std::string &what) {
  for (const auto &e : r.errors)
    if (e.find(what) != std::string::npos)
      return true;
  return false;
}

static RouteFile run(Context &ctx, const CV &cv, const RouteFile &in, const FrontOptions &fo, Result &res) {
  Mapping m;
  Problem p = from_route_file(cv, in, fo, m);
  Options o;
  o.threads = 4;
  o.verbose = false;
  o.bb_margin = 10;
  o.hot_radius = 0;
  res = route::route(ctx, p, o);
  return to_route_file(cv, in, p, m, res);
}

int main() {
  Device dev;
  const CV &cv = dev.cv();
  Context ctx(cv, dev.model(), 4, false);
  RouteFile ep = read_route(std::string(QCV_TEST_DIR) + "/data/route/calib_logic.ep.route");

  // 1. Route from endpoints; independent check passes.
  Result res;
  FrontOptions fo;
  RouteFile out = run(ctx, cv, ep, fo, res);
  CHECK(res.ok);
  CHECK_EQ(res.overused, size_t(0));
  CheckReport rep = check_route(cv, ep, out, {});
  CHECK(rep.ok);
  CHECK_EQ(rep.nets, ep.nets.size());
  if (!rep.ok)
    for (auto &e : rep.errors)
      fprintf(stderr, "  %s\n", e.c_str());

  // 2. The checker catches broken results. Pick a net with a path of >= 3 nodes.
  size_t a = 0;
  while (a < out.nets.size() && out.nets[a].nodes.size() < 4)
    a++;
  CHECK(a < out.nets.size());
  size_t b = (a + 1) % out.nets.size();
  {
    RouteFile bad = out; // parent that is not a source of the node
    RoutedNet &n = bad.nets[a];
    n.parent[n.nodes.size() - 1] = 0;
    CheckReport r = check_route(cv, ep, bad, {});
    CHECK(!r.ok && has_error(r, "no edge"));
  }
  {
    RouteFile bad = out; // a node in two nets
    bad.nets[b].add(bad.nets[a].nodes[1], 0);
    CheckReport r = check_route(cv, ep, bad, {});
    CHECK(!r.ok && has_error(r, "is used by nets"));
  }
  {
    RouteFile bad = out; // a pin no longer reached: drop the leaf behind the first pin
    RoutedNet &n = bad.nets[a];
    rnode_t leaf = cv.pnode_to_rnode(n.pins[0].pnode());
    RoutedNet m;
    m.name = n.name;
    m.pins = n.pins;
    std::vector<int32_t> map(n.nodes.size(), -1);
    for (size_t k = 0; k < n.nodes.size(); k++)
      if (n.nodes[k].rnode() != leaf)
        map[k] = m.add(n.nodes[k], n.parent[k] < 0 ? -1 : map[size_t(n.parent[k])]);
    n = m;
    CheckReport r = check_route(cv, ep, bad, {});
    CHECK(!r.ok && has_error(r, "not reached"));
  }
  {
    RouteFile bad = out; // pins changed
    bad.nets[a].pins.pop_back();
    CheckReport r = check_route(cv, ep, bad, {});
    CHECK(!r.ok && has_error(r, "pins differ"));
  }
  {
    RouteFile bad = out; // a root the input did not give
    bad.nets[a].parent[1] = -1;
    CheckReport r = check_route(cv, ep, bad, {});
    CHECK(!r.ok && has_error(r, "is not a source"));
  }
  {
    RouteFile bad = out; // a net missing
    bad.nets.pop_back();
    CheckReport r = check_route(cv, ep, bad, {});
    CHECK(!r.ok && has_error(r, "missing from the output"));
  }
  {
    RouteFile ref = out, bad = out; // locked net changed
    ref.nets[a].locked = true;
    bad.nets[a].locked = true;
    bad.nets[a] = out.nets[b];
    bad.nets[a].name = out.nets[a].name;
    bad.nets[a].locked = true;
    CheckReport r = check_route(cv, ref, bad, {});
    CHECK(!r.ok && has_error(r, "was changed"));
  }
  {
    RouteFile ref = ep; // region violated
    Region &g = ref.constraints.add_region("tiny");
    g.rects.push_back({0, 0, 1, 1});
    ref.nets[a].region = "tiny";
    CheckReport r = check_route(cv, ref, out, {});
    CHECK(!r.ok && has_error(r, "outside region"));
  }

  // 3. LUT input permutation (test mode): pins may move within an ALM.
  {
    Result rp;
    FrontOptions fp;
    fp.permute_alm = true;
    RouteFile op = run(ctx, cv, ep, fp, rp);
    CHECK(rp.ok);
    CheckOptions co;
    co.permute_alm = true;
    CheckReport r = check_route(cv, ep, op, co);
    CHECK(r.ok);
    size_t moved = 0;
    for (size_t i = 0; i < op.nets.size(); i++)
      for (size_t k = 0; k < op.nets[i].pins.size() && k < ep.nets[i].pins.size(); k++)
        moved += op.nets[i].pins[k] != ep.nets[i].pins[k];
    printf("permutation: %zu of the pins moved, %zu nodes (fixed pins: %zu)\n", moved, rp.nodes_used, res.nodes_used);
    CHECK(moved > 0);
  }

  // 4. Incremental: lock 90% of the routed nets, reroute the rest from endpoints.
  {
    RouteFile in = out;
    std::mt19937 rng(7);
    size_t freed = 0;
    for (RoutedNet &n : in.nets) {
      if (rng() % 10 == 0) {
        RoutedNet e;
        e.name = n.name;
        e.pins = n.pins;
        for (size_t k = 0; k < n.nodes.size(); k++)
          if (n.parent[k] < 0)
            e.add(n.nodes[k], -1);
        n = e;
        freed++;
      } else
        n.locked = true;
    }
    Result ri;
    RouteFile oi = run(ctx, cv, in, fo, ri);
    CHECK(ri.ok);
    CheckReport r = check_route(cv, in, oi, {});
    CHECK(r.ok);
    CHECK_EQ(r.locked, in.nets.size() - freed);
  }

  // 5. Region: nets whose routed tree lies in a rectangle, confined to it,
  //    everything else locked.
  {
    RouteFile in = out;
    Rect rect{0, 0, 0, 0};
    // the bounding box of the design's middle: around the first net's root
    int cx = out.nets[a].nodes[0].x, cy = out.nets[a].nodes[0].y;
    rect = {cx - 6, cy - 6, cx + 6, cy + 6};
    in.constraints.add_region("R").rects.push_back(rect);
    size_t inside = 0;
    for (RoutedNet &n : in.nets) {
      bool ok = true;
      for (const Node &x : n.nodes)
        ok &= rect.contains(x.x, x.y);
      if (!ok) {
        n.locked = true;
        continue;
      }
      RoutedNet e;
      e.name = n.name;
      e.region = "R";
      e.pins = n.pins;
      for (size_t k = 0; k < n.nodes.size(); k++)
        if (n.parent[k] < 0)
          e.add(n.nodes[k], -1);
      n = e;
      inside++;
    }
    printf("region test: %zu nets inside\n", inside);
    CHECK(inside > 10);
    Result rr;
    RouteFile orr = run(ctx, cv, in, fo, rr);
    CHECK(rr.ok);
    CheckReport r = check_route(cv, in, orr, {});
    CHECK(r.ok);
  }

  // 6. Boundary pins: a net that enters through `bpin in` (its root removed)
  //    and must also leave through a `bpin out` node.
  {
    RouteFile in = ep;
    size_t k = 0, child = 0;
    for (; k < out.nets.size(); k++) {
      const RoutedNet &n = out.nets[k];
      size_t kids = 0;
      for (size_t j = 0; j < n.nodes.size(); j++)
        if (n.parent[j] == 0)
          kids++, child = j;
      if (kids == 1 && n.nodes.size() >= 4 && n.pins.size() >= 1 && !is_clock_type(n.nodes[0].type))
        break;
    }
    CHECK(k < out.nets.size());
    if (k < out.nets.size()) {
      in.nets[k].nodes.clear();
      in.nets[k].parent.clear();
      in.constraints.bpins.push_back({in.nets[k].name, out.nets[k].nodes[child], false, true});
      Result rb;
      RouteFile ob = run(ctx, cv, in, fo, rb);
      CHECK(rb.ok);
      CheckReport r = check_route(cv, in, ob, {});
      CHECK(r.ok);
      CHECK(ob.nets[k].nodes.size() > 0 && ob.nets[k].nodes[0] == out.nets[k].nodes[child]);
      in.constraints.bpins.push_back({in.nets[k].name, out.nets[k].nodes[out.nets[k].nodes.size() - 2], true, true});
      ob = run(ctx, cv, in, fo, rb);
      CHECK(rb.ok);
      r = check_route(cv, in, ob, {});
      CHECK(r.ok);
    }
  }

  // 7. Timing-driven mode: every net critical; still converges and checks.
  {
    Mapping m;
    FrontOptions ft;
    for (const RoutedNet &n : ep.nets)
      ft.crit[n.name] = 0.9f;
    Problem p = from_route_file(cv, ep, ft, m);
    Options o;
    o.threads = 4;
    o.verbose = false;
    o.timing = true;
    Result rt = route::route(ctx, p, o);
    CHECK(rt.ok);
    CheckReport r = check_route(cv, ep, to_route_file(cv, ep, p, m, rt), {});
    CHECK(r.ok);
    printf("timing-driven: %zu nodes (%zu without)\n", rt.nodes_used, res.nodes_used);
  }

  // 8. `net NAME L region=R` round-trips.
  {
    RouteFile r = parse_route("qcv-route 1\nnetlist -\norigin abs\nregion R 1 1 5 5\nnet a L region=R\nnet b region=R\n", "t");
    CHECK(r.nets.size() == 2 && r.nets[0].locked && r.nets[0].region == "R" && !r.nets[1].locked);
    RouteFile back = parse_route(write_route(r), "t2");
    CHECK(back.nets[0].region == "R" && back.nets[1].region == "R" && back.nets[0].locked);
    CHECK_THROWS(parse_route("qcv-route 1\nnet a X\n", "t3"));
  }

  // 9. Input errors are reported, not routed: a source used by two nets.
  {
    RouteFile in = ep;
    in.nets[b].nodes[0] = in.nets[a].nodes[0];
    Mapping m;
    Problem p = from_route_file(cv, in, fo, m);
    Options o;
    o.verbose = false;
    o.threads = 2;
    Result r = route::route(ctx, p, o);
    CHECK(!r.ok && !r.problems.empty());
  }
  return check_result("route");
}
