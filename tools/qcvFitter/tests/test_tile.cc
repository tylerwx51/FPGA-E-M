// D2-D4 (docs/tiles.md): region check, floorplan, tile fit and stamping.
//
//   test_tile [<hier.json>]      default: tests/d2/d2_tiles.json
//
// Checks:
//   - the region check reproduces G2's table (gates/G2/REPORT.md): valid
//     shifts along a DSP column by multiples of 4 rows, invalid by 2 rows,
//     across row 32, between DSP columns; clock taps the same where valid;
//   - path_less orders instance paths by their numbers;
//   - the floorplan of the D2 test design: pe x4 and mix x3 tiled, every
//     class member verified against its representative, the file round trip
//     is exact, tiles and glue cover every tile position exactly once;
//   - a tile fit of the pe class (placed, routed inside its region, route
//     check), stamped at every member with every node, edge, pin and site
//     verified; a corrupted node and a shift that is not a class shift are
//     both reported as stamp errors.
#include "alm/alm.h"
#include "check.h"
#include "netlist/netlist.h"
#include "route/router.h"
#include "tile/floorplan.h"
#include "tile/region_check.h"
#include "tile/tile.h"
#include "util/text.h"

#include <map>

using namespace qcv;

int main(int argc, char **argv) {
  std::string json = argc > 1 ? argv[1] : std::string(QCV_TEST_DIR) + "/d2/d2_tiles.json";
  Device dev;
  Timer t;
  tile::RegionCheck rc(dev.cv());
  printf("region check index %.2f s\n", rc.build_secs);

  // G2's table (gates/G2/REPORT.md, "Valid shifts" and "Verification").
  struct Case {
    Rect r;
    int dx, dy;
    bool ok;
  } cases[] = {
      {{11, 2, 25, 7}, 0, 4, true},    {{11, 2, 25, 7}, 0, 24, true},  {{11, 4, 25, 9}, 0, 20, true},
      {{11, 33, 25, 38}, 0, 36, true}, {{26, 2, 43, 7}, 0, 24, true},  {{26, 39, 43, 44}, 0, 32, true},
      {{45, 2, 66, 7}, 0, 24, true},   {{67, 4, 88, 9}, 0, 20, true},  {{11, 36, 25, 41}, 0, 2, false},
      {{11, 26, 25, 31}, 0, 7, false}, {{11, 2, 25, 7}, 0, 31, false}, {{26, 33, 43, 38}, 0, 8, false},
      {{10, 7, 25, 12}, 0, 8, false},  {{18, 8, 22, 13}, 12, 0, false}, {{11, 69, 25, 74}, 0, 4, false},
  };
  for (const Case &c : cases) {
    tile::RegionCmp r = rc.compare(c.r, c.dx, c.dy);
    if (r.stampable() != c.ok)
      fprintf(stderr, "region %d,%d..%d,%d shift (%d,%d): expected %s, got %s %s\n", c.r.x0, c.r.y0, c.r.x1, c.r.y1, c.dx,
              c.dy, c.ok ? "valid" : "invalid", r.stampable() ? "valid" : "invalid", r.why.c_str());
    CHECK_EQ(r.stampable(), c.ok);
  }
  printf("region checks %.2f s\n", t.secs());

  CHECK(tile::path_less("g[2].u", "g[10].u"));
  CHECK(!tile::path_less("g[10].u", "g[2].u"));
  CHECK(tile::path_less("a.b", "a.c"));

  // Floorplan of the D2 design, under build's rules.
  alm::set_default_ext_inputs(36);
  alm::set_local_drives_only(true);
  Netlist nl = read_yosys_json(json);
  tile::DesignPack dp = tile::pack_design(nl, nullptr, true, true);
  std::vector<std::pair<int32_t, const PackedNetlist *>> mp;
  for (auto &m : dp.modules)
    mp.push_back({m.first, &m.second});
  tile::Floorplan fp = tile::make_floorplan(dev, rc, nl, mp, tile::FloorOptions());
  printf("%s", fp.text().c_str());
  std::map<std::string, int> tiled;
  for (const tile::FpInst &i : fp.insts)
    if (i.cls >= 0)
      tiled[fp.modules[size_t(i.module)].need.name]++;
  CHECK_EQ(tiled["pe"], 4);
  CHECK_EQ(tiled["mix"], 3);
  for (const tile::FpClass &c : fp.classes)
    for (int m : c.members) {
      const tile::FpInst &i = fp.insts[size_t(m)];
      CHECK(rc.compare(c.rep, 0, i.dy).stampable());
      CHECK_EQ(i.rect.y0 - c.rep.y0, i.dy);
    }
  std::string text = tile::write_floorplan(fp);
  tile::Floorplan back = tile::parse_floorplan(text, "round-trip");
  CHECK_EQ(tile::write_floorplan(back), text);
  tile::bind_floorplan(back, nl);
  std::vector<int> cover(size_t(dev.width()) * size_t(dev.height()), 0);
  auto mark = [&](const Rect &r) {
    for (int x = r.x0; x <= r.x1; x++)
      for (int y = r.y0; y <= r.y1; y++)
        cover[size_t(x) * size_t(dev.height()) + size_t(y)]++;
  };
  for (const tile::FpInst &i : fp.insts)
    if (i.cls >= 0)
      mark(i.rect);
  for (const Rect &r : fp.glue)
    mark(r);
  size_t bad = 0;
  for (int c : cover)
    bad += c != 1;
  CHECK_EQ(bad, size_t(0));

  // Tile fit of the pe class and stamping.
  int pe_cls = -1;
  for (const tile::FpClass &c : fp.classes)
    if (fp.modules[size_t(c.module)].need.name == "pe")
      pe_cls = c.id;
  CHECK(pe_cls >= 0);
  if (pe_cls >= 0) {
    const tile::FpClass &c = fp.classes[size_t(pe_cls)];
    int32_t mi = nl.find_module("pe");
    const Netlist &def = *nl.modules[size_t(mi)].def;
    const PackedNetlist *pk = nullptr;
    for (auto &m : dp.modules)
      if (m.first == mi)
        pk = &m.second;
    std::vector<int> dys;
    for (int m : c.members)
      dys.push_back(fp.insts[size_t(m)].dy);
    std::vector<Rect> others;
    for (const tile::FpInst &i : fp.insts)
      if (i.cls >= 0)
        others.push_back(i.rect);
    route::Context ctx(dev.cv(), dev.model(), 2, false);
    tile::TileFitOptions o;
    o.threads = 2;
    o.lab_inputs = 36;
    o.verbose = false;
    tile::TileResult tr = tile::fit_tile(dev, ctx, def, *pk, c.rep, dys, others, o);
    if (!tr.ok)
      fprintf(stderr, "tile fit: %s\n", tr.error.c_str());
    CHECK(tr.ok);
    CHECK_EQ(tr.info["route_check"], std::string("ok"));
    if (tr.ok) {
      for (int m : c.members) {
        tile::Stamp s = tile::stamp_tile(dev, nl, def, tr, fp.insts[size_t(m)], m, ctx);
        for (auto &e : s.rep.errors)
          fprintf(stderr, "unexpected: %s\n", e.c_str());
        CHECK(s.rep.errors.empty());
        CHECK(s.rep.nodes > 0 && s.rep.pins > 0 && s.rep.sites > 0);
      }
      // A node that does not exist at the target is reported, and its net marked for repair.
      tile::TileResult bad_node = tr;
      for (RoutedNet &n : bad_node.route.nets)
        if (n.nodes.size() > 2) {
          n.nodes[1].z += 900;
          break;
        }
      tile::Stamp s1 = tile::stamp_tile(dev, nl, def, bad_node, fp.insts[size_t(c.members[0])], c.members[0], ctx);
      CHECK(!s1.rep.errors.empty());
      bool unverified = false;
      for (auto &sn : s1.nets)
        unverified |= !sn.verified;
      CHECK(unverified);
      // A shift by 2 rows is not a translation of this graph: edges are missing.
      tile::FpInst moved = fp.insts[size_t(c.members[0])];
      moved.dy = 2;
      moved.rect.y0 += 2;
      moved.rect.y1 += 2;
      tile::Stamp s2 = tile::stamp_tile(dev, nl, def, tr, moved, c.members[0], ctx);
      printf("shift by 2 rows: %zu stamp errors (expected some)\n", s2.rep.errors.size());
      CHECK(!s2.rep.errors.empty());
    }
  }
  printf("total %.2f s\n", t.secs());
  return check_result("tile");
}
