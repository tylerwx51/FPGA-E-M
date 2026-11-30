// Placer checks (K3) on tests/data/small.json, packed in memory:
//   - E2, E1 and the E4 knobs give placements the independent checker accepts;
//   - same seed -> identical .place; another seed -> still legal;
//   - region constraint (--region and a region in the input .place);
//   - partial placement: half the objects fixed at a previous result;
//   - the checker itself rejects broken placements (site used twice, chain
//     out of order or at a disallowed head, fixed object moved, object
//     outside its region, ALM on a non-ALM site, missing object).
// The calibration designs are placed by ctest entries in tests/k3.cmake;
//   test_place <netlist.json> <pack> <place> [quartus.pin]
// runs the partial-placement check on such a design.
#include "check.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "netlist/netlist.h"
#include "place/placer.h"
#include "prepack/prepack.h"
#include "util/text.h"

#include <cstdio>
#include <map>

using namespace qcv;

namespace {

bool legal(Device &dev, const Netlist &nl, const PackedNetlist &pk, const PlaceFile &pl, place::CheckOptions co = {},
           const char *what = "") {
  co.skip_types = {"BNONE"};
  place::CheckReport r = place::check(dev, nl, pk, pl, co);
  if (!r.errors.empty())
    fprintf(stderr, "%s: %s", what, r.text().c_str());
  return r.errors.empty();
}

size_t count_errors(Device &dev, const Netlist &nl, const PackedNetlist &pk, const PlaceFile &pl,
                    place::CheckOptions co = {}) {
  co.skip_types = {"BNONE"};
  return place::check(dev, nl, pk, pl, co).errors.size();
}

Placement *find(PlaceFile &pf, const std::string &n) {
  for (auto &p : pf.objs)
    if (p.obj == n)
      return &p;
  return nullptr;
}

} // namespace

// Partial placement on a real design: chains/groups/objects of every second
// "unit" fixed at the given result, the rest re-placed with another seed.
static int partial_design(const char *json, const char *packf, const char *placef, const char *pins) {
  Netlist nl = read_yosys_json(json);
  PackedNetlist pk = read_pack(packf);
  PlaceFile prev = read_place(placef);
  Device dev;
  std::map<std::string, std::string> head;
  for (const auto &ch : pk.chains)
    for (const auto &x : ch.alms)
      head[x] = ch.alms[0];
  for (const auto &g : pk.labs)
    for (const auto &x : g.alms)
      head[x] = g.alms[0];
  std::map<std::string, size_t> index;
  for (size_t i = 0; i < prev.objs.size(); i++)
    index[prev.objs[i].obj] = i;
  PlaceFile fixed = prev;
  size_t nfix = 0;
  for (size_t i = 0; i < fixed.objs.size(); i++) {
    auto h = head.find(fixed.objs[i].obj);
    size_t k = h == head.end() ? i : index[h->second];
    if (k % 2 || fixed.objs[i].locked) {
      fixed.objs[i].locked = true;
      nfix++;
    } else {
      fixed.objs[i].placed = false;
    }
  }
  place::Inputs in;
  in.init = &fixed;
  if (pins && *pins)
    in.pin_fix = place::read_quartus_pin(pins);
  place::Options opt;
  opt.seed = 11;
  opt.verbose = false;
  opt.chain_fill = true;
  opt.chain_mid = true;    // the command's chain defaults (docs/placer.md 1): the input
  opt.chain_bypass = true; // placement may use them, and the freed chains need them to fit
  place::Result r = place::run(dev, nl, pk, in, opt);
  place::CheckOptions co;
  co.chain_mid = true;
  co.chain_bypass = true;
  co.constraints = &fixed;
  place::CheckReport cr = place::check(dev, nl, pk, r.place, co);
  printf("partial   %zu of %zu objects fixed; re-placed: hpwl %.0f (previous run's file: see its log)\n%s", nfix,
         fixed.objs.size(), r.hpwl, cr.text().c_str());
  CHECK(cr.errors.empty());
  CHECK(nfix > 0 && nfix < fixed.objs.size());
  return check_result("place_partial");
}

int main(int argc, char **argv) {
  // QCV_LAB_INPUTS=N: the strict LAB input rule of qcvfitter build (docs/flow.md 3.2).
  if (const char *li = getenv("QCV_LAB_INPUTS")) {
    alm::set_default_ext_inputs(atoi(li));
    alm::set_local_drives_only(true);
  }
  if (argc >= 4)
    return partial_design(argv[1], argv[2], argv[3], argc >= 5 ? argv[4] : "");
  Netlist nl = read_yosys_json(std::string(QCV_TEST_DIR) + "/data/small.json");
  PrepackStats st;
  PackedNetlist pk = prepack(nl, PrepackOptions{}, st);
  CHECK(pk.validate().empty());
  CHECK(!pk.chains.empty());
  Device dev;

  place::Inputs in;
  in.skip_types = {"BNONE"}; // (small.json's tristate buffer is now inside its open-drain pad block, F2a)
  place::Options opt;
  opt.verbose = false;

  // E2 default, determinism.
  place::Result a = place::run(dev, nl, pk, in, opt);
  CHECK(legal(dev, nl, pk, a.place, {}, "e2"));
  CHECK_EQ(a.alms, pk.alms.size());
  CHECK_EQ(a.blocks, pk.blocks.size());
  place::Result a2 = place::run(dev, nl, pk, in, opt);
  CHECK(write_place(a.place) == write_place(a2.place));
  {
    place::Options o2 = opt;
    o2.seed = 7;
    place::Result b = place::run(dev, nl, pk, in, o2);
    CHECK(legal(dev, nl, pk, b.place, {}, "e2 seed 7"));
  }
  // Threads (small designs fall back to the serial loop) and determinism.
  {
    place::Options o2 = opt;
    o2.threads = 4;
    place::Result b = place::run(dev, nl, pk, in, o2), c = place::run(dev, nl, pk, in, o2);
    CHECK(legal(dev, nl, pk, b.place, {}, "threads"));
    CHECK(write_place(b.place) == write_place(c.place));
  }
  // E1 and E4 knobs.
  for (int mode = 0; mode < 4; mode++) {
    place::Options o2 = opt;
    o2.e1 = mode & 1;
    o2.chain_mid = o2.chain_fill = (mode & 2) != 0;
    place::Result b = place::run(dev, nl, pk, in, o2);
    place::CheckOptions co;
    co.chain_mid = o2.chain_mid;
    co.chain_fill_rule = !o2.chain_fill;
    CHECK(legal(dev, nl, pk, b.place, co, "e1/e4"));
  }

  // Region: --region confines ALMs and M10K/DSP blocks.
  {
    place::Inputs in2 = in;
    in2.region.push_back({30, 20, 33, 23});
    place::Result b = place::run(dev, nl, pk, in2, opt);
    place::CheckOptions co;
    co.region = in2.region;
    CHECK(legal(dev, nl, pk, b.place, co, "region"));
    for (const Placement &p : b.place.objs)
      if (p.site.bt == CV::LAB || p.site.bt == CV::MLAB)
        CHECK(p.site.x >= 30 && p.site.x <= 33 && p.site.y >= 20 && p.site.y <= 23);
  }
  // Region from an input .place (default-region and region=).
  {
    PlaceFile c;
    c.header.kind = "place";
    c.header.netlist = pk.header.netlist;
    c.constraints.add_region("r").rects.push_back({10, 40, 14, 44});
    c.constraints.add_region("r2").rects.push_back({60, 10, 61, 11});
    c.constraints.default_region = "r";
    std::string lone; // an ALM outside chains and groups
    {
      std::map<std::string, int> member;
      for (const auto &ch : pk.chains)
        for (const auto &x : ch.alms)
          member[x] = 1;
      for (const auto &g : pk.labs)
        for (const auto &x : g.alms)
          member[x] = 1;
      for (const auto &al : pk.alms)
        if (!member.count(al.name)) {
          lone = al.name;
          break;
        }
    }
    Placement p;
    p.obj = lone;
    p.region = "r2";
    c.objs.push_back(p);
    place::Inputs in2 = in;
    in2.init = &c;
    place::Result b = place::run(dev, nl, pk, in2, opt);
    place::CheckOptions co;
    co.constraints = &c;
    CHECK(legal(dev, nl, pk, b.place, co, "input regions"));
    const Placement *q = b.place.find(lone);
    CHECK(q && q->site.x >= 60 && q->site.x <= 61 && q->site.y >= 10 && q->site.y <= 11);
  }

  // Partial placement: every second object fixed at the first result.
  {
    // Chains and groups are fixed or free as a whole (decided by their head).
    PlaceFile fixed = a.place;
    std::map<std::string, std::string> head;
    for (const auto &ch : pk.chains)
      for (const auto &x : ch.alms)
        head[x] = ch.alms[0];
    for (const auto &g : pk.labs)
      for (const auto &x : g.alms)
        head[x] = g.alms[0];
    std::map<std::string, size_t> index;
    for (size_t i = 0; i < fixed.objs.size(); i++)
      index[fixed.objs[i].obj] = i;
    std::vector<size_t> fixed_idx;
    for (size_t i = 0; i < fixed.objs.size(); i++) {
      auto h = head.find(fixed.objs[i].obj);
      size_t k = h == head.end() ? i : index[h->second];
      if (k % 2) {
        fixed.objs[i].locked = true;
        fixed_idx.push_back(i);
      } else {
        fixed.objs[i].placed = false;
      }
    }
    CHECK(!fixed_idx.empty() && fixed_idx.size() < fixed.objs.size());
    place::Inputs in2 = in;
    in2.init = &fixed;
    place::Options o2 = opt;
    o2.seed = 3;
    place::Result b = place::run(dev, nl, pk, in2, o2);
    place::CheckOptions co;
    co.constraints = &fixed;
    CHECK(legal(dev, nl, pk, b.place, co, "partial"));
    for (size_t i : fixed_idx) {
      const Placement *q = b.place.find(fixed.objs[i].obj);
      CHECK(q && q->site == fixed.objs[i].site && q->locked);
    }
    // --refine: unlocked input positions are a start, the rest still fixed.
    o2.refine = true;
    place::Result c = place::run(dev, nl, pk, in2, o2);
    CHECK(legal(dev, nl, pk, c.place, co, "refine"));
  }

  // Relative output and back: translate keeps legality.
  {
    PlaceFile rel = a.place;
    rel.translate(-5, -5);
    rel.header.relative = true;
    PlaceFile back = parse_place(write_place(rel), "rel");
    back.translate(5, 5);
    back.header.relative = false;
    CHECK(legal(dev, nl, pk, back, {}, "relative round trip"));
  }

  // The checker rejects broken placements.
  {
    // Two objects on one site.
    PlaceFile b = a.place;
    Placement *x = nullptr, *y = nullptr;
    for (auto &p : b.objs)
      if (p.site.bt == CV::LAB || p.site.bt == CV::MLAB) {
        if (!x)
          x = &p;
        else if (!y && p.site != x->site) {
          y = &p;
          break;
        }
      }
    CHECK(x && y);
    y->site = x->site;
    CHECK(count_errors(dev, nl, pk, b) > 0);
  }
  {
    // Chain out of order: swap the slots of the first chain's first two ALMs.
    PlaceFile b = a.place;
    const auto &ch = pk.chains[0].alms;
    if (ch.size() >= 2) {
      Placement *p0 = find(b, ch[0]), *p1 = find(b, ch[1]);
      std::swap(p0->site, p1->site);
      CHECK(count_errors(dev, nl, pk, b) > 0);
    }
    // Chain head at ALM 5: rejected unless chain_mid.
    PlaceFile c = a.place;
    for (size_t k = 0; k < ch.size(); k++) {
      Placement *p = find(c, ch[k]);
      int off = 5 + int(k);
      const Placement *h = find(a.place, ch[0]);
      p->site = {h->site.bt, h->site.x, h->site.y - off / 10, off % 10}; // same column, head at ALM 5
    }
    place::CheckOptions co;
    size_t e0 = count_errors(dev, nl, pk, c, co);
    co.chain_mid = true;
    size_t e1 = count_errors(dev, nl, pk, c, co);
    CHECK(e0 > e1);
  }
  {
    // ALM on an M10K site, block on a LAB site, a missing object.
    PlaceFile b = a.place;
    for (auto &p : b.objs)
      if (p.site.bt == CV::LAB) {
        p.site = {CV::M10K, 5, 10, 0};
        break;
      }
    CHECK(count_errors(dev, nl, pk, b) > 0);
    PlaceFile c = a.place;
    c.objs.pop_back();
    CHECK(count_errors(dev, nl, pk, c) > 0);
    place::CheckOptions co;
    co.require_all = false;
    CHECK_EQ(count_errors(dev, nl, pk, c, co), size_t(0));
  }
  {
    // Fixed object at its site: fine; moved: rejected. Object outside its region.
    PlaceFile cons = a.place;
    cons.objs[0].locked = true;
    PlaceFile b = a.place;
    place::CheckOptions co;
    co.constraints = &cons;
    CHECK_EQ(count_errors(dev, nl, pk, b, co), size_t(0));
    // Move it to some free LAB slot far away.
    std::map<std::tuple<int, int, int>, int> used;
    for (auto &p : b.objs)
      used[{p.site.x, p.site.y, p.site.z}] = 1;
    for (const Site &s : dev.sites(CV::LAB))
      if (!used.count({s.x, s.y, s.z}) && std::abs(s.x - b.objs[0].site.x) > 3 && b.objs[0].site.bt == CV::LAB) {
        b.objs[0].site = s;
        break;
      }
    if (b.objs[0].site != a.place.objs[0].site)
      CHECK(count_errors(dev, nl, pk, b, co) > 0);
    PlaceFile r = a.place;
    r.constraints.add_region("tiny").rects.push_back({0, 0, 0, 0});
    r.objs[0].region = "tiny";
    CHECK(count_errors(dev, nl, pk, r) > 0);
  }
  return check_result("place");
}
