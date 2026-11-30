// Independent legality check of a .place. It shares nothing with the
// annealer's incremental state: every LAB is rebuilt from scratch from the
// file, chains are re-derived from the .pack, sites are checked against the
// device's site lists.
//
// Checks: every (kept) object placed; each on an existing site of its type
// (ALMs on LAB/MLAB sites matching the tile type); no site used twice; every
// LAB passes a fresh alm::LabState; chains occupy consecutive slots in carry
// order from an allowed head; lab groups share one LAB, MLAB groups on an
// MLAB tile; optionally no non-chain ALM in a LAB with chain ALMs; fixed (L)
// objects of the constraint file at their sites; regions (region=,
// default-region, --region) met.
#include "place/placer.h"

#include "util/text.h"

#include <algorithm>
#include <map>
#include <set>
#include <unordered_map>

namespace qcv::place {

std::string CheckReport::text() const {
  std::string s = "check     " + std::to_string(alms) + " ALMs, " + std::to_string(blocks) + " blocks, " +
                  std::to_string(labs) + " LABs, " + std::to_string(chains) + " chains: ";
  if (trusted)
    s = "check     " + std::to_string(trusted) +
        " decoded ALMs in modes the pack cannot describe: LAB rules checked with every net they read as an input\n" + s;
  if (errors.empty())
    return s + "legal\n";
  s += std::to_string(errors.size()) + " problems\n";
  for (size_t i = 0; i < errors.size() && i < 20; i++)
    s += "  illegal: " + errors[i] + "\n";
  return s;
}

CheckReport check(Device &dev, const Netlist &nl, const PackedNetlist &pack, const PlaceFile &pl_in,
                  const CheckOptions &opt) {
  CheckReport rep;
  auto err = [&](const std::string &e) {
    if (rep.errors.size() < 1000)
      rep.errors.push_back(e);
  };
  if (pl_in.header.relative) {
    err("relative .place: translate it first");
    return rep;
  }
  const PlaceFile &pl = pl_in;
  alm::PackReqs reqs = alm::load_pack_reqs(nl, pack, opt.unfit_pack);
  rep.trusted = reqs.trusted.size();
  for (const auto &b : reqs.bad)
    err("pack ALM rejected by the model: " + b);

  // Object table.
  std::unordered_map<std::string, int> alm_i, blk_i;
  for (size_t i = 0; i < pack.alms.size(); i++)
    alm_i[pack.alms[i].name] = int(i);
  for (size_t i = 0; i < pack.blocks.size(); i++)
    blk_i[pack.blocks[i].name] = int(i);

  // Kept objects (--only), chains and groups as a whole.
  auto kept_name = [&](const std::string &n, bool use_only) {
    for (const auto &p : opt.exclude)
      if (n.rfind(p, 0) == 0)
        return false;
    return !use_only || only_match(nl, opt.only, n);
  };
  std::vector<char> keep_a(pack.alms.size()), keep_b(pack.blocks.size());
  for (size_t i = 0; i < pack.alms.size(); i++) {
    std::string fc = pack.alms[i].name;
    for (const auto &c : pack.alms[i].cell)
      if (!c.empty()) {
        fc = c;
        break;
      }
    bool any = opt.only.empty();
    for (const auto &c : pack.alms[i].cell)
      if (!c.empty() && only_match(nl, opt.only, c))
        any = true;
    keep_a[i] = any && kept_name(fc, false);
  }
  auto whole = [&](const std::vector<std::string> &mem) {
    bool any = false;
    for (auto &n : mem)
      any |= keep_a[alm_i.at(n)] != 0;
    for (auto &n : mem)
      keep_a[alm_i.at(n)] = any;
  };
  for (const auto &c : pack.chains)
    whole(c.alms);
  for (const auto &g : pack.labs)
    whole(g.alms);
  for (size_t i = 0; i < pack.blocks.size(); i++) {
    std::string fc = pack.blocks[i].name;
    for (const auto &r : pack.blocks[i].roles)
      if (r.first.rfind("x.", 0) != 0) {
        fc = r.second;
        break;
      }
    keep_b[i] = kept_name(fc, true) && std::find(opt.skip_types.begin(), opt.skip_types.end(), pack.blocks[i].type) ==
                                     opt.skip_types.end();
  }

  // Positions.
  std::vector<const Placement *> pa(pack.alms.size(), nullptr), pb(pack.blocks.size(), nullptr);
  std::set<Site> used;
  for (const Placement &p : pl.objs) {
    std::string n = pl.header.full_name(p.obj);
    auto ia = alm_i.find(n);
    auto ib = blk_i.find(n);
    if (ia == alm_i.end() && ib == blk_i.end()) {
      err("object " + n + " is not in the pack");
      continue;
    }
    if (!p.placed)
      continue;
    if (!used.insert(p.site).second)
      err("site " + site_name(p.site) + " used twice (" + n + ")");
    if (!dev.site_exists(p.site)) {
      err(n + ": " + site_name(p.site) + " is not a site of the device");
      continue;
    }
    if (ia != alm_i.end()) {
      if (p.site.bt != CV::LAB && p.site.bt != CV::MLAB)
        err("ALM " + n + " on a " + CV::block_type_names[p.site.bt] + " site");
      pa[ia->second] = &p;
    } else {
      block_type_t bt;
      if (!block_type_from_name(pack.blocks[ib->second].type, bt) || bt != p.site.bt)
        err("block " + n + " (" + pack.blocks[ib->second].type + ") on a " + CV::block_type_names[p.site.bt] +
            " site");
      pb[ib->second] = &p;
    }
  }
  if (opt.require_all) {
    for (size_t i = 0; i < pack.alms.size(); i++)
      if (keep_a[i] && !pa[i])
        err("ALM " + pack.alms[i].name + " not placed");
    for (size_t i = 0; i < pack.blocks.size(); i++)
      if (keep_b[i] && !pb[i])
        err("block " + pack.blocks[i].name + " not placed");
  }
  for (size_t i = 0; i < pack.alms.size(); i++)
    rep.alms += pa[i] != nullptr;
  for (size_t i = 0; i < pack.blocks.size(); i++)
    rep.blocks += pb[i] != nullptr;

  // LABs from scratch.
  std::vector<std::vector<int32_t>> chains = pack_chains(nl, pack, opt.unfit_pack);
  std::vector<char> in_chain(pack.alms.size(), 0);
  for (const auto &c : chains)
    for (int32_t i : c)
      in_chain[i] = 1;
  std::map<std::pair<int, int>, std::vector<int>> labs;
  for (size_t i = 0; i < pack.alms.size(); i++)
    if (pa[i])
      labs[{pa[i]->site.x, pa[i]->site.y}].push_back(int(i));
  rep.labs = labs.size();
  for (auto &kv : labs) {
    int x = kv.first.first, y = kv.first.second;
    bool mlab = dev.is_mlab(x, y);
    alm::LabState st(mlab);
    int nch = 0, nfr = 0;
    for (int i : kv.second) {
      if (pa[i]->site.bt != (mlab ? CV::MLAB : CV::LAB))
        err("ALM " + pack.alms[i].name + ": site type " + CV::block_type_names[pa[i]->site.bt] +
            " does not match the tile");
      st.add(reqs.sum[i]);
      (in_chain[i] ? nch : nfr)++;
    }
    std::string why = st.why();
    if (!why.empty())
      err("LAB " + std::to_string(x) + "." + std::to_string(y) + ": " + why);
    if (opt.chain_fill_rule && nch && nfr)
      err("LAB " + std::to_string(x) + "." + std::to_string(y) + " holds chain and non-chain ALMs");
  }

  // Chains. ALM 0 -> 9 within a LAB, then to the LAB below (y - 1); the
  // carry leaves a LAB from ALM 9, or from ALM 4 of an MLAB tile (bypass),
  // and enters at ALM 0, or at ALM 5 of a LAB tile (bypass); at most one chain
  // leaves each LAB. Heads at ALM 0, at 5 with chain_mid, anywhere for a
  // carry-initialiser head with chain_any.
  std::map<std::pair<int, int>, int> exits;
  for (const auto &c : chains) {
    const Placement *h = pa[c[0]];
    if (!h)
      continue;
    rep.chains++;
    std::string cname = pack.alms[c[0]].name;
    int z0 = h->site.z;
    if (!(z0 == 0 || (opt.chain_mid && z0 == 5) || (opt.chain_any && chain_head_free(nl, pack, c[0]))))
      err("chain " + cname + " starts at ALM " + std::to_string(z0));
    for (size_t k = 1; k < c.size(); k++) {
      const Placement *p = pa[c[k - 1]], *q = pa[c[k]];
      bool ok = q && q->site.x == p->site.x;
      if (ok && q->site.y == p->site.y) {
        ok = q->site.z == p->site.z + 1;
      } else if (ok && q->site.y == p->site.y - 1) {
        bool out9 = p->site.z == 9, out4 = opt.chain_bypass && p->site.z == 4 && dev.is_mlab(p->site.x, p->site.y);
        bool in0 = q->site.z == 0, in5 = opt.chain_bypass && q->site.z == 5 && !dev.is_mlab(q->site.x, q->site.y);
        ok = (out9 || out4) && (in0 || in5);
        exits[{p->site.x, p->site.y}]++;
      } else {
        ok = false;
      }
      if (!ok) {
        err("chain " + cname + ": ALM " + std::to_string(k) + " (" + pack.alms[c[k]].name + ") not in carry order");
        break;
      }
    }
  }
  for (auto &e : exits)
    if (e.second > 1)
      err("LAB " + std::to_string(e.first.first) + "." + std::to_string(e.first.second) + ": " +
          std::to_string(e.second) + " chains leave it downward (one carry out)");
  // Groups.
  for (const auto &g : pack.labs) {
    const Placement *f = pa[alm_i.at(g.alms[0])];
    if (!f)
      continue;
    for (auto &n : g.alms) {
      const Placement *p = pa[alm_i.at(n)];
      if (!p || p->site.x != f->site.x || p->site.y != f->site.y)
        err("lab group " + g.name + " is split");
    }
    if (g.mlab && !dev.is_mlab(f->site.x, f->site.y))
      err("MLAB group " + g.name + " not on an MLAB tile");
  }

  // Fixed objects and regions.
  auto in_region = [&](const Constraints &c, const std::string &rn, const Site &s, bool &found) {
    const Region *r = c.region(rn);
    found = r != nullptr;
    return r && r->contains(s.x, s.y);
  };
  auto has_kind_sites = [&](const Region &r, const Site &s) {
    // default regions bind only object kinds with sites inside them
    for (const Rect &rc : r.rects)
      for (int x = std::max(0, rc.x0); x <= std::min(dev.width() - 1, rc.x1); x++)
        for (int y = std::max(0, rc.y0); y <= std::min(dev.height() - 1, rc.y1); y++)
          for (block_type_t b : dev.tile_blocks(x, y))
            if (b == s.bt || ((s.bt == CV::LAB || s.bt == CV::MLAB) && (b == CV::LAB || b == CV::MLAB)))
              return true;
    return false;
  };
  auto check_obj_regions = [&](const PlaceFile &src, bool src_is_result) {
    for (const Placement &p : src.objs) {
      std::string n = src.header.full_name(p.obj);
      const Placement *r = nullptr;
      auto ia = alm_i.find(n);
      auto ib = blk_i.find(n);
      if (ia != alm_i.end())
        r = pa[ia->second];
      else if (ib != blk_i.end())
        r = pb[ib->second];
      if (!r)
        continue;
      if (!src_is_result && p.locked && p.placed && r->site != p.site)
        err("fixed object " + n + " moved from " + site_name(p.site) + " to " + site_name(r->site));
      std::string rn = p.region.empty() ? src.constraints.default_region : p.region;
      if (rn.empty())
        continue;
      bool found = false;
      bool ok = in_region(src.constraints, rn, r->site, found);
      if (!found) {
        err(n + ": region " + rn + " not defined");
        continue;
      }
      if (!ok && p.region.empty() && !has_kind_sites(*src.constraints.region(rn), r->site))
        continue;
      if (!ok)
        err(n + " at " + site_name(r->site) + " is outside region " + rn);
    }
  };
  check_obj_regions(pl, true);
  if (opt.constraints)
    check_obj_regions(*opt.constraints, false);
  if (!opt.region.empty()) {
    Region r;
    r.rects = opt.region;
    auto in_cli = [&](const Placement *p) { return r.contains(p->site.x, p->site.y); };
    for (size_t i = 0; i < pack.alms.size(); i++)
      if (pa[i] && !in_cli(pa[i]) && !(opt.constraints && opt.constraints->find(pack.alms[i].name) &&
                                       !opt.constraints->find(pack.alms[i].name)->region.empty()))
        err("ALM " + pack.alms[i].name + " outside --region");
    for (size_t i = 0; i < pack.blocks.size(); i++)
      if (pb[i] && (pb[i]->site.bt == CV::M10K || pb[i]->site.bt == CV::DSP) && !in_cli(pb[i]) &&
          has_kind_sites(r, pb[i]->site))
        err("block " + pack.blocks[i].name + " outside --region");
  }
  return rep;
}

} // namespace qcv::place
