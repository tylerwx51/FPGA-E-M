// Region translation check: G2's region_cmp (gates/G2/g2tiles.cc) as a
// library. The comparison rules are G2's, unchanged; see region_check.h.
#include "asm/mistral_private.h" // first: Mistral's private tables (rnode sources, inverters, timing)

#include "tile/region_check.h"

#include "util/text.h"

#include <algorithm>
#include <cstring>

namespace qcv::tile {

namespace {

using RB = CV::rnode_base;

bool is_clock_type(int t) { return (t >= CV::GCLK && t <= CV::PMUX) || t == CV::GCLKFB || t == CV::RCLKFB; }
bool is_tap_type(int t) { return t == CV::TCLK || t == CV::XCLKB1 || t == CV::XCLKB2A || t == CV::XCLKB2B; }

int slot_count(const RB *rb) {
  if (rb->pattern == 0xff)
    return 0;
  if (rb->pattern == 0xfe)
    return 1;
  return CV::rmux_patterns[rb->pattern].span;
}

uint64_t mix64(uint64_t z) {
  z += 0x9e3779b97f4a7c15ULL;
  z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
  z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
  return z ^ (z >> 31);
}
struct H {
  uint64_t h = 0x243f6a8885a308d3ULL;
  void add(uint64_t w) { h = mix64(h ^ w) + 0x632be59bd9b4e019ULL; }
};
uint64_t fbits(float f) {
  uint32_t u;
  memcpy(&u, &f, 4);
  return u;
}

// Tile-relative reference to a routing node: type, dx, dy, z.
uint64_t rel(rnode_t s, int x, int y) {
  if (!s)
    return 0;
  int dx = int(CV::rn2x(s)) - x, dy = int(CV::rn2y(s)) - y;
  return (uint64_t(CV::rn2t(s)) << 40) | (uint64_t(dx + 512) << 28) | (uint64_t(dy + 512) << 16) | CV::rn2z(s);
}
std::string rel2s(uint64_t r) {
  if (!r)
    return "-";
  char b[64];
  snprintf(b, sizeof b, "%s(%+d,%+d).%d", CV::rnode_type_names[r >> 40], int((r >> 28) & 0xfff) - 512,
           int((r >> 16) & 0xfff) - 512, int(r & 0xffff));
  return b;
}
uint64_t relp(pnode_t p, int x, int y) {
  if (!p)
    return 0;
  int dx = int(CV::pn2x(p)) - x, dy = int(CV::pn2y(p)) - y;
  return (uint64_t(CV::pn2bt(p)) << 56) ^ (uint64_t(CV::pn2pt(p)) << 40) ^ (uint64_t(uint8_t(CV::pn2bi(p))) << 32) ^
         (uint64_t(dx + 128) << 24) ^ (uint64_t(dy + 128) << 16) ^ uint16_t(CV::pn2pi(p));
}
bool in_box(rnode_t r, const Rect &b) { return b.contains(int(CV::rn2x(r)), int(CV::rn2y(r))); }

} // namespace

RegionCheck::RegionCheck(const CV &cvc) : cv_(cvc) {
  Timer t;
  CV &cv = const_cast<CV &>(cvc);
  nx_ = cv.get_tile_sx();
  ny_ = cv.get_tile_sy();
  for (auto r : cv.rnodes()) {
    const RB &rb = r;
    nodes_.push_back({r.id(), &rb});
  }
  std::sort(nodes_.begin(), nodes_.end(), [](const N &a, const N &b) { return a.id < b.id; });
  std::vector<uint32_t> cnt(0x4000 + 1, 0);
  for (const N &n : nodes_)
    cnt[CV::rn2p(n.id) + 1]++;
  tile_start_.assign(0x4000 + 1, 0);
  for (size_t p = 0; p < 0x4000; p++)
    tile_start_[p + 1] = tile_start_[p] + cnt[p + 1];
  tile_nodes_.assign(nodes_.size(), 0);
  std::vector<uint32_t> fill(tile_start_.begin(), tile_start_.end() - 1);
  for (uint32_t i = 0; i < nodes_.size(); i++) // ids sorted, so each tile's list is sorted by id
    tile_nodes_[fill[CV::rn2p(nodes_[i].id)]++] = i;
  inv_.assign(nodes_.size(), 0);
  for (uint32_t i = 0; i != cv.dhead->count_inv; i++) {
    int32_t k = find(cv.inverter_infos[i].node);
    if (k >= 0)
      inv_[size_t(k)] = 1;
  }
  blk_.assign(size_t(nx_) * size_t(ny_), 0);
  for (int x = 0; x < nx_; x++)
    for (int y = 0; y < ny_; y++) {
      CV::pos_t pos = CV::xy2pos(x, y);
      H hb;
      hb.add(cv.tile_types[pos]);
      for (auto b : cv.pos_get_bels(pos))
        hb.add(b);
      blk_[size_t(x) * size_t(ny_) + size_t(y)] = hb.h;
    }
  build_secs = t.secs();
}

int32_t RegionCheck::find(rnode_t r) const {
  auto it = std::lower_bound(nodes_.begin(), nodes_.end(), r, [](const N &a, rnode_t b) { return a.id < b; });
  return it != nodes_.end() && it->id == r ? int32_t(it - nodes_.begin()) : -1;
}

uint64_t RegionCheck::block_sig(int x, int y) const {
  if (x < 0 || y < 0 || x >= nx_ || y >= ny_)
    return 0;
  return blk_[size_t(x) * size_t(ny_) + size_t(y)];
}

void RegionCheck::local_sources(uint32_t ni, const Rect &box, std::vector<uint64_t> &v) const {
  v.clear();
  const RB *rb = static_cast<const RB *>(nodes_[ni].rb);
  const rnode_t *src = CV::rnode_sources(rb);
  int x = CV::rn2x(nodes_[ni].id), y = CV::rn2y(nodes_[ni].id);
  for (int k = 0; k < slot_count(rb); k++)
    if (src[k] && in_box(src[k], box))
      v.push_back(rel(src[k], x, y));
  std::sort(v.begin(), v.end());
}

uint64_t RegionCheck::tap_hash(uint32_t ni, int x, int y, bool exact) const {
  const RB *rb = static_cast<const RB *>(nodes_[ni].rb);
  H h;
  h.add(CV::rn2t(nodes_[ni].id));
  h.add(CV::rn2z(nodes_[ni].id));
  const rnode_t *src = CV::rnode_sources(rb);
  std::vector<uint64_t> v;
  for (int k = 0; k < slot_count(rb); k++)
    if (src[k])
      v.push_back(exact ? rel(src[k], x, y) : (uint64_t(CV::rn2t(src[k])) << 16 | CV::rn2z(src[k])));
  std::sort(v.begin(), v.end());
  for (uint64_t w : v)
    h.add(w);
  return h.h;
}

uint64_t RegionCheck::tim_hash(uint32_t ni, int x, int y) const {
  const RB *rb = static_cast<const RB *>(nodes_[ni].rb);
  H h;
  if (rb->line_info_index == 0xffff)
    h.add(0xffff);
  else {
    const auto &li = cv_.rli_data[rb->line_info_index];
    h.add(fbits(li.tc1));
    h.add(fbits(li.tc2));
    h.add(fbits(li.r85));
    h.add(fbits(li.c));
    h.add(li.length);
  }
  h.add(rb->drivers[0]);
  h.add(rb->drivers[1]);
  h.add(rb->driver_position);
  h.add(rb->target_count);
  const CV::rnode_target *tg = CV::rnode_targets(rb);
  const uint16_t *tp = CV::rnode_target_positions(rb);
  for (int k = 0; k < rb->target_count; k++) {
    if (tg[k].rn & 0x80000000)
      h.add(uint64_t(tg[k].rn) << 1);
    else
      h.add(rel(tg[k].rn, x, y));
    h.add(tp[k]);
  }
  return h.h;
}

std::string RegionCheck::tim_cause(uint32_t a, uint32_t b) const {
  const RB *ra = static_cast<const RB *>(nodes_[a].rb), *rb = static_cast<const RB *>(nodes_[b].rb);
  if ((ra->line_info_index == 0xffff) != (rb->line_info_index == 0xffff))
    return "line-presence";
  if (ra->line_info_index != 0xffff) {
    const auto &la = cv_.rli_data[ra->line_info_index], &lb = cv_.rli_data[rb->line_info_index];
    if (la.length != lb.length)
      return "line-length";
    if (la.r85 != lb.r85 || la.c != lb.c || la.tc1 != lb.tc1 || la.tc2 != lb.tc2)
      return "line-rc";
  }
  if (ra->drivers[0] != rb->drivers[0] || ra->drivers[1] != rb->drivers[1])
    return "driver";
  if (ra->target_count != rb->target_count)
    return "target-count";
  return "target";
}

RegionCmp RegionCheck::compare(const Rect &a, int dx, int dy, bool timing) const {
  RegionCmp r;
  auto fail = [&](const std::string &w) {
    if (r.ok)
      r.why = w;
    r.ok = false;
  };
  Rect b{a.x0 + dx, a.y0 + dy, a.x1 + dx, a.y1 + dy};
  if (a.x0 < 0 || a.y0 < 0 || a.x1 >= nx_ || a.y1 >= ny_ || b.x0 < 0 || b.y0 < 0 || b.x1 >= nx_ || b.y1 >= ny_) {
    fail("outside the grid");
    return r;
  }
  std::vector<uint64_t> va, vb;
  for (int x = a.x0; x <= a.x1; x++)
    for (int y = a.y0; y <= a.y1; y++) {
      int x2 = x + dx, y2 = y + dy;
      char at[64];
      snprintf(at, sizeof at, "(%d,%d)->(%d,%d) ", x, y, x2, y2);
      if (block_sig(x, y) != block_sig(x2, y2)) {
        fail(std::string(at) + "block types differ");
        if (!timing)
          return r;
      }
      size_t pa = CV::xy2pos(x, y), pb = CV::xy2pos(x2, y2);
      int na = 0, nb = 0;
      for (uint32_t k = tile_start_[pb]; k < tile_start_[pb + 1]; k++)
        if (!is_clock_type(CV::rn2t(nodes_[tile_nodes_[k]].id)))
          nb++;
      for (uint32_t k = tile_start_[pa]; k < tile_start_[pa + 1]; k++) {
        uint32_t ni = tile_nodes_[k];
        rnode_t an = nodes_[ni].id;
        int t = CV::rn2t(an);
        bool clk = is_clock_type(t);
        if (!clk)
          na++;
        if (clk && !is_tap_type(t))
          continue; // spine: not part of a stamp
        rnode_t bn = CV::rnode(CV::rnode_type_t(t), x2, y2, CV::rn2z(an));
        int32_t bi = find(bn);
        r.nodes++;
        if (bi < 0) {
          if (clk) {
            if (r.clk_ok)
              r.clk_why = std::string(at) + "no clock node " + rnode_name(bn);
            r.clk_ok = r.clk_exact = false;
          } else
            fail(std::string(at) + "no node " + rnode_name(bn));
          continue;
        }
        if (clk) {
          if (tap_hash(ni, x, y, false) != tap_hash(uint32_t(bi), x2, y2, false)) {
            if (r.clk_ok)
              r.clk_why = std::string(at) + "clock mux " + rnode_name(an) + " differs";
            r.clk_ok = false;
          }
          if (tap_hash(ni, x, y, true) != tap_hash(uint32_t(bi), x2, y2, true))
            r.clk_exact = false;
        } else {
          local_sources(ni, a, va);
          local_sources(uint32_t(bi), b, vb);
          if (va != vb && r.ok) {
            std::string d;
            std::vector<uint64_t> oa, ob;
            std::set_difference(va.begin(), va.end(), vb.begin(), vb.end(), std::back_inserter(oa));
            std::set_difference(vb.begin(), vb.end(), va.begin(), va.end(), std::back_inserter(ob));
            for (uint64_t w : oa)
              d += " -" + rel2s(w);
            for (uint64_t w : ob)
              d += " +" + rel2s(w);
            fail(std::string(at) + "sources of " + rnode_name(an) + " differ:" + d);
          }
          if (relp(cv_.rnode_to_pnode(an), x, y) != relp(cv_.rnode_to_pnode(bn), x2, y2))
            fail(std::string(at) + "port of " + rnode_name(an) + " differs");
          if (inv_[ni] != inv_[size_t(bi)])
            fail(std::string(at) + "inverter of " + rnode_name(an) + " differs");
        }
        if (timing) {
          r.tim_nodes++;
          if (tim_hash(ni, x, y) != tim_hash(uint32_t(bi), x2, y2)) {
            r.tim_diff++;
            r.tim_causes[std::string(CV::rnode_type_names[t]) + ":" + tim_cause(ni, uint32_t(bi))]++;
          }
        }
        if (!r.ok && !timing)
          return r;
      }
      if (na != nb)
        fail(std::string(at) + "node count " + std::to_string(na) + " vs " + std::to_string(nb));
    }
  return r;
}

} // namespace qcv::tile
