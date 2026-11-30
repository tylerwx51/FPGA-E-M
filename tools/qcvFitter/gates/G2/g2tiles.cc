// g2tiles: translation signatures of the Cyclone V routing graph (qcvFitter
// gate G2). For every tile it hashes the block type, the routing nodes the
// tile owns (with mux sources as tile-relative references), the block port to
// routing connections, the clock taps and the per-node timing data. Tiles with
// equal signatures can exchange placement and routing by translation.
//
//   g2tiles sigmap <out.csv>                       signature map
//   g2tiles columns                                per-column breaks (strict tile sigs)
//   g2tiles window <x0> <x1> <h>                   y-shift classes of a region
//   g2tiles xshift <xa> <xb> <y0> <h>              DSP column xa onto xb, any dy in -8..8
//   g2tiles grow <xd> <h> <xmin> <xmax> [ylo yhi]  widest window around a DSP column
//                                                  where all period-4 shifts hold
//   g2tiles regions <out.csv> <h> xd:x0:x1 ...     classes of DSP-aligned regions
//   g2tiles why <x0> <y0> <x1> <y1> <dx> <dy>      region check with causes
//   g2tiles clocks                                 clock sector map
//   g2tiles diff <x1> <y1> <x2> <y2>               why two tiles differ
//   g2tiles verify <x0> <y0> <x1> <y1> <dx> <dy> <n> <seed>
//                                                  random routes, translated and checked
//
// Mistral's private tables (timing, mux encoding) are read through a
// private->public define; nothing is written into the model.

#include <algorithm>
#include <array>
#include <cassert>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#define private public
#include "cyclonev.h"
#undef private

using CV = mistral::CycloneV;
using rnode_t = CV::rnode_t;
using pnode_t = CV::pnode_t;

static CV *cv;

// ---------------------------------------------------------------- graph

struct Node {
  rnode_t id;
  const CV::rnode_base *rb;
};

static std::vector<Node> nodes;
static std::unordered_map<rnode_t, uint32_t> nidx;
static std::vector<std::vector<uint32_t>> tile_nodes(0x4000);
static std::unordered_set<rnode_t> inv_nodes;
static std::vector<uint32_t> fo_start, fo; // fanout CSR over dense ids

static bool is_clock_type(int t) {
  return (t >= CV::GCLK && t <= CV::PMUX) || t == CV::GCLKFB || t == CV::RCLKFB;
}

// Per-tile clock taps: the buffers and muxes that bring a spine clock into a
// tile. Everything else of clock type is spine infrastructure (GCLK, RCLK,
// SCLK, HCLK, PMUX ...) that a stamped module never configures.
static bool is_tap_type(int t) {
  return t == CV::TCLK || t == CV::XCLKB1 || t == CV::XCLKB2A || t == CV::XCLKB2B;
}

static int slot_count(const CV::rnode_base *rb) {
  if (rb->pattern == 0xff)
    return 0;
  if (rb->pattern == 0xfe)
    return 1;
  return CV::rmux_patterns[rb->pattern].span;
}

static void load_graph() {
  cv = CV::get_model("5CSEBA6U23I7");
  if (!cv) {
    fprintf(stderr, "no model\n");
    exit(1);
  }
  for (auto r : cv->rnodes()) {
    const CV::rnode_base &rb = r;
    nidx[r.id()] = nodes.size();
    nodes.push_back({r.id(), &rb});
  }
  for (uint32_t i = 0; i < nodes.size(); i++)
    tile_nodes[CV::rn2p(nodes[i].id)].push_back(i);
  for (auto &v : tile_nodes)
    std::sort(v.begin(), v.end(), [](uint32_t a, uint32_t b) { return nodes[a].id < nodes[b].id; });
  for (uint32_t i = 0; i != cv->dhead->count_inv; i++)
    inv_nodes.insert(cv->inverter_infos[i].node);

  size_t n = nodes.size();
  std::vector<uint32_t> cnt(n + 1, 0);
  for (uint32_t d = 0; d < n; d++) {
    const rnode_t *src = CV::rnode_sources(nodes[d].rb);
    int sc = slot_count(nodes[d].rb);
    for (int k = 0; k < sc; k++)
      if (src[k]) {
        auto it = nidx.find(src[k]);
        if (it != nidx.end())
          cnt[it->second]++;
      }
  }
  fo_start.assign(n + 1, 0);
  for (size_t i = 0; i < n; i++)
    fo_start[i + 1] = fo_start[i] + cnt[i];
  fo.assign(fo_start[n], 0);
  std::vector<uint32_t> fill(fo_start.begin(), fo_start.end() - 1);
  for (uint32_t d = 0; d < n; d++) {
    const rnode_t *src = CV::rnode_sources(nodes[d].rb);
    int sc = slot_count(nodes[d].rb);
    for (int k = 0; k < sc; k++)
      if (src[k]) {
        auto it = nidx.find(src[k]);
        if (it != nidx.end())
          fo[fill[it->second]++] = d;
      }
  }
}

// ---------------------------------------------------------------- hashing

static inline uint64_t mix64(uint64_t z) {
  z += 0x9e3779b97f4a7c15ULL;
  z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
  z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
  return z ^ (z >> 31);
}

struct H {
  uint64_t h = 0x243f6a8885a308d3ULL;
  void add(uint64_t w) { h = mix64(h ^ w) + 0x632be59bd9b4e019ULL; }
};

static uint64_t fbits(float f) {
  uint32_t u;
  memcpy(&u, &f, 4);
  return u;
}

// Tile-relative reference to a routing node: type, dx, dy, z.
static uint64_t rel(rnode_t s, int x, int y) {
  if (!s)
    return 0;
  int dx = int(CV::rn2x(s)) - x, dy = int(CV::rn2y(s)) - y;
  return (uint64_t(CV::rn2t(s)) << 40) | (uint64_t(dx + 512) << 28) | (uint64_t(dy + 512) << 16) | CV::rn2z(s);
}

static std::string rel2s(uint64_t r) {
  if (!r)
    return "-";
  char b[64];
  snprintf(b, sizeof b, "%s(%+d,%+d).%d", CV::rnode_type_names[r >> 40], int((r >> 28) & 0xfff) - 512,
           int((r >> 16) & 0xfff) - 512, int(r & 0xffff));
  return b;
}

static uint64_t relp(pnode_t p, int x, int y) {
  if (!p)
    return 0;
  int dx = int(CV::pn2x(p)) - x, dy = int(CV::pn2y(p)) - y;
  return (uint64_t(CV::pn2bt(p)) << 56) ^ (uint64_t(CV::pn2pt(p)) << 40) ^ (uint64_t(uint8_t(CV::pn2bi(p))) << 32) ^
         (uint64_t(dx + 128) << 24) ^ (uint64_t(dy + 128) << 16) ^ uint16_t(CV::pn2pi(p));
}


enum Comp { C_BLK, C_RT, C_PRT, C_CLKA, C_CLK, C_TIM, C_ENC, C_COUNT };
static const char *comp_names[C_COUNT] = {"block", "routing", "ports", "clock-struct", "clock-exact", "timing", "encoding"};

// Hash of one node for one component; 0 means the node is not part of it.
static uint64_t node_hash(int comp, uint32_t ni, int x, int y) {
  const Node &n = nodes[ni];
  const CV::rnode_base *rb = n.rb;
  int t = CV::rn2t(n.id), z = CV::rn2z(n.id);
  bool clk = is_clock_type(t);
  H h;
  h.add(t);
  h.add(z);
  const rnode_t *src = CV::rnode_sources(rb);
  int sc = slot_count(rb);
  switch (comp) {
  case C_RT: {
    // The set of sources matters for stamping; the mux pattern and slot order
    // only decide the configuration bits, which Mistral encodes per node.
    if (clk)
      return 0;
    h.add(rb->pattern == 0xff ? 0 : 1);
    h.add(inv_nodes.count(n.id));
    int drv = rb->drivers[0];
    h.add(drv == 0xff ? 2 : cv->dn_info[0].drivers[drv].invert);
    std::vector<uint64_t> v;
    for (int k = 0; k < sc; k++)
      if (src[k])
        v.push_back(rel(src[k], x, y));
    std::sort(v.begin(), v.end());
    for (uint64_t w : v)
      h.add(w);
    return h.h;
  }
  case C_CLK:
  case C_CLKA: {
    if (!clk || (comp == C_CLKA && !is_tap_type(t)))
      return 0;
    std::vector<uint64_t> v;
    for (int k = 0; k < sc; k++)
      if (src[k])
        v.push_back(comp == C_CLK ? rel(src[k], x, y) : (uint64_t(CV::rn2t(src[k])) << 16 | CV::rn2z(src[k])));
    std::sort(v.begin(), v.end());
    for (uint64_t w : v)
      h.add(w);
    return h.h;
  }
  case C_PRT: {
    pnode_t p = cv->rnode_to_pnode(n.id);
    if (!p)
      return 0;
    h.add(relp(p, x, y));
    return h.h;
  }
  case C_TIM: {
    if (rb->line_info_index == 0xffff)
      h.add(0xffff);
    else {
      const auto &li = cv->rli_data[rb->line_info_index];
      h.add(fbits(li.tc1));
      h.add(fbits(li.tc2));
      h.add(fbits(li.r85));
      h.add(fbits(li.c));
      h.add(li.length);
    }
    h.add(rb->drivers[0]);
    h.add(rb->drivers[1]);
    h.add(rb->driver_position); // distance along the wire, not a tile
    h.add(rb->target_count);
    const CV::rnode_target *tg = CV::rnode_targets(rb);
    const uint16_t *tp = CV::rnode_target_positions(rb);
    for (int k = 0; k < rb->target_count; k++) {
      if (tg[k].rn & 0x80000000)
        h.add(uint64_t(tg[k].rn) << 1);
      else
        h.add(rel(tg[k].rn, x, y));
      h.add(tp[k]); // distance along the wire (plus flag bits)
    }
    return h.h;
  }
  case C_ENC: {
    if (rb->pattern >= 0xfe)
      return 0;
    int64_t off = int64_t(rb->fw_pos) - int64_t(cv->pos2bit(CV::xy2pos(x, y)));
    h.add(rb->pattern);
    h.add(uint64_t(off));
    for (int k = 0; k < sc; k++)
      h.add(rel(src[k], x, y));
    return h.h;
  }
  }
  return 0;
}

struct TileSig {
  int x, y;
  int ttype;
  std::string bels;
  int nn = 0;
  uint64_t c[C_COUNT];
  uint64_t stamp; // block + routing + ports + clock structure
  uint64_t full;  // everything
};

static std::vector<TileSig> sigs; // index x*NY+y
static int NX, NY;

static const char *ttype_name(int t) {
  static const char *n[] = {"EMPTY", "LAB", "MLAB", "M10K", "DSP", "DSP2"};
  return n[t];
}

static TileSig &S(int x, int y) { return sigs[x * NY + y]; }

static void compute_sigs() {
  NX = cv->get_tile_sx();
  NY = cv->get_tile_sy();
  sigs.resize(NX * NY);
  // Port table entries (periphery/HPS) and port-to-port links, by tile.
  std::vector<std::vector<std::pair<uint64_t, uint64_t>>> extra(0x4000);
  for (auto &pr : cv->get_all_p2r()) {
    int x = CV::pn2x(pr.first), y = CV::pn2y(pr.first);
    extra[CV::pn2p(pr.first)].push_back({relp(pr.first, x, y), rel(pr.second, x, y)});
  }
  for (auto &pp : cv->get_all_p2p()) {
    int x = CV::pn2x(pp.first), y = CV::pn2y(pp.first);
    extra[CV::pn2p(pp.first)].push_back({relp(pp.first, x, y) ^ 1, relp(pp.second, x, y)});
  }
  for (auto &v : extra)
    std::sort(v.begin(), v.end());

  for (int x = 0; x < NX; x++)
    for (int y = 0; y < NY; y++) {
      TileSig &s = S(x, y);
      s.x = x;
      s.y = y;
      CV::pos_t pos = CV::xy2pos(x, y);
      s.ttype = cv->tile_types[pos];
      for (auto b : cv->pos_get_bels(pos)) {
        if (!s.bels.empty())
          s.bels += "+";
        s.bels += CV::block_type_names[b];
      }
      s.nn = tile_nodes[pos].size();
      H hb;
      hb.add(s.ttype);
      for (auto b : cv->pos_get_bels(pos))
        hb.add(b);
      s.c[C_BLK] = hb.h;
      for (int c = C_RT; c < C_COUNT; c++) {
        H h;
        for (uint32_t ni : tile_nodes[pos]) {
          uint64_t v = node_hash(c, ni, x, y);
          if (v)
            h.add(v);
        }
        if (c == C_PRT)
          for (auto &e : extra[pos]) {
            h.add(e.first);
            h.add(e.second);
          }
        s.c[c] = h.h;
      }
      H st;
      st.add(s.c[C_BLK]);
      st.add(s.c[C_RT]);
      st.add(s.c[C_PRT]);
      st.add(s.c[C_CLKA]);
      s.stamp = st.h;
      H fu;
      for (int c = 0; c < C_COUNT; c++)
        fu.add(s.c[c]);
      s.full = fu.h;
    }
}

// Small dense ids for printing.
struct Ids {
  std::unordered_map<uint64_t, int> m;
  int get(uint64_t h) {
    auto it = m.find(h);
    if (it != m.end())
      return it->second;
    int id = m.size();
    m[h] = id;
    return id;
  }
};

// ---------------------------------------------------------------- diff

static std::string diff_tiles(int x1, int y1, int x2, int y2, bool verbose) {
  const TileSig &a = S(x1, y1), &b = S(x2, y2);
  std::string out;
  char buf[512];
  if (a.c[C_BLK] != b.c[C_BLK]) {
    snprintf(buf, sizeof buf, "block %s[%s] vs %s[%s]; ", ttype_name(a.ttype), a.bels.c_str(), ttype_name(b.ttype),
             b.bels.c_str());
    out += buf;
  }
  for (int c = C_RT; c < C_COUNT; c++) {
    if (a.c[c] == b.c[c])
      continue;
    // Per node keyed by (type, z).
    std::map<uint32_t, uint64_t> ma, mb;
    for (uint32_t ni : tile_nodes[CV::xy2pos(x1, y1)]) {
      uint64_t v = node_hash(c, ni, x1, y1);
      if (v)
        ma[(CV::rn2t(nodes[ni].id) << 16) | CV::rn2z(nodes[ni].id)] = v;
    }
    for (uint32_t ni : tile_nodes[CV::xy2pos(x2, y2)]) {
      uint64_t v = node_hash(c, ni, x2, y2);
      if (v)
        mb[(CV::rn2t(nodes[ni].id) << 16) | CV::rn2z(nodes[ni].id)] = v;
    }
    std::map<int, std::array<int, 3>> by_type; // only a, only b, differ
    uint32_t example = 0xffffffff;
    for (auto &e : ma) {
      auto it = mb.find(e.first);
      if (it == mb.end())
        by_type[e.first >> 16][0]++;
      else if (it->second != e.second) {
        by_type[e.first >> 16][2]++;
        if (example == 0xffffffff)
          example = e.first;
      }
    }
    for (auto &e : mb)
      if (!ma.count(e.first))
        by_type[e.first >> 16][1]++;
    out += comp_names[c];
    out += "{";
    bool first = true;
    for (auto &e : by_type) {
      snprintf(buf, sizeof buf, "%s%s:", first ? "" : " ", CV::rnode_type_names[e.first]);
      out += buf;
      first = false;
      if (e.second[0]) {
        snprintf(buf, sizeof buf, "-%d", e.second[0]);
        out += buf;
      }
      if (e.second[1]) {
        snprintf(buf, sizeof buf, "+%d", e.second[1]);
        out += buf;
      }
      if (e.second[2]) {
        snprintf(buf, sizeof buf, "~%d", e.second[2]);
        out += buf;
      }
    }
    if (by_type.empty())
      out += "port-table";
    out += "} ";
    if (verbose && example != 0xffffffff && (c == C_RT || c == C_CLK || c == C_CLKA)) {
      int t = example >> 16, z = example & 0xffff;
      rnode_t na = CV::rnode(CV::rnode_type_t(t), x1, y1, z), nb = CV::rnode(CV::rnode_type_t(t), x2, y2, z);
      const CV::rnode_base *ra = nodes[nidx[na]].rb, *rbb = nodes[nidx[nb]].rb;
      out += "\n    e.g. " + CV::rn2s(na) + " pat " + std::to_string(ra->pattern) + ":";
      for (int k = 0; k < slot_count(ra); k++)
        out += " " + rel2s(rel(CV::rnode_sources(ra)[k], x1, y1));
      out += "\n         " + CV::rn2s(nb) + " pat " + std::to_string(rbb->pattern) + ":";
      for (int k = 0; k < slot_count(rbb); k++)
        out += " " + rel2s(rel(CV::rnode_sources(rbb)[k], x2, y2));
      out += "\n   ";
    }
  }
  return out;
}

// Short cause letters: B block, R routing, P ports, K clock structure,
// k clock exact, T timing, E encoding.
static std::string cause_letters(const TileSig &a, const TileSig &b) {
  static const char L[C_COUNT] = {'B', 'R', 'P', 'K', 'k', 'T', 'E'};
  std::string s;
  for (int c = 0; c < C_COUNT; c++)
    if (a.c[c] != b.c[c])
      s += L[c];
  return s;
}

// ---------------------------------------------------------------- commands

static int cmd_sigmap(const char *path) {
  FILE *f = fopen(path, "w");
  if (!f) {
    perror(path);
    return 1;
  }
  Ids is, ir, ip, ika, ik, it, ie, ifu;
  fprintf(f, "x,y,tile_type,bels,nodes,stamp_sig,full_sig,routing_id,ports_id,clock_struct_id,clock_exact_id,timing_id,encoding_id\n");
  for (int x = 0; x < NX; x++)
    for (int y = 0; y < NY; y++) {
      const TileSig &s = S(x, y);
      if (!s.nn && s.ttype == 0 && s.bels.empty())
        continue;
      fprintf(f, "%d,%d,%s,%s,%d,%d,%d,%d,%d,%d,%d,%d,%d\n", x, y, ttype_name(s.ttype), s.bels.c_str(), s.nn,
              is.get(s.stamp), ifu.get(s.full), ir.get(s.c[C_RT]), ip.get(s.c[C_PRT]), ika.get(s.c[C_CLKA]),
              ik.get(s.c[C_CLK]), it.get(s.c[C_TIM]), ie.get(s.c[C_ENC]));
    }
  fclose(f);
  printf("tiles with content: %zu stamp classes, %zu full classes, %zu routing, %zu timing\n", is.m.size(),
         ifu.m.size(), ir.m.size(), it.m.size());
  return 0;
}

// For each column: block type runs and rows where the stamp signature breaks
// the column's period (1 for LAB/MLAB/M10K, 2 for DSP).
static int cmd_columns() {
  for (int x = 0; x < NX; x++) {
    std::string types;
    int ymin = -1, ymax = -1, ncontent = 0;
    for (int y = 0; y < NY; y++)
      if (S(x, y).nn) {
        ncontent++;
        if (ymin < 0)
          ymin = y;
        ymax = y;
      }
    if (!ncontent)
      continue;
    int p = 1;
    for (int y = 0; y < NY; y++)
      if (S(x, y).ttype == CV::T_DSP)
        p = 2;
    // Runs of block type.
    std::string runs;
    int y = 0;
    while (y < NY) {
      int t = S(x, y).ttype;
      std::string bl = S(x, y).bels;
      int y2 = y;
      while (y2 + 1 < NY && S(x, y2 + 1).ttype == t && (p == 2 || S(x, y2 + 1).bels == bl))
        y2++;
      if (t || !bl.empty()) {
        char b[160];
        snprintf(b, sizeof b, " %s[%d..%d]", t ? ttype_name(t) : bl.c_str(), y, y2);
        runs += b;
      }
      y = y2 + 1;
    }
    printf("x=%d period %d nodes-rows %d..%d:%s\n", x, p, ymin, ymax, runs.c_str());
    // Breaks.
    std::string br;
    int nb = 0;
    for (int yy = ymin + p; yy <= ymax; yy++) {
      const TileSig &a = S(x, yy - p), &b = S(x, yy);
      if (a.stamp != b.stamp) {
        char t[64];
        snprintf(t, sizeof t, " %d:%s", yy, cause_letters(a, b).c_str());
        br += t;
        nb++;
      }
    }
    printf("   stamp breaks vs y-%d (%d):%s\n", p, nb, br.c_str());
    std::string tb;
    int nt = 0;
    for (int yy = ymin + p; yy <= ymax; yy++) {
      const TileSig &a = S(x, yy - p), &b = S(x, yy);
      if (a.stamp == b.stamp && a.full != b.full) {
        char t[64];
        snprintf(t, sizeof t, " %d:%s", yy, cause_letters(a, b).c_str());
        tb += t;
        nt++;
      }
    }
    printf("   stamp-equal but full differs (%d):%s\n", nt, tb.c_str());
  }
  return 0;
}

static int dsp_count(int x0, int x1, int y0, int hgt) {
  int n = 0;
  for (int x = x0; x <= x1; x++)
    for (int y = y0; y < y0 + hgt; y++)
      if (S(x, y).ttype == CV::T_DSP)
        n++;
  return n;
}

static bool in_box(rnode_t r, int x0, int y0, int x1, int y1) {
  int x = CV::rn2x(r), y = CV::rn2y(r);
  return x >= x0 && x <= x1 && y >= y0 && y <= y1;
}

// Sources of a node that are owned inside the box, tile-relative and sorted.
static void local_sources(uint32_t ni, int x0, int y0, int x1, int y1, std::vector<uint64_t> &v) {
  v.clear();
  const CV::rnode_base *rb = nodes[ni].rb;
  const rnode_t *src = CV::rnode_sources(rb);
  int x = CV::rn2x(nodes[ni].id), y = CV::rn2y(nodes[ni].id);
  for (int k = 0; k < slot_count(rb); k++)
    if (src[k] && in_box(src[k], x0, y0, x1, y1))
      v.push_back(rel(src[k], x, y));
  std::sort(v.begin(), v.end());
}

static std::string tim_cause(uint32_t a, uint32_t b) {
  const CV::rnode_base *ra = nodes[a].rb, *rb = nodes[b].rb;
  int xa = CV::rn2x(nodes[a].id), ya = CV::rn2y(nodes[a].id);
  int xb = CV::rn2x(nodes[b].id), yb = CV::rn2y(nodes[b].id);
  if ((ra->line_info_index == 0xffff) != (rb->line_info_index == 0xffff))
    return "line-presence";
  if (ra->line_info_index != 0xffff) {
    const auto &la = cv->rli_data[ra->line_info_index], &lb = cv->rli_data[rb->line_info_index];
    if (la.length != lb.length)
      return "line-length";
    if (la.r85 != lb.r85 || la.c != lb.c || la.tc1 != lb.tc1 || la.tc2 != lb.tc2)
      return "line-rc";
  }
  if (ra->drivers[0] != rb->drivers[0] || ra->drivers[1] != rb->drivers[1])
    return "driver";
  if (ra->driver_position != rb->driver_position)
    return "driver-pos";
  if (ra->target_count != rb->target_count)
    return "target-count";
  const CV::rnode_target *ta = CV::rnode_targets(ra), *tb = CV::rnode_targets(rb);
  const uint16_t *pa = CV::rnode_target_positions(ra), *pb = CV::rnode_target_positions(rb);
  for (int k = 0; k < ra->target_count; k++) {
    bool ca = ta[k].rn & 0x80000000, cb = tb[k].rn & 0x80000000;
    if (ca != cb)
      return "target-kind";
    if (ca && ta[k].rn != tb[k].rn)
      return "load-cap";
    if (!ca && rel(ta[k].rn, xa, ya) != rel(tb[k].rn, xb, yb))
      return "target-node";
    if (pa[k] != pb[k])
      return "target-distance";
  }
  return "other";
}

struct RegionCmp {
  bool ok = true;       // block types, data routing and ports translate
  bool clk_ok = true;   // clock mux structure at the tiles translates
  bool clk_exact = true; // clock sources at the same relative position
  int tim_nodes = 0, tim_diff = 0, spine_nodes = 0;
  std::map<std::string, int> tim_causes;
  std::string why, clk_why;
};

// Node-level check that box A=(x0,y0)-(x1,y1) maps onto A+(dx,dy): same
// block types, every data node owned in A has its translate in A+d with the
// same port and the same sources among nodes owned in the region, and no
// extra nodes. With full, also compares clocks and timing data.
static RegionCmp region_cmp(int x0, int y0, int x1, int y1, int dx, int dy, bool full) {
  RegionCmp r;
  auto fail = [&](const std::string &w) {
    if (r.ok)
      r.why = w;
    r.ok = false;
  };
  std::vector<uint64_t> va, vb;
  for (int x = x0; x <= x1 && (r.ok || full); x++)
    for (int y = y0; y <= y1 && (r.ok || full); y++) {
      int x2 = x + dx, y2 = y + dy;
      if (x2 < 0 || y2 < 0 || x2 >= NX || y2 >= NY) {
        fail("outside the grid");
        return r;
      }
      const TileSig &A = S(x, y), &B = S(x2, y2);
      char at[64];
      snprintf(at, sizeof at, "(%d,%d)->(%d,%d) ", x, y, x2, y2);
      if (A.c[C_BLK] != B.c[C_BLK]) {
        fail(std::string(at) + "block " + ttype_name(A.ttype) + "[" + A.bels + "] vs " + ttype_name(B.ttype) + "[" +
             B.bels + "]");
        if (!full)
          return r;
      }
      int na = 0, nb = 0;
      for (uint32_t ni : tile_nodes[CV::xy2pos(x2, y2)])
        if (!is_clock_type(CV::rn2t(nodes[ni].id)))
          nb++;
      for (uint32_t ni : tile_nodes[CV::xy2pos(x, y)]) {
        rnode_t a = nodes[ni].id;
        int t = CV::rn2t(a);
        rnode_t b = CV::rnode(CV::rnode_type_t(t), x2, y2, CV::rn2z(a));
        auto it = nidx.find(b);
        bool clk = is_clock_type(t);
        if (!clk)
          na++;
        if (clk && !is_tap_type(t)) {
          r.spine_nodes++;
          continue;
        }
        if (it == nidx.end()) {
          if (clk) {
            if (r.clk_ok)
              r.clk_why = std::string(at) + "no clock node " + CV::rn2s(b);
            r.clk_ok = r.clk_exact = false;
          } else
            fail(std::string(at) + "no node " + CV::rn2s(b));
          continue;
        }
        uint32_t bi = it->second;
        if (clk) {
          if (node_hash(C_CLKA, ni, x, y) != node_hash(C_CLKA, bi, x2, y2)) {
            if (r.clk_ok)
              r.clk_why = std::string(at) + "clock mux " + CV::rn2s(a) + " differs";
            r.clk_ok = false;
          }
          if (node_hash(C_CLK, ni, x, y) != node_hash(C_CLK, bi, x2, y2))
            r.clk_exact = false;
        } else {
          local_sources(ni, x0, y0, x1, y1, va);
          local_sources(bi, x0 + dx, y0 + dy, x1 + dx, y1 + dy, vb);
          if (va != vb && r.ok) {
            std::string d;
            std::vector<uint64_t> oa, ob;
            std::set_difference(va.begin(), va.end(), vb.begin(), vb.end(), std::back_inserter(oa));
            std::set_difference(vb.begin(), vb.end(), va.begin(), va.end(), std::back_inserter(ob));
            for (uint64_t w : oa)
              d += " -" + rel2s(w);
            for (uint64_t w : ob)
              d += " +" + rel2s(w);
            fail(std::string(at) + "sources of " + CV::rn2s(a) + " differ:" + d);
          } else if (va != vb)
            fail("");
          if (relp(cv->rnode_to_pnode(a), x, y) != relp(cv->rnode_to_pnode(b), x2, y2))
            fail(std::string(at) + "port of " + CV::rn2s(a) + " differs");
          if (inv_nodes.count(a) != inv_nodes.count(b))
            fail(std::string(at) + "inverter of " + CV::rn2s(a) + " differs");
        }
        if (full) {
          r.tim_nodes++;
          if (node_hash(C_TIM, ni, x, y) != node_hash(C_TIM, bi, x2, y2)) {
            r.tim_diff++;
            r.tim_causes[std::string(CV::rnode_type_names[t]) + ":" + tim_cause(ni, bi)]++;
          }
        }
        if (!r.ok && !full)
          return r;
      }
      if (na != nb)
        fail(std::string(at) + "node count " + std::to_string(na) + " vs " + std::to_string(nb));
    }
  return r;
}

// Necessary condition for an isomorphism that relabels tracks: per tile, the
// multiset over data nodes of (type, multiset of (source type, dx, dy)) for
// sources owned in the box, ignoring every z. Equal here but unequal in
// region_cmp means the difference may be only track labels.
static bool region_zfree(int x0, int y0, int x1, int y1, int dx, int dy, std::string &why) {
  for (int x = x0; x <= x1; x++)
    for (int y = y0; y <= y1; y++) {
      std::vector<uint64_t> ka, kb;
      for (int side = 0; side < 2; side++) {
        int tx = x + (side ? dx : 0), ty = y + (side ? dy : 0);
        int bx0 = x0 + (side ? dx : 0), by0 = y0 + (side ? dy : 0), bx1 = x1 + (side ? dx : 0),
            by1 = y1 + (side ? dy : 0);
        if (tx < 0 || ty < 0 || tx >= NX || ty >= NY) {
          why = "outside the grid";
          return false;
        }
        auto &k = side ? kb : ka;
        for (uint32_t ni : tile_nodes[CV::xy2pos(tx, ty)]) {
          int t = CV::rn2t(nodes[ni].id);
          if (is_clock_type(t))
            continue;
          std::vector<uint64_t> v;
          const CV::rnode_base *rb = nodes[ni].rb;
          const rnode_t *src = CV::rnode_sources(rb);
          for (int q = 0; q < slot_count(rb); q++)
            if (src[q] && in_box(src[q], bx0, by0, bx1, by1))
              v.push_back(rel(src[q], tx, ty) & ~0xffffULL);
          std::sort(v.begin(), v.end());
          H h;
          h.add(t);
          h.add(relp(cv->rnode_to_pnode(nodes[ni].id), tx, ty) != 0);
          for (uint64_t w : v)
            h.add(w);
          k.push_back(h.h);
        }
        std::sort(k.begin(), k.end());
      }
      if (ka != kb || S(x, y).c[C_BLK] != S(x + dx, y + dy).c[C_BLK]) {
        char b[96];
        snprintf(b, sizeof b, "(%d,%d)->(%d,%d) differs even ignoring track labels", x, y, x + dx, y + dy);
        why = b;
        return false;
      }
    }
  return true;
}

struct UF {
  std::vector<int> p;
  UF(int n) : p(n) {
    for (int i = 0; i < n; i++)
      p[i] = i;
  }
  int f(int a) { return p[a] == a ? a : p[a] = f(p[a]); }
  void u(int a, int b) { p[f(a)] = f(b); }
};

// Valid y shifts for a region x0..x1 of height hgt, at every start row.
static int cmd_window(int x0, int x1, int hgt) {
  int n = NY - hgt + 1;
  UF uf(n);
  std::vector<std::vector<int>> shifts(n);
  for (int a = 0; a < n; a++) {
    // A region must contain whole DSP blocks and some content.
    for (int b = a + 1; b < n; b++) {
      RegionCmp r = region_cmp(x0, a, x1, a + hgt - 1, 0, b - a, false);
      if (r.ok) {
        uf.u(a, b);
        shifts[a].push_back(b - a);
      }
    }
  }
  std::map<int, std::vector<int>> cls;
  for (int a = 0; a < n; a++)
    cls[uf.f(a)].push_back(a);
  printf("window x=%d..%d height %d: start rows grouped by translation equivalence\n", x0, x1, hgt);
  int k = 0;
  for (auto &c : cls) {
    if (c.second.size() < 2)
      continue;
    int y0 = c.second[0];
    // Transitivity check: every member must match the first directly.
    bool trans = true;
    RegionCmp agg;
    std::map<std::string, int> causes;
    int tn = 0, td = 0;
    bool clk_ok = true, clk_exact = true;
    for (int m : c.second) {
      if (m == y0)
        continue;
      RegionCmp r = region_cmp(x0, y0, x1, y0 + hgt - 1, 0, m - y0, true);
      if (!r.ok)
        trans = false;
      clk_ok &= r.clk_ok;
      clk_exact &= r.clk_exact;
      tn += r.tim_nodes;
      td += r.tim_diff;
      for (auto &e : r.tim_causes)
        causes[e.first] += e.second;
    }
    printf("  class %d: %zu regions, %d DSP blocks, y0 =", k++, c.second.size(), dsp_count(x0, x1, y0, hgt));
    for (int m : c.second)
      printf(" %d", m);
    printf("\n     direct match to first: %s; clock structure %s; clock sources same position %s; timing nodes "
           "differing %d/%d",
           trans ? "all" : "NOT ALL", clk_ok ? "same" : "DIFFERS", clk_exact ? "yes" : "no", td, tn);
    std::vector<std::pair<int, std::string>> cs;
    for (auto &e : causes)
      cs.push_back({-e.second, e.first});
    std::sort(cs.begin(), cs.end());
    for (size_t i = 0; i < cs.size() && i < 6; i++)
      printf(" %s=%d", cs[i].second.c_str(), -cs[i].first);
    printf("\n");
  }
  int singles = 0;
  for (auto &c : cls)
    if (c.second.size() == 1)
      singles++;
  printf("  %d start rows match no other start row\n", singles);
  return 0;
}

static std::vector<std::vector<int>> dsp_spans(int xd);
static std::vector<int> span_starts(const std::vector<int> &sp, int hgt);

// Translation classes of DSP-aligned engine regions, one window per DSP
// column, as CSV for the floorplanner.
static int cmd_regions(const char *path, int hgt, int nw, char **wspec) {
  FILE *f = fopen(path, "w");
  if (!f) {
    perror(path);
    return 1;
  }
  fprintf(f, "dsp_x,x0,x1,y0,y1,dsp_blocks,class,members,valid_dy\n");
  for (int w = 0; w < nw; w++) {
    int xd, x0, x1;
    if (sscanf(wspec[w], "%d:%d:%d", &xd, &x0, &x1) != 3) {
      fprintf(stderr, "window spec xd:x0:x1\n");
      return 1;
    }
    std::vector<int> st;
    for (auto &sp : dsp_spans(xd))
      for (int y : span_starts(sp, hgt))
        st.push_back(y);
    UF uf(st.size());
    std::vector<std::vector<int>> dys(st.size());
    for (size_t a = 0; a < st.size(); a++)
      for (size_t b = 0; b < st.size(); b++)
        if (a != b && region_cmp(x0, st[a], x1, st[a] + hgt - 1, 0, st[b] - st[a], false).ok) {
          uf.u(a, b);
          dys[a].push_back(st[b] - st[a]);
        }
    std::map<int, int> cid, csize;
    for (size_t a = 0; a < st.size(); a++)
      csize[uf.f(a)]++;
    int printed = 0;
    for (size_t a = 0; a < st.size(); a++) {
      int r = uf.f(a);
      if (!cid.count(r))
        cid[r] = printed++;
      std::string d;
      for (int v : dys[a])
        d += (d.empty() ? "" : " ") + std::to_string(v);
      fprintf(f, "%d,%d,%d,%d,%d,%d,%c%d,%d,%s\n", xd, x0, x1, st[a], st[a] + hgt - 1, dsp_count(x0, x1, st[a], hgt),
              'A' + w, cid[r], csize[r], d.c_str());
    }
    printf("x=%d window %d..%d: %zu DSP-aligned starts, %d classes:", xd, x0, x1, st.size(), printed);
    std::map<int, std::vector<int>> mem;
    for (size_t a = 0; a < st.size(); a++)
      mem[cid[uf.f(a)]].push_back(st[a]);
    for (auto &m : mem) {
      printf(" [%c%d:", 'A' + w, m.first);
      for (int y : m.second)
        printf(" %d", y);
      printf("]");
    }
    printf("\n");
  }
  fclose(f);
  return 0;
}

static int cmd_why(int x0, int y0, int x1, int y1, int dx, int dy) {
  RegionCmp r = region_cmp(x0, y0, x1, y1, dx, dy, true);
  printf("box x %d..%d y %d..%d shift (%+d,%+d): %s%s%s; clock structure %s, clock exact %s; timing %d/%d nodes "
         "differ\n",
         x0, x1, y0, y1, dx, dy, r.ok ? "VALID" : "invalid", r.ok ? "" : ": first difference ", r.why.c_str(),
         r.clk_ok ? "same" : "differs", r.clk_exact ? "same" : "differs", r.tim_diff, r.tim_nodes);
  if (!r.ok) {
    std::string w;
    bool z = region_zfree(x0, y0, x1, y1, dx, dy, w);
    printf("   ignoring track labels (z): %s%s\n", z ? "equal (difference may be labelling only)" : "", w.c_str());
  }
  if (!r.clk_ok)
    printf("   clock: %s\n", r.clk_why.c_str());
  if (r.spine_nodes)
    printf("   %d clock spine nodes are owned by tiles in the box (not compared)\n", r.spine_nodes);
  for (auto &e : r.tim_causes)
    printf("   timing %s: %d\n", e.first.c_str(), e.second);
  return 0;
}

// DSP block bottoms in column xd, grouped into runs of consecutive blocks.
static std::vector<std::vector<int>> dsp_spans(int xd) {
  std::vector<std::vector<int>> sp;
  for (int y = 0; y < NY; y++)
    if (S(xd, y).ttype == CV::T_DSP) {
      if (sp.empty() || y != sp.back().back() + 2)
        sp.emplace_back();
      sp.back().push_back(y);
    }
  return sp;
}

// Start rows of DSP-aligned regions of height hgt inside one span.
static int g_ylo = 0, g_yhi = 1000; // optional row limits for regions

static std::vector<int> span_starts(const std::vector<int> &sp, int hgt) {
  std::vector<int> v;
  for (int b : sp)
    if (b + hgt - 1 <= sp.back() + 1 && b >= g_ylo && b + hgt - 1 <= g_yhi)
      v.push_back(b);
  return v;
}

// Do all period-p shifts inside each span hold for window x0..x1?
static bool window_ok(int xd, int x0, int x1, int hgt, int period, std::string &why) {
  for (auto &sp : dsp_spans(xd)) {
    auto st = span_starts(sp, hgt);
    for (size_t i = 0; i < st.size(); i++)
      for (size_t j = i + 1; j < st.size(); j++) {
        int dy = st[j] - st[i];
        if (dy % period)
          continue;
        RegionCmp r = region_cmp(x0, st[i], x1, st[i] + hgt - 1, 0, dy, false);
        if (!r.ok) {
          char b[64];
          snprintf(b, sizeof b, "y0=%d dy=%+d: ", st[i], dy);
          why = b + r.why;
          return false;
        }
      }
  }
  return true;
}

static int cmd_grow(int xd, int hgt, int xmin, int xmax) {
  auto sp = dsp_spans(xd);
  printf("DSP column x=%d, region height %d, region rows within %d..%d:\n", xd, hgt, g_ylo, std::min(g_yhi, NY - 1));
  for (auto &s : sp) {
    auto st = span_starts(s, hgt);
    printf("  span: %zu blocks, bottoms y=%d..%d step 2; DSP-aligned region starts:", s.size(), s.front(), s.back());
    for (int y : st)
      printf(" %d", y);
    printf("\n");
  }
  std::string why;
  for (int p : {2, 4}) {
    bool ok = window_ok(xd, xd, xd, hgt, p, why);
    printf("  column alone, every shift by a multiple of %d inside a span: %s%s\n", p, ok ? "valid" : "INVALID: ",
           ok ? "" : why.c_str());
  }
  int L = 0, R = 0;
  std::string wl, wr;
  while (xd - L - 1 >= xmin) {
    if (!window_ok(xd, xd - L - 1, xd, hgt, 4, why)) {
      wl = why;
      break;
    }
    L++;
  }
  if (xd - L - 1 < xmin)
    wl = "limit";
  while (xd + R + 1 <= xmax) {
    if (!window_ok(xd, xd, xd + R + 1, hgt, 4, why)) {
      wr = why;
      break;
    }
    R++;
  }
  if (xd + R + 1 > xmax)
    wr = "limit";
  printf("  period-4 shifts hold for x=%d..%d (left limit: %s)\n", xd - L, xd, wl.c_str());
  printf("  period-4 shifts hold for x=%d..%d (right limit: %s)\n", xd, xd + R, wr.c_str());
  bool ok = window_ok(xd, xd - L, xd + R, hgt, 4, why);
  printf("  combined window x=%d..%d (%d columns): %s%s\n", xd - L, xd + R, L + R + 1, ok ? "valid" : "INVALID: ",
         ok ? "" : why.c_str());
  // Shifts between spans (e.g. across row 32).
  if (sp.size() > 1) {
    auto a = span_starts(sp[0], hgt), b = span_starts(sp[1], hgt);
    int nv = 0, nt = 0;
    std::string w;
    for (int ya : a)
      for (int yb : b) {
        nt++;
        RegionCmp r = region_cmp(xd, ya, xd, ya + hgt - 1, 0, yb - ya, false);
        if (r.ok)
          nv++;
        else if (w.empty())
          w = r.why;
      }
    printf("  shifts between span 1 and span 2 (column alone): %d/%d valid%s%s\n", nv, nt, w.empty() ? "" : "; e.g. ",
           w.c_str());
  }
  return 0;
}

// Largest window around DSP column xa that maps onto the same window around xb.
static int cmd_xshift(int xa, int xb, int y0, int hgt) {
  printf("x=%d -> x=%d (dx=%+d), region rows %d..%d:\n", xa, xb, xb - xa, y0, y0 + hgt - 1);
  int nmap = 0;
  for (int dy = -8; dy <= 8; dy++) {
    RegionCmp c0 = region_cmp(xa, y0, xa, y0 + hgt - 1, xb - xa, dy, false);
    if (!c0.ok) {
      if (dy == 0 || (dy == 2 && y0 >= 33) || (dy == -1 && y0 >= 33))
        printf("  dy=%+d: DSP column alone does not map: %s\n", dy, c0.why.c_str());
      continue;
    }
    nmap++;
    int L = 0, R = 0;
    std::string wl, wr;
    while (true) {
      RegionCmp c = region_cmp(xa - L - 1, y0, xa, y0 + hgt - 1, xb - xa, dy, false);
      if (!c.ok) {
        wl = c.why;
        break;
      }
      L++;
    }
    while (true) {
      RegionCmp c = region_cmp(xa, y0, xa + R + 1, y0 + hgt - 1, xb - xa, dy, false);
      if (!c.ok) {
        wr = c.why;
        break;
      }
      R++;
    }
    printf("  dy=%+d: DSP column maps; extends %d columns left (stops: %s), %d right (stops: %s)\n", dy, L,
           wl.c_str(), R, wr.c_str());
  }
  printf("  shifts with dy in -8..8 under which the DSP column alone maps: %d\n", nmap);
  return 0;
}

// Trace the clock tree upwards from a tile's TCLK nodes to the first HCLK
// (or BCLK) and SCLK feeding them.
static void clock_roots(int x, int y, std::set<rnode_t> &hclk, std::set<rnode_t> &sclk) {
  std::vector<rnode_t> st;
  std::set<rnode_t> seen;
  for (uint32_t ni : tile_nodes[CV::xy2pos(x, y)])
    if (CV::rn2t(nodes[ni].id) == CV::TCLK)
      st.push_back(nodes[ni].id);
  while (!st.empty()) {
    rnode_t r = st.back();
    st.pop_back();
    if (!seen.insert(r).second)
      continue;
    int t = CV::rn2t(r);
    if (t == CV::HCLK || t == CV::BCLK) {
      hclk.insert(r & ~0x3ffu);
    }
    if (t == CV::SCLK) {
      sclk.insert(r & ~0x3ffu);
      continue;
    }
    auto it = nidx.find(r);
    if (it == nidx.end())
      continue;
    const CV::rnode_base *rb = nodes[it->second].rb;
    const rnode_t *src = CV::rnode_sources(rb);
    for (int k = 0; k < slot_count(rb); k++)
      if (src[k] && is_clock_type(CV::rn2t(src[k])))
        st.push_back(src[k]);
  }
}

static int cmd_clocks() {
  std::map<std::set<rnode_t>, std::vector<std::pair<int, int>>> hs, ss;
  for (int x = 0; x < NX; x++)
    for (int y = 0; y < NY; y++) {
      std::set<rnode_t> h, s;
      clock_roots(x, y, h, s);
      if (h.empty() && s.empty())
        continue;
      hs[h].push_back({x, y});
      ss[s].push_back({x, y});
    }
  auto bbox = [](const std::vector<std::pair<int, int>> &v) {
    int x0 = 999, x1 = -1, y0 = 999, y1 = -1;
    for (auto &p : v) {
      x0 = std::min(x0, p.first);
      x1 = std::max(x1, p.first);
      y0 = std::min(y0, p.second);
      y1 = std::max(y1, p.second);
    }
    char b[64];
    snprintf(b, sizeof b, "x %d..%d y %d..%d (%zu tiles)", x0, x1, y0, y1, v.size());
    return std::string(b);
  };
  printf("HCLK/BCLK spine groups (tiles fed from the same set of HCLK/BCLK roots): %zu\n", hs.size());
  for (auto &e : hs) {
    std::string r;
    for (rnode_t n : e.first)
      r += " " + CV::rn2s(n).substr(0, CV::rn2s(n).size() - 5);
    printf("  %-40s roots%s\n", bbox(e.second).c_str(), r.c_str());
  }
  printf("SCLK sector groups: %zu\n", ss.size());
  for (auto &e : ss) {
    std::string r;
    int k = 0;
    for (rnode_t n : e.first)
      if (k++ < 4)
        r += " " + CV::rn2s(n).substr(0, CV::rn2s(n).size() - 5);
    printf("  %-40s roots%s%s\n", bbox(e.second).c_str(), r.c_str(), e.first.size() > 4 ? " ..." : "");
  }
  return 0;
}

// ---------------------------------------------------------------- verify

static std::vector<uint32_t> bfs_stamp;
static std::vector<int32_t> bfs_parent;
static uint32_t bfs_gen = 0;

// BFS from s over data nodes owned inside the box; returns reached nodes.
static void bfs(uint32_t s, int x0, int y0, int x1, int y1, std::vector<uint32_t> &reached, std::mt19937_64 &rng) {
  if (bfs_stamp.empty()) {
    bfs_stamp.assign(nodes.size(), 0);
    bfs_parent.assign(nodes.size(), -1);
  }
  bfs_gen++;
  reached.clear();
  reached.push_back(s);
  bfs_stamp[s] = bfs_gen;
  bfs_parent[s] = -1;
  std::vector<uint32_t> nb;
  for (size_t i = 0; i < reached.size(); i++) {
    uint32_t u = reached[i];
    nb.assign(fo.begin() + fo_start[u], fo.begin() + fo_start[u + 1]);
    std::shuffle(nb.begin(), nb.end(), rng);
    for (uint32_t v : nb) {
      if (bfs_stamp[v] == bfs_gen)
        continue;
      rnode_t r = nodes[v].id;
      if (is_clock_type(CV::rn2t(r)) || !in_box(r, x0, y0, x1, y1))
        continue;
      bfs_stamp[v] = bfs_gen;
      bfs_parent[v] = u;
      reached.push_back(v);
    }
  }
}

static std::vector<uint32_t> path_to(uint32_t t) {
  std::vector<uint32_t> p;
  for (int32_t u = t; u >= 0; u = bfs_parent[u])
    p.push_back(u);
  std::reverse(p.begin(), p.end());
  return p;
}

static bool is_block_input(uint32_t v) {
  int t = CV::rn2t(nodes[v].id);
  return (t == CV::GOUT || t == CV::TCLK) && cv->rnode_to_pnode(nodes[v].id);
}

struct VerifyResult {
  int routes = 0, pass = 0, hops = 0, missing_node = 0, missing_edge = 0, port_mismatch = 0;
  std::string first_fail;
  std::map<std::string, int> ends; // block types at route ends
};

static VerifyResult verify(int x0, int y0, int x1, int y1, int dx, int dy, int n, uint64_t seed) {
  VerifyResult res;
  std::mt19937_64 rng(seed);
  // Start points: block outputs (GIN/LD with a port) inside the box.
  std::vector<uint32_t> starts;
  for (int x = x0; x <= x1; x++)
    for (int y = y0; y <= y1; y++)
      for (uint32_t ni : tile_nodes[CV::xy2pos(x, y)]) {
        int t = CV::rn2t(nodes[ni].id);
        if ((t == CV::GIN || t == CV::LD) && cv->rnode_to_pnode(nodes[ni].id))
          starts.push_back(ni);
      }
  if (starts.empty())
    return res;
  std::vector<uint32_t> reached, reached2;
  int attempts = 0;
  while (res.routes < n && attempts < n * 20) {
    attempts++;
    uint32_t s = starts[rng() % starts.size()];
    bfs(s, x0, y0, x1, y1, reached, rng);
    if (reached.size() < 2)
      continue;
    // Detour through a random intermediate node, then to a block input.
    uint32_t m = reached[1 + rng() % (reached.size() - 1)];
    std::vector<uint32_t> p1 = path_to(m);
    bfs(m, x0, y0, x1, y1, reached2, rng);
    std::vector<uint32_t> targets;
    for (uint32_t v : reached2)
      if (v != m && is_block_input(v))
        targets.push_back(v);
    if (targets.empty())
      continue;
    std::vector<uint32_t> p2 = path_to(targets[rng() % targets.size()]);
    std::vector<uint32_t> path = p1;
    path.insert(path.end(), p2.begin() + 1, p2.end());
    std::set<uint32_t> uniq(path.begin(), path.end());
    if (uniq.size() != path.size())
      continue; // loop; draw again
    res.routes++;
    for (uint32_t e : {path.front(), path.back()})
      res.ends[std::string(CV::block_type_names[CV::pn2bt(cv->rnode_to_pnode(nodes[e].id))]) +
               (e == path.front() ? "-out" : "-in")]++;
    bool ok = true;
    std::string why;
    auto tr = [&](rnode_t r) {
      return CV::rnode(CV::rn2t(r), CV::rn2x(r) + dx, CV::rn2y(r) + dy, CV::rn2z(r));
    };
    for (size_t i = 0; i < path.size(); i++) {
      rnode_t a = nodes[path[i]].id, at = tr(a);
      auto it = nidx.find(at);
      if (it == nidx.end()) {
        ok = false;
        res.missing_node++;
        if (why.empty())
          why = "no node " + CV::rn2s(at) + " (from " + CV::rn2s(a) + ")";
        break;
      }
      if (i > 0) {
        res.hops++;
        rnode_t pt = tr(nodes[path[i - 1]].id);
        const CV::rnode_base *rb = nodes[it->second].rb;
        bool found = false;
        for (int k = 0; k < slot_count(rb); k++)
          if (CV::rnode_sources(rb)[k] == pt)
            found = true;
        if (!found) {
          ok = false;
          res.missing_edge++;
          if (why.empty())
            why = "no edge " + CV::rn2s(pt) + " -> " + CV::rn2s(at);
          break;
        }
      }
    }
    if (ok) {
      for (uint32_t e : {path.front(), path.back()}) {
        rnode_t a = nodes[e].id;
        pnode_t pa = cv->rnode_to_pnode(a), pb = cv->rnode_to_pnode(tr(a));
        pnode_t pexp = CV::pnode(CV::pn2bt(pa), CV::pn2x(pa) + dx, CV::pn2y(pa) + dy, CV::pn2pt(pa), CV::pn2bi(pa),
                                 CV::pn2pi(pa));
        if (pb != pexp) {
          ok = false;
          res.port_mismatch++;
          if (why.empty())
            why = "port " + CV::pn2s(pa) + " maps to " + (pb ? CV::pn2s(pb) : std::string("nothing"));
        }
      }
    }
    if (ok)
      res.pass++;
    else if (res.first_fail.empty())
      res.first_fail = why;
  }
  return res;
}

static int cmd_verify(int x0, int y0, int x1, int y1, int dx, int dy, int n, uint64_t seed) {
  VerifyResult r = verify(x0, y0, x1, y1, dx, dy, n, seed);
  printf("verify box x %d..%d y %d..%d shift (%+d,%+d): %d/%d routes pass (%d hops checked; fails: %d missing "
         "node, %d missing edge, %d port)%s%s\n",
         x0, x1, y0, y1, dx, dy, r.pass, r.routes, r.hops, r.missing_node, r.missing_edge, r.port_mismatch,
         r.first_fail.empty() ? "" : "; first: ", r.first_fail.c_str());
  printf("   route ends:");
  for (auto &e : r.ends)
    printf(" %s=%d", e.first.c_str(), e.second);
  printf("\n");
  return 0;
}

// Signature claim for a box and shift (node-level region check).
static int claim(int x0, int y0, int x1, int y1, int dx, int dy) {
  return region_cmp(x0, y0, x1, y1, dx, dy, false).ok;
}

int main(int argc, char **argv) {
  if (argc < 2) {
    fprintf(stderr, "usage: see header of g2tiles.cc\n");
    return 1;
  }
  load_graph();
  compute_sigs();
  std::string c = argv[1];
  auto I = [&](int i) { return atoi(argv[i]); };
  if (c == "sigmap" && argc == 3)
    return cmd_sigmap(argv[2]);
  if (c == "columns")
    return cmd_columns();
  if (c == "window" && argc == 5)
    return cmd_window(I(2), I(3), I(4));
  if (c == "xshift" && argc == 6)
    return cmd_xshift(I(2), I(3), I(4), I(5));
  if (c == "grow" && (argc == 6 || argc == 8)) {
    if (argc == 8) {
      g_ylo = I(6);
      g_yhi = I(7);
    }
    return cmd_grow(I(2), I(3), I(4), I(5));
  }
  if (c == "regions" && argc >= 5)
    return cmd_regions(argv[2], I(3), argc - 4, argv + 4);
  if (c == "why" && argc == 8)
    return cmd_why(I(2), I(3), I(4), I(5), I(6), I(7));
  if (c == "clocks")
    return cmd_clocks();
  if (c == "diff" && argc == 6) {
    printf("(%d,%d) vs (%d,%d): %s\n", I(2), I(3), I(4), I(5), diff_tiles(I(2), I(3), I(4), I(5), true).c_str());
    return 0;
  }
  if (c == "claim" && argc == 8) {
    printf("%d\n", claim(I(2), I(3), I(4), I(5), I(6), I(7)));
    return 0;
  }
  if (c == "verify" && argc == 10) {
    printf("signature claim: %s\n", claim(I(2), I(3), I(4), I(5), I(6), I(7)) ? "valid" : "INVALID");
    return cmd_verify(I(2), I(3), I(4), I(5), I(6), I(7), I(8), strtoull(argv[9], nullptr, 0));
  }
  fprintf(stderr, "bad command\n");
  return 1;
}
