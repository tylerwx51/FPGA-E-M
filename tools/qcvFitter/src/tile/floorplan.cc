// D2 floorplanner; the rules are in floorplan.h and docs/tiles.md section 2.
#include "tile/floorplan.h"

#include "util/text.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <functional>
#include <set>

namespace qcv::tile {

namespace {

// Per-tile resources of the device, indexed x * ny + y.
struct Grid {
  int nx = 0, ny = 0;
  std::vector<uint8_t> lab, mlab, m10k, dsp; // dsp: a DSP block's bottom tile
  explicit Grid(const Device &dev) : nx(dev.width()), ny(dev.height()) {
    size_t n = size_t(nx) * size_t(ny);
    lab.assign(n, 0);
    mlab.assign(n, 0);
    m10k.assign(n, 0);
    dsp.assign(n, 0);
    for (pos_t p : dev.tiles(CV::LAB))
      lab[at(CV::pos2x(p), CV::pos2y(p))] = 1;
    for (pos_t p : dev.tiles(CV::MLAB)) {
      lab[at(CV::pos2x(p), CV::pos2y(p))] = 1;
      mlab[at(CV::pos2x(p), CV::pos2y(p))] = 1;
    }
    for (pos_t p : dev.tiles(CV::M10K))
      m10k[at(CV::pos2x(p), CV::pos2y(p))] = 1;
    for (pos_t p : dev.tiles(CV::DSP))
      dsp[at(CV::pos2x(p), CV::pos2y(p))] = 1;
  }
  size_t at(int x, int y) const { return size_t(x) * size_t(ny) + size_t(y); }
  bool in(int x, int y) const { return x >= 0 && y >= 0 && x < nx && y < ny; }
  RectRes res(const Rect &r) const {
    RectRes o;
    for (int x = std::max(0, r.x0); x <= std::min(nx - 1, r.x1); x++)
      for (int y = std::max(0, r.y0); y <= std::min(ny - 1, r.y1); y++) {
        size_t k = at(x, y);
        o.labs += lab[k];
        o.mlabs += mlab[k];
        o.m10k += m10k[k];
        if (dsp[k] && y + 1 <= r.y1) // a DSP block is two tiles tall
          o.dsp++;
      }
    return o;
  }
};

bool overlaps(const Rect &a, const Rect &b) { return a.x0 <= b.x1 && b.x0 <= a.x1 && a.y0 <= b.y1 && b.y0 <= a.y1; }

struct Slot {
  Rect r;
  int col = 0;     // anchor column (or strip x0 for LAB-only modules)
  int span = 0;    // span index within the column
  int cls = -1;    // candidate class (index into a per-module list)
};

struct Need {
  int labs = 0, mlabs = 0, m10k = 0, dsp = 0;
};

bool enough(const RectRes &r, const Need &n) {
  return r.labs >= n.labs && r.mlabs >= n.mlabs && r.m10k >= n.m10k && r.dsp >= n.dsp;
}

std::string rect_text(const Rect &r) {
  char b[64];
  snprintf(b, sizeof b, "%d %d %d %d", r.x0, r.y0, r.x1, r.y1);
  return b;
}

} // namespace

RectRes rect_resources(const Device &dev, const Rect &r) { return Grid(dev).res(r); }

bool path_less(const std::string &a, const std::string &b) {
  size_t i = 0, j = 0;
  while (i < a.size() && j < b.size()) {
    if (isdigit((unsigned char)a[i]) && isdigit((unsigned char)b[j])) {
      size_t i2 = i, j2 = j;
      while (i2 < a.size() && isdigit((unsigned char)a[i2]))
        i2++;
      while (j2 < b.size() && isdigit((unsigned char)b[j2]))
        j2++;
      unsigned long long va = std::stoull(a.substr(i, i2 - i)), vb = std::stoull(b.substr(j, j2 - j));
      if (va != vb)
        return va < vb;
      i = i2;
      j = j2;
      continue;
    }
    if (a[i] != b[j])
      return a[i] < b[j];
    i++;
    j++;
  }
  return a.size() - i < b.size() - j;
}

ModuleNeed module_need(const Netlist &nl, int32_t module, const PackedNetlist &pack) {
  ModuleNeed n;
  const ModuleDef &md = nl.modules[size_t(module)];
  n.module = module;
  n.name = md.name;
  n.hash = md.hash;
  n.alms = pack.alms.size();
  for (const PackedLab &l : pack.labs)
    if (l.mlab) {
      n.mlab_labs++;
      n.mlab_alms += l.alms.size();
    }
  for (const PackedBlock &b : pack.blocks) {
    if (b.type == "M10K")
      n.m10k++;
    else if (b.type == "DSP")
      n.dsp++;
    else
      n.other_blocks++;
  }
  for (const TopPort &tp : md.def->ports)
    n.port_bits += tp.nets.size();
  n.chains = pack.chains.size();
  for (const PackedChain &c : pack.chains)
    n.max_chain = std::max(n.max_chain, c.alms.size());
  for (int32_t i : md.instances)
    if (nl.modinsts[size_t(i)].parent < 0)
      n.instances.push_back(i);
  std::sort(n.instances.begin(), n.instances.end(),
            [&](int32_t a, int32_t b) { return path_less(nl.modinsts[size_t(a)].path, nl.modinsts[size_t(b)].path); });
  return n;
}

Floorplan make_floorplan(const Device &dev, const RegionCheck &rc, const Netlist &nl,
                         const std::vector<std::pair<int32_t, const PackedNetlist *>> &module_packs,
                         const FloorOptions &o) {
  Timer timer;
  Floorplan F;
  F.netlist = fmt_hex64(nl.hash);
  F.device = dev.model();
  Grid G(dev);
  std::vector<Rect> used; // tiles of modules already planned

  // Modules: the scarcest anchor first (DSP, then M10K, then LAB-only), larger first.
  std::vector<ModuleNeed> needs;
  for (const auto &mp : module_packs) {
    ModuleNeed n = module_need(nl, mp.first, *mp.second);
    if (!o.only.empty() && std::find(o.only.begin(), o.only.end(), n.name) == o.only.end())
      continue;
    if (int(n.instances.size()) < o.min_instances) {
      F.notes.push_back("module " + n.name + ": " + std::to_string(n.instances.size()) +
                        " instance(s), below the minimum; fitted with the glue");
      continue;
    }
    if (n.other_blocks) {
      F.notes.push_back("module " + n.name + ": holds blocks other than M10K and DSP; fitted with the glue");
      continue;
    }
    needs.push_back(std::move(n));
  }
  std::stable_sort(needs.begin(), needs.end(), [](const ModuleNeed &a, const ModuleNeed &b) {
    int ka = a.dsp ? 0 : a.m10k ? 1 : 2, kb = b.dsp ? 0 : b.m10k ? 1 : 2;
    if (ka != kb)
      return ka < kb;
    return a.alms > b.alms;
  });

  for (ModuleNeed &mn : needs) {
    FpModule fm;
    fm.need = mn;
    fm.fill_target = o.fill;
    Need need;
    need.mlabs = int(mn.mlab_labs);
    need.labs = int(mn.mlab_labs) + int(std::ceil(double(mn.alms - mn.mlab_alms) / (10.0 * o.fill)));
    need.m10k = int(mn.m10k);
    need.dsp = int(mn.dsp);
    fm.anchor = mn.dsp ? "DSP" : mn.m10k ? "M10K" : "LAB";
    auto free_rect = [&](const Rect &r) {
      for (const Rect &u : used)
        if (overlaps(u, r))
          return false;
      return true;
    };
    std::vector<Slot> cand;

    if (mn.dsp || mn.m10k) {
      // Anchor columns and their spans (runs of evenly spaced blocks).
      const auto &bits = mn.dsp ? G.dsp : G.m10k;
      int bh = mn.dsp ? 2 : 1;
      int k = mn.dsp ? int(mn.dsp) : int(mn.m10k);
      // At least min_rows, and tall enough for the longest carry chain (10 ALMs per LAB).
      int rows = std::max(o.min_rows, int((mn.max_chain + 9) / 10));
      if (rows > 0)
        k = std::max(k, (rows + bh - 1) / bh);
      int h = k * bh;
      if (!mn.dsp)
        h = std::max(4, (h + 3) / 4 * 4); // M10K anchor: the routing period
      fm.height = h;
      struct Span {
        int x, y0, y1;                  // rows covered by the span's blocks
        std::vector<int> starts;        // slot start rows
        std::vector<int> blocks;        // anchor block rows
      };
      // Slot start rows of a span for tiles of kk anchor blocks (height hh).
      auto span_starts = [&](const Span &S, int kk, int hh) {
        std::vector<int> st;
        if (mn.dsp) {
          for (size_t q = 0; q + size_t(kk) <= S.blocks.size(); q += size_t(kk))
            st.push_back(S.blocks[q]);
        } else {
          for (int y = S.y0; y + hh - 1 <= S.y1; y += hh)
            st.push_back(y);
        }
        return st;
      };
      std::vector<Span> spans;
      for (int x = 0; x < G.nx; x++) {
        std::vector<int> b;
        for (int y = 0; y < G.ny; y++)
          if (bits[G.at(x, y)])
            b.push_back(y);
        for (size_t i = 0; i < b.size();) {
          size_t j = i;
          while (j + 1 < b.size() && b[j + 1] - b[j] == bh)
            j++;
          Span s{x, b[i], b[j] + bh - 1, {}, std::vector<int>(b.begin() + long(i), b.begin() + long(j) + 1)};
          s.starts = span_starts(s, k, h);
          if (!s.starts.empty())
            spans.push_back(s);
          i = j + 1;
        }
      }
      // Bands. Spans whose rows overlap form a row group and share the x
      // axis. The group's outer edges are trimmed first: from the device
      // edge inward, while slot pairs of the outermost span (row difference
      // a multiple of 4) do not translate; the outermost x where all pairs
      // but one pass is kept (one pair may involve an edge slot). Then the
      // trimmed range is split between the group's columns so that each band
      // holds an equal share of LAB tiles.
      std::vector<int> grp(spans.size());
      for (size_t a = 0; a < spans.size(); a++)
        grp[a] = int(a);
      std::function<int(int)> gf = [&](int a) { return grp[size_t(a)] == a ? a : grp[size_t(a)] = gf(grp[size_t(a)]); };
      for (size_t a = 0; a < spans.size(); a++)
        for (size_t b = a + 1; b < spans.size(); b++)
          if (spans[b].y0 <= spans[a].y1 && spans[a].y0 <= spans[b].y1)
            grp[size_t(gf(int(b)))] = gf(int(a));
      std::vector<std::pair<int, int>> band(spans.size(), {0, G.nx - 1});
      auto pairs_of = [&](const Span &S) {
        std::vector<std::pair<int, int>> pairs;
        for (size_t a = 0; a < S.starts.size(); a++)
          for (size_t b = a + 1; b < S.starts.size(); b++)
            if ((S.starts[b] - S.starts[a]) % 4 == 0) {
              pairs.push_back({S.starts[a], S.starts[b]});
              break;
            }
        return pairs;
      };
      auto trim = [&](const Span &S, bool left) {
        auto pairs = pairs_of(S);
        int edge = left ? 0 : G.nx - 1;
        if (pairs.empty())
          return edge;
        std::vector<std::pair<int, int>> sc; // x, score
        int mx = 0;
        for (int x = edge; left ? x <= S.x : x >= S.x; x += left ? 1 : -1) {
          int ok = 0;
          for (auto &p : pairs)
            ok += rc.compare(left ? Rect{x, p.first, S.x, p.first + h - 1} : Rect{S.x, p.first, x, p.first + h - 1}, 0,
                             p.second - p.first)
                      .stampable();
          sc.push_back({x, ok});
          mx = std::max(mx, ok);
          if (ok == int(pairs.size()))
            break;
        }
        int thr = pairs.size() >= 3 ? std::max(1, mx - 1) : mx;
        for (auto &q : sc)
          if (q.second >= thr)
            return q.first;
        return S.x;
      };
      for (size_t a = 0; a < spans.size(); a++) {
        if (gf(int(a)) != int(a))
          continue;
        std::vector<size_t> mem;
        for (size_t b = 0; b < spans.size(); b++)
          if (gf(int(b)) == int(a))
            mem.push_back(b);
        std::sort(mem.begin(), mem.end(), [&](size_t p, size_t q) { return spans[p].x < spans[q].x; });
        int ylo = 1 << 30, yhi = -1;
        for (size_t b : mem) {
          ylo = std::min(ylo, spans[b].starts.front());
          yhi = std::max(yhi, spans[b].starts.back() + h - 1);
        }
        int L = trim(spans[mem.front()], true), R = trim(spans[mem.back()], false);
        std::vector<int> w(size_t(G.nx), 0);
        int total = 0;
        for (int x = L; x <= R; x++) {
          for (int y = ylo; y <= yhi; y++)
            w[size_t(x)] += G.lab[G.at(x, y)];
          total += w[size_t(x)];
        }
        size_t m = mem.size();
        std::vector<int> bnd(m > 0 ? m - 1 : 0);
        for (size_t i = 0; i + 1 < m; i++) {
          int target = int(std::lround(double(total) * double(i + 1) / double(m)));
          int cum = 0, xb = spans[mem[i + 1]].x - 1;
          for (int x = L; x <= R; x++) {
            cum += w[size_t(x)];
            if (cum >= target) {
              xb = x;
              break;
            }
          }
          bnd[i] = std::min(std::max(xb, spans[mem[i]].x), spans[mem[i + 1]].x - 1);
        }
        for (size_t i = 0; i < m; i++)
          band[mem[i]] = {i == 0 ? L : bnd[i - 1] + 1, i + 1 == m ? R : bnd[i]};
      }
      for (size_t si = 0; si < spans.size(); si++) {
        Span &S = spans[si];
        int bx0 = band[si].first, bx1 = band[si].second;
        // Taller tiles where the band cannot hold the module's M10K and
        // MLAB memories in k anchor blocks' rows (more anchor blocks per
        // tile; the extra ones stay unused).
        int hh = h;
        auto band_ok = [&](int hgt, const std::vector<int> &st) {
          if (st.empty())
            return false;
          for (int y : st) {
            RectRes rr = G.res(Rect{bx0, y, bx1, y + hgt - 1});
            if (rr.m10k < need.m10k || rr.mlabs < need.mlabs || rr.dsp < need.dsp)
              return false;
          }
          return true;
        };
        if (!band_ok(h, S.starts))
          for (int kk = k + 1; kk <= int(S.blocks.size()); kk++) {
            int h2 = mn.dsp ? kk * bh : std::max(4, (kk * bh + 3) / 4 * 4);
            std::vector<int> st = span_starts(S, kk, h2);
            if (band_ok(h2, st)) {
              hh = h2;
              S.starts = st;
              F.notes.push_back("module " + mn.name + ": column " + std::to_string(S.x) + " rows " +
                                std::to_string(S.y0) + ".." + std::to_string(S.y1) + ": tiles of " + std::to_string(h2) +
                                " rows (the band holds the M10K/MLAB needs only then)");
              break;
            }
          }
        // Width: the narrowest range around the anchor column holding the
        // module in every slot of the span (most centred, then leftmost);
        // else the whole band.
        int best_x0 = bx0, best_x1 = bx1;
        bool found = false;
        for (int wd = 1; wd <= bx1 - bx0 + 1 && !found; wd++) {
          int bestc = 1 << 30;
          for (int x0 = std::max(bx0, S.x - wd + 1); x0 <= std::min(S.x, bx1 - wd + 1); x0++) {
            int x1 = x0 + wd - 1;
            bool all = true;
            for (int y : S.starts)
              if (!enough(G.res(Rect{x0, y, x1, y + hh - 1}), need)) {
                all = false;
                break;
              }
            if (!all)
              continue;
            int c = std::abs((x0 + x1) - 2 * S.x);
            if (c < bestc) {
              bestc = c;
              best_x0 = x0;
              best_x1 = x1;
              found = true;
            }
          }
        }
        if (getenv("QCV_FP_DEBUG"))
          fprintf(stderr, "fp: %s column %d span %d..%d: %zu starts, band %d..%d, tile x %d..%d%s\n", mn.name.c_str(), S.x,
                  S.y0, S.y1, S.starts.size(), bx0, bx1, best_x0, best_x1, found ? "" : " (whole band, overfilled)");
        for (int y : S.starts) {
          Rect r{best_x0, y, best_x1, y + hh - 1};
          RectRes rr = G.res(r);
          if (rr.dsp < need.dsp || rr.m10k < need.m10k || rr.mlabs < need.mlabs || rr.labs == 0 || !free_rect(r)) {
            if (getenv("QCV_FP_DEBUG"))
              fprintf(stderr, "fp:   slot y %d dropped: dsp %d m10k %d mlab %d labs %d free %d\n", y, rr.dsp, rr.m10k,
                      rr.mlabs, rr.labs, int(free_rect(r)));
            continue;
          }
          cand.push_back({r, S.x, int(si), -1});
        }
      }
    } else {
      // LAB-only: strips of 4-row tiles, the narrowest width that holds the
      // module, columns of tiles left to right.
      int h = std::max(4, std::max(o.min_rows, int((mn.max_chain + 9) / 10)));
      h = (h + 3) / 4 * 4;
      fm.height = h;
      // At least square (a strip loses most of its wires to the region edge),
      // and wide enough for the boundary pins: measured on the D2 test design,
      // 48 port bits did not route in 4 x 4 LABs and did in 4 x 6 at every seed.
      int wd = std::max(h, int((mn.port_bits + 2 * size_t(h) - 1) / (2 * size_t(h))));
      for (; wd <= G.nx; wd++) {
        int ok = 0;
        for (int x0 = 0; x0 + wd - 1 < G.nx && !ok; x0++)
          ok = enough(G.res(Rect{x0, G.ny / 2 - 2, x0 + wd - 1, G.ny / 2 + 1}), need);
        if (ok)
          break;
      }
      for (int x0 = 1; x0 + wd - 1 < G.nx; x0 += wd)
        for (int y = 1; y + h - 1 < G.ny - 1; y += h) {
          Rect r{x0, y, x0 + wd - 1, y + h - 1};
          if (free_rect(r) && enough(G.res(r), need))
            cand.push_back({r, x0, 0, -1});
        }
    }
    fm.slots = cand.size();

    // Candidate classes: same column and x range, compared with each class's first slot.
    struct CC {
      Rect rep;
      int col;
      int n = 0;
    };
    std::vector<CC> ccs;
    for (Slot &s : cand) {
      for (size_t c = 0; c < ccs.size() && s.cls < 0; c++)
        if (ccs[c].col == s.col && ccs[c].rep.x0 == s.r.x0 && ccs[c].rep.x1 == s.r.x1 && ccs[c].rep.y1 - ccs[c].rep.y0 == s.r.y1 - s.r.y0 &&
            rc.compare(ccs[c].rep, 0, s.r.y0 - ccs[c].rep.y0).stampable())
          s.cls = int(c);
      if (s.cls < 0) {
        s.cls = int(ccs.size());
        ccs.push_back({s.r, s.col, 0});
      }
      ccs[size_t(s.cls)].n++;
    }
    // Snake order: columns left to right, up one, down the next.
    std::vector<int> cols;
    for (const Slot &s : cand)
      cols.push_back(s.col);
    std::sort(cols.begin(), cols.end());
    cols.erase(std::unique(cols.begin(), cols.end()), cols.end());
    if (!(mn.dsp || mn.m10k)) {
      // LAB-only: strips whose slots form the largest classes first (the
      // regular interior of the device), then left to right.
      std::map<int, int> best;
      for (const Slot &s : cand)
        best[s.col] = std::max(best[s.col], ccs[size_t(s.cls)].n);
      std::stable_sort(cols.begin(), cols.end(), [&](int a, int b) { return best[a] > best[b]; });
    }
    std::vector<Slot> order;
    for (size_t ci = 0; ci < cols.size(); ci++) {
      std::vector<Slot> c;
      for (const Slot &s : cand)
        if (s.col == cols[ci])
          c.push_back(s);
      std::sort(c.begin(), c.end(), [](const Slot &a, const Slot &b) { return a.r.y0 < b.r.y0; });
      if (ci % 2)
        std::reverse(c.begin(), c.end());
      order.insert(order.end(), c.begin(), c.end());
    }
    size_t want = mn.instances.size();
    if (o.max_tiles >= 0)
      want = std::min(want, size_t(o.max_tiles));
    while (order.size() > want) {
      int drop = -1;
      for (int i = int(order.size()) - 1; i >= 0 && drop < 0; i--)
        if (ccs[size_t(order[size_t(i)].cls)].n == 1)
          drop = i;
      if (drop < 0)
        drop = int(order.size()) - 1;
      ccs[size_t(order[size_t(drop)].cls)].n--;
      order.erase(order.begin() + drop);
    }
    // Final classes over the chosen slots; the representative is the lowest member.
    int mi = int(F.modules.size());
    std::map<int, int> cmap; // candidate class -> floorplan class
    fm.labs_min = 1 << 30;
    for (size_t i = 0; i < mn.instances.size(); i++) {
      FpInst fi;
      fi.modinst = mn.instances[i];
      fi.path = nl.modinsts[size_t(fi.modinst)].path;
      fi.module = mi;
      if (i < order.size()) {
        const Slot &s = order[i];
        fi.rect = s.r;
        RectRes rr = G.res(s.r);
        fm.labs_min = std::min(fm.labs_min, rr.labs);
        fm.labs_max = std::max(fm.labs_max, rr.labs);
        double fill = double(mn.alms) / (10.0 * rr.labs);
        fm.fill_max = std::max(fm.fill_max, fill);
        auto it = cmap.find(s.cls);
        if (it == cmap.end()) {
          FpClass c;
          c.id = int(F.classes.size());
          c.module = mi;
          it = cmap.emplace(s.cls, c.id).first;
          F.classes.push_back(c);
        }
        fi.cls = it->second;
        F.classes[size_t(fi.cls)].members.push_back(int(F.insts.size()));
        used.push_back(s.r);
      }
      F.insts.push_back(fi);
    }
    if (fm.labs_min == 1 << 30)
      fm.labs_min = 0;
    for (auto &kv : cmap) {
      FpClass &c = F.classes[size_t(kv.second)];
      std::sort(c.members.begin(), c.members.end(),
                [&](int a, int b) { return F.insts[size_t(a)].rect.y0 < F.insts[size_t(b)].rect.y0; });
      c.rep = F.insts[size_t(c.members[0])].rect;
      for (int m : c.members) {
        FpInst &fi = F.insts[size_t(m)];
        fi.dy = fi.rect.y0 - c.rep.y0;
        if (fi.dy) {
          RegionCmp r = rc.compare(c.rep, 0, fi.dy, true);
          if (!r.stampable())
            throw Error("floorplan: class " + std::to_string(c.id) + " member " + fi.path + " fails the region check: " +
                        r.why + r.clk_why);
          c.clk_exact &= r.clk_exact;
          c.tim_diff = std::max(c.tim_diff, r.tim_diff);
          c.tim_nodes = std::max(c.tim_nodes, r.tim_nodes);
        }
      }
    }
    if (fm.fill_max > o.fill + 1e-9)
      F.notes.push_back("module " + mn.name + ": tiles fill up to " + std::to_string(int(std::lround(fm.fill_max * 100))) +
                        "% of their LAB slots, above the " + std::to_string(int(std::lround(o.fill * 100))) +
                        "% target: the bands between anchor columns are too narrow (docs/tiles.md 1)");
    size_t flat = mn.instances.size() - std::min(order.size(), mn.instances.size());
    if (flat)
      F.notes.push_back("module " + mn.name + ": " + std::to_string(flat) + " instance(s) without a tile; fitted with the glue");
    F.modules.push_back(std::move(fm));
  }

  set_glue(F, G.nx, G.ny);
  F.secs = timer.secs();
  return F;
}

void set_glue(Floorplan &F, int nx, int ny) {
  F.glue.clear();
  {
    std::vector<std::vector<std::pair<int, int>>> rows(static_cast<size_t>(ny));
    for (int y = 0; y < ny; y++) {
      std::vector<uint8_t> t(size_t(nx), 0);
      for (const FpInst &fi : F.insts)
        if (fi.cls >= 0 && y >= fi.rect.y0 && y <= fi.rect.y1)
          for (int x = fi.rect.x0; x <= fi.rect.x1; x++)
            t[size_t(x)] = 1;
      for (int x = 0; x < nx;) {
        if (t[size_t(x)]) {
          x++;
          continue;
        }
        int x1 = x;
        while (x1 + 1 < nx && !t[size_t(x1 + 1)])
          x1++;
        rows[size_t(y)].push_back({x, x1});
        x = x1 + 1;
      }
    }
    std::vector<Rect> open;
    for (int y = 0; y <= ny; y++) {
      const auto *cur = y < ny ? &rows[size_t(y)] : nullptr;
      std::vector<Rect> next;
      for (const Rect &r : open) {
        bool cont = cur && std::find(cur->begin(), cur->end(), std::make_pair(r.x0, r.x1)) != cur->end();
        if (cont)
          next.push_back(Rect{r.x0, r.y0, r.x1, y});
        else
          F.glue.push_back(r);
      }
      if (cur)
        for (auto &iv : *cur) {
          bool have = false;
          for (const Rect &r : next)
            have |= r.x0 == iv.first && r.x1 == iv.second;
          if (!have)
            next.push_back(Rect{iv.first, y, iv.second, y});
        }
      open = next;
    }
    std::sort(F.glue.begin(), F.glue.end(), [](const Rect &a, const Rect &b) {
      return a.y0 != b.y0 ? a.y0 < b.y0 : a.x0 < b.x0;
    });
  }
}

std::string Floorplan::layout_key() const {
  Hasher h;
  for (const FpInst &i : insts)
    if (i.cls >= 0)
      h.add(rect_text(i.rect));
  return fmt_hex64(h.h);
}

std::string Floorplan::text() const {
  std::string o;
  char b[512];
  for (const FpModule &m : modules) {
    size_t tiled = 0;
    std::set<int> cl;
    for (const FpInst &i : insts)
      if (&modules[size_t(i.module)] == &m && i.cls >= 0) {
        tiled++;
        cl.insert(i.cls);
      }
    snprintf(b, sizeof b,
             "module %s (%s): %zu ALMs, %zu MLAB LABs, %zu M10K, %zu DSP; anchor %s, %d rows; %zu candidate slots; "
             "%zu of %zu instances tiled in %zu classes; tile LABs %d..%d, fill up to %.0f%% (target %.0f%%)\n",
             m.need.name.c_str(), fmt_hex64(m.need.hash).c_str(), m.need.alms, m.need.mlab_labs, m.need.m10k,
             m.need.dsp, m.anchor.c_str(), m.height, m.slots, tiled, m.need.instances.size(), cl.size(), m.labs_min,
             m.labs_max, m.fill_max * 100, m.fill_target * 100);
    o += b;
  }
  for (const FpClass &c : classes) {
    std::string mem;
    for (int m : c.members)
      mem += " " + std::to_string(insts[size_t(m)].rect.y0);
    snprintf(b, sizeof b, "  class %2d %s: x %d..%d, %d rows, %zu members at rows%s; clock taps %s; delay data differs in %d of %d nodes\n",
             c.id, modules[size_t(c.module)].need.name.c_str(), c.rep.x0, c.rep.x1, c.rep.y1 - c.rep.y0 + 1,
             c.members.size(), mem.c_str(), c.clk_exact ? "same" : "same structure", c.tim_diff, c.tim_nodes);
    o += b;
  }
  snprintf(b, sizeof b, "glue: %zu rectangles\n", glue.size());
  o += b;
  for (const auto &n : notes)
    o += "note: " + n + "\n";
  return o;
}

std::string write_floorplan(const Floorplan &f) {
  std::string o = "qcv-floorplan 1\nnetlist " + f.netlist + "\ndevice " + f.device + "\n";
  char b[512];
  for (const FpModule &m : f.modules) {
    snprintf(b, sizeof b, "module %s %s anchor %s height %d alms %zu mlab %zu m10k %zu dsp %zu fill-target %.3f fill-max %.3f labs %d %d slots %zu\n",
             escape_name(m.need.name).c_str(), fmt_hex64(m.need.hash).c_str(), m.anchor.c_str(), m.height, m.need.alms,
             m.need.mlab_labs, m.need.m10k, m.need.dsp, m.fill_target, m.fill_max, m.labs_min, m.labs_max, m.slots);
    o += b;
  }
  for (const FpClass &c : f.classes) {
    snprintf(b, sizeof b, "class %d %s %s members %zu clock %s timing-diff %d %d\n", c.id,
             escape_name(f.modules[size_t(c.module)].need.name).c_str(), rect_text(c.rep).c_str(), c.members.size(),
             c.clk_exact ? "exact" : "struct", c.tim_diff, c.tim_nodes);
    o += b;
  }
  for (const FpInst &i : f.insts) {
    o += "inst " + escape_name(i.path) + " " + escape_name(f.modules[size_t(i.module)].need.name) + " " +
         (i.cls >= 0 ? std::to_string(i.cls) : "-") + " " + rect_text(i.rect) + " dy " + std::to_string(i.dy) + "\n";
  }
  for (const Rect &r : f.glue)
    o += "glue " + rect_text(r) + "\n";
  for (const auto &n : f.notes)
    o += "note " + escape_name(n) + "\n";
  return o;
}

Floorplan parse_floorplan(std::string_view text, const std::string &file) {
  Floorplan f;
  LineReader lr(text, file);
  bool magic = false;
  auto rect = [&](size_t k) {
    const auto &t = lr.tok();
    if (t.size() < k + 4)
      lr.error("rectangle expected");
    return Rect{int(to_int(lr, t[k])), int(to_int(lr, t[k + 1])), int(to_int(lr, t[k + 2])), int(to_int(lr, t[k + 3]))};
  };
  std::map<std::string, int> mods;
  while (lr.next()) {
    const auto &t = lr.tok();
    if (!magic) {
      if (t[0] != "qcv-floorplan")
        lr.error("not a floorplan file");
      magic = true;
      continue;
    }
    if (t[0] == "netlist" && t.size() >= 2)
      f.netlist = std::string(t[1]);
    else if (t[0] == "device" && t.size() >= 2)
      f.device = std::string(t[1]);
    else if (t[0] == "module" && t.size() >= 3) {
      FpModule m;
      m.need.name = unescape_name(t[1]);
      int64_t h = 0;
      m.need.hash = std::stoull(std::string(t[2]), nullptr, 16);
      (void)h;
      for (size_t k = 3; k + 1 < t.size(); k += 2) {
        std::string key(t[k]);
        if (key == "anchor")
          m.anchor = std::string(t[k + 1]);
        else if (key == "height")
          m.height = int(to_int(lr, t[k + 1]));
        else if (key == "alms")
          m.need.alms = size_t(to_int(lr, t[k + 1]));
        else if (key == "mlab")
          m.need.mlab_labs = size_t(to_int(lr, t[k + 1]));
        else if (key == "m10k")
          m.need.m10k = size_t(to_int(lr, t[k + 1]));
        else if (key == "dsp")
          m.need.dsp = size_t(to_int(lr, t[k + 1]));
        else if (key == "fill-target")
          m.fill_target = to_double(lr, t[k + 1]);
        else if (key == "fill-max")
          m.fill_max = to_double(lr, t[k + 1]);
        else if (key == "labs" && k + 2 < t.size()) {
          m.labs_min = int(to_int(lr, t[k + 1]));
          m.labs_max = int(to_int(lr, t[k + 2]));
          k++;
        } else if (key == "slots")
          m.slots = size_t(to_int(lr, t[k + 1]));
      }
      mods[m.need.name] = int(f.modules.size());
      f.modules.push_back(m);
    } else if (t[0] == "class" && t.size() >= 7) {
      FpClass c;
      c.id = int(to_int(lr, t[1]));
      auto it = mods.find(unescape_name(t[2]));
      if (it == mods.end())
        lr.error("unknown module");
      c.module = it->second;
      c.rep = rect(3);
      for (size_t k = 7; k + 1 < t.size(); k++) {
        if (t[k] == "clock")
          c.clk_exact = t[k + 1] == "exact";
        else if (t[k] == "timing-diff" && k + 2 < t.size()) {
          c.tim_diff = int(to_int(lr, t[k + 1]));
          c.tim_nodes = int(to_int(lr, t[k + 2]));
        }
      }
      if (c.id != int(f.classes.size()))
        lr.error("classes out of order");
      f.classes.push_back(c);
    } else if (t[0] == "inst" && t.size() >= 10) {
      FpInst i;
      i.path = unescape_name(t[1]);
      auto it = mods.find(unescape_name(t[2]));
      if (it == mods.end())
        lr.error("unknown module");
      i.module = it->second;
      i.cls = t[3] == "-" ? -1 : int(to_int(lr, t[3]));
      i.rect = rect(4);
      i.dy = int(to_int(lr, t[9]));
      if (i.cls >= int(f.classes.size()))
        lr.error("unknown class");
      if (i.cls >= 0)
        f.classes[size_t(i.cls)].members.push_back(int(f.insts.size()));
      f.insts.push_back(i);
    } else if (t[0] == "glue")
      f.glue.push_back(rect(1));
    else if (t[0] == "note" && t.size() >= 2)
      f.notes.push_back(unescape_name(t[1]));
    else
      lr.error("unknown line");
  }
  for (FpClass &c : f.classes)
    std::stable_sort(c.members.begin(), c.members.end(),
                     [&](int a, int b) { return f.insts[size_t(a)].rect.y0 < f.insts[size_t(b)].rect.y0; });
  return f;
}

void bind_floorplan(Floorplan &f, const Netlist &nl) {
  std::map<std::string, int32_t> by_path;
  for (size_t i = 0; i < nl.modinsts.size(); i++)
    by_path[nl.modinsts[i].path] = int32_t(i);
  for (FpModule &m : f.modules) {
    int32_t mi = nl.find_module(m.need.name);
    if (mi < 0 || nl.modules[size_t(mi)].hash != m.need.hash)
      throw Error("floorplan: module " + m.need.name + " is not in the netlist with hash " + fmt_hex64(m.need.hash));
    m.need.module = mi;
  }
  for (FpInst &i : f.insts) {
    auto it = by_path.find(i.path);
    if (it == by_path.end())
      throw Error("floorplan: instance " + i.path + " is not in the netlist");
    i.modinst = it->second;
  }
}

Floorplan read_floorplan(const std::string &path) {
  std::string s = read_file(path);
  return parse_floorplan(s, path);
}

std::string floorplan_svg(const Device &dev, const Floorplan &f) {
  Grid G(dev);
  const int c = 9;
  int W = G.nx * c, Hh = G.ny * c;
  std::string o;
  char b[512];
  snprintf(b, sizeof b,
           "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"%d\" height=\"%d\" font-family=\"sans-serif\" font-size=\"8\">\n"
           "<rect width=\"%d\" height=\"%d\" fill=\"#fff\"/>\n",
           W + 2, Hh + 2, W + 2, Hh + 2);
  o += b;
  auto Y = [&](int y) { return (G.ny - 1 - y) * c; };
  for (int x = 0; x < G.nx; x++)
    for (int y = 0; y < G.ny; y++) {
      size_t k = G.at(x, y);
      const char *col = G.dsp[k] ? "#e8a33d" : G.m10k[k] ? "#5b8def" : G.mlab[k] ? "#c9c9c9" : G.lab[k] ? "#e6e6e6" : nullptr;
      if (!col)
        continue;
      snprintf(b, sizeof b, "<rect x=\"%d\" y=\"%d\" width=\"%d\" height=\"%d\" fill=\"%s\"/>\n", x * c, Y(y) - (G.dsp[k] ? c : 0),
               c - 1, (G.dsp[k] ? 2 * c : c) - 1, col);
      o += b;
    }
  static const char *pal[] = {"#1b9e77", "#d95f02", "#7570b3", "#e7298a", "#66a61e", "#e6ab02",
                              "#a6761d", "#666666", "#1f78b4", "#b2df8a", "#fb9a99", "#cab2d6"};
  for (const FpInst &i : f.insts) {
    if (i.cls < 0)
      continue;
    const Rect &r = i.rect;
    snprintf(b, sizeof b,
             "<rect x=\"%d\" y=\"%d\" width=\"%d\" height=\"%d\" fill=\"%s\" fill-opacity=\"0.35\" stroke=\"%s\" stroke-width=\"1.5\"/>\n"
             "<text x=\"%d\" y=\"%d\">c%d</text>\n",
             r.x0 * c, Y(r.y1), (r.x1 - r.x0 + 1) * c - 1, (r.y1 - r.y0 + 1) * c - 1, pal[i.cls % 12], pal[i.cls % 12],
             r.x0 * c + 2, Y(r.y1) + 9, i.cls);
    o += b;
  }
  o += "</svg>\n";
  return o;
}

} // namespace qcv::tile
