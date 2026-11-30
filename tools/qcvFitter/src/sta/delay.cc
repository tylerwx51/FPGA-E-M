// K5 delay model (see delay.h). Needs Mistral's private routing tables for
// the circuit signature, hence the private-access header first.
#include "asm/mistral_private.h"
#include "sta/delay.h"
#include "util/text.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <unistd.h>
#include <thread>

namespace qcv::sta {

// ----------------------------------------------------------------- CellTiming

namespace {
struct Field {
  const char *name;
  int CellTiming::*i;
  double CellTiming::*d;
};
const Field k_fields[] = {
    {"lut_internal", &CellTiming::lut_internal, nullptr},
    {"carry_lab", &CellTiming::carry_lab, nullptr},
    {"ff_tco", &CellTiming::ff_tco, nullptr},
    {"ff_tsu", &CellTiming::ff_tsu, nullptr},
    {"ff_th", &CellTiming::ff_th, nullptr},
    {"ff_pin", &CellTiming::ff_pin, nullptr},
    {"lab_clk", &CellTiming::lab_clk, nullptr},
    {"io_in", &CellTiming::io_in, nullptr},
    {"io_out", &CellTiming::io_out, nullptr},
    {"opaque_tco", &CellTiming::opaque_tco, nullptr},
    {"opaque_tsu", &CellTiming::opaque_tsu, nullptr},
    {"opaque_th", &CellTiming::opaque_th, nullptr},
    {"unc_pin", &CellTiming::unc_pin, nullptr},
    {"unc_pll", &CellTiming::unc_pll, nullptr},
    {"route_scale", nullptr, &CellTiming::route_scale},
    {"cell_scale", nullptr, &CellTiming::cell_scale},
};
} // namespace

void CellTiming::set(const std::string &kv_list) {
  for (auto item : split(kv_list, ',')) {
    if (item.empty())
      continue;
    std::string_view k, v;
    if (!split_kv(item, k, v))
      fail("timing override '" + std::string(item) + "': expected key=value");
    std::string val(v);
    char *end = nullptr;
    double x = strtod(val.c_str(), &end);
    if (end == val.c_str() || *end)
      fail("timing override '" + std::string(item) + "': not a number");
    bool found = false;
    for (const auto &f : k_fields)
      if (k == f.name) {
        if (f.i)
          this->*f.i = int(std::lround(x));
        else
          this->*f.d = x;
        found = true;
      }
    static const char *arr[] = {"A", "B", "C", "D", "E", "F"};
    for (int i = 0; i < 6 && !found; i++)
      if (k == std::string("lut_") + arr[i]) {
        lut_min[i] = int(std::lround(lut_min[i] * x / lut_max[i]));
        lut_max[i] = int(std::lround(x));
        found = true;
      }
    if (!found)
      fail("timing override: unknown key '" + std::string(k) + "'");
  }
}

std::string CellTiming::describe() const {
  std::string s;
  char b[64];
  for (const auto &f : k_fields) {
    if (f.i)
      snprintf(b, sizeof b, "%s=%d ", f.name, this->*f.i);
    else
      snprintf(b, sizeof b, "%s=%g ", f.name, this->*f.d);
    s += b;
  }
  s += "lut=";
  for (int i = 0; i < 6; i++)
    s += std::to_string(lut_max[i]) + (i < 5 ? "/" : "");
  return s;
}

// ----------------------------------------------------------------- DelayModel

namespace {
uint64_t mix(uint64_t h, uint64_t v) {
  h ^= v + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
  return h * 0x100000001b3ull;
}
constexpr double k_ramp_s = 100e-12; // nominal input transition (0 -> vdd)
// The best wire mix underestimates real routes (detours, congestion): linear
// correction fitted on the routed connections of the three calibration
// designs (docs/sta.md, `sta --estimate-check`).
constexpr double k_est_a = -353, k_est_b = 1.85;
} // namespace

DelayModel::DelayModel(const CV &cv, CV::timing_slot_t temp) : cv_(cv), temp_(temp) {
  didx_max_ = int(cv_.dn_lookup->index_sg[cv_.model->speed_grade][temp_][CV::DELAY_MAX]);
}

int DelayModel::fallback(CV::rnode_type_t t) {
  // nextpnr-mistral delay.cc (getPipDelay), worst of the four edges.
  switch (t) {
  case CV::SCLK: return 139;
  case CV::SCLKB1: return 370;
  case CV::SCLKB2: return 83;
  case CV::HCLK: return 239;
  case CV::HCLKB: return 244;
  case CV::XCLKB1: return 125;
  case CV::GIN: return 100;
  case CV::H14: return 291;
  case CV::H3: return 226;
  case CV::H6: return 275;
  case CV::V12: return 374;
  case CV::V2: return 231;
  case CV::V4: return 294;
  case CV::TD: return 208;
  default: return 0;
  }
}

InWave DelayModel::in_wave(rnode_t src) const {
  pnode_t pn = cv_.rnode_to_pnode(src);
  if (pn && (CV::pn2bt(pn) == CV::LAB || CV::pn2bt(pn) == CV::MLAB)) {
    CV::bmux_type_t bmux;
    bool local = false;
    switch (CV::pn2pt(pn)) {
    case CV::FFT0: bmux = CV::TDFF0; break;
    case CV::FFT1: bmux = CV::TDFF1; break;
    case CV::FFT1L: bmux = CV::TDFF1L; local = true; break;
    case CV::FFB0: bmux = CV::BDFF0; break;
    case CV::FFB1: bmux = CV::BDFF1; break;
    case CV::FFB1L: bmux = CV::BDFF1L; local = true; break;
    default: return InWave::RAMP;
    }
    CV::bmux_setting_t s;
    cv_.bmux_get(CV::pn2bt(pn), CV::pn2p(pn), bmux, CV::pn2bi(pn), s);
    bool ff = s.s == CV::REG;
    return ff ? (local ? InWave::LAB_FF_L : InWave::LAB_FF_G) : (local ? InWave::LAB_COMB_L : InWave::LAB_COMB_G);
  }
  if (pn && CV::pn2bt(pn) == CV::GPIO)
    return InWave::IO;
  if (CV::rn2t(src) == CV::SCLK) {
    const CV::rnode_base *rb = cv_.rnode_lookup(src);
    rnode_t s = rb ? cv_.rmux_get_source(rb) : 0;
    if (s && CV::rn2t(s) == CV::GCLK)
      return InWave::GCLK;
    if (s && CV::rn2t(s) == CV::RCLK)
      return InWave::RCLK;
  }
  return InWave::RAMP;
}

rnode_t DelayModel::mux_source(const CV &cv, rnode_t rn) {
  const CV::rnode_base *rb = cv.rnode_lookup(rn);
  if (!rb || rb->pattern >= 0xfe)
    return 0;
  return cv.rmux_get_source(*rb);
}

void DelayModel::mux_reset(CV &cv, rnode_t rn) {
  const CV::rnode_base *rb = cv.rnode_lookup(rn);
  if (!rb || rb->pattern >= 0xfe)
    return;
  cv.rmux_set_val(*rb, CV::rmux_patterns[rb->pattern].def);
}

uint64_t DelayModel::signature(rnode_t src, rnode_t dst, InWave w) const {
  const CV::rnode_base *rb = cv_.rnode_lookup(src);
  int incoming = 0;
  if (rb->pattern == 16) {
    rnode_t rns = cv_.rmux_get_source(rb);
    if (rns) {
      const CV::rnode_base *rbs = cv_.rnode_lookup(rns);
      const CV::rnode_target *st = CV::rnode_targets(rbs);
      for (int i = 0; i != rbs->target_count; i++)
        if (st[i].rn == src) {
          incoming = (CV::rnode_target_positions(rbs)[i] & 0x8000) ? 1 : 0;
          break;
        }
    }
  }
  uint64_t h = 1469598103934665603ull;
  h = mix(h, uint64_t(temp_) << 8 | uint64_t(w));
  h = mix(h, rb->drivers[incoming]);
  h = mix(h, rb->line_info_index);
  h = mix(h, rb->driver_position);
  h = mix(h, rb->target_count);
  const CV::rnode_target *tg = CV::rnode_targets(rb);
  const uint16_t *tp = CV::rnode_target_positions(rb);
  int outi = -1;
  for (int i = 0; i < rb->target_count; i++) {
    h = mix(h, tp[i]);
    if (tg[i].rn & 0x80000000) {
      uint32_t c;
      memcpy(&c, &tg[i].caps, 4);
      h = mix(h, c);
      continue;
    }
    const CV::rnode_base *rnt = cv_.rnode_lookup(tg[i].rn);
    int bi = tp[i] & 0x8000 ? 1 : 0;
    h = mix(h, rnt->drivers[bi]);
    bool on = rnt->pattern == 0xfe || cv_.rmux_get_source(*rnt) == src;
    h = mix(h, on);
    if (tg[i].rn == dst)
      outi = i;
  }
  // Nodes without line data have a single generic output.
  h = mix(h, rb->line_info_index == 0xffff ? 0xffffu : unsigned(outi + 1));
  return h;
}

LinkDelay DelayModel::simulate(rnode_t src, rnode_t dst, InWave w, bool *matched) const {
  *matched = true;
  LinkDelay r;
  double vdd = cv_.dn_info[didx_max_].vdd;
  double dmx[2] = {0, 0}, dmi[2] = {0, 0};
  for (int e = 0; e < 2; e++) {
    CV::edge_t edge = e ? CV::RF_FALL : CV::RF_RISE;
    mistral::AnalogSim::wave in;
    if (w != InWave::RAMP)
      cv_.rnode_timing_build_input_wave(src, temp_, CV::DELAY_MAX, edge, CV::EST_SLOW, in);
    if (in.empty()) {
      in.emplace_back(mistral::AnalogSim::time_slot(0, edge == CV::RF_RISE ? 0 : vdd));
      in.emplace_back(mistral::AnalogSim::time_slot(k_ramp_s, edge == CV::RF_RISE ? vdd : 0));
    }
    mistral::AnalogSim sim;
    int input = -1;
    std::vector<std::pair<rnode_t, int>> outs;
    cv_.rnode_timing_build_circuit(src, temp_, CV::DELAY_MAX, edge, sim, input, outs);
    int oi = -1;
    for (size_t o = 0; o < outs.size(); o++)
      if (outs[o].first == dst)
        oi = int(o);
    if (oi < 0)
      for (size_t o = 0; o < outs.size(); o++)
        if (outs[o].first == 0)
          oi = int(o);
    if (oi < 0) {
      *matched = false;
      int f = fallback(CV::rn2t(src));
      r.max_r = r.max_f = int16_t(f);
      r.min_r = r.min_f = int16_t(f * 0.9);
      return r;
    }
    sim.set_input_wave(input, in);
    mistral::AnalogSim::wave ow;
    mistral::AnalogSim::time_interval d;
    sim.set_output_wave(outs[size_t(oi)].second, ow, d);
    sim.run();
    dmx[e] = d.mx * 1e12;
    dmi[e] = d.mi * 1e12;
  }
  auto clamp16 = [](double v) { return int16_t(std::max(-32000.0, std::min(32000.0, std::round(v)))); };
  r.max_r = clamp16(dmx[0]);
  r.max_f = clamp16(dmx[1]);
  r.min_r = clamp16(dmi[0]);
  r.min_f = clamp16(dmi[1]);
  return r;
}

uint32_t DelayModel::typical_key(rnode_t rn) const {
  const CV::rnode_base *rb = cv_.rnode_lookup(rn);
  unsigned len = 0;
  if (rb && rb->line_info_index != 0xffff)
    len = cv_.rli_data[rb->line_info_index].length / 64;
  return uint32_t(CV::rn2t(rn)) << 16 | std::min(len, 0xffffu);
}

void DelayModel::learn(rnode_t src, const LinkDelay &d) {
  // caller holds mu_
  TypAcc &a = typical_[typical_key(src)];
  a.sum += d.max();
  a.n++;
}

LinkDelay DelayModel::link(rnode_t src, rnode_t dst, InWave wov) {
  if (!src || !cv_.rnode_lookup(src))
    return LinkDelay{};
  auto mode = cv_.rnode_timing_get_mode(src);
  if (mode == CV::RTM_NO_DELAY)
    return LinkDelay{};
  if (mode == CV::RTM_P2P) {
    stats.p2p++;
    return LinkDelay{};
  }
  if (mode != CV::RTM_CIRCUIT) {
    stats.unsupported++;
    int f = fallback(CV::rn2t(src));
    return LinkDelay{int16_t(f), int16_t(f), int16_t(f * 0.9), int16_t(f * 0.9)};
  }
  InWave w = wov == InWave::NONE ? in_wave(src) : wov;
  uint64_t key = signature(src, dst, w);
  {
    std::lock_guard<std::mutex> g(mu_);
    auto it = memo_.find(key);
    if (it != memo_.end()) {
      stats.hits++;
      return it->second;
    }
  }
  bool matched;
  LinkDelay d = simulate(src, dst, w, &matched);
  stats.sims++;
  if (!matched)
    stats.unmatched++;
  std::lock_guard<std::mutex> g(mu_);
  if (matched)
    learn(src, d);
  memo_.emplace(key, d);
  return d;
}

void DelayModel::links(const std::vector<LinkReq> &in, std::vector<LinkDelay> &out, int threads) {
  out.assign(in.size(), LinkDelay{});
  if (threads <= 0)
    threads = int(std::max(1u, std::thread::hardware_concurrency()));
  // Pass 1: classify and sign every link (parallel), pass 2: simulate the
  // distinct missing signatures (parallel), pass 3: fill.
  std::vector<uint64_t> keys(in.size(), 0);
  std::vector<uint8_t> kind(in.size(), 0); // 0 zero, 1 fallback, 2 circuit
  std::vector<InWave> wave(in.size(), InWave::RAMP);
  auto par = [&](size_t n, auto fn) {
    std::vector<std::thread> th;
    std::atomic<size_t> next{0};
    for (int t = 0; t < threads; t++)
      th.emplace_back([&] {
        for (;;) {
          size_t b = next.fetch_add(1024);
          if (b >= n)
            break;
          for (size_t i = b; i < std::min(n, b + 1024); i++)
            fn(i);
        }
      });
    for (auto &t : th)
      t.join();
  };
  par(in.size(), [&](size_t i) {
    rnode_t src = in[i].src;
    if (!src || !cv_.rnode_lookup(src)) {
      kind[i] = 0;
      return;
    }
    auto mode = cv_.rnode_timing_get_mode(src);
    if (mode == CV::RTM_NO_DELAY || mode == CV::RTM_P2P) {
      kind[i] = 0;
      if (mode == CV::RTM_P2P)
        stats.p2p++;
    } else if (mode != CV::RTM_CIRCUIT) {
      kind[i] = 1;
      stats.unsupported++;
    } else {
      kind[i] = 2;
      wave[i] = in[i].w == InWave::NONE ? in_wave(src) : in[i].w;
      keys[i] = signature(src, in[i].dst, wave[i]);
    }
  });
  std::vector<size_t> todo;
  {
    std::unordered_map<uint64_t, size_t> first;
    for (size_t i = 0; i < in.size(); i++) {
      if (kind[i] != 2)
        continue;
      if (memo_.count(keys[i]))
        continue;
      if (first.emplace(keys[i], i).second)
        todo.push_back(i);
    }
  }
  std::vector<LinkDelay> res(todo.size());
  std::vector<uint8_t> ok(todo.size(), 1);
  par(todo.size(), [&](size_t j) {
    size_t i = todo[j];
    bool matched;
    res[j] = simulate(in[i].src, in[i].dst, wave[i], &matched);
    ok[j] = matched;
  });
  stats.sims += todo.size();
  for (size_t j = 0; j < todo.size(); j++) {
    if (!ok[j])
      stats.unmatched++;
    else
      learn(in[todo[j]].src, res[j]);
    memo_.emplace(keys[todo[j]], res[j]);
  }
  size_t hits = 0;
  for (size_t i = 0; i < in.size(); i++) {
    if (kind[i] == 2) {
      out[i] = memo_.at(keys[i]);
      hits++;
    } else if (kind[i] == 1) {
      int f = fallback(CV::rn2t(in[i].src));
      out[i] = LinkDelay{int16_t(f), int16_t(f), int16_t(f * 0.9), int16_t(f * 0.9)};
    }
  }
  stats.hits += hits - std::min(hits, todo.size());
}

int DelayModel::node_typical(rnode_t rn) { return int(std::lround(typical_raw(rn) * cells.route_scale)); }

int DelayModel::typical_raw(rnode_t rn) {
  uint32_t k = typical_key(rn);
  {
    std::lock_guard<std::mutex> g(mu_);
    auto it = typical_.find(k);
    if (it != typical_.end() && it->second.n)
      return int(std::lround(it->second.sum / it->second.n));
    // Same type, any length.
    double s = 0;
    uint32_t n = 0;
    for (const auto &e : typical_)
      if ((e.first >> 16) == (k >> 16)) {
        s += e.second.sum;
        n += e.second.n;
      }
    if (n)
      return int(std::lround(s / n));
  }
  // Built-in means from fdtd2d's routing (slow 100 C, docs/sta.md).
  int d;
  switch (CV::rn2t(rn)) {
  case CV::GIN: d = 78; break;
  case CV::GOUT: d = 124; break;
  case CV::TD: d = 140; break;
  case CV::LD: d = 85; break;
  case CV::H3: d = 166; break;
  case CV::H6: d = 243; break;
  case CV::H14: d = 274; break;
  case CV::V2: d = 168; break;
  case CV::V4: d = 236; break;
  case CV::V12: d = 287; break;
  default: d = fallback(CV::rn2t(rn)); break;
  }
  return d;
}

void DelayModel::build_estimate() {
  est_w_ = cv_.get_tile_sx();
  est_h_ = cv_.get_tile_sy();
  // Per-wire typical delays (learnt or built in), cost to cover a distance
  // with spans {3, 6, 14} horizontally and {2, 4, 12} vertically (allowing
  // overshoot), plus output (GIN), LAB input line (TD) and ALM input (GOUT).
  auto typ = [&](CV::rnode_type_t t) {
    rnode_t probe = CV::rnode(t, 40, 40, 0);
    if (!cv_.rnode_lookup(probe))
      probe = CV::rnode(t, 20, 20, 0);
    return typical_raw(probe);  // unscaled: callers apply route_scale
  };
  int h3 = typ(CV::H3), h6 = typ(CV::H6), h14 = typ(CV::H14);
  int v2 = typ(CV::V2), v4 = typ(CV::V4), v12 = typ(CV::V12);
  int base = typ(CV::GIN) + typ(CV::TD) + typ(CV::GOUT);
  auto cover = [](int n, int s1, int c1, int s2, int c2, int s3, int c3) {
    std::vector<int> best(size_t(n) + 16, 1 << 28);
    best[0] = 0;
    for (int d = 1; d < int(best.size()); d++)
      for (auto sc : {std::make_pair(s1, c1), std::make_pair(s2, c2), std::make_pair(s3, c3)})
        best[size_t(d)] = std::min(best[size_t(d)], best[size_t(std::max(0, d - sc.first))] + sc.second);
    // allow overshoot: cost(d) = min over d' >= d
    for (int d = int(best.size()) - 2; d >= 0; d--)
      best[size_t(d)] = std::min(best[size_t(d)], best[size_t(d) + 1]);
    return best;
  };
  auto hx = cover(est_w_, 3, h3, 6, h6, 14, h14);
  auto vy = cover(est_h_, 2, v2, 4, v4, 12, v12);
  est_.assign(size_t(est_w_) * size_t(est_h_), 0);
  for (int dx = 0; dx < est_w_; dx++)
    for (int dy = 0; dy < est_h_; dy++)
      est_[size_t(dx) * size_t(est_h_) + size_t(dy)] =
          (dx == 0 && dy == 0) ? typ(CV::TD) + typ(CV::GOUT)
                               : std::max(typ(CV::TD) + typ(CV::GOUT),
                                          int(std::lround(k_est_a + k_est_b * (base + hx[size_t(dx)] + vy[size_t(dy)]))));
}

int DelayModel::estimate(int x0, int y0, int x1, int y1) {
  if (est_.empty())
    build_estimate();
  int dx = std::min(std::abs(x1 - x0), est_w_ - 1), dy = std::min(std::abs(y1 - y0), est_h_ - 1);
  return est_[size_t(dx) * size_t(est_h_) + size_t(dy)];
}

// ----------------------------------------------------------------- cache file

namespace {
const char k_magic[8] = {'Q', 'C', 'V', 'D', 'L', 'Y', '0', '1'};
}

std::string DelayModel::default_cache_path(const std::string &model) {
  if (const char *e = getenv("QCV_DELAY_CACHE"))
    return e;
  std::string base;
  if (const char *x = getenv("XDG_CACHE_HOME"))
    base = x;
  else if (const char *h = getenv("HOME"))
    base = std::string(h) + "/.cache";
  else
    return "";
  return base + "/qcvfitter/rnode-delays-" + model + ".bin";
}

size_t DelayModel::memo_size() const {
  std::lock_guard<std::mutex> g(mu_);
  return memo_.size();
}

size_t DelayModel::load_cache(const std::string &path) {
  std::ifstream f(path, std::ios::binary);
  if (!f)
    return 0;
  char magic[8];
  uint32_t temp = 0, sg = 0;
  uint64_t n = 0;
  f.read(magic, 8);
  f.read(reinterpret_cast<char *>(&temp), 4);
  f.read(reinterpret_cast<char *>(&sg), 4);
  f.read(reinterpret_cast<char *>(&n), 8);
  if (!f || memcmp(magic, k_magic, 8) || temp != uint32_t(temp_) || sg != uint32_t(cv_.model->speed_grade))
    return 0;
  struct Rec {
    uint64_t k;
    LinkDelay d;
  };
  std::vector<Rec> recs(n);
  f.read(reinterpret_cast<char *>(recs.data()), std::streamsize(n * sizeof(Rec)));
  if (!f)
    return 0;
  std::lock_guard<std::mutex> g(mu_);
  for (const auto &r : recs)
    memo_.emplace(r.k, r.d);
  return n;
}

size_t DelayModel::save_cache(const std::string &path) const {
  struct Rec {
    uint64_t k;
    LinkDelay d;
  };
  std::vector<Rec> recs;
  {
    std::lock_guard<std::mutex> g(mu_);
    recs.reserve(memo_.size());
    for (const auto &e : memo_)
      recs.push_back(Rec{e.first, e.second});
  }
  std::error_code ec;
  std::filesystem::path dir = std::filesystem::path(path).parent_path();
  if (!dir.empty())
    std::filesystem::create_directories(dir, ec);
  std::string tmp = path + ".tmp" + std::to_string(getpid());
  std::ofstream f(tmp, std::ios::binary);
  if (!f)
    return 0;
  uint32_t temp = uint32_t(temp_), sg = uint32_t(cv_.model->speed_grade);
  uint64_t n = recs.size();
  f.write(k_magic, 8);
  f.write(reinterpret_cast<const char *>(&temp), 4);
  f.write(reinterpret_cast<const char *>(&sg), 4);
  f.write(reinterpret_cast<const char *>(&n), 8);
  f.write(reinterpret_cast<const char *>(recs.data()), std::streamsize(n * sizeof(Rec)));
  f.close();
  if (!f || rename(tmp.c_str(), path.c_str()) != 0)
    return 0;
  return n;
}

} // namespace qcv::sta
