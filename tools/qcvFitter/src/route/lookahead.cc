#include "route/lookahead.h"

#include "util/text.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <queue>
#include <sys/stat.h>
#include <unistd.h>
#include <thread>

namespace qcv::route {

namespace {

// Types the data search expands. Clock-network types get h = 0.
const CV::rnode_type_t kDataTypes[] = {CV::GIN, CV::LD, CV::H14, CV::H3, CV::H6, CV::V12,
                                       CV::V2,  CV::V4, CV::WM,  CV::TD, CV::TDMUX};

} // namespace

void Lookahead::build(const Graph &g, const std::vector<float> &base_cost, int threads) {
  Timer t;
  tab_.assign(size_t(NTYPES) * DIM * DIM, INFINITY);
  std::fill(has_.begin(), has_.end(), 0);
  int sx = 0, sy = 0;
  for (uint32_t i = 0; i < g.size(); i++)
    sx = std::max(sx, g.x(i)), sy = std::max(sy, g.y(i));
  int cx = sx / 2, cy = sy / 2;

  // Samples: nodes of each type in a window around the centre, spread over
  // x (LAB, M10K and DSP columns differ), y and z.
  struct Job {
    CV::rnode_type_t t;
    uint32_t src;
  };
  std::vector<Job> jobs;
  const int per_type = 24;
  for (CV::rnode_type_t ty : kDataTypes) {
    std::vector<uint32_t> cand;
    for (uint32_t i = 0; i < g.size(); i++)
      if (g.type(i) == ty && std::abs(g.x(i) - cx) <= 8 && std::abs(g.y(i) - cy) <= 2 && g.fo_begin(i) != g.fo_end(i))
        cand.push_back(i);
    if (cand.empty())
      continue;
    has_[ty] = 1;
    int n = std::min<int>(per_type, int(cand.size()));
    for (int k = 0; k < n; k++)
      jobs.push_back({ty, cand[size_t(k) * cand.size() / size_t(n)]});
  }
  samples = int(jobs.size());

  std::mutex mu;
  std::atomic<size_t> next{0};
  auto worker = [&]() {
    std::vector<float> dist(g.size(), INFINITY);
    std::vector<uint32_t> touched;
    std::vector<float> local(size_t(DIM) * DIM);
    for (;;) {
      size_t j = next++;
      if (j >= jobs.size())
        break;
      const Job &jb = jobs[j];
      std::fill(local.begin(), local.end(), INFINITY);
      using QE = std::pair<float, uint32_t>;
      std::priority_queue<QE, std::vector<QE>, std::greater<QE>> q;
      int x0 = g.x(jb.src), y0 = g.y(jb.src);
      dist[jb.src] = 0;
      touched.push_back(jb.src);
      q.push({0.f, jb.src});
      while (!q.empty()) {
        auto [d, u] = q.top();
        q.pop();
        if (d > dist[u])
          continue;
        for (const uint32_t *p = g.fo_leaf(u); p != g.fo_end(u); p++) {
          uint32_t v = *p;
          if (g.type(v) != CV::GOUT)
            continue;
          float c = d + base_cost[g.type(v)];
          float &e = local[size_t(g.x(v) - x0 + OFF) * DIM + size_t(g.y(v) - y0 + OFF)];
          e = std::min(e, c);
        }
        for (const uint32_t *p = g.fo_begin(u); p != g.fo_leaf(u); p++) {
          uint32_t v = *p;
          if (is_clock_type(g.type(v)))
            continue;
          float c = d + base_cost[g.type(v)];
          if (c < dist[v]) {
            if (dist[v] == INFINITY)
              touched.push_back(v);
            dist[v] = c;
            q.push({c, v});
          }
        }
      }
      for (uint32_t v : touched)
        dist[v] = INFINITY;
      touched.clear();
      std::lock_guard<std::mutex> lk(mu);
      float *tt = &tab_[size_t(jb.t) * DIM * DIM];
      for (size_t k = 0; k < local.size(); k++)
        tt[k] = std::min(tt[k], local[k]);
    }
  };
  std::vector<std::thread> th;
  for (int i = 0; i < std::max(1, threads); i++)
    th.emplace_back(worker);
  for (auto &x : th)
    x.join();

  // Offsets no sample reached (beyond the die from the centre): fill each
  // quadrant outward with the largest value toward the origin, which keeps
  // the estimate monotone and below what the reached entries say.
  for (int ty = 0; ty < NTYPES; ty++) {
    if (!has_[ty])
      continue;
    float *tt = &tab_[size_t(ty) * DIM * DIM];
    auto at = [&](int dx, int dy) -> float & { return tt[size_t(dx + OFF) * DIM + size_t(dy + OFF)]; };
    if (at(0, 0) == INFINITY)
      at(0, 0) = 0;
    for (int qx : {-1, 1})
      for (int qy : {-1, 1})
        for (int ax = 0; ax < OFF; ax++)
          for (int ay = 0; ay < OFF; ay++) {
            int dx = qx * ax, dy = qy * ay;
            float &e = at(dx, dy);
            if (e != INFINITY)
              continue;
            float a = ax > 0 ? at(dx - qx, dy) : 0, b = ay > 0 ? at(dx, dy - qy) : 0;
            e = std::max(a == INFINITY ? 0 : a, b == INFINITY ? 0 : b);
          }
  }
  build_secs = t.secs();
}

bool Lookahead::load(const std::string &path, uint64_t key) {
  if (path.empty())
    return false;
  FILE *f = fopen(path.c_str(), "rb");
  if (!f)
    return false;
  uint64_t k = 0;
  bool ok = fread(&k, 8, 1, f) == 1 && k == key;
  if (ok) {
    tab_.assign(size_t(NTYPES) * DIM * DIM, 0);
    ok = fread(has_.data(), 1, NTYPES, f) == size_t(NTYPES) && fread(tab_.data(), 4, tab_.size(), f) == tab_.size();
  }
  fclose(f);
  if (!ok)
    tab_.clear();
  return ok;
}

void Lookahead::save(const std::string &path, uint64_t key) const {
  if (path.empty())
    return;
  std::string tmp = path + ".tmp" + std::to_string(::getpid());
  FILE *f = fopen(tmp.c_str(), "wb");
  if (!f)
    return;
  bool ok = fwrite(&key, 8, 1, f) == 1 && fwrite(has_.data(), 1, NTYPES, f) == size_t(NTYPES) &&
            fwrite(tab_.data(), 4, tab_.size(), f) == tab_.size();
  ok = fclose(f) == 0 && ok;
  if (ok)
    rename(tmp.c_str(), path.c_str());
  else
    remove(tmp.c_str());
}

std::string lookahead_cache_path(const std::string &model) {
  std::string dir;
  if (const char *e = getenv("QCV_CACHE_DIR"); e && *e)
    dir = e;
  else if (const char *x = getenv("XDG_CACHE_HOME"); x && *x)
    dir = std::string(x) + "/qcvfitter";
  else if (const char *h = getenv("HOME"); h && *h) {
    mkdir((std::string(h) + "/.cache").c_str(), 0755);
    dir = std::string(h) + "/.cache/qcvfitter";
  } else
    return "";
  mkdir(dir.c_str(), 0755);
  return dir + "/lookahead-" + model + ".bin";
}

} // namespace qcv::route
