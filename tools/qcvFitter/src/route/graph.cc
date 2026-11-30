#include "route/graph.h"

#include "util/text.h"

namespace qcv::route {

bool is_clock_type(CV::rnode_type_t t) {
  switch (t) {
  case CV::GCLK: case CV::GCLKFB: case CV::RCLK: case CV::RCLKFB: case CV::PCLK: case CV::SCLK:
  case CV::SCLKB1: case CV::SCLKB2: case CV::HCLK: case CV::HCLKB: case CV::BCLK: case CV::BCLKB:
  case CV::XCLKB1: case CV::XCLKB2A: case CV::XCLKB2B: case CV::TCLK: case CV::PMUX:
    return true;
  default:
    return false;
  }
}

Graph::Graph(const CV &cv) {
  Timer t;
  size_t n = 0;
  for (const auto &r : cv.rnodes()) {
    (void)r;
    n++;
  }
  rn_.reserve(n);
  xs_.reserve(n);
  ys_.reserve(n);
  shift_ = 64;
  size_t cap = 1;
  while (cap < 2 * n)
    cap <<= 1, shift_--;
  mask_ = uint32_t(cap - 1);
  keys_.assign(cap, 0);
  vals_.assign(cap, 0);
  for (const auto &r : cv.rnodes()) {
    rnode_t rn = r.id();
    uint32_t h = hash(rn);
    while (keys_[h])
      h = (h + 1) & mask_;
    keys_[h] = rn;
    vals_[h] = uint32_t(rn_.size());
    rn_.push_back(rn);
    xs_.push_back(uint8_t(CV::rn2x(rn)));
    ys_.push_back(uint8_t(CV::rn2y(rn)));
  }

  // Fanin straight from the mux source lists.
  fixed_.assign(n, 0);
  fi_start_.assign(n + 1, 0);
  std::vector<uint32_t> fo_cnt(n, 0);
  {
    uint32_t i = 0;
    for (const auto &r : cv.rnodes()) {
      uint32_t c = 0;
      if (r.pattern() != 0xff) {
        if (r.pattern() == 0xfe)
          fixed_[i] = 1;
        for (rnode_t s : r.sources()) {
          uint32_t si = id(s);
          if (si == NO_ID)
            continue;
          fi_.push_back(si);
          fo_cnt[si]++;
          c++;
        }
      }
      fi_start_[i + 1] = fi_start_[i] + c;
      i++;
    }
  }
  // Fanout, leaves last.
  fo_start_.assign(n + 1, 0);
  for (size_t i = 0; i < n; i++)
    fo_start_[i + 1] = fo_start_[i] + fo_cnt[i];
  fo_.assign(fo_start_[n], 0);
  std::vector<uint32_t> head(fo_start_.begin(), fo_start_.end() - 1), tail(fo_start_.begin() + 1, fo_start_.end());
  for (uint32_t d = 0; d < n; d++) {
    bool leaf = fo_cnt[d] == 0;
    for (uint32_t k = fi_start_[d]; k < fi_start_[d + 1]; k++) {
      uint32_t s = fi_[k];
      if (leaf)
        fo_[--tail[s]] = d;
      else
        fo_[head[s]++] = d;
    }
  }
  fo_leaf_ = std::move(head);
  build_secs = t.secs();
}

} // namespace qcv::route
