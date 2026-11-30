#include "blocks/pll/pll_place.h"
#include "asm/devextra.h"

#include <cstring>
#include <deque>
#include <unordered_map>

namespace qcv {
namespace pll {

std::vector<pos_t> sites(const CV &cv) { return cv.fpll_get_pos(); }

std::vector<RefInput> ref_inputs(const Periph &ph, pos_t gpio, int z) {
  std::vector<RefInput> r;
  pnode_t comb = CV::pnode(CV::GPIO, gpio, CV::COMBOUT, z, -1);
  for (pnode_t d : ph.p2p_dests(comb))
    if (CV::pn2bt(d) == CV::FPLL && CV::pn2pt(d) == CV::CLKIN)
      r.push_back({CV::pn2p(d), int(CV::pn2pi(d))});
  return r;
}

bool ref_pad(const Periph &ph, pos_t fpll, int n, pos_t &gpio, int &z) {
  pnode_t s = ph.p2p_source(CV::pnode(CV::FPLL, fpll, CV::CLKIN, -1, n));
  if (!s || CV::pn2bt(s) != CV::GPIO)
    return false;
  gpio = CV::pn2p(s);
  z = CV::pn2bi(s);
  return true;
}

std::vector<OutPath> out_paths(const Periph &ph, pos_t fpll) {
  std::vector<OutPath> r;
  for (int c = 0; c < 9; c++)
    for (pnode_t d : ph.p2p_dests(CV::pnode(CV::FPLL, fpll, CV::PLLCOUT, -1, c)))
      if (CV::pn2pt(d) == CV::PLLIN)
        r.push_back({c, CV::pn2bt(d), CV::pn2p(d), int(CV::pn2pi(d))});
  return r;
}

int counter_of(const Periph &ph, pos_t fpll, pnode_t pllin) {
  pnode_t s = ph.p2p_source(pllin);
  if (!s || CV::pn2bt(s) != CV::FPLL || CV::pn2p(s) != fpll || CV::pn2pt(s) != CV::PLLCOUT)
    return -1;
  return int(CV::pn2pi(s));
}

bool feedback_mux(const Periph &ph, pos_t fpll, Feedback &fb) {
  for (pnode_t d : ph.p2p_dests(CV::pnode(CV::FPLL, fpll, CV::PLLMOUT0, -1, -1))) {
    block_type_t bt = CV::pn2bt(d);
    if ((bt != CV::CMUXVG && bt != CV::CMUXHG) || CV::pn2pt(d) != CV::PLLMIN)
      continue;
    fb.bt = bt;
    fb.cmux = CV::pn2p(d);
    fb.j = int(CV::pn2pi(d));
    fb.mux = "PLL_FEEDBACK_ENABLE_" + std::to_string(fb.j);
    return true;
  }
  return false;
}

Path feedback_route(const CV &cv, const Periph &ph, pos_t fpll) {
  Path p;
  Feedback fb;
  if (!feedback_mux(ph, fpll, fb))
    return p;
  // Which of the mux's CLKFBOUT lines carries PLLMIN.j: its rank among the
  // PLLMIN inputs that have an FPLL behind them. Mistral lists CMUXVG(42,0)'s
  // as GCLKFB.22.18.2, .22.18.0, .66.18.0; Quartus uses the first for
  // FPLL(0,14) (PLLMIN.0) and the second for FPLL(0,0) (PLLMIN.2). Other
  // sites follow the same rule unverified (docs/pll.md).
  int rank = 0;
  for (int i = 0; i < fb.j; i++)
    if (ph.p2p_source(CV::pnode(fb.bt, fb.cmux, CV::PLLMIN, -1, i)))
      rank++;
  rnode_t want = cv.pnode_to_rnode(CV::pnode(fb.bt, fb.cmux, CV::CLKFBOUT, -1, rank));
  if (!want)
    return p;
  // Clock-network node types (plus the TD/TDMUX/DCMUX entry into a block port).
  static const char *const kinds[] = {"DCMUX", "TDMUX",   "TD",      "TCLK",  "XCLKB1", "XCLKB2A", "XCLKB2B",
                                      "HCLKB", "HCLK",    "SCLKB1",  "SCLKB2", "SCLK",  "GCLKFB",  "GCLK",
                                      "RCLK",  "BCLK",    "PCLK",    nullptr};
  auto clocky = [&](rnode_t rn) {
    const char *t = CV::rnode_type_names[CV::rn2t(rn)];
    for (int i = 0; kinds[i]; i++)
      if (!strcmp(t, kinds[i]))
        return true;
    return false;
  };
  // Backward breadth-first search from both feedback inputs to a CLKFBOUT
  // node of the feedback mux.
  std::unordered_map<rnode_t, rnode_t> next; // node -> its child towards the sink
  std::unordered_map<rnode_t, pnode_t> sink_of;
  std::deque<std::pair<rnode_t, int>> q;
  for (port_type_t pt : {CV::FBCLK_IN_L0, CV::FBCLK_IN_R0}) {
    pnode_t s = CV::pnode(CV::FPLL, fpll, pt, -1, -1);
    rnode_t rn = cv.pnode_to_rnode(s);
    if (!rn)
      continue;
    next[rn] = 0;
    sink_of[rn] = s;
    q.push_back({rn, 0});
  }
  rnode_t root = 0;
  while (!q.empty() && !root) {
    auto [rn, d] = q.front();
    q.pop_front();
    if (d > 24)
      continue;
    for (rnode_t s : rnode_sources_of(cv, rn)) {
      if (next.count(s) || !clocky(s))
        continue;
      next[s] = rn;
      sink_of[s] = sink_of[rn];
      if (s == want) {
        root = s;
        break;
      }
      q.push_back({s, d + 1});
    }
  }
  if (!root)
    return p;
  for (rnode_t rn = root; rn; rn = next[rn]) {
    p.parent.push_back(int(p.nodes.size()) - 1);
    p.nodes.push_back(rn);
  }
  p.sink = sink_of[root];
  return p;
}

} // namespace pll
} // namespace qcv
