#include "asm/periph.h"

#include <algorithm>

namespace qcv {

Periph::Periph(const CV &c) : cv(c) {
  for (auto &pp : cv.get_all_p2p()) {
    p2p_src_[pp.second] = pp.first;
    p2p_dst_[pp.first].push_back(pp.second);
  }
  // HMC fabric ports whose bypass reaches a GPIO port (Mistral's pin lookup).
  for (auto &pr : cv.get_all_p2r()) {
    pnode_t pn = pr.first;
    if (CV::pn2bt(pn) != CV::HMC)
      continue;
    pnode_t b = cv.hmc_get_bypass(pn);
    if (!b)
      continue;
    pnode_t g = cv.p2p_to(b);
    if (!g || CV::pn2bt(g) != CV::GPIO) {
      g = 0;
      for (pnode_t d : cv.p2p_from(b))
        if (CV::pn2bt(d) == CV::GPIO) {
          g = d;
          break;
        }
    }
    if (!g || CV::pn2bi(g) < 0)
      continue;
    gpio_to_fabric_[g] = pn;
    fabric_to_gpio_[pn] = g;
  }
  dqs_ = cv.dqs16_get_pos();
  gpio_ = cv.gpio_get_pos();
}

pnode_t Periph::fabric_port(pnode_t g) const {
  auto it = gpio_to_fabric_.find(g);
  return it == gpio_to_fabric_.end() ? g : it->second;
}

pnode_t Periph::gpio_of(pnode_t f) const {
  if (CV::pn2bt(f) == CV::GPIO)
    return f;
  auto it = fabric_to_gpio_.find(f);
  return it == fabric_to_gpio_.end() ? 0 : it->second;
}

// DQS16 (dx, dy) holds per-pad settings for four GPIO blocks, four pads
// each: index = 4 * kb + pad. kb = 2 is the GPIO block at the DQS16's own
// coordinate; the others are its neighbours along the edge in GPIO-block
// order (not fixed offsets: some edge tiles hold no GPIO). Measured on the
// calibration bitstreams and fdtd2d: on the bottom edge kb grows towards
// lower x (kb 3 = previous block, kb 1 and 0 = the next two), on the right
// edge kb grows with y (kb 1 and 0 = the two blocks below, kb 3 = the one
// above). The top and left edges are assumed to follow the bottom and right
// ones (not observed: no user pins there in the reference designs).
static int edge_index(const std::vector<int> &v, int c) {
  auto it = std::lower_bound(v.begin(), v.end(), c);
  return it != v.end() && *it == c ? int(it - v.begin()) : -1;
}

bool Periph::dqs16_slot(pos_t gpio, int pad, pos_t &dqs, int &idx) const {
  int gx = CV::pos2x(gpio), gy = CV::pos2y(gpio);
  for (pos_t d : dqs_) {
    int dx = CV::pos2x(d), dy = CV::pos2y(d);
    bool vertical;
    if (gx == dx && gy == dy)
      vertical = gy != 0; // same tile: kb = 2 either way
    else if (gx == dx)
      vertical = true;
    else if (gy == dy)
      vertical = false;
    else
      continue;
    std::vector<int> coords;
    for (pos_t g : gpio_)
      if (vertical ? int(CV::pos2x(g)) == dx : int(CV::pos2y(g)) == dy)
        coords.push_back(vertical ? CV::pos2y(g) : CV::pos2x(g));
    std::sort(coords.begin(), coords.end());
    coords.erase(std::unique(coords.begin(), coords.end()), coords.end());
    int ig = edge_index(coords, vertical ? gy : gx), id = edge_index(coords, vertical ? dy : dx);
    if (ig < 0 || id < 0)
      continue;
    int kb = vertical ? 2 + (ig - id) : 2 - (ig - id);
    if (kb >= 0 && kb < 4) {
      dqs = d;
      idx = 4 * kb + pad;
      return true;
    }
  }
  return false;
}

bool Periph::dqs16_pad(pos_t dqs, int idx, pos_t &gpio, int &pad) const {
  pad = idx % 4;
  for (pos_t g : gpio_) {
    pos_t d2;
    int i2;
    if (dqs16_slot(g, pad, d2, i2) && d2 == dqs && i2 == idx) {
      gpio = g;
      return true;
    }
  }
  return false;
}

pnode_t Periph::p2p_source(pnode_t dst) const {
  auto it = p2p_src_.find(dst);
  return it == p2p_src_.end() ? 0 : it->second;
}

std::vector<pnode_t> Periph::p2p_dests(pnode_t src) const {
  auto it = p2p_dst_.find(src);
  return it == p2p_dst_.end() ? std::vector<pnode_t>() : it->second;
}

int Periph::cmux_outputs(block_type_t bt) {
  switch (bt) {
  case CV::CMUXHG: case CV::CMUXVG: return 4;
  case CV::CMUXCR: return 6;
  case CV::CMUXHR: return 12;
  case CV::CMUXVR: return 20;
  default: return 0;
  }
}

int Periph::cmux_values(block_type_t bt) {
  switch (bt) {
  case CV::CMUXHG: case CV::CMUXVG: return 64;
  case CV::CMUXCR: return 16;
  case CV::CMUXHR: return 32;
  case CV::CMUXVR: return 16;
  default: return 0;
  }
}

bool Periph::cmux_entry(block_type_t bt, int k, int v, int &kind, int &n) {
  if (k < 0 || k >= cmux_outputs(bt) || v < 0 || v >= cmux_values(bt))
    return false;
  std::pair<uint8_t, uint8_t> e;
  switch (bt) {
  case CV::CMUXHG: e = CV::cmuxhg_link_table[k][v]; break;
  case CV::CMUXVG: e = CV::cmuxvg_link_table[k][v]; break;
  case CV::CMUXCR: e = CV::cmuxcr_link_table[k][v]; break;
  case CV::CMUXHR: e = CV::cmuxhr_link_table[k][v]; break;
  case CV::CMUXVR: e = CV::cmuxvr_link_table[k][v]; break;
  default: return false;
  }
  kind = e.first;
  n = e.second;
  return true;
}

int Periph::cmux_value(block_type_t bt, int k, int kind, int n) {
  for (int v = 0; v < cmux_values(bt); v++) {
    int kk, nn;
    if (cmux_entry(bt, k, v, kk, nn) && kk == kind && nn == n)
      return v;
  }
  return -1;
}

const char *Periph::cmux_link_name(int kind) { return CV::cmux_link_names[kind]; }

std::vector<PadOption> default_pad_options(bool output, bool input) {
  std::vector<PadOption> o;
  if (!output && !input)
    return o;
  o.push_back({PadOption::GPIO_MUX, "USE_WEAK_PULLUP", "0"});
  if (output) {
    o.push_back({PadOption::GPIO_MUX, "DRIVE_STRENGTH", "V3P3_LVTTL_16MA_LVCMOS_2MA"});
    o.push_back({PadOption::GPIO_MUX, "IOCSR_STD", "DIS"});
    o.push_back({PadOption::DQS_MUX, "RB_T9_SEL_EREG_CFF_DELAY", "0x1f"});
    o.push_back({PadOption::INV, "OEIN.0", "1"});
    o.push_back({PadOption::INV, "OEIN.1", "0"});
  }
  return o;
}

} // namespace qcv
