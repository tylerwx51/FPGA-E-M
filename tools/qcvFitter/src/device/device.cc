#include "device/device.h"
#include "blocks/dsp/dsp.h"
#include "util/text.h"

#include <algorithm>
#include <map>

namespace qcv {

namespace {

template <typename T> struct NameTable {
  std::unordered_map<std::string_view, T> m;
  explicit NameTable(const char *const *names) {
    for (int i = 0; names[i]; i++)
      m.emplace(names[i], T(i));
  }
  bool find(std::string_view s, T &out) const {
    auto it = m.find(s);
    if (it == m.end())
      return false;
    out = it->second;
    return true;
  }
};

const NameTable<block_type_t> &bt_table() {
  static NameTable<block_type_t> t(CV::block_type_names);
  return t;
}
const NameTable<port_type_t> &pt_table() {
  static NameTable<port_type_t> t(CV::port_type_names);
  return t;
}
const NameTable<CV::rnode_type_t> &rt_table() {
  static NameTable<CV::rnode_type_t> t(CV::rnode_type_names);
  return t;
}

// Splits "TYPE.a.b.c" into the type and three signed integers.
bool split4(std::string_view s, std::string_view &type, int64_t v[3]) {
  size_t d0 = s.find('.');
  if (d0 == std::string_view::npos)
    return false;
  type = s.substr(0, d0);
  size_t p = d0 + 1;
  for (int i = 0; i < 3; i++) {
    size_t d = i < 2 ? s.find('.', p) : s.size();
    if (d == std::string_view::npos)
      return false;
    if (!parse_int(s.substr(p, d - p), v[i]))
      return false;
    p = d + 1;
  }
  return true;
}

void put_int(std::string &o, int v) { o += std::to_string(v); }

} // namespace

bool block_type_from_name(std::string_view s, block_type_t &bt) { return bt_table().find(s, bt); }
bool port_type_from_name(std::string_view s, port_type_t &pt) { return pt_table().find(s, pt); }
bool rnode_type_from_name(std::string_view s, CV::rnode_type_t &t) { return rt_table().find(s, t); }

std::string site_name(const Site &s, int ox, int oy) {
  std::string o = CV::block_type_names[s.bt];
  o += '.';
  put_int(o, s.x - ox);
  o += '.';
  put_int(o, s.y - oy);
  o += '.';
  put_int(o, s.z);
  return o;
}

bool parse_site(std::string_view s, Site &out, int ox, int oy) {
  std::string_view t;
  int64_t v[3];
  if (!split4(s, t, v) || !block_type_from_name(t, out.bt))
    return false;
  out.x = int(v[0] + ox);
  out.y = int(v[1] + oy);
  out.z = int(v[2]);
  return true;
}

std::string rnode_name(rnode_t rn, int ox, int oy) {
  std::string o = CV::rnode_type_names[CV::rn2t(rn)];
  o += '.';
  put_int(o, int(CV::rn2x(rn)) - ox);
  o += '.';
  put_int(o, int(CV::rn2y(rn)) - oy);
  o += '.';
  put_int(o, int(CV::rn2z(rn)));
  return o;
}

bool parse_rel_rnode(std::string_view s, RelNode &out) {
  std::string_view t;
  int64_t v[3];
  if (!split4(s, t, v) || !rnode_type_from_name(t, out.type))
    return false;
  out.x = int(v[0]);
  out.y = int(v[1]);
  out.z = int(v[2]);
  return true;
}

bool parse_rnode(std::string_view s, rnode_t &out, int ox, int oy) {
  RelNode r;
  if (!parse_rel_rnode(s, r))
    return false;
  int x = r.x + ox, y = r.y + oy;
  if (x < 0 || x > 127 || y < 0 || y > 127 || r.z < 0 || r.z > 1023 || r.type == CV::NONE)
    return false;
  out = CV::rnode(r.type, uint32_t(x), uint32_t(y), uint32_t(r.z));
  return true;
}

std::string port_name(const PortRef &p) {
  std::string o = CV::port_type_names[p.pt];
  if (p.index >= 0) {
    o += '.';
    o += std::to_string(p.index);
  }
  return o;
}

bool parse_port(std::string_view s, PortRef &out) {
  size_t d = s.find('.');
  out.index = -1;
  if (d != std::string_view::npos) {
    int64_t v;
    if (!parse_int(s.substr(d + 1), v) || v < 0)
      return false;
    out.index = int(v);
    s = s.substr(0, d);
  }
  return port_type_from_name(s, out.pt);
}

Device::Device(const std::string &model) : model_(model) {
  cv_.reset(CV::get_model(model));
  if (!cv_)
    fail("unknown device model " + model);
}

Device::~Device() = default;

const std::vector<Site> &Device::sites(block_type_t bt) const {
  auto it = sites_.find(int(bt));
  if (it != sites_.end())
    return it->second;
  std::vector<Site> v;
  if (bt == CV::GPIO) {
    int np = CV::package_infos[cv_->current_model()->package].pin_count;
    const CV::pin_info_t *pins = cv_->current_model()->variant.die.packages[cv_->current_model()->package]->pins;
    for (int i = 0; i < np; i++) {
      const auto &p = pins[i];
      if ((p.flags & CV::PIN_IO_MASK) != CV::PIN_GPIO)
        continue;
      pos_t pos = p.pad & 0x3fff;
      const auto &gp = cv_->gpio_get_pos();
      if (std::find(gp.begin(), gp.end(), pos) == gp.end())
        continue;
      v.push_back({CV::GPIO, int(CV::pos2x(pos)), int(CV::pos2y(pos)), int(p.pad >> 14)});
    }
  } else {
    int per = (bt == CV::LAB || bt == CV::MLAB) ? ALMS_PER_LAB : 1;
    for (pos_t pos : tiles(bt))
      for (int z = 0; z < per; z++)
        v.push_back({bt, int(CV::pos2x(pos)), int(CV::pos2y(pos)), z});
  }
  std::sort(v.begin(), v.end());
  v.erase(std::unique(v.begin(), v.end()), v.end());
  return sites_[int(bt)] = std::move(v);
}

// Mistral keeps LAB/MLAB/M10K/DSP and the HPS blocks in its per-tile list
// (pos_get_bels) but the periphery blocks only in per-type position lists.
const std::vector<pos_t> *Device::periphery(block_type_t bt) const {
  switch (bt) {
  case CV::GPIO: return &cv_->gpio_get_pos();
  case CV::DQS16: return &cv_->dqs16_get_pos();
  case CV::FPLL: return &cv_->fpll_get_pos();
  case CV::CMUXCR: return &cv_->cmuxc_get_pos();
  case CV::CMUXVG: return &cv_->cmuxv_get_pos();
  case CV::CMUXHG: return &cv_->cmuxh_get_pos();
  case CV::DLL: return &cv_->dll_get_pos();
  case CV::HSSI: return &cv_->hssi_get_pos();
  case CV::CBUF: return &cv_->cbuf_get_pos();
  case CV::LVL: return &cv_->lvl_get_pos();
  case CV::CTRL: return &cv_->ctrl_get_pos();
  case CV::PMA3: return &cv_->pma3_get_pos();
  case CV::SERPAR: return &cv_->serpar_get_pos();
  case CV::TERM: return &cv_->term_get_pos();
  case CV::HIP: return &cv_->hip_get_pos();
  case CV::HMC: return &cv_->hmc_get_pos();
  default: return nullptr;
  }
}

std::vector<pos_t> Device::tiles(block_type_t bt) const {
  std::vector<pos_t> r;
  if (const auto *v = periphery(bt)) {
    r = *v;
  } else {
    for (int x = 0; x < width(); x++)
      for (int y = 0; y < height(); y++) {
        pos_t pos = CV::xy2pos(x, y);
        for (block_type_t b : cv_->pos_get_bels(pos))
          if (b == bt)
            r.push_back(pos);
      }
  }
  std::sort(r.begin(), r.end());
  r.erase(std::unique(r.begin(), r.end()), r.end());
  return r;
}

std::vector<std::pair<block_type_t, size_t>> Device::block_type_counts() const {
  std::map<int, size_t> c;
  for (int x = 0; x < width(); x++)
    for (int y = 0; y < height(); y++)
      for (block_type_t b : cv_->pos_get_bels(CV::xy2pos(x, y)))
        if (!periphery(b))
          c[int(b)]++;
  for (int b = 0; CV::block_type_names[b]; b++)
    if (const auto *v = periphery(block_type_t(b)))
      if (!v->empty())
        c[b] = tiles(block_type_t(b)).size();
  std::vector<std::pair<block_type_t, size_t>> r;
  for (auto &e : c)
    r.emplace_back(block_type_t(e.first), e.second);
  return r;
}

bool Device::site_exists(const Site &s) const {
  const auto &v = sites(s.bt);
  return std::binary_search(v.begin(), v.end(), s);
}

bool Device::is_mlab(int x, int y) const {
  for (block_type_t b : tile_blocks(x, y))
    if (b == CV::MLAB)
      return true;
  return false;
}

pnode_t Device::pnode(const Site &s, const PortRef &p, bool per_slot) const {
  return CV::pnode(s.bt, uint32_t(s.x), uint32_t(s.y), p.pt, int8_t(per_slot ? s.z : -1), int16_t(p.index));
}

rnode_t Device::port_rnode(const Site &s, const PortRef &p, bool per_slot) const {
  return cv_->pnode_to_rnode(pnode(s, p, per_slot));
}

const std::vector<std::pair<pnode_t, rnode_t>> &Device::block_ports(block_type_t bt, int x, int y) const {
  if (!ports_built_) {
    // Periphery ports are in Mistral's p2r table; LAB, MLAB, M10K and DSP
    // ports are computed by pnode_to_rnode from GOUT/GIN/LD/TCLK nodes of the
    // tile, so those nodes are mapped back (as Mistral's get_all_p2ri does).
    auto add = [&](pnode_t p, rnode_t r) {
      uint64_t key = (uint64_t(CV::pn2bt(p)) << 16) | CV::pn2p(p);
      ports_[key].emplace_back(p, r);
    };
    for (const auto &e : cv_->get_all_p2r())
      add(e.first, e.second);
    std::vector<rnode_t> cand;
    auto logic_node = [](rnode_t r) {
      auto t = CV::rn2t(r);
      return r && (t == CV::GOUT || t == CV::GIN || t == CV::LD || t == CV::TCLK);
    };
    for (const auto &r : cv_->rnodes()) {
      if (logic_node(r.id()))
        cand.push_back(r.id());
      for (rnode_t s : r.sources())
        if (logic_node(s))
          cand.push_back(s);
    }
    std::sort(cand.begin(), cand.end());
    cand.erase(std::unique(cand.begin(), cand.end()), cand.end());
    for (rnode_t r : cand) {
      pnode_t p = dsp::rnode_to_pnode(*cv_, r); // B3: includes the top DSPs' upper tile
      if (!p)
        continue;
      auto b = CV::pn2bt(p);
      if (b == CV::LAB || b == CV::MLAB || b == CV::M10K || b == CV::DSP)
        add(p, r);
    }
    for (auto &e : ports_)
      std::sort(e.second.begin(), e.second.end());
    for (auto &e : ports_)
      e.second.erase(std::unique(e.second.begin(), e.second.end()), e.second.end());
    ports_built_ = true;
  }
  static const std::vector<std::pair<pnode_t, rnode_t>> none;
  auto it = ports_.find((uint64_t(bt) << 16) | CV::xy2pos(uint32_t(x), uint32_t(y)));
  return it == ports_.end() ? none : it->second;
}

const CV::pin_info_t *Device::pin(std::string_view name) const {
  if (name.substr(0, 4) == "PIN_")
    name = name.substr(4);
  return cv_->pin_find_name(std::string(name));
}

bool Device::pin_site(std::string_view name, Site &out) const {
  const CV::pin_info_t *p = pin(name);
  if (!p)
    return false;
  pos_t pos = p->pad & 0x3fff;
  out = {CV::GPIO, int(CV::pos2x(pos)), int(CV::pos2y(pos)), int(p->pad >> 14)};
  return true;
}

} // namespace qcv
