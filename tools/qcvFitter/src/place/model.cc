// Placer model: atoms from the .pack, nets from the netlist, LAB tiles and
// block sites from the device. Also measure() (wirelength of any placement).
#include "place/model.h"

#include "util/text.h"

#include <algorithm>
#include <cstring>

namespace qcv::place {

float fanout_q(int pins) {
  // VPR's crossing-count correction for the half-perimeter of multi-pin nets.
  static const float cc[50] = {1.0f,    1.0f,    1.0f,    1.0828f, 1.1536f, 1.2206f, 1.2823f, 1.3385f, 1.3991f,
                               1.4493f, 1.4974f, 1.5455f, 1.5937f, 1.6418f, 1.6899f, 1.7304f, 1.7709f, 1.8114f,
                               1.8519f, 1.8924f, 1.9288f, 1.9652f, 2.0015f, 2.0379f, 2.0743f, 2.1061f, 2.1379f,
                               2.1698f, 2.2016f, 2.2334f, 2.2646f, 2.2958f, 2.3271f, 2.3583f, 2.3895f, 2.4187f,
                               2.4479f, 2.4772f, 2.5064f, 2.5356f, 2.5610f, 2.5864f, 2.6117f, 2.6371f, 2.6625f,
                               2.6887f, 2.7148f, 2.7410f, 2.7671f, 2.7933f};
  if (pins < 50)
    return cc[std::max(pins, 0)];
  return 2.7933f + 0.02616f * float(pins - 50);
}

// --only: a cell matches a prefix by its name or by its instance path + ".".
bool only_match(const Netlist &nl, const std::vector<std::string> &only, const std::string &cell) {
  if (only.empty())
    return true;
  int32_t ci = nl.find_cell(cell);
  std::string path = ci >= 0 ? nl.instances[nl.cells[ci].inst].path + "." : std::string();
  for (const auto &p : only)
    if (cell.compare(0, p.size(), p) == 0 || (!path.empty() && path.compare(0, p.size(), p) == 0))
      return true;
  return false;
}

std::vector<std::vector<int32_t>> pack_chains(const Netlist &nl, const PackedNetlist &pk, bool derive) {
  std::unordered_map<std::string, int32_t> alm_idx;
  alm_idx.reserve(pk.alms.size() * 2);
  for (size_t i = 0; i < pk.alms.size(); i++)
    alm_idx[pk.alms[i].name] = int32_t(i);
  std::vector<std::vector<int32_t>> out;
  for (const auto &c : pk.chains) {
    std::vector<int32_t> v;
    for (const auto &n : c.alms) {
      auto it = alm_idx.find(n);
      if (it == alm_idx.end())
        throw Error("place: chain member " + n + " is not an ALM");
      v.push_back(it->second);
    }
    out.push_back(std::move(v));
  }
  if (!derive || !out.empty())
    return out;
  // A .pack without chain lines (unfit writes none: the chain is implicit in
  // Quartus's placement): chains from the netlist, adder CO -> next ALM's CI.
  std::vector<int32_t> alm_of_cell(nl.cells.size(), -1);
  for (size_t i = 0; i < pk.alms.size(); i++)
    for (int sl : {SLOT_T_ARITH, SLOT_B_ARITH})
      if (!pk.alms[i].cell[sl].empty()) {
        int32_t ci = nl.find_cell(pk.alms[i].cell[sl]);
        if (ci >= 0)
          alm_of_cell[ci] = int32_t(i);
      }
  std::vector<int32_t> next(pk.alms.size(), -1);
  std::vector<uint8_t> has_prev(pk.alms.size(), 0), arith(pk.alms.size(), 0);
  for (size_t c = 0; c < nl.cells.size(); c++) {
    int32_t i = alm_of_cell[c];
    if (i < 0)
      continue;
    arith[i] = 1;
    int32_t co = nl.pin_net(uint32_t(c), "CO");
    if (co < NET_FIRST_REAL)
      continue;
    const qcv::Net &N = nl.nets[co];
    for (uint32_t k = N.sink_begin; k < N.sink_end; k++) {
      const Pin &sp = nl.pins[nl.sinks[k]];
      int32_t j = alm_of_cell[sp.cell];
      if (j >= 0 && j != i && nl.port_names[sp.port] == "CI" && next[i] < 0 && !has_prev[j]) {
        next[i] = j;
        has_prev[j] = 1;
      }
    }
  }
  for (size_t i = 0; i < pk.alms.size(); i++)
    if (arith[i] && !has_prev[i] && next[i] >= 0) {
      std::vector<int32_t> v;
      for (int32_t j = int32_t(i); j >= 0 && v.size() < 100000; j = next[j])
        v.push_back(j);
      out.push_back(std::move(v));
    }
  return out;
}

bool chain_head_free(const Netlist &nl, const PackedNetlist &pk, int32_t alm) {
  const PackedAlm &a = pk.alms[size_t(alm)];
  const std::string &cn = a.cell[SLOT_T_ARITH];
  if (cn.empty())
    return false; // the chain starts in the bottom half: the top half's carry out is not modelled
  int32_t ci = nl.find_cell(cn);
  if (ci < 0)
    return false;
  uint32_t lut0, lut1;
  if (!a.mask[0].empty()) {
    uint64_t m = std::stoull(a.mask[0], nullptr, 16);
    lut0 = uint32_t(m & 0xffff), lut1 = uint32_t(m >> 16 & 0xffff);
  } else {
    lut0 = uint32_t(nl.param_bits(uint32_t(ci), "LUT0") & 0xffff);
    lut1 = uint32_t(nl.param_bits(uint32_t(ci), "LUT1") & 0xffff);
  }
  if (!alm::arith_carry_initialiser(lut0, lut1))
    return false;
  int32_t so = nl.pin_net(uint32_t(ci), "SO");
  return so < NET_FIRST_REAL || nl.nets[so].sink_end == nl.nets[so].sink_begin; // sum = !CI: must be unused
}

void Model::build_atoms(const std::vector<std::string> &only, const std::vector<std::string> &skip_types,
                        const std::vector<std::string> &exclude) {
  auto excluded = [&](const std::string &n) {
    for (const auto &p : exclude)
      if (n.compare(0, p.size(), p) == 0)
        return true;
    return false;
  };
  reqs = alm::load_pack_reqs(nl, pk, !strict);
  if (strict && !reqs.bad.empty())
    throw Error("place: the pack has ALMs the legality model rejects, first: " + reqs.bad[0]);
  std::unordered_map<std::string, int32_t> alm_idx;
  alm_idx.reserve(pk.alms.size() * 2);
  for (size_t i = 0; i < pk.alms.size(); i++)
    alm_idx[pk.alms[i].name] = int32_t(i);
  auto first_cell = [&](const PackedAlm &a) -> std::string {
    for (const auto &c : a.cell)
      if (!c.empty())
        return c;
    return a.name;
  };
  // Which ALMs are kept: by the first cell's name; chains and groups as a whole.
  std::vector<uint8_t> keep(pk.alms.size(), 0);
  for (size_t i = 0; i < pk.alms.size(); i++)
    keep[i] = !excluded(first_cell(pk.alms[i])) && (only.empty() || [&] {
                for (const auto &c : pk.alms[i].cell)
                  if (!c.empty() && only_match(nl, only, c))
                    return true;
                return false;
              }());
  auto members = [&](const std::vector<std::string> &names) {
    std::vector<int32_t> v;
    for (const auto &n : names) {
      auto it = alm_idx.find(n);
      if (it == alm_idx.end())
        throw Error("place: pack member " + n + " is not an ALM");
      v.push_back(it->second);
    }
    return v;
  };
  std::vector<std::vector<int32_t>> pchains = pack_chains(nl, pk, false), pgroups;
  for (const auto &g : pk.labs)
    pgroups.push_back(members(g.alms));
  derived_chains = 0;
  if (derive_chains && pchains.empty()) {
    pchains = pack_chains(nl, pk, true);
    derived_chains = int(pchains.size());
  }
  for (auto *set : {&pchains, &pgroups})
    for (auto &v : *set) {
      bool any = false;
      for (int32_t i : v)
        any |= keep[i] != 0;
      for (int32_t i : v)
        keep[i] = any;
    }
  alm_atom.assign(pk.alms.size(), -1);
  blk_atom.assign(pk.blocks.size(), -1);
  cell_atom.assign(nl.cells.size(), -1);
  for (size_t i = 0; i < pk.alms.size(); i++) {
    if (!keep[i])
      continue;
    Atom a;
    a.kind = A_ALM;
    a.pack = int32_t(i);
    alm_atom[i] = int32_t(at.size());
    const PackedAlm &p = pk.alms[i];
    for (const auto &c : p.cell)
      if (!c.empty()) {
        int32_t ci = nl.find_cell(c);
        if (ci < 0)
          throw Error("place: unknown cell " + c);
        cell_atom[ci] = int32_t(at.size());
        if (a.first_cell < 0)
          a.first_cell = ci;
      }
    for (const auto &c : p.absorbed) {
      int32_t ci = nl.find_cell(c);
      if (ci >= 0)
        cell_atom[ci] = int32_t(at.size());
    }
    at.push_back(a);
  }
  for (auto &v : pchains) {
    if (alm_atom[v[0]] < 0)
      continue;
    int32_t c = int32_t(chains.size());
    chain_free.push_back(chain_head_free(nl, pk, v[0]));
    chains.emplace_back();
    for (size_t k = 0; k < v.size(); k++) {
      int32_t a = alm_atom[v[k]];
      at[a].chain = c;
      at[a].coff = int32_t(k);
      chains.back().push_back(a);
    }
  }
  for (size_t g = 0; g < pgroups.size(); g++) {
    auto &v = pgroups[g];
    if (alm_atom[v[0]] < 0)
      continue;
    int32_t gi = int32_t(groups.size());
    groups.emplace_back();
    group_mlab.push_back(pk.labs[g].mlab);
    for (int32_t i : v) {
      int32_t a = alm_atom[i];
      if (at[a].chain >= 0)
        throw Error("place: ALM " + pk.alms[i].name + " is in a chain and a lab group (not supported)");
      at[a].group = gi;
      groups.back().push_back(a);
    }
  }
  for (size_t i = 0; i < pk.blocks.size(); i++) {
    const PackedBlock &b = pk.blocks[i];
    std::string fc;
    for (const auto &r : b.roles)
      if (r.first.compare(0, 2, "x.") != 0) {
        fc = r.second;
        break;
      }
    if (!only_match(nl, only, fc.empty() ? b.name : fc) || excluded(fc.empty() ? b.name : fc) ||
        std::find(skip_types.begin(), skip_types.end(), b.type) != skip_types.end())
      continue;
    block_type_t bt;
    if (!block_type_from_name(b.type, bt))
      throw Error("place: block " + b.name + " has unknown type " + b.type);
    Atom a;
    a.kind = A_BLOCK;
    a.pack = int32_t(i);
    a.stype = stype_of(bt, true);
    a.pad = bt == CV::GPIO;
    blk_atom[i] = int32_t(at.size());
    for (const auto &r : b.roles) {
      if (r.first.compare(0, 2, "x.") == 0)
        continue;
      int32_t ci = nl.find_cell(r.second);
      if (ci < 0)
        throw Error("place: block " + b.name + ": unknown cell " + r.second);
      cell_atom[ci] = int32_t(at.size());
      if (a.first_cell < 0)
        a.first_cell = ci;
    }
    at.push_back(a);
  }
}

void Model::build_nets() {
  alm::NetCtx ctx(nl);
  alm::absorb_from_pack(ctx, pk);
  // Clock nets: a clock-network signal with a CLK* sink.
  std::vector<uint8_t> clock(nl.nets.size(), 0);
  for (size_t n = NET_FIRST_REAL; n < nl.nets.size(); n++) {
    if (!ctx.global[n])
      continue;
    const qcv::Net &N = nl.nets[n];
    for (uint32_t s = N.sink_begin; s < N.sink_end; s++) {
      const Pin &p = nl.pins[nl.sinks[s]];
      if (nl.port_names[p.port].compare(0, 3, "CLK") == 0) {
        clock[n] = 1;
        break;
      }
    }
  }
  std::vector<std::pair<int32_t, int32_t>> pr; // (resolved net, atom)
  pr.reserve(nl.pins.size());
  for (const Pin &p : nl.pins) {
    int32_t a = cell_atom[p.cell];
    if (a < 0 || p.net < NET_FIRST_REAL)
      continue;
    bool inv = false;
    int32_t n = ctx.resolve(p.net, inv);
    if (n < NET_FIRST_REAL)
      continue;
    pr.emplace_back(n, a);
  }
  std::sort(pr.begin(), pr.end());
  pr.erase(std::unique(pr.begin(), pr.end()), pr.end());
  raw_pnet.assign(nl.nets.size(), -1);
  np_begin.clear();
  np.clear();
  net_raw.clear();
  q.clear();
  clock_nets = 0;
  for (size_t i = 0; i < pr.size();) {
    size_t j = i;
    while (j < pr.size() && pr[j].first == pr[i].first)
      j++;
    int32_t n = pr[i].first;
    if (clock[n]) {
      clock_nets++;
    } else if (j - i >= 2) {
      raw_pnet[n] = int32_t(net_raw.size());
      net_raw.push_back(n);
      np_begin.push_back(uint32_t(np.size()));
      for (size_t k = i; k < j; k++)
        np.push_back(pr[k].second);
      q.push_back(fanout_q(int(j - i)));
    }
    i = j;
  }
  np_begin.push_back(uint32_t(np.size()));
  // Raw nets behind absorbed NOTs map to the net they resolve to.
  for (size_t n = NET_FIRST_REAL; n < nl.nets.size(); n++) {
    bool inv = false;
    int32_t r = ctx.resolve(int32_t(n), inv);
    if (r != int32_t(n) && r >= 0)
      raw_pnet[n] = raw_pnet[r];
  }
  // Atom -> nets.
  std::vector<uint32_t> cnt(at.size() + 1, 0);
  for (int32_t a : np)
    cnt[a + 1]++;
  for (size_t i = 0; i < at.size(); i++)
    cnt[i + 1] += cnt[i];
  an_begin = cnt;
  an.assign(np.size(), 0);
  std::vector<uint32_t> fill(an_begin.begin(), an_begin.end() - 1);
  for (size_t n = 0; n + 1 < np_begin.size(); n++)
    for (uint32_t k = np_begin[n]; k < np_begin[n + 1]; k++)
      an[fill[np[k]]++] = int32_t(n);
}

int Model::stype_of(block_type_t bt, bool create) {
  for (size_t i = 0; i < stypes.size(); i++)
    if (stypes[i].bt == bt)
      return int(i);
  if (!create)
    return -1;
  SiteType st;
  st.bt = bt;
  st.sites = dev.sites(bt);
  st.occ.assign(st.sites.size(), -1);
  if (bt == CV::GPIO) {
    // Bank of each pad, from the package pin table; HPS pins are unusable.
    const CV &cv = dev.cv();
    int np = CV::package_infos[cv.current_model()->package].pin_count;
    const CV::pin_info_t *pins = cv.current_model()->variant.die.packages[cv.current_model()->package]->pins;
    st.bank.assign(st.sites.size(), -1);
    for (int i = 0; i < np; i++) {
      const auto &p = pins[i];
      if ((p.flags & CV::PIN_IO_MASK) != CV::PIN_GPIO || (p.flags & CV::PIN_HPS))
        continue;
      pos_t pos = p.pad & 0x3fff;
      Site s{CV::GPIO, int(CV::pos2x(pos)), int(CV::pos2y(pos)), int(p.pad >> 14)};
      auto it = std::lower_bound(st.sites.begin(), st.sites.end(), s);
      if (it == st.sites.end() || *it != s)
        continue;
      std::string b = p.io_block ? p.io_block : "?";
      int id = -1;
      for (size_t k = 0; k < bank_names.size(); k++)
        if (bank_names[k] == b)
          id = int(k);
      if (id < 0) {
        id = int(bank_names.size());
        bank_names.push_back(b);
      }
      st.bank[it - st.sites.begin()] = int8_t(id);
    }
  }
  stypes.push_back(std::move(st));
  return int(stypes.size() - 1);
}

int Model::find_site(int st, const Site &s) const {
  const auto &v = stypes[st].sites;
  auto it = std::lower_bound(v.begin(), v.end(), s);
  return it != v.end() && *it == s ? int(it - v.begin()) : -1;
}

void Model::build_device() {
  W = dev.width();
  H = dev.height();
  tile_lab.assign(size_t(W) * H, -1);
  for (block_type_t bt : {CV::LAB, CV::MLAB})
    for (const Site &s : dev.sites(bt))
      if (s.z == 0) {
        tile_lab[size_t(s.x) * H + s.y] = int32_t(labs.size());
        labs.push_back({int16_t(s.x), int16_t(s.y), bt == CV::MLAB});
      }
}

// ------------------------------------------------------------------ measure

WlStats measure(Device &dev, const Netlist &nl, const PackedNetlist &pack, const PlaceFile &pl) {
  Model m(dev, nl, pack);
  m.strict = false; // only connectivity is needed (e.g. a Quartus fit read back by unfit)
  m.build_atoms({});
  m.build_nets();
  std::vector<int> x(m.at.size(), -1), y(m.at.size(), -1);
  WlStats st;
  if (pl.header.relative)
    fail("measure: relative .place needs translating first");
  // Name -> atom.
  std::unordered_map<std::string, int32_t> idx;
  for (size_t a = 0; a < m.at.size(); a++)
    idx[m.atom_name(int(a))] = int32_t(a);
  for (const Placement &p : pl.objs) {
    if (!p.placed)
      continue;
    auto it = idx.find(pl.header.full_name(p.obj));
    if (it == idx.end())
      continue;
    x[it->second] = p.site.x;
    y[it->second] = p.site.y;
  }
  // Debug probe: QCV_CUTS="c,c,..." prints the nets (<= 1000 pins) crossing x = c + 0.5.
  if (const char *cs = getenv("QCV_CUTS")) {
    for (auto t : split(cs, ',')) {
      int64_t c;
      if (!parse_int(t, c))
        continue;
      size_t k = 0;
      for (size_t n = 0; n + 1 < m.np_begin.size(); n++) {
        if (m.np_begin[n + 1] - m.np_begin[n] > 1000)
          continue;
        int lo = 1 << 20, hi = -1;
        for (uint32_t j = m.np_begin[n]; j < m.np_begin[n + 1]; j++)
          if (x[m.np[j]] >= 0)
            lo = std::min(lo, x[m.np[j]]), hi = std::max(hi, x[m.np[j]]);
        k += lo <= c && c < hi;
      }
      printf("cut       x = %lld.5: %zu nets\n", (long long)c, k);
    }
  }
  // Debug probe: QCV_HIST prints the HPWL histogram of 2-3 pin nets, split
  // by whether a block (DSP, M10K, pad, ...) is on the net.
  if (getenv("QCV_HIST")) {
    const int nb = 9;
    const int edge[nb] = {0, 1, 2, 4, 8, 16, 32, 64, 1 << 20};
    double cnt[2][nb] = {}, sum[2][nb] = {};
    for (size_t n = 0; n + 1 < m.np_begin.size(); n++) {
      uint32_t k0 = m.np_begin[n], k1 = m.np_begin[n + 1];
      if (k1 - k0 > 3)
        continue;
      int lx = 1 << 20, hx = -1, ly = 1 << 20, hy = -1, blk = 0;
      for (uint32_t j = k0; j < k1; j++) {
        int a = m.np[j];
        if (x[a] < 0)
          continue;
        blk |= m.at[a].kind == A_BLOCK;
        lx = std::min(lx, x[a]), hx = std::max(hx, x[a]), ly = std::min(ly, y[a]), hy = std::max(hy, y[a]);
      }
      if (hx < 0)
        continue;
      int h = (hx - lx) + (hy - ly), b = 0;
      while (b + 1 < nb && h > edge[b])
        b++;
      cnt[blk][b]++, sum[blk][b] += h;
    }
    for (int k = 0; k < 2; k++) {
      printf("hist      2-3 pin nets %s a block:", k ? "with" : "without");
      for (int b = 0; b < nb; b++)
        printf(" <=%d:%.0f/%.0f", edge[b], cnt[k][b], sum[k][b]);
      printf("\n");
    }
  }
  if (const char *lv = getenv("QCV_LONG")) {
    // Debug probe: the N longest 2-3 pin nets without a block.
    std::vector<std::pair<int, size_t>> v;
    for (size_t n = 0; n + 1 < m.np_begin.size(); n++) {
      uint32_t k0 = m.np_begin[n], k1 = m.np_begin[n + 1];
      if (k1 - k0 > 3)
        continue;
      int lx = 1 << 20, hx = -1, ly = 1 << 20, hy = -1;
      bool blk = false;
      for (uint32_t j = k0; j < k1; j++) {
        int a = m.np[j];
        blk |= m.at[a].kind == A_BLOCK || x[a] < 0;
        if (x[a] >= 0)
          lx = std::min(lx, x[a]), hx = std::max(hx, x[a]), ly = std::min(ly, y[a]), hy = std::max(hy, y[a]);
      }
      if (!blk)
        v.push_back({(hx - lx) + (hy - ly), n});
    }
    std::sort(v.rbegin(), v.rend());
    for (size_t i = 0; i < v.size() && i < size_t(atoi(lv)); i++) {
      size_t n = v[i].second;
      printf("long      %d %s:", v[i].first, m.nl.nets[m.net_raw[n]].name.c_str());
      for (uint32_t j = m.np_begin[n]; j < m.np_begin[n + 1]; j++)
        printf(" %s@%d,%d", m.atom_name(m.np[j]).substr(0, 60).c_str(), x[m.np[j]], y[m.np[j]]);
      printf("\n");
    }
  }
  for (size_t n = 0; n + 1 < m.np_begin.size(); n++) {
    int x0 = 1 << 20, x1 = -1, y0 = 1 << 20, y1 = -1;
    bool miss = false;
    for (uint32_t k = m.np_begin[n]; k < m.np_begin[n + 1]; k++) {
      int a = m.np[k];
      if (x[a] < 0) {
        miss = true;
        continue;
      }
      x0 = std::min(x0, x[a]);
      x1 = std::max(x1, x[a]);
      y0 = std::min(y0, y[a]);
      y1 = std::max(y1, y[a]);
    }
    if (miss)
      st.missing++;
    if (x1 < 0)
      continue;
    double h = (x1 - x0) + (y1 - y0);
    st.hpwl += h;
    st.wl += h * m.q[n];
    st.nets++;
  }
  return st;
}

} // namespace qcv::place
