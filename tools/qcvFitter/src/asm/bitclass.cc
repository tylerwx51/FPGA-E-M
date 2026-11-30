// Bit ownership by Mistral's tables; a port of gates/G3/shellbits.cc's
// build_ownership() and diff.
#include "asm/mistral_private.h"

#include "asm/bitclass.h"

#include <cstdio>
#include <map>
#include <memory>
#include <mutex>

namespace qcv {

const char *const bit_class_names[BC_COUNT] = {"a:logic", "b:routing", "c:io", "d:periphery", "e:unattributed"};

namespace {
bool fabric_bt(block_type_t bt) { return bt == CV::LAB || bt == CV::MLAB || bt == CV::M10K || bt == CV::DSP; }
} // namespace

struct OwnershipBuilder {
  BitOwnership &O;
  const CV &cv;

  void set(std::vector<int32_t> &v, uint32_t i, int32_t o) {
    if (v[i] >= 0 && v[i] != o)
      return; // first owner wins (985 CRAM and 205 PRAM overlaps, G3)
    v[i] = o;
  }
  int32_t add(const BitOwner &o) {
    O.owners_.push_back(o);
    return int32_t(O.owners_.size() - 1);
  }

  void mark_bmux(block_type_t btype, pos_t pos, uint32_t base, const CV::bmux *muxes, CV::bmux_ram_t mode,
                 int variant, BitClass cls, BitOwner::Kind kind) {
    const auto &di = cv.di;
    for (; muxes->mux; muxes++) {
      if (!(muxes->variant == -1 || muxes->variant == variant))
        continue;
      for (int idx = 0; idx != muxes->span; idx++) {
        BitOwner ow;
        ow.cls = cls;
        ow.kind = kind;
        ow.bt = btype;
        ow.pos = pos;
        ow.mux = muxes->mux;
        ow.midx = muxes->span == 1 ? -1 : idx;
        int32_t o = add(ow);
        switch (mode) {
        case CV::BM_CRAM: {
          const uint16_t *bt = CV::bmux_cram_bpos + 2 * (muxes->bit_offset + idx * muxes->bits);
          for (uint8_t b = 0; b != muxes->bits; b++) {
            set(O.cram_, base + bt[1] * di.cram_sx + bt[0], o);
            bt += 2;
          }
          break;
        }
        case CV::BM_PRAM: {
          const uint16_t *bt = CV::bmux_pram_bpos + muxes->bit_offset + idx * muxes->bits;
          int r = (base >> 16) & 31;
          for (uint8_t b = 0; b != muxes->bits; b++) {
            uint32_t p = (base & 0xffff) + bt[0];
            if (base & (1 << 23))
              CV::bmux_dqs16_adjust(p, bt[0], base & (1 << 22));
            if (p < cv.pram[r].size())
              set(O.pram_, O.pram_base_[r] + p, o);
            bt++;
          }
          break;
        }
        case CV::BM_ORAM: {
          const uint16_t *bt = CV::bmux_oram_bpos + 2 * (muxes->bit_offset + idx * muxes->bits);
          for (uint8_t b = 0; b != muxes->bits; b++) {
            set(O.oram_, bt[0] * 64 + bt[1], o);
            bt += 2;
          }
          break;
        }
        case CV::BM_DCRAM: {
          const uint16_t *bt = CV::bmux_pram_bpos + muxes->bit_offset + idx * muxes->bits;
          for (uint8_t b = 0; b != muxes->bits; b++) {
            const auto &d = di.dcram_pos[(base & 0xffff) + bt[0]];
            set(O.cram_, d.y * di.cram_sx + d.x, o);
            bt++;
          }
          break;
        }
        }
      }
    }
  }

  void build() {
    const auto &di = cv.di;
    O.cram_.assign(size_t(di.cram_sx) * di.cram_sy, -1);
    O.pram_base_[0] = 0;
    for (int i = 0; i != 32; i++)
      O.pram_base_[i + 1] = O.pram_base_[i] + cv.pram[i].size();
    O.pram_.assign(O.pram_base_[32], -1);
    O.oram_.assign(32 * 64, -1);
    const auto A = BC_LOGIC, P = BC_PERIPH;
    const auto K = BitOwner::BMUX;
    for (auto p : cv.lab_pos) mark_bmux(CV::LAB, p, cv.pos2bit(p), CV::bm_lab, CV::BM_CRAM, 0, A, K);
    for (auto p : cv.mlab_pos) mark_bmux(CV::MLAB, p, cv.pos2bit(p), CV::bm_mlab, CV::BM_CRAM, 0, A, K);
    for (auto p : cv.m10k_pos) mark_bmux(CV::M10K, p, cv.pos2bit(p), CV::bm_m10k, CV::BM_CRAM, 0, A, K);
    for (auto p : cv.dsp_pos) mark_bmux(CV::DSP, p, cv.pos2bit(p), CV::bm_dsp, CV::BM_CRAM, 0, A, K);
    if (di.hps_blocks) {
      auto p = di.hps_blocks[CV::I_HPS_CLOCKS];
      mark_bmux(CV::HPS_CLOCKS, p, cv.pos2bit(p), CV::bm_hps_clocks, CV::BM_CRAM, 0, P, K);
    }
    for (uint32_t i = 0; i != di.ioblocks_count; i++)
      if (di.ioblocks[i].idx == 0 && di.ioblocks[i].btype == CV::GPIO)
        mark_bmux(CV::GPIO, di.ioblocks[i].pos, di.ioblocks[i].pram, CV::bm_gpio, CV::BM_PRAM,
                  (di.ioblocks[i].pram & (1 << 24)) ? 1 : 0, BC_IO, K);
    for (uint32_t i = 0; i != di.dqs16_count; i++)
      mark_bmux(CV::DQS16, di.dqs16s[i].pos, di.dqs16s[i].pram, CV::bm_dqs16, CV::BM_PRAM, 0, P, K);
    for (auto p : cv.fpll_pos) mark_bmux(CV::FPLL, p, cv.fpll2pram(p), CV::bm_fpll, CV::BM_PRAM, 0, P, K);
    for (auto p : cv.cmuxc_pos) mark_bmux(CV::CMUXCR, p, cv.cmuxc2pram(p), CV::bm_cmuxcr, CV::BM_PRAM, 0, P, K);
    for (auto p : cv.cmuxv_pos) mark_bmux(CV::CMUXVR, p, cv.cmuxv2pram(p), CV::bm_cmuxvr, CV::BM_PRAM, 0, P, K);
    for (auto p : cv.cmuxv_pos) mark_bmux(CV::CMUXVG, p, cv.cmuxv2pram(p), CV::bm_cmuxvg, CV::BM_PRAM, 0, P, K);
    for (auto p : cv.cmuxh_pos) mark_bmux(CV::CMUXHR, p, cv.cmuxh2pram(p), CV::bm_cmuxhr, CV::BM_PRAM, 0, P, K);
    for (auto p : cv.cmuxh_pos) mark_bmux(CV::CMUXHG, p, cv.cmuxh2pram(p), CV::bm_cmuxhg, CV::BM_PRAM, 0, P, K);
    for (auto p : cv.dll_pos) mark_bmux(CV::DLL, p, cv.dll2pram(p), CV::bm_dll, CV::BM_PRAM, 0, P, K);
    for (auto p : cv.hssi_pos) mark_bmux(CV::HSSI, p, cv.hssi2pram(p), CV::bm_hssi, CV::BM_PRAM, 0, P, K);
    for (auto p : cv.cbuf_pos) mark_bmux(CV::CBUF, p, cv.cbuf2pram(p), CV::bm_cbuf, CV::BM_PRAM, 0, P, K);
    for (auto p : cv.lvl_pos) mark_bmux(CV::LVL, p, cv.lvl2pram(p), CV::bm_lvl, CV::BM_PRAM, 0, P, K);
    for (auto p : cv.pma3_pos) {
      uint32_t pr = cv.pma32pram(p);
      mark_bmux(CV::PMA3, p, pr, CV::bm_pma3, CV::BM_PRAM, (pr >> 24) & 1, P, K);
      mark_bmux(CV::PMA3, p, 18 * ((pr >> 24) & 3), CV::bm_pma3c, CV::BM_DCRAM, 0, P, K);
    }
    for (auto p : cv.serpar_pos) mark_bmux(CV::SERPAR, p, cv.serpar2pram(p), CV::bm_serpar, CV::BM_PRAM, 0, P, K);
    for (auto p : cv.term_pos) mark_bmux(CV::TERM, p, cv.term2pram(p), CV::bm_term, CV::BM_PRAM, 0, P, K);
    for (auto p : cv.hip_pos) mark_bmux(CV::HIP, p, cv.hip2pram(p), CV::bm_hip, CV::BM_PRAM, 0, P, K);
    for (auto p : cv.hmc_pos) mark_bmux(CV::HMC, p, cv.hmc2pram(p), CV::bm_hmc, CV::BM_PRAM, 0, P, K);
    mark_bmux(CV::BNONE, 0, 0, CV::bm_opt, CV::BM_ORAM, 0, P, BitOwner::OPT);

    for (const CV::rnode_base *r = reinterpret_cast<const CV::rnode_base *>(cv.rnode_info);
         r != reinterpret_cast<const CV::rnode_base *>(cv.rnode_info_end); r = CV::rnode_next(r)) {
      if (r->pattern >= 0xfe)
        continue;
      BitOwner ow;
      ow.cls = BC_ROUTE;
      ow.kind = BitOwner::RMUX;
      ow.rn = r->node;
      pnode_t pn = cv.rnode_to_pnode(r->node);
      if (pn) {
        ow.bt = CV::pn2bt(pn);
        ow.pos = CV::pn2p(pn);
      }
      int32_t o = add(ow);
      const auto &pat = CV::rmux_patterns[r->pattern];
      const uint8_t *bits = CV::rmux_xy + pat.o_xy * 2;
      for (uint8_t b = 0; b != pat.bits; b++) {
        set(O.cram_, r->fw_pos + bits[0] + bits[1] * di.cram_sx, o);
        bits += 2;
      }
    }
    for (uint32_t i = 0; i != cv.dhead->count_inv; i++) {
      const auto &inf = cv.inverter_infos[i];
      BitOwner ow;
      ow.kind = BitOwner::INV;
      ow.rn = inf.node;
      pnode_t pn = cv.rnode_to_pnode(inf.node);
      ow.bt = pn ? CV::pn2bt(pn) : CV::BNONE;
      ow.pos = pn ? CV::pn2p(pn) : 0;
      ow.cls = ow.bt == CV::GPIO ? BC_IO : fabric_bt(ow.bt) ? BC_LOGIC : BC_PERIPH;
      int32_t o = add(ow);
      set(O.cram_, inf.pos_and_def & ~CV::inverter_info::DEF_MASK, o);
    }
    BitOwner f1;
    f1.cls = BC_PERIPH;
    f1.kind = BitOwner::FORCED1;
    int32_t o = add(f1);
    for (uint32_t i = 0; i != di.forced_1_count; i++)
      set(O.cram_, di.forced_1_pos[i].y * di.cram_sx + di.forced_1_pos[i].x, o);
  }
};

BitOwnership::BitOwnership(const CV &cv) {
  OwnershipBuilder b{*this, cv};
  b.build();
}

std::string BitOwnership::owner_name(const CV &cv, int32_t o) const {
  if (o < 0)
    return "-";
  const BitOwner &w = owners_[o];
  char buf[256];
  switch (w.kind) {
  case BitOwner::BMUX:
    snprintf(buf, sizeof buf, "%s(%d,%d).%s%s", CV::block_type_names[w.bt], CV::pos2x(w.pos), CV::pos2y(w.pos),
             CV::bmux_type_names[w.mux], w.midx >= 0 ? ("[" + std::to_string(w.midx) + "]").c_str() : "");
    break;
  case BitOwner::OPT:
    snprintf(buf, sizeof buf, "OPT.%s", CV::bmux_type_names[w.mux]);
    break;
  case BitOwner::RMUX:
  case BitOwner::INV: {
    std::string dst = rnode_name(w.rn);
    pnode_t pn = cv.rnode_to_pnode(w.rn);
    if (pn)
      dst += "=" + CV::pn2s(pn);
    snprintf(buf, sizeof buf, "%s %s", w.kind == BitOwner::RMUX ? "RMUX" : "INV", dst.c_str());
    break;
  }
  case BitOwner::FORCED1:
    snprintf(buf, sizeof buf, "FORCED1");
    break;
  }
  return buf;
}

const BitOwnership &bit_ownership(const CV &cv) {
  static std::unique_ptr<BitOwnership> o;
  static std::mutex m;
  std::lock_guard<std::mutex> g(m);
  if (!o)
    o.reset(new BitOwnership(cv));
  return *o;
}

std::string bmux_value_text(const CV::bmux_setting_t &s) {
  switch (s.type) {
  case CV::MT_MUX: return s.s == CV::BMNONE ? "?" : CV::bmux_type_names[s.s];
  case CV::MT_NUM: return std::to_string(int32_t(s.s));
  case CV::MT_BOOL: return s.s ? "1" : "0";
  default: {
    std::string r = "0x";
    char h[4];
    for (int i = int(s.r.size()) - 1; i >= 0; i--) {
      snprintf(h, sizeof h, "%02x", s.r[i]);
      r += h;
    }
    return r;
  }
  }
}

bool bmux_apply(CV &cv, const CV::bmux_setting_t &s) {
  int midx = s.midx < 0 ? 0 : s.midx;
  switch (s.type) {
  case CV::MT_MUX: return cv.bmux_m_set(s.btype, s.pos, s.mux, midx, CV::bmux_type_t(s.s));
  case CV::MT_NUM: return cv.bmux_n_set(s.btype, s.pos, s.mux, midx, s.s);
  case CV::MT_BOOL: return cv.bmux_b_set(s.btype, s.pos, s.mux, midx, s.s);
  default: return cv.bmux_r_set(s.btype, s.pos, s.mux, midx, s.r);
  }
}

bool opt_apply(CV &cv, const CV::opt_setting_t &s) {
  switch (s.type) {
  case CV::MT_MUX: return cv.opt_m_set(s.mux, CV::bmux_type_t(s.s));
  case CV::MT_NUM: return cv.opt_n_set(s.mux, s.s);
  case CV::MT_BOOL: return cv.opt_b_set(s.mux, s.s);
  default: return cv.opt_r_set(s.mux, s.r);
  }
}

namespace {
inline bool cram_bit(const CV &cv, uint32_t p) { return (cv.cram[p >> 3] >> (p & 7)) & 1; }

std::string rmux_src(const CV &cv, rnode_t rn) {
  const CV::rnode_base *r = cv.rnode_lookup(rn);
  if (!r)
    return "?";
  rnode_t s = cv.rmux_get_source(*r);
  return s ? rnode_name(s) : "none";
}
} // namespace

BitDiff compare_bits(const CV &a, const CV &b, size_t max_lines, bool with_oram) {
  const BitOwnership &O = bit_ownership(a);
  const auto &di = a.di;
  BitDiff d;
  std::map<int32_t, std::vector<std::string>> per_owner;
  std::vector<std::string> unattr;
  char buf[96];
  auto note = [&](int32_t o, const char *what) {
    d.differing[O.cls(o)]++;
    if (o < 0) {
      if (unattr.size() < 64)
        unattr.push_back(what);
    } else
      per_owner[o].push_back(what);
  };
  for (uint32_t y = 32; y != di.cram_sy; y++)
    for (uint32_t x = 0; x != di.cram_sx; x++) {
      uint32_t p = y * di.cram_sx + x;
      bool va = cram_bit(a, p), vb = cram_bit(b, p);
      int32_t o = O.cram_owner(p);
      d.set_a[O.cls(o)] += va;
      d.set_b[O.cls(o)] += vb;
      if (va != vb) {
        snprintf(buf, sizeof buf, "cram(%u,%u)=%d>%d", x, y, va, vb);
        note(o, buf);
      }
    }
  for (int r = 0; r != 32; r++)
    for (uint32_t i = 0; i != a.pram[r].size(); i++) {
      bool va = a.pram[r][i], vb = b.pram[r][i];
      int32_t o = O.pram_owner(r, i);
      d.set_a[O.cls(o)] += va;
      d.set_b[O.cls(o)] += vb;
      if (va != vb) {
        snprintf(buf, sizeof buf, "pram%d[%u]=%d>%d", r, i, va, vb);
        note(o, buf);
      }
    }
  if (with_oram)
    for (int s = 0; s != 32; s++)
      for (int bit = 0; bit != 40; bit++) {
        bool va = (a.oram[s] >> bit) & 1, vb = (b.oram[s] >> bit) & 1;
        int32_t o = O.oram_owner(s, bit);
        d.set_a[O.cls(o)] += va;
        d.set_b[O.cls(o)] += vb;
        if (va != vb) {
          snprintf(buf, sizeof buf, "oram[%d][%d]=%d>%d", s, bit, va, vb);
          note(o, buf);
        }
      }
  d.owners_differing = per_owner.size();
  for (auto &e : per_owner) {
    if (d.lines.size() >= max_lines)
      break;
    const BitOwner &w = O.owner(e.first);
    std::string l = std::string(bit_class_names[w.cls]) + " " + O.owner_name(a, e.first);
    if (w.kind == BitOwner::RMUX)
      l += "  src A=" + rmux_src(a, w.rn) + " B=" + rmux_src(b, w.rn);
    if (w.kind == BitOwner::BMUX) {
      CV::bmux_setting_t sa, sb;
      if (a.bmux_get(w.bt, w.pos, w.mux, std::max(w.midx, 0), sa) &&
          b.bmux_get(w.bt, w.pos, w.mux, std::max(w.midx, 0), sb))
        l += "  A=" + bmux_value_text(sa) + " B=" + bmux_value_text(sb);
    }
    l += "  [";
    for (size_t i = 0; i < e.second.size() && i < 6; i++)
      l += (i ? " " : "") + e.second[i];
    if (e.second.size() > 6)
      l += " ... " + std::to_string(e.second.size()) + " bits";
    l += "]";
    d.lines.push_back(l);
  }
  for (auto &u : unattr)
    if (d.lines.size() < max_lines + 64)
      d.lines.push_back("e:unattributed " + u);
  return d;
}

std::string format_bitdiff(const BitDiff &d) {
  std::string o;
  char buf[160];
  for (int k = 0; k < BC_COUNT; k++) {
    snprintf(buf, sizeof buf, "  %-16s differing %8llu   set %9llu / %9llu\n", bit_class_names[k],
             (unsigned long long)d.differing[k], (unsigned long long)d.set_a[k], (unsigned long long)d.set_b[k]);
    o += buf;
  }
  for (auto &l : d.lines)
    o += "    " + l + "\n";
  return o;
}

} // namespace qcv
