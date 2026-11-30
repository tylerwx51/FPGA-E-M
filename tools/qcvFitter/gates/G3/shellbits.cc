// shellbits: attribute every configuration bit of a Cyclone V .rbf to its
// owner in Mistral's database and diff bitstreams by owner (qcvFitter gate G3).
//
//   shellbits roundtrip <rbf>...            load + save; byte-compare with the file
//   shellbits rawlost <rbf>...              where the bytes a load + save loses sit
//   shellbits classes <rbf>...              class sizes and set bits per file
//   shellbits diff <a.rbf> <b.rbf> [all]    differing bits grouped by owner
//   shellbits unattr <rbf>...               set bits that no owner covers, by tile
//   shellbits portmux <rbf>...              routing muxes into periphery inputs:
//                                           selected source and its driving block
//   shellbits ports <prefix> <rbf>...       inputs of blocks named <prefix>*: driver,
//                                           constant tie-off, inverter
//   shellbits shell <out|-> <pin> <rbf>...  the shell set: size, diffs, and every
//                                           differing periphery owner outside it
//   shellbits opts <rbf>...                 option RAM, named and raw
//   shellbits mlabbit <dx> <dy> <rbf>...    unknown MLAB bit vs RAM_DIS
//
// The model is fixed to 5CSEBA6U23I7 (DE10-Nano).
//
// Ownership is static (it depends on the die, not on the bitstream); it is
// rebuilt from Mistral's tables exactly the way Mistral's own readers walk them
// (cv-bmux.cc bmux_val_read, cv-rmux.cc rmux_get_val, cv-inv.cc inv_get,
// cyclonev.cc forced_1_set). Mistral keeps those tables private, so they are
// opened up with the preprocessor below; no Mistral code is changed.
#include <stdint.h>
#include <string.h>
#include <vector>
#include <string>
#include <functional>
#include <unordered_map>
#include <cassert>
#include <memory>
#include <array>
#include <iterator>
#include <map>
#include <set>
#include <fstream>
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include "mistral-analogsim.h"
#define private public
#include "cyclonev.h"
#undef private

using CV = mistral::CycloneV;

static const char *MODEL = "5CSEBA6U23I7";

enum Cls : uint8_t { C_LOGIC, C_ROUTE, C_IO, C_PERIPH, C_UNATTR, C_N };
static const char *cls_name[C_N] = {"a:logic", "b:routing", "c:io", "d:periphery", "e:unattributed"};

enum Kind : uint8_t { K_BMUX, K_RMUX, K_INV, K_FORCED1, K_OPT };

struct Owner {
  Cls cls;
  Kind kind;
  CV::block_type_t bt = CV::BNONE;
  CV::pos_t pos = 0;
  CV::bmux_type_t mux = CV::bmux_type_t(0);
  int midx = -1;
  CV::rnode_t rn = 0;
  bool periph_dest = false; // K_RMUX: destination is an input of a non-fabric block
};

struct Bits {
  enum Ram { CRAM, PRAM, ORAM };
  Ram ram;
  uint32_t idx; // CRAM: y*sx+x; PRAM: pram_base[bit]+i; ORAM: strip*64+bit
};

struct Ownership {
  CV *cv;
  std::vector<Owner> owners;
  std::vector<int32_t> cram, pram, oram;
  uint32_t pram_base[33];
  uint64_t overlaps[3] = {0, 0, 0};
  std::map<std::pair<int, int>, uint64_t> overlap_cls; // (old cls, new cls) -> count

  void set(std::vector<int32_t> &v, uint32_t i, int32_t o, int ram) {
    if(v[i] >= 0 && v[i] != o) {
      overlaps[ram]++;
      overlap_cls[{owners[v[i]].cls, owners[o].cls}]++;
      return; // first owner wins
    }
    v[i] = o;
  }
  int32_t add(const Owner &o) {
    owners.push_back(o);
    return int32_t(owners.size() - 1);
  }
};

static bool fabric_bt(CV::block_type_t bt) {
  return bt == CV::LAB || bt == CV::MLAB || bt == CV::M10K || bt == CV::DSP;
}

static Cls cls_of_block(CV::block_type_t bt) {
  if(fabric_bt(bt))
    return C_LOGIC;
  if(bt == CV::GPIO)
    return C_IO;
  return C_PERIPH;
}

// Same walk as CycloneV::bmux_get_any + bmux_val_read, marking positions.
static void mark_bmux(Ownership &O, CV::block_type_t btype, CV::pos_t pos, uint32_t base,
                      const CV::bmux *muxes, CV::bmux_ram_t mode, int variant, Cls cls, Kind kind) {
  CV &cv = *O.cv;
  const auto &di = cv.di;
  for(; muxes->mux; muxes++) {
    if(!(muxes->variant == -1 || muxes->variant == variant))
      continue;
    for(int idx = 0; idx != muxes->span; idx++) {
      Owner ow;
      ow.cls = cls;
      ow.kind = kind;
      ow.bt = btype;
      ow.pos = pos;
      ow.mux = muxes->mux;
      ow.midx = muxes->span == 1 ? -1 : idx;
      int32_t o = O.add(ow);
      switch(mode) {
      case CV::BM_CRAM: {
        const uint16_t *bt = CV::bmux_cram_bpos + 2 * (muxes->bit_offset + idx * muxes->bits);
        for(uint8_t b = 0; b != muxes->bits; b++) {
          uint32_t p = base + bt[1] * di.cram_sx + bt[0];
          O.set(O.cram, p, o, 0);
          bt += 2;
        }
        break;
      }
      case CV::BM_PRAM: {
        const uint16_t *bt = CV::bmux_pram_bpos + muxes->bit_offset + idx * muxes->bits;
        int r = (base >> 16) & 31;
        for(uint8_t b = 0; b != muxes->bits; b++) {
          uint32_t p = (base & 0xffff) + bt[0];
          if(base & (1 << 23))
            CV::bmux_dqs16_adjust(p, bt[0], base & (1 << 22));
          if(p < cv.pram[r].size())
            O.set(O.pram, O.pram_base[r] + p, o, 1);
          bt++;
        }
        break;
      }
      case CV::BM_ORAM: {
        const uint16_t *bt = CV::bmux_oram_bpos + 2 * (muxes->bit_offset + idx * muxes->bits);
        for(uint8_t b = 0; b != muxes->bits; b++) {
          O.set(O.oram, bt[0] * 64 + bt[1], o, 2);
          bt += 2;
        }
        break;
      }
      case CV::BM_DCRAM: {
        const uint16_t *bt = CV::bmux_pram_bpos + muxes->bit_offset + idx * muxes->bits;
        for(uint8_t b = 0; b != muxes->bits; b++) {
          const auto &d = di.dcram_pos[(base & 0xffff) + bt[0]];
          O.set(O.cram, d.y * di.cram_sx + d.x, o, 0);
          bt++;
        }
        break;
      }
      }
    }
  }
}

static Ownership *build_ownership(CV *cv) {
  auto *O = new Ownership;
  O->cv = cv;
  const auto &di = cv->di;
  O->cram.assign(size_t(di.cram_sx) * di.cram_sy, -1);
  O->pram_base[0] = 0;
  for(int i = 0; i != 32; i++)
    O->pram_base[i + 1] = O->pram_base[i] + cv->pram[i].size();
  O->pram.assign(O->pram_base[32], -1);
  O->oram.assign(32 * 64, -1);

  // Block muxes, same list as CycloneV::bmux_get().
  for(auto p : cv->lab_pos)  mark_bmux(*O, CV::LAB,  p, cv->pos2bit(p), CV::bm_lab,  CV::BM_CRAM, 0, C_LOGIC, K_BMUX);
  for(auto p : cv->mlab_pos) mark_bmux(*O, CV::MLAB, p, cv->pos2bit(p), CV::bm_mlab, CV::BM_CRAM, 0, C_LOGIC, K_BMUX);
  for(auto p : cv->m10k_pos) mark_bmux(*O, CV::M10K, p, cv->pos2bit(p), CV::bm_m10k, CV::BM_CRAM, 0, C_LOGIC, K_BMUX);
  for(auto p : cv->dsp_pos)  mark_bmux(*O, CV::DSP,  p, cv->pos2bit(p), CV::bm_dsp,  CV::BM_CRAM, 0, C_LOGIC, K_BMUX);
  if(di.hps_blocks) {
    auto p = di.hps_blocks[CV::I_HPS_CLOCKS];
    mark_bmux(*O, CV::HPS_CLOCKS, p, cv->pos2bit(p), CV::bm_hps_clocks, CV::BM_CRAM, 0, C_PERIPH, K_BMUX);
  }
  for(uint32_t i = 0; i != di.ioblocks_count; i++)
    if(di.ioblocks[i].idx == 0 && di.ioblocks[i].btype == CV::GPIO)
      mark_bmux(*O, CV::GPIO, di.ioblocks[i].pos, di.ioblocks[i].pram, CV::bm_gpio, CV::BM_PRAM,
                (di.ioblocks[i].pram & (1 << 24)) ? 1 : 0, C_IO, K_BMUX);
  for(uint32_t i = 0; i != di.dqs16_count; i++)
    mark_bmux(*O, CV::DQS16, di.dqs16s[i].pos, di.dqs16s[i].pram, CV::bm_dqs16, CV::BM_PRAM, 0, C_PERIPH, K_BMUX);
  for(auto p : cv->fpll_pos)  mark_bmux(*O, CV::FPLL,   p, cv->fpll2pram(p),  CV::bm_fpll,   CV::BM_PRAM, 0, C_PERIPH, K_BMUX);
  for(auto p : cv->cmuxc_pos) mark_bmux(*O, CV::CMUXCR, p, cv->cmuxc2pram(p), CV::bm_cmuxcr, CV::BM_PRAM, 0, C_PERIPH, K_BMUX);
  for(auto p : cv->cmuxv_pos) mark_bmux(*O, CV::CMUXVR, p, cv->cmuxv2pram(p), CV::bm_cmuxvr, CV::BM_PRAM, 0, C_PERIPH, K_BMUX);
  for(auto p : cv->cmuxv_pos) mark_bmux(*O, CV::CMUXVG, p, cv->cmuxv2pram(p), CV::bm_cmuxvg, CV::BM_PRAM, 0, C_PERIPH, K_BMUX);
  for(auto p : cv->cmuxh_pos) mark_bmux(*O, CV::CMUXHR, p, cv->cmuxh2pram(p), CV::bm_cmuxhr, CV::BM_PRAM, 0, C_PERIPH, K_BMUX);
  for(auto p : cv->cmuxh_pos) mark_bmux(*O, CV::CMUXHG, p, cv->cmuxh2pram(p), CV::bm_cmuxhg, CV::BM_PRAM, 0, C_PERIPH, K_BMUX);
  for(auto p : cv->dll_pos)   mark_bmux(*O, CV::DLL,    p, cv->dll2pram(p),   CV::bm_dll,    CV::BM_PRAM, 0, C_PERIPH, K_BMUX);
  for(auto p : cv->hssi_pos)  mark_bmux(*O, CV::HSSI,   p, cv->hssi2pram(p),  CV::bm_hssi,   CV::BM_PRAM, 0, C_PERIPH, K_BMUX);
  for(auto p : cv->cbuf_pos)  mark_bmux(*O, CV::CBUF,   p, cv->cbuf2pram(p),  CV::bm_cbuf,   CV::BM_PRAM, 0, C_PERIPH, K_BMUX);
  for(auto p : cv->lvl_pos)   mark_bmux(*O, CV::LVL,    p, cv->lvl2pram(p),   CV::bm_lvl,    CV::BM_PRAM, 0, C_PERIPH, K_BMUX);
  for(auto p : cv->pma3_pos) {
    uint32_t pr = cv->pma32pram(p);
    mark_bmux(*O, CV::PMA3, p, pr, CV::bm_pma3, CV::BM_PRAM, (pr >> 24) & 1, C_PERIPH, K_BMUX);
    mark_bmux(*O, CV::PMA3, p, 18 * ((pr >> 24) & 3), CV::bm_pma3c, CV::BM_DCRAM, 0, C_PERIPH, K_BMUX);
  }
  for(auto p : cv->serpar_pos) mark_bmux(*O, CV::SERPAR, p, cv->serpar2pram(p), CV::bm_serpar, CV::BM_PRAM, 0, C_PERIPH, K_BMUX);
  for(auto p : cv->term_pos)   mark_bmux(*O, CV::TERM,   p, cv->term2pram(p),   CV::bm_term,   CV::BM_PRAM, 0, C_PERIPH, K_BMUX);
  for(auto p : cv->hip_pos)    mark_bmux(*O, CV::HIP,    p, cv->hip2pram(p),    CV::bm_hip,    CV::BM_PRAM, 0, C_PERIPH, K_BMUX);
  for(auto p : cv->hmc_pos)    mark_bmux(*O, CV::HMC,    p, cv->hmc2pram(p),    CV::bm_hmc,    CV::BM_PRAM, 0, C_PERIPH, K_BMUX);

  // Option RAM.
  mark_bmux(*O, CV::BNONE, 0, 0, CV::bm_opt, CV::BM_ORAM, 0, C_PERIPH, K_OPT);

  // Routing muxes.
  for(const CV::rnode_base *r = reinterpret_cast<const CV::rnode_base *>(cv->rnode_info);
      r != reinterpret_cast<const CV::rnode_base *>(cv->rnode_info_end); r = CV::rnode_next(r)) {
    if(r->pattern >= 0xfe)
      continue;
    Owner ow;
    ow.cls = C_ROUTE;
    ow.kind = K_RMUX;
    ow.rn = r->node;
    CV::pnode_t pn = cv->rnode_to_pnode(r->node);
    if(pn) {
      ow.bt = CV::pn2bt(pn);
      ow.pos = CV::pn2p(pn);
      ow.periph_dest = !fabric_bt(ow.bt);
    }
    int32_t o = O->add(ow);
    const auto &pat = CV::rmux_patterns[r->pattern];
    const uint8_t *bits = CV::rmux_xy + pat.o_xy * 2;
    for(uint8_t b = 0; b != pat.bits; b++) {
      O->set(O->cram, r->fw_pos + bits[0] + bits[1] * di.cram_sx, o, 0);
      bits += 2;
    }
  }

  // Programmable inverters on periphery inputs.
  for(uint32_t i = 0; i != cv->dhead->count_inv; i++) {
    const auto &inf = cv->inverter_infos[i];
    Owner ow;
    ow.kind = K_INV;
    ow.rn = inf.node;
    CV::pnode_t pn = cv->rnode_to_pnode(inf.node);
    ow.bt = pn ? CV::pn2bt(pn) : CV::BNONE;
    ow.pos = pn ? CV::pn2p(pn) : 0;
    ow.cls = ow.bt == CV::GPIO ? C_IO : fabric_bt(ow.bt) ? C_LOGIC : C_PERIPH;
    int32_t o = O->add(ow);
    O->set(O->cram, inf.pos_and_def & ~CV::inverter_info::DEF_MASK, o, 0);
  }

  // Bits Mistral always forces to 1.
  {
    Owner ow;
    ow.cls = C_PERIPH;
    ow.kind = K_FORCED1;
    int32_t o = O->add(ow);
    for(uint32_t i = 0; i != di.forced_1_count; i++)
      O->set(O->cram, di.forced_1_pos[i].y * di.cram_sx + di.forced_1_pos[i].x, o, 0);
  }
  return O;
}

static std::vector<uint8_t> load_file(const char *path) {
  std::ifstream f(path, std::ios::binary);
  if(!f) {
    perror(path);
    exit(2);
  }
  return std::vector<uint8_t>(std::istreambuf_iterator<char>(f), {});
}

static CV *load(const char *path) {
  CV *cv = CV::get_model(MODEL);
  auto d = load_file(path);
  cv->rbf_load(d.data(), d.size());
  return cv;
}

static inline bool cram_bit(const CV *cv, uint32_t p) { return (cv->cram[p >> 3] >> (p & 7)) & 1; }

static std::string owner_str(const Ownership &O, int32_t o) {
  if(o < 0)
    return "-";
  const Owner &w = O.owners[o];
  char buf[256];
  switch(w.kind) {
  case K_BMUX:
    snprintf(buf, sizeof buf, "%s(%d,%d).%s%s", CV::block_type_names[w.bt], CV::pos2x(w.pos), CV::pos2y(w.pos),
             CV::bmux_type_names[w.mux], w.midx >= 0 ? ("[" + std::to_string(w.midx) + "]").c_str() : "");
    break;
  case K_OPT:
    snprintf(buf, sizeof buf, "OPT.%s", CV::bmux_type_names[w.mux]);
    break;
  case K_RMUX:
  case K_INV: {
    std::string dst = CV::rn2s(w.rn);
    CV::pnode_t pn = O.cv->rnode_to_pnode(w.rn);
    if(pn)
      dst += "=" + CV::pn2s(pn);
    snprintf(buf, sizeof buf, "%s %s", w.kind == K_RMUX ? "RMUX" : "INV", dst.c_str());
    break;
  }
  case K_FORCED1:
    snprintf(buf, sizeof buf, "FORCED1");
    break;
  }
  return buf;
}

// Tile coordinates of a cram bit.
static std::pair<int, int> cram_tile(const CV *cv, uint32_t x, uint32_t y) {
  const auto &di = cv->di;
  int tx = -1;
  for(int i = 0; i != di.tile_sx; i++)
    if(di.x_to_bx[i] <= x)
      tx = i;
  int ty = y < 2 ? -1 : int((y - 2) / 86);
  return {tx, ty};
}

static int cmd_roundtrip(int argc, char **argv) {
  for(int i = 0; i != argc; i++) {
    auto in = load_file(argv[i]);
    CV *cv = CV::get_model(MODEL);
    cv->rbf_load(in.data(), in.size());
    std::vector<uint8_t> out;
    cv->rbf_save(out);
    size_t n = std::min(in.size(), out.size()), diff = 0, first = SIZE_MAX, last = 0;
    for(size_t j = 0; j != n; j++)
      if(in[j] != out[j]) {
        diff++;
        first = std::min(first, j);
        last = j;
      }
    printf("%s: in %zu bytes, out %zu bytes, %zu differing bytes", argv[i], in.size(), out.size(), diff);
    if(diff)
      printf(" (0x%zx..0x%zx)", first, last);
    printf("\n");
    delete cv;
  }
  return 0;
}

struct Counts {
  uint64_t size[C_N] = {}, set[C_N] = {};
};

static void count_cls(const Ownership &O, const CV *cv, Counts &c, bool sizes) {
  const auto &di = cv->di;
  // cram rows below 32 are not carried by the .rbf (Mistral loads from y = 32).
  for(uint32_t y = 32; y != di.cram_sy; y++)
    for(uint32_t x = 0; x != di.cram_sx; x++) {
      uint32_t p = y * di.cram_sx + x;
      int32_t o = O.cram[p];
      Cls k = o < 0 ? C_UNATTR : O.owners[o].cls;
      if(sizes) c.size[k]++;
      if(cram_bit(cv, p)) c.set[k]++;
    }
  for(int r = 0; r != 32; r++)
    for(uint32_t i = 0; i != cv->pram[r].size(); i++) {
      int32_t o = O.pram[O.pram_base[r] + i];
      Cls k = o < 0 ? C_UNATTR : O.owners[o].cls;
      if(sizes) c.size[k]++;
      if(cv->pram[r][i]) c.set[k]++;
    }
  for(int s = 0; s != 32; s++)
    for(int b = 0; b != 40; b++) {
      int32_t o = O.oram[s * 64 + b];
      Cls k = o < 0 ? C_UNATTR : O.owners[o].cls;
      if(sizes) c.size[k]++;
      if((cv->oram[s] >> b) & 1) c.set[k]++;
    }
}

static int cmd_classes(int argc, char **argv) {
  CV *ref = CV::get_model(MODEL);
  Ownership *O = build_ownership(ref);
  Counts sz;
  count_cls(*O, ref, sz, true);
  printf("die %s cram %ux%u (rows 32..%u carried), pram %u bits, oram 32x40\n", ref->di.name, ref->di.cram_sx,
         ref->di.cram_sy, ref->di.cram_sy - 1, O->pram_base[32]);
  printf("ownership overlaps: cram %llu pram %llu oram %llu\n", (unsigned long long)O->overlaps[0],
         (unsigned long long)O->overlaps[1], (unsigned long long)O->overlaps[2]);
  for(auto &e : O->overlap_cls)
    printf("  overlap %s over %s: %llu\n", cls_name[e.first.second], cls_name[e.first.first], (unsigned long long)e.second);
  // Split each class by RAM for the size table.
  uint64_t by_ram[3][C_N] = {};
  for(uint32_t y = 32; y != ref->di.cram_sy; y++)
    for(uint32_t x = 0; x != ref->di.cram_sx; x++) {
      int32_t o = O->cram[y * ref->di.cram_sx + x];
      by_ram[0][o < 0 ? C_UNATTR : O->owners[o].cls]++;
    }
  for(uint32_t i = 0; i != O->pram_base[32]; i++)
    by_ram[1][O->pram[i] < 0 ? C_UNATTR : O->owners[O->pram[i]].cls]++;
  for(int s = 0; s != 32; s++)
    for(int b = 0; b != 40; b++) {
      int32_t o = O->oram[s * 64 + b];
      by_ram[2][o < 0 ? C_UNATTR : O->owners[o].cls]++;
    }
  printf("\n%-16s %12s %10s %8s %12s\n", "class", "cram", "pram", "oram", "total");
  for(int k = 0; k != C_N; k++)
    printf("%-16s %12llu %10llu %8llu %12llu\n", cls_name[k], (unsigned long long)by_ram[0][k],
           (unsigned long long)by_ram[1][k], (unsigned long long)by_ram[2][k], (unsigned long long)sz.size[k]);
  printf("\nset bits per file:\n%-50s", "file");
  for(int k = 0; k != C_N; k++)
    printf(" %14s", cls_name[k]);
  printf("\n");
  for(int i = 0; i != argc; i++) {
    CV *cv = load(argv[i]);
    Counts c;
    count_cls(*O, cv, c, false);
    printf("%-50s", argv[i]);
    for(int k = 0; k != C_N; k++)
      printf(" %14llu", (unsigned long long)c.set[k]);
    printf("\n");
    delete cv;
  }
  return 0;
}

// Diff two bitstreams. Prints one line per differing owner with its class.
// Classes a and b are summarised unless "all" is given; routing muxes whose
// destination is a periphery input are always listed.
static int cmd_diff(int argc, char **argv) {
  if(argc < 2)
    return 1;
  bool all = argc > 2 && !strcmp(argv[2], "all");
  CV *a = load(argv[0]);
  CV *b = load(argv[1]);
  Ownership *O = build_ownership(a);
  const auto &di = a->di;
  struct D {
    std::vector<std::string> bits;
  };
  std::map<int32_t, D> per_owner;  // owner -> differing bit list
  std::map<std::pair<int, int>, std::vector<std::string>> unattr_by_tile;
  uint64_t ndiff[C_N] = {}, nown[C_N] = {}, nperiph_rmux = 0;
  char buf[96];
  for(uint32_t y = 32; y != di.cram_sy; y++)
    for(uint32_t x = 0; x != di.cram_sx; x++) {
      uint32_t p = y * di.cram_sx + x;
      bool va = cram_bit(a, p), vb = cram_bit(b, p);
      if(va == vb)
        continue;
      int32_t o = O->cram[p];
      snprintf(buf, sizeof buf, "cram(%u,%u)=%d>%d", x, y, va, vb);
      if(o < 0) {
        ndiff[C_UNATTR]++;
        unattr_by_tile[cram_tile(a, x, y)].push_back(buf);
      } else {
        ndiff[O->owners[o].cls]++;
        per_owner[o].bits.push_back(buf);
      }
    }
  for(int r = 0; r != 32; r++)
    for(uint32_t i = 0; i != a->pram[r].size(); i++) {
      bool va = a->pram[r][i], vb = b->pram[r][i];
      if(va == vb)
        continue;
      int32_t o = O->pram[O->pram_base[r] + i];
      snprintf(buf, sizeof buf, "pram%d[%u]=%d>%d", r, i, va, vb);
      if(o < 0) {
        ndiff[C_UNATTR]++;
        unattr_by_tile[{-1, r}].push_back(buf);
      } else {
        ndiff[O->owners[o].cls]++;
        per_owner[o].bits.push_back(buf);
      }
    }
  for(int s = 0; s != 32; s++)
    for(int bit = 0; bit != 40; bit++) {
      bool va = (a->oram[s] >> bit) & 1, vb = (b->oram[s] >> bit) & 1;
      if(va == vb)
        continue;
      int32_t o = O->oram[s * 64 + bit];
      snprintf(buf, sizeof buf, "oram[%d][%d]=%d>%d", s, bit, va, vb);
      if(o < 0) {
        ndiff[C_UNATTR]++;
        unattr_by_tile[{-2, s}].push_back(buf);
      } else {
        ndiff[O->owners[o].cls]++;
        per_owner[o].bits.push_back(buf);
      }
    }
  for(auto &e : per_owner)
    nown[O->owners[e.first].cls]++;
  printf("A=%s\nB=%s\n", argv[0], argv[1]);
  for(int k = 0; k != C_N; k++)
    printf("class %-16s differing bits %10llu  owners %8llu\n", cls_name[k], (unsigned long long)ndiff[k],
           (unsigned long long)nown[k]);
  // Fabric logic: per block type summary.
  std::map<std::string, uint64_t> logic_bt;
  for(auto &e : per_owner) {
    const Owner &w = O->owners[e.first];
    if(w.cls == C_LOGIC)
      logic_bt[CV::block_type_names[w.bt]] += e.second.bits.size();
    if(w.kind == K_RMUX && w.periph_dest)
      nperiph_rmux++;
  }
  for(auto &e : logic_bt)
    printf("  a:logic %-8s %llu bits\n", e.first.c_str(), (unsigned long long)e.second);
  printf("  b:routing muxes with a periphery-block input as destination that differ: %llu\n",
         (unsigned long long)nperiph_rmux);

  auto src_str = [&](CV *cv, CV::rnode_t rn) -> std::string {
    const CV::rnode_base *r = cv->rnode_lookup(rn);
    if(!r)
      return "?";
    CV::rnode_t s = cv->rmux_get_source(*r);
    if(!s)
      return "none";
    std::string t = CV::rn2s(s);
    CV::pnode_t pn = cv->rnode_to_pnode(s);
    if(pn)
      t += "=" + CV::pn2s(pn);
    return t;
  };

  printf("\n# differing owners in classes c, d (and a, b with 'all'); routing muxes into periphery always\n");
  for(auto &e : per_owner) {
    const Owner &w = O->owners[e.first];
    bool show = all || w.cls == C_IO || w.cls == C_PERIPH || (w.kind == K_RMUX && w.periph_dest);
    if(!show)
      continue;
    printf("%-14s %s", cls_name[w.cls], owner_str(*O, e.first).c_str());
    if(w.kind == K_RMUX)
      printf("  src A=%s B=%s", src_str(a, w.rn).c_str(), src_str(b, w.rn).c_str());
    if(w.kind == K_BMUX || w.kind == K_OPT) {
      CV::bmux_setting_t sa, sb;
      if(w.kind == K_BMUX && a->bmux_get(w.bt, w.pos, w.mux, std::max(w.midx, 0), sa) && b->bmux_get(w.bt, w.pos, w.mux, std::max(w.midx, 0), sb)) {
        auto v = [](const CV::bmux_setting_t &s) -> std::string {
          switch(s.type) {
          case CV::MT_MUX: return CV::bmux_type_names[s.s];
          case CV::MT_NUM: return std::to_string(s.s);
          case CV::MT_BOOL: return s.s ? "1" : "0";
          default: {
            std::string r = "0x";
            char h[4];
            for(int i = int(s.r.size()) - 1; i >= 0; i--) {
              snprintf(h, sizeof h, "%02x", s.r[i]);
              r += h;
            }
            return r;
          }
          }
        };
        printf("  A=%s B=%s", v(sa).c_str(), v(sb).c_str());
      }
    }
    printf("  [");
    for(size_t i = 0; i != e.second.bits.size() && i < 8; i++)
      printf("%s%s", i ? " " : "", e.second.bits[i].c_str());
    if(e.second.bits.size() > 8)
      printf(" ... %zu bits", e.second.bits.size());
    printf("]\n");
  }
  {
    // Unattributed cram diffs grouped by the tile's blocks and the bit's offset inside the tile.
    std::map<std::string, uint64_t> g;
    for(auto &e : unattr_by_tile) {
      if(e.first.first < 0 || e.first.second < 0) {
        g[e.first.first == -1 ? "pram" + std::to_string(e.first.second) : "oram"] += e.second.size();
        continue;
      }
      std::string bels;
      for(auto bt : a->tile_bels[CV::xy2pos(e.first.first, e.first.second)])
        bels += std::string(bels.empty() ? "" : "+") + CV::block_type_names[bt];
      if(bels.empty())
        bels = "none";
      for(auto &s : e.second) {
        unsigned x, y;
        sscanf(s.c_str(), "cram(%u,%u)", &x, &y);
        char k[128];
        snprintf(k, sizeof k, "%s dx=%u dy=%u", bels.c_str(), x - di.x_to_bx[e.first.first], (y - 2) % 86);
        g[k]++;
      }
    }
    printf("\n# unattributed differing bits grouped by tile blocks and in-tile offset\n");
    for(auto &e : g)
      printf("e-group %-40s %llu\n", e.first.c_str(), (unsigned long long)e.second);
  }
  printf("\n# unattributed differing bits, by cram tile (x,y) / pram block (-1,r) / oram (-2,s)\n");
  for(auto &e : unattr_by_tile) {
    printf("e:unattributed tile(%d,%d) %zu bits", e.first.first, e.first.second, e.second.size());
    if(e.first.first >= 0 && e.first.second >= 0) {
      auto &bels = a->tile_bels[CV::xy2pos(e.first.first, e.first.second)];
      printf(" bels:");
      for(auto bt : bels)
        printf(" %s", CV::block_type_names[bt]);
    }
    printf("  [");
    for(size_t i = 0; i != e.second.size() && i < 8; i++)
      printf("%s%s", i ? " " : "", e.second[i].c_str());
    if(e.second.size() > 8)
      printf(" ...");
    printf("]\n");
  }
  return 0;
}

// Set bits that no owner covers.
static int cmd_unattr(int argc, char **argv) {
  CV *ref = CV::get_model(MODEL);
  Ownership *O = build_ownership(ref);
  const auto &di = ref->di;
  for(int i = 0; i != argc; i++) {
    CV *cv = load(argv[i]);
    std::map<std::pair<int, int>, std::vector<std::string>> t;
    uint64_t n = 0;
    char buf[64];
    for(uint32_t y = 32; y != di.cram_sy; y++)
      for(uint32_t x = 0; x != di.cram_sx; x++) {
        uint32_t p = y * di.cram_sx + x;
        if(O->cram[p] < 0 && cram_bit(cv, p)) {
          snprintf(buf, sizeof buf, "(%u,%u)", x, y);
          t[cram_tile(cv, x, y)].push_back(buf);
          n++;
        }
      }
    for(int r = 0; r != 32; r++)
      for(uint32_t j = 0; j != cv->pram[r].size(); j++)
        if(O->pram[O->pram_base[r] + j] < 0 && cv->pram[r][j]) {
          snprintf(buf, sizeof buf, "pram%d[%u]", r, j);
          t[{-1, r}].push_back(buf);
          n++;
        }
    for(int s = 0; s != 32; s++)
      for(int b = 0; b != 40; b++)
        if(O->oram[s * 64 + b] < 0 && ((cv->oram[s] >> b) & 1)) {
          snprintf(buf, sizeof buf, "oram[%d][%d]", s, b);
          t[{-2, s}].push_back(buf);
          n++;
        }
    printf("%s: %llu set unattributed bits\n", argv[i], (unsigned long long)n);
    for(auto &e : t) {
      printf("  tile(%d,%d) %zu", e.first.first, e.first.second, e.second.size());
      if(e.first.first >= 0 && e.first.second >= 0) {
        printf(" bels:");
        for(auto bt : cv->tile_bels[CV::xy2pos(e.first.first, e.first.second)])
          printf(" %s", CV::block_type_names[bt]);
      }
      printf(" [");
      for(size_t k = 0; k != e.second.size() && k < 6; k++)
        printf("%s%s", k ? " " : "", e.second[k].c_str());
      printf("%s]\n", e.second.size() > 6 ? " ..." : "");
    }
    delete cv;
  }
  return 0;
}

// Routing muxes whose destination is a periphery-block input. For each one
// that is not at its default in some file: the selected source and the block
// output that ultimately drives it (following the active mux chain), per file.
// "undriven:<wire>" means the chain ends at a wire nothing drives, i.e. the
// input carries no design signal.
static std::string trace_driver(CV *cv, CV::rnode_t rn) {
  std::set<CV::rnode_t> seen;
  for(int step = 0; step != 400; step++) {
    if(!seen.insert(rn).second)
      return "loop";
    CV::pnode_t pn = cv->rnode_to_pnode(rn);
    const CV::rnode_base *r = cv->rnode_lookup(rn);
    CV::rnode_t src = 0;
    if(r && r->pattern == 0xfe)
      src = CV::rnode_sources(r)[0];
    else if(r && r->pattern < 0xfe)
      src = cv->rmux_get_source(*r);
    if(!src) {
      if(pn)
        return CV::pn2s(pn);
      return "undriven:" + CV::rn2s(rn);
    }
    rn = src;
  }
  return "too-long";
}

static int cmd_portmux(int argc, char **argv) {
  std::vector<CV *> cvs;
  for(int i = 0; i != argc; i++)
    cvs.push_back(load(argv[i]));
  Ownership *O = build_ownership(cvs[0]);
  std::map<std::string, uint64_t> per;
  for(size_t oi = 0; oi != O->owners.size(); oi++) {
    const Owner &w = O->owners[oi];
    if(w.kind != K_RMUX || !w.periph_dest)
      continue;
    std::vector<std::string> src, drv;
    bool any = false;
    for(auto *cv : cvs) {
      const CV::rnode_base *r = cv->rnode_lookup(w.rn);
      CV::rnode_t s = r ? cv->rmux_get_source(*r) : 0;
      bool def = cv->rmux_is_default(w.rn);
      if(!def)
        any = true;
      src.push_back(def ? "default" : s ? CV::rn2s(s) : "none");
      drv.push_back(s ? trace_driver(cv, s) : "-");
    }
    if(!any)
      continue;
    bool same_src = std::all_of(src.begin(), src.end(), [&](const std::string &x) { return x == src[0]; });
    int undriven = 0;
    for(auto &d : drv)
      if(d == "-" || d.rfind("undriven", 0) == 0)
        undriven++;
    CV::pnode_t pn = O->cv->rnode_to_pnode(w.rn);
    std::string key = std::string(CV::block_type_names[w.bt]) + ":" + CV::port_type_names[CV::pn2pt(pn)] +
                      (same_src ? " same-src" : " diff-src") +
                      (undriven == 0 ? " driven-in-all" : undriven == int(cvs.size()) ? " undriven-in-all" : " undriven-in-some");
    per[key]++;
    printf("%s %s", same_src ? "same" : "DIFF", owner_str(*O, int32_t(oi)).c_str());
    if(const auto *pin = O->cv->pin_find_pnode(pn))
      printf(" pin=%s", pin->name);
    for(size_t i = 0; i != cvs.size(); i++)
      printf(" | %s <- %s", src[i].c_str(), drv[i].c_str());
    printf("\n");
  }
  for(auto &e : per)
    printf("# %-60s %llu\n", e.first.c_str(), (unsigned long long)e.second);
  return 0;
}

// Every periphery-block input whose block type name starts with <prefix>:
// per file, the selected source and its driver (or "undriven"), and the
// programmable inverter value if the input has one. Lists inputs that are not
// at their default (mux or inverter) in at least one file.
static int cmd_ports(int argc, char **argv) {
  if(argc < 2)
    return 1;
  std::string prefix = argv[0];
  std::vector<CV *> cvs;
  for(int i = 1; i != argc; i++)
    cvs.push_back(load(argv[i]));
  CV *c0 = cvs[0];
  // rnode -> inverter info index
  std::unordered_map<CV::rnode_t, uint32_t> inv;
  for(uint32_t i = 0; i != c0->dhead->count_inv; i++)
    inv[c0->inverter_infos[i].node] = i;
  std::set<CV::rnode_t> nodes;
  for(const CV::rnode_base *r = reinterpret_cast<const CV::rnode_base *>(c0->rnode_info);
      r != reinterpret_cast<const CV::rnode_base *>(c0->rnode_info_end); r = CV::rnode_next(r)) {
    CV::pnode_t pn = c0->rnode_to_pnode(r->node);
    if(!pn || fabric_bt(CV::pn2bt(pn)))
      continue;
    if(std::string(CV::block_type_names[CV::pn2bt(pn)]).rfind(prefix, 0) != 0)
      continue;
    if(r->pattern < 0xfe || inv.count(r->node))
      nodes.insert(r->node);
  }
  std::map<std::string, uint64_t> summ;
  for(auto rn : nodes) {
    const CV::rnode_base *rb = c0->rnode_lookup(rn);
    bool has_mux = rb && rb->pattern < 0xfe;
    bool has_inv = inv.count(rn);
    std::vector<std::string> col;
    bool any = false;
    for(auto *cv : cvs) {
      std::string t;
      if(has_mux) {
        bool def = cv->rmux_is_default(rn);
        CV::rnode_t s = cv->rmux_get_source(*cv->rnode_lookup(rn));
        if(!def) any = true;
        t = def ? "mux=default" : "mux=" + (s ? trace_driver(cv, s) : std::string("none"));
      } else
        t = "nomux";
      if(has_inv) {
        const auto &inf = cv->inverter_infos[inv[rn]];
        uint32_t pos = inf.pos_and_def & ~CV::inverter_info::DEF_MASK;
        bool v = cram_bit(cv, pos);
        int d = cv->inv_get_default(inf);
        if(v != (d == 1)) any = true;
        t += std::string(" inv=") + (v ? "1" : "0") + (v == (d == 1) ? "" : "*");
      }
      col.push_back(t);
    }
    if(!any)
      continue;
    bool same = std::all_of(col.begin(), col.end(), [&](const std::string &x) { return x == col[0]; });
    CV::pnode_t pn = c0->rnode_to_pnode(rn);
    printf("%s %s", same ? "same" : "DIFF", CV::pn2s(pn).c_str());
    for(auto &t : col)
      printf(" | %s", t.c_str());
    printf("\n");
    // summary key: block:port, and per-file state class
    std::string k = std::string(CV::block_type_names[CV::pn2bt(pn)]) + ":" + CV::port_type_names[CV::pn2pt(pn)] + (same ? " same" : " DIFF");
    summ[k]++;
  }
  for(auto &e : summ)
    printf("# %-50s %llu\n", e.first.c_str(), (unsigned long long)e.second);
  return 0;
}

// The shell image definition (see REPORT.md section 5). Membership is by block
// and pin identity, not by observed equality:
//   - GPIO per-pin muxes (span 4) of every pin whose use in the .pin file is
//     HPS_DDR3_* or an *_HPS reference pin; GPIO per-block muxes (span 1) of
//     every block holding such a pin
//   - every block mux of DQS16 groups holding such a pin (a DQS16 at (89,y)
//     serves the GPIO blocks y-2..y+1); DLL(89,81); TERM(89,34);
//     SERPAR(89,42), SERPAR(89,69); LVL(17,0), LVL(17,81)
//   - the programmable inverter (and routing mux, if any) of every HPS input
//     that the soc_system configuration ties to a constant: HPS_FPGA2SDRAM
//     CFG_* ports, all HPS_BOOT and HPS_DBG_APB inputs
struct ShellPins {
  std::set<std::pair<CV::pos_t, int>> ddr;  // (GPIO pos, pad index)
  std::set<CV::pos_t> ddr_blocks;
  std::set<std::pair<CV::pos_t, int>> other_used; // other used pins in DDR blocks
};
static ShellPins *g_pins = nullptr;

static void load_pins(CV *cv, const char *path) {
  g_pins = new ShellPins;
  std::ifstream f(path);
  std::string line;
  std::map<std::string, std::string> use;
  while(std::getline(f, line)) {
    std::vector<std::string> fl;
    size_t st = 0;
    for(;;) {
      size_t e = line.find(':', st);
      std::string t = line.substr(st, e == std::string::npos ? std::string::npos : e - st);
      t.erase(0, t.find_first_not_of(' '));
      t.erase(t.find_last_not_of(' ') + 1);
      fl.push_back(t);
      if(e == std::string::npos) break;
      st = e + 1;
    }
    if(fl.size() > 2 && !fl[1].empty() && isalpha(fl[1][0]) && isdigit(fl[1].back()))
      use[fl[1]] = fl[0];
  }
  for(uint32_t i = 0; i != cv->di.ioblocks_count; i++) {
    const auto &io = cv->di.ioblocks[i];
    if(io.btype != CV::GPIO)
      continue;
    for(int k = 0; k != 4; k++) {
      const auto *pin = cv->pin_find_pos(io.pos, k);
      if(!pin)
        continue;
      auto it = use.find(pin->name);
      if(it == use.end())
        continue;
      const std::string &u = it->second;
      bool ddr = u.rfind("HPS_DDR3", 0) == 0 || (u.size() > 4 && u.compare(u.size() - 4, 4, "_HPS") == 0);
      if(ddr) {
        g_pins->ddr.insert({io.pos, k});
        g_pins->ddr_blocks.insert(io.pos);
      }
    }
  }
  for(auto p : g_pins->ddr_blocks)
    for(int k = 0; k != 4; k++) {
      const auto *pin = cv->pin_find_pos(p, k);
      if(!pin || g_pins->ddr.count({p, k}))
        continue;
      auto it = use.find(pin->name);
      if(it != use.end() && it->second.rfind("RESERVED", 0) != 0 && it->second.rfind("GND", 0) != 0)
        g_pins->other_used.insert({p, k});
    }
}

static bool in_shell(const Ownership &O, const Owner &w) {
  auto x = CV::pos2x(w.pos), y = CV::pos2y(w.pos);
  if(w.kind == K_BMUX) {
    switch(w.bt) {
    case CV::GPIO:
      if(w.midx >= 0)
        return g_pins->ddr.count({w.pos, w.midx});
      return g_pins->ddr_blocks.count(w.pos);
    case CV::DQS16:
      for(int dy = -2; dy <= 1; dy++)
        if(g_pins->ddr_blocks.count(CV::xy2pos(x, y + dy)))
          return true;
      return false;
    case CV::DLL: return x == 89 && y == 81;
    case CV::TERM: return x == 89 && y == 34;
    case CV::SERPAR: return x == 89 && (y == 42 || y == 69);
    case CV::LVL: return x == 17 && (y == 0 || y == 81);
    default: return false;
    }
  }
  if(w.kind == K_INV || w.kind == K_RMUX) {
    CV::pnode_t pn = O.cv->rnode_to_pnode(w.rn);
    if(!pn)
      return false;
    auto bt = CV::pn2bt(pn);
    std::string port = CV::port_type_names[CV::pn2pt(pn)];
    if(bt == CV::HPS_BOOT || bt == CV::HPS_DBG_APB)
      return true;
    if(bt == CV::HPS_FPGA2SDRAM && port.rfind("CFG_", 0) == 0)
      return true;
  }
  return false;
}

// shellbits shell <list-out|-> <shell.pin> <rbf>...: size of the shell set, per-file
// differences inside it (relative to the first file), and every periphery
// owner outside it (classes c, d, inverters, routing muxes into periphery
// inputs) that differs between any two of the files.
static int cmd_shell(int argc, char **argv) {
  if(argc < 3)
    return 1;
  std::vector<CV *> cvs;
  for(int i = 2; i != argc; i++)
    cvs.push_back(load(argv[i]));
  Ownership *O = build_ownership(cvs[0]);
  const auto &di = cvs[0]->di;
  load_pins(cvs[0], argv[1]);
  printf("DDR pins from %s: %zu in %zu GPIO blocks; other used pins sharing those blocks: %zu\n", argv[1],
         g_pins->ddr.size(), g_pins->ddr_blocks.size(), g_pins->other_used.size());
  for(auto &e : g_pins->other_used)
    printf("  shared block GPIO(%u,%u) pad %d pin %s\n", CV::pos2x(e.first), CV::pos2y(e.first), e.second,
           cvs[0]->pin_find_pos(e.first, e.second)->name);
  std::vector<char> owner_in(O->owners.size());
  for(size_t i = 0; i != O->owners.size(); i++)
    owner_in[i] = in_shell(*O, O->owners[i]);
  // Bits per owner, with a reader per file.
  struct BitRef { int ram; uint32_t a, b; };
  std::vector<std::vector<BitRef>> bits(O->owners.size());
  for(uint32_t y = 32; y != di.cram_sy; y++)
    for(uint32_t x = 0; x != di.cram_sx; x++) {
      int32_t o = O->cram[y * di.cram_sx + x];
      if(o >= 0) bits[o].push_back({0, x, y});
    }
  for(int r = 0; r != 32; r++)
    for(uint32_t i = 0; i != cvs[0]->pram[r].size(); i++) {
      int32_t o = O->pram[O->pram_base[r] + i];
      if(o >= 0) bits[o].push_back({1, uint32_t(r), i});
    }
  for(int s = 0; s != 32; s++)
    for(int b = 0; b != 40; b++) {
      int32_t o = O->oram[s * 64 + b];
      if(o >= 0) bits[o].push_back({2, uint32_t(s), uint32_t(b)});
    }
  auto val = [&](CV *cv, const BitRef &r) -> bool {
    if(r.ram == 0) return cram_bit(cv, r.b * di.cram_sx + r.a);
    if(r.ram == 1) return cv->pram[r.a][r.b];
    return (cv->oram[r.a] >> r.b) & 1;
  };
  FILE *lf = strcmp(argv[0], "-") ? fopen(argv[0], "w") : nullptr;
  uint64_t nbits[3] = {}, nown = 0, ndiff_in = 0;
  std::map<std::string, uint64_t> per_block;
  for(size_t i = 0; i != O->owners.size(); i++) {
    if(!owner_in[i])
      continue;
    nown++;
    const Owner &w = O->owners[i];
    std::string blk = w.kind == K_BMUX ? std::string(CV::block_type_names[w.bt]) + "(" + std::to_string(CV::pos2x(w.pos)) + "," + std::to_string(CV::pos2y(w.pos)) + ")"
                                       : std::string(w.kind == K_INV ? "INV " : "RMUX ") + CV::block_type_names[CV::pn2bt(O->cv->rnode_to_pnode(w.rn))];
    per_block[blk] += bits[i].size();
    for(auto &r : bits[i]) {
      nbits[r.ram]++;
      if(lf) {
        if(r.ram == 0) fprintf(lf, "cram %u %u", r.a, r.b);
        else if(r.ram == 1) fprintf(lf, "pram %u %u", r.a, r.b);
        else fprintf(lf, "oram %u %u", r.a, r.b);
        fprintf(lf, " %d %s\n", int(val(cvs[0], r)), owner_str(*O, int32_t(i)).c_str());
      }
      for(size_t f = 1; f != cvs.size(); f++)
        if(val(cvs[f], r) != val(cvs[0], r)) {
          ndiff_in++;
          printf("SHELL-DIFF %s file %zu %s\n", owner_str(*O, int32_t(i)).c_str(), f, r.ram == 0 ? "cram" : r.ram == 1 ? "pram" : "oram");
        }
    }
  }
  if(lf)
    fclose(lf);
  printf("shell set: %llu owners, %llu cram + %llu pram + %llu oram bits; differing bits across files: %llu\n",
         (unsigned long long)nown, (unsigned long long)nbits[0], (unsigned long long)nbits[1], (unsigned long long)nbits[2],
         (unsigned long long)ndiff_in);
  for(auto &e : per_block) {
    printf("  shell %-28s %6llu bits", e.first.c_str(), (unsigned long long)e.second);
    unsigned bx, by;
    if(sscanf(e.first.c_str(), "GPIO(%u,%u)", &bx, &by) == 2) {
      printf("  pins:");
      for(int k = 0; k != 4; k++)
        if(const auto *pin = cvs[0]->pin_find_pos(CV::xy2pos(bx, by), k))
          printf(" %s", pin->name);
    }
    printf("\n");
  }
  // Outside the shell: periphery owners that differ between any two files.
  std::map<std::string, uint64_t> outside;
  printf("\n# periphery owners outside the shell that differ between files (value per file)\n");
  for(size_t i = 0; i != O->owners.size(); i++) {
    if(owner_in[i])
      continue;
    const Owner &w = O->owners[i];
    bool periph = w.cls == C_IO || w.cls == C_PERIPH || (w.kind == K_RMUX && w.periph_dest);
    if(!periph)
      continue;
    std::vector<std::string> v;
    bool diff = false;
    for(auto *cv : cvs) {
      std::string s;
      for(auto &r : bits[i])
        s += val(cv, r) ? '1' : '0';
      if(!v.empty() && s != v[0])
        diff = true;
      v.push_back(s);
    }
    if(!diff)
      continue;
    std::string key;
    if(w.kind == K_RMUX || w.kind == K_INV) {
      CV::pnode_t pn = O->cv->rnode_to_pnode(w.rn);
      key = std::string(w.kind == K_RMUX ? "RMUX into " : "INV on ") + (pn ? std::string(CV::block_type_names[CV::pn2bt(pn)]) + ":" + CV::port_type_names[CV::pn2pt(pn)] : "?");
    } else if(w.kind == K_OPT)
      key = owner_str(*O, int32_t(i));
    else
      key = std::string(CV::block_type_names[w.bt]) + "(" + std::to_string(CV::pos2x(w.pos)) + "," + std::to_string(CV::pos2y(w.pos)) + ")";
    outside[key]++;
    printf("OUT %s", owner_str(*O, int32_t(i)).c_str());
    for(auto &s : v)
      printf(" | %s", s.size() > 24 ? (s.substr(0, 24) + "..").c_str() : s.c_str());
    printf("\n");
  }
  printf("\n# summary of differing periphery owners outside the shell\n");
  for(auto &e : outside)
    printf("OUTSUM %-48s %llu\n", e.first.c_str(), (unsigned long long)e.second);
  return 0;
}

// Option RAM: every named option and the raw strips, one column per file.
static int cmd_opts(int argc, char **argv) {
  std::vector<CV *> cvs;
  for(int i = 0; i != argc; i++)
    cvs.push_back(load(argv[i]));
  auto o0 = cvs[0]->opt_get();
  for(size_t k = 0; k != o0.size(); k++) {
    printf("%-28s", CV::bmux_type_names[o0[k].mux]);
    for(auto *cv : cvs) {
      auto o = cv->opt_get()[k];
      std::string v;
      switch(o.type) {
      case CV::MT_MUX: v = CV::bmux_type_names[o.s]; break;
      case CV::MT_NUM: v = std::to_string(o.s); break;
      case CV::MT_BOOL: v = o.s ? "1" : "0"; break;
      default: {
        char h[4];
        v = "0x";
        for(int i = int(o.r.size()) - 1; i >= 0; i--) { snprintf(h, sizeof h, "%02x", o.r[i]); v += h; }
      }
      }
      printf(" %-14s", v.c_str());
    }
    printf("\n");
  }
  for(int st = 0; st != 32; st++) {
    printf("oram[%2d]                    ", st);
    for(auto *cv : cvs)
      printf(" %010llx    ", (unsigned long long)cv->oram[st]);
    printf("\n");
  }
  return 0;
}

// Split a .rbf into header (option frame + peripheral frames), the framed
// configuration array (decompressed if needed) and the trailer, the way
// CycloneV::rbf_load reads it.
struct Raw {
  std::vector<uint8_t> head, framed, tail;
  bool compressed;
  uint32_t frame_bytes, frames;
};

static Raw split_raw(CV *cv, const std::vector<uint8_t> &data) {
  const auto &di = cv->di;
  Raw r;
  uint32_t mpram = cv->max_pram_block_size();
  uint32_t pram_frame_bytes = (di.frame_size + 2) * 4;
  uint32_t oram_frame_bytes = pram_frame_bytes + 104;
  uint32_t pram_blocks = (mpram + di.frame_size - 1) / di.frame_size;
  uint32_t hsz = oram_frame_bytes + pram_frame_bytes * pram_blocks;
  r.head.assign(data.begin(), data.begin() + hsz);
  uint32_t padding = (64 - (di.cram_sy & 63)) ^ 32;
  r.frame_bytes = (di.cram_sy + 256 + padding) / 8;
  r.frames = di.cram_sx;
  uint32_t framed_bytes = di.cram_sx * r.frame_bytes;
  CV::opt_setting_t comp;
  cv->opt_get(CV::COMPRESSION_DIS, comp);
  r.compressed = !comp.s;
  if(r.compressed) {
    r.framed.assign(framed_bytes, 0);
    const uint8_t *c = data.data() + hsz;
    bool high = false;
    auto rd = [&]() -> uint8_t { if(high) { high = false; return *c++ >> 4; } else { high = true; return *c & 0xf; } };
    uint8_t *u = r.framed.data();
    while(u < r.framed.data() + framed_bytes) {
      uint8_t key = rd(), v;
      v = key & 1 ? rd() : 0;
      v |= key & 2 ? rd() << 4 : 0;
      *u++ = v;
      v = key & 4 ? rd() : 0;
      v |= key & 8 ? rd() << 4 : 0;
      *u++ = v;
    }
    if(high)
      c++;
    r.tail.assign(c, data.data() + data.size());
  } else {
    r.framed.assign(data.begin() + hsz, data.begin() + hsz + framed_bytes);
    r.tail.assign(data.begin() + hsz + framed_bytes, data.end());
  }
  return r;
}

// What a load + save does not reproduce: header bytes, frame bits (mapped to
// cram x,y or frame trailer/CRC), trailer bytes.
static int cmd_rawlost(int argc, char **argv) {
  for(int i = 0; i != argc; i++) {
    auto in = load_file(argv[i]);
    CV *cv = CV::get_model(MODEL);
    cv->rbf_load(in.data(), in.size());
    std::vector<uint8_t> out;
    cv->rbf_save(out);
    Raw a = split_raw(cv, in), b = split_raw(cv, out);
    const auto &di = cv->di;
    size_t hd = 0;
    for(size_t j = 0; j != a.head.size(); j++)
      hd += a.head[j] != b.head[j];
    printf("%s: compressed %d; header %zu bytes, %zu differ; trailer %zu/%zu bytes, %s\n", argv[i], a.compressed,
           a.head.size(), hd, a.tail.size(), b.tail.size(), a.tail == b.tail ? "same" : "differ");
    if(hd) {
      printf("  header differing bytes:");
      int n = 0;
      for(size_t j = 0; j != a.head.size(); j++)
        if(a.head[j] != b.head[j] && n++ < 16)
          printf(" 0x%zx:%02x>%02x", j, a.head[j], b.head[j]);
      printf("\n");
    }
    uint32_t padding = (64 - (di.cram_sy & 63)) ^ 32;
    int32_t offset = padding - 32;
    uint32_t cram_frame_bits = di.frame_size - 7;
    std::map<std::string, uint64_t> where;
    std::map<uint32_t, uint64_t> ys;
    uint32_t xmin = UINT32_MAX, xmax = 0;
    uint64_t setin = 0;
    for(uint32_t x = 0; x != a.frames; x++)
      for(uint32_t pos = 0; pos != a.frame_bytes * 8; pos++) {
        bool va = (a.framed[x * a.frame_bytes + (pos >> 3)] >> (pos & 7)) & 1;
        bool vb = (b.framed[x * b.frame_bytes + (pos >> 3)] >> (pos & 7)) & 1;
        if(va == vb)
          continue;
        setin += va;
        std::string w;
        if(pos < 224)
          w = "frame bits 0..223 (frame header)";
        else if(pos >= a.frame_bytes * 8 - 64)
          w = pos >= a.frame_bytes * 8 - 16 ? "frame crc16" : "frame edcrc/trailer";
        else {
          uint32_t ya = (pos - 224) / 32, yb = 31 ^ ((pos - 224) % 32);
          int64_t y = int64_t(yb) * cram_frame_bits + ya - offset;
          if(y < 32)
            w = "cram rows < 32 (not loaded by Mistral)";
          else if(y >= di.cram_sy)
            w = "cram rows >= cram_sy (padding)";
          else
            w = "cram rows 32..cram_sy-1";
          ys[uint32_t(y)]++;
        }
        where[w]++;
        xmin = std::min(xmin, x);
        xmax = std::max(xmax, x);
      }
    for(auto &e : where)
      printf("  %-44s %llu bits\n", e.first.c_str(), (unsigned long long)e.second);
    {
      // EDCRC word: bytes frame_bytes-8 .. -5.
      uint64_t fz = 0, mz = 0, both = 0, nd = 0;
      std::vector<uint32_t> fx;
      for(uint32_t x = 0; x != a.frames; x++) {
        uint32_t ea, eb;
        memcpy(&ea, &a.framed[x * a.frame_bytes + a.frame_bytes - 8], 4);
        memcpy(&eb, &b.framed[x * b.frame_bytes + b.frame_bytes - 8], 4);
        if(ea == eb)
          continue;
        nd++;
        fx.push_back(x);
        if(!ea) fz++; else if(!eb) mz++; else both++;
      }
      if(nd) {
        printf("  edcrc differs in %llu frames: file 0 / rewrite nonzero %llu, file nonzero / rewrite 0 %llu, both nonzero %llu\n  frames:",
               (unsigned long long)nd, (unsigned long long)fz, (unsigned long long)mz, (unsigned long long)both);
        // print as ranges
        for(size_t k = 0; k < fx.size();) {
          size_t e = k;
          while(e + 1 < fx.size() && fx[e + 1] == fx[e] + 1) e++;
          printf(" %u-%u", fx[k], fx[e]);
          k = e + 1;
        }
        printf("\n");
      }
    }
    if(!where.empty()) {
      printf("  frames x %u..%u; %llu of the lost bits are 1 in the file\n  rows:", xmin, xmax, (unsigned long long)setin);
      int n = 0;
      for(auto &e : ys)
        if(n++ < 40)
          printf(" %u:%llu", e.first, (unsigned long long)e.second);
      printf("\n");
    }
    delete cv;
  }
  return 0;
}

// MLAB tiles: joint counts of an unknown in-tile bit (dx,dy) and the MLAB's
// RAM_DIS setting (clear = the MLAB is used as memory).
static int cmd_mlabbit(int argc, char **argv) {
  if(argc < 3)
    return 1;
  unsigned dx = atoi(argv[0]), dy = atoi(argv[1]);
  for(int i = 2; i != argc; i++) {
    CV *cv = load(argv[i]);
    std::map<std::pair<int, int>, int> n;
    for(auto p : cv->mlab_pos) {
      uint32_t bit = cv->pos2bit(p) + dy * cv->di.cram_sx + dx;
      CV::bmux_setting_t s;
      s.s = 2;
      cv->bmux_get(CV::MLAB, p, CV::RAM_DIS, 0, s);
      n[{cram_bit(cv, bit), int(s.s)}]++;
    }
    printf("%s: MLAB tiles by (bit %u.%u, RAM_DIS):", argv[i], dx, dy);
    for(auto &e : n)
      printf(" (%d,%d)=%d", e.first.first, e.first.second, e.second);
    printf("\n");
    delete cv;
  }
  return 0;
}

int main(int argc, char **argv) {
  if(argc < 3) {
    fprintf(stderr, "usage: shellbits roundtrip|rawlost|classes|diff|unattr|portmux|ports|shell|opts|mlabbit ... (see source header)\n");
    return 1;
  }
  std::string c = argv[1];
  if(c == "roundtrip") return cmd_roundtrip(argc - 2, argv + 2);
  if(c == "classes") return cmd_classes(argc - 2, argv + 2);
  if(c == "diff") return cmd_diff(argc - 2, argv + 2);
  if(c == "unattr") return cmd_unattr(argc - 2, argv + 2);
  if(c == "portmux") return cmd_portmux(argc - 2, argv + 2);
  if(c == "rawlost") return cmd_rawlost(argc - 2, argv + 2);
  if(c == "mlabbit") return cmd_mlabbit(argc - 2, argv + 2);
  if(c == "ports") return cmd_ports(argc - 2, argv + 2);
  if(c == "shell") return cmd_shell(argc - 2, argv + 2);
  if(c == "opts") return cmd_opts(argc - 2, argv + 2);
  fprintf(stderr, "unknown command %s\n", c.c_str());
  return 1;
}
