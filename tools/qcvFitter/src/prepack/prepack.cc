// Prepack: see prepack.h and docs/alm.md. Every decision is checked with the
// ALM legality model (alm::check_alm), so prepack never writes an ALM the
// model rejects. Order of work, all in netlist cell order (deterministic):
//   1. inverters: fold MISTRAL_NOT into the LUT masks / adder LUTs / control
//      polarities of their sinks, or into the driving LUT when the NOT only
//      feeds one register's D; otherwise keep it as a 1-input LUT
//   2. carry chains: CI = 0 heads, CO -> CI, two adder bits per ALM;
//      registers fed by a sum go into the sum's half
//   3. LUTs with the registers they feed; 6-input LUTs take a whole ALM
//   4. LUT pairs by shared inputs and connectivity, then (dense) any legal pair
//   5. lone registers into free register slots via the E/F pin path:
//      ALMs that already carry their D, the ALM driving D, then (dense) ALMs
//      with the same control set
//   6. the rest into register-only ALMs (route-through LUT + pin path)
//   7. MLAB groups, blocks
#include "prepack/prepack.h"
#include "flow/padpack.h"
#include "blocks/dsp/dsp.h"

#include "alm/packreq.h"
#include "blocks/m10k/m10k.h"
#include "blocks/hps/hps_netlist.h"
#include "blocks/mlab/mlab_legal.h"
#include "blocks/hps/hps_hooks.h"
#include "device/device.h"
#include "util/text.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <unordered_map>

namespace qcv {

using namespace alm;

namespace {

// ---------------------------------------------------------------- mask algebra (n variables)

uint64_t m_cof(uint64_t m, int n, int i, int v) {
  uint64_t r = 0;
  for (int j = 0; j < (1 << n); j++) {
    int k = (j & ~(1 << i)) | (v << i);
    r |= (m >> k & 1) << j;
  }
  return r;
}
uint64_t m_flip(uint64_t m, int n, int i) {
  uint64_t r = 0;
  for (int j = 0; j < (1 << n); j++)
    r |= (m >> (j ^ (1 << i)) & 1) << j;
  return r;
}
uint64_t m_merge(uint64_t m, int n, int i, int j) { // var i := var j
  uint64_t r = 0;
  for (int k = 0; k < (1 << n); k++) {
    int idx = (k & ~(1 << i)) | ((k >> j & 1) << i);
    r |= (m >> idx & 1) << k;
  }
  return r;
}
uint64_t m_not(uint64_t m, int n) { return n >= 6 ? ~m : ~m & ((uint64_t(1) << (1 << n)) - 1); }

// Removes inputs that are -1 or irrelevant.
void m_compact(uint64_t &m, std::vector<int32_t> &in) {
  int n = int(in.size());
  uint32_t sup = lut_support(m, n);
  std::vector<int> keep;
  for (int i = 0; i < n; i++)
    if (in[i] >= 0 && (sup >> i & 1))
      keep.push_back(i);
  int k = int(keep.size());
  uint64_t r = 0;
  for (int j = 0; j < (1 << k); j++) {
    int idx = 0;
    for (int b = 0; b < k; b++)
      idx |= (j >> b & 1) << keep[b];
    r |= (m >> idx & 1) << j;
  }
  std::vector<int32_t> ni;
  for (int i : keep)
    ni.push_back(in[i]);
  m = r;
  in = ni;
}

const char *const lut_pins[6] = {"A", "B", "C", "D", "E", "F"};
const char *const arith_pins[5] = {"A", "B", "C", "D0", "D1"};

bool is_alut(CellKind k) {
  return k == CellKind::ALUT2 || k == CellKind::ALUT3 || k == CellKind::ALUT4 || k == CellKind::ALUT5 ||
         k == CellKind::ALUT6;
}

using CtlKey = std::array<int32_t, 10>;

struct Packer {
  const Netlist &nl;
  const PrepackOptions &opt;
  PrepackStats &st;
  NetCtx ctx;
  std::vector<ProtoHalf> fn;          // per cell: folded function (LUT kinds and adders), cell = -1 if none
  std::vector<uint8_t> pushed;        // per cell (LUT): output inverted, out = NOT's output
  std::vector<int32_t> pushed_by;     // per LUT cell: the NOT folded on its output side
  std::vector<int32_t> alm_of;        // per cell: ALM index
  std::vector<uint8_t> ff_done;       // per cell (FF): placed
  std::vector<uint8_t> hps_not;       // per cell: soc_system port inverter (F2c, blocks/hps/hps_netlist.h)
  std::unordered_map<int32_t, std::vector<uint32_t>> ffs_by_d; // net -> FFs with that DATAIN
  std::vector<ProtoAlm> alms;
  std::vector<uint8_t> alm_arith;
  std::vector<std::vector<int>> chains; // ALM indices

  Packer(const Netlist &n, const PrepackOptions &o, PrepackStats &s) : nl(n), opt(o), st(s), ctx(n) {}

  bool legal(const ProtoAlm &p) {
    AlmReq q = make_req(ctx, p);
    AlmResult r;
    return check_alm(q, r);
  }

  int32_t pin(uint32_t c, const char *p) const { return nl.pin_net(c, p); }
  std::string port_of(uint32_t pinidx) const { return nl.port_names[nl.pins[pinidx].port]; }

  // ---- 1. inverters
  void fold_inverters() {
    size_t nc = nl.cells.size();
    pushed.assign(nc, 0);
    pushed_by.assign(nc, -1);
    for (uint32_t c = 0; c < nc; c++) {
      if (nl.cells[c].kind != CellKind::NOT)
        continue;
      st.not_total++;
      if (!hps_not.empty() && hps_not[c]) {
        ctx.absorbed[c] = 1; // part of the soc_system block: no LUT, and not resolved through (its output is routed)
        continue;
      }
      int32_t y = pin(c, "Q"), x = pin(c, "A");
      if (y < 0)
        continue;
      const qcv::Net &Y = nl.nets[y];
      bool all = Y.sink_end > Y.sink_begin && !ctx.to_port[y];
      int ff_d = 0, other = 0;
      for (uint32_t s = Y.sink_begin; s < Y.sink_end; s++) {
        uint32_t p = nl.sinks[s];
        const Cell &S = nl.cells[nl.pins[p].cell];
        std::string port = port_of(p);
        bool fold = false;
        if (is_alut(S.kind))
          fold = port.size() == 1 && port[0] >= 'A' && port[0] <= 'F';
        else if (S.kind == CellKind::ALUT_ARITH)
          fold = port == "A" || port == "B" || port == "C" || port == "D0" || port == "D1";
        else if (S.kind == CellKind::FF)
          fold = port == "CLK" || port == "ENA" || port == "ACLR" || port == "SCLR" || port == "SLOAD";
        if (!fold) {
          all = false;
          if (S.kind == CellKind::FF && port == "DATAIN")
            ff_d++;
          else
            other++;
        }
      }
      if (all) {
        ctx.absorb_not(c);
        st.not_sink++;
        continue;
      }
      // Output side: x from a LUT whose only sink is this NOT, y feeding one register's D.
      if (ff_d == 1 && other == 0 && !ctx.to_port[y] && x >= NET_FIRST_REAL && !ctx.to_port[x]) {
        int32_t L = ctx.driver_cell[x];
        const qcv::Net &X = nl.nets[x];
        if (L >= 0 && is_alut(nl.cells[L].kind) && X.sink_end - X.sink_begin == 1) {
          pushed[L] = 1;
          pushed_by[L] = int32_t(c);
          ctx.absorbed[c] = 1; // absorbed, but y stays a real net (not_in untouched)
          st.not_out++;
          continue;
        }
      }
      st.not_kept++;
    }
  }

  // ---- folded functions
  void build_functions() {
    size_t nc = nl.cells.size();
    fn.assign(nc, ProtoHalf());
    for (uint32_t c = 0; c < nc; c++) {
      const Cell &C = nl.cells[c];
      ProtoHalf &H = fn[c];
      if (is_alut(C.kind) || (C.kind == CellKind::NOT && !ctx.absorbed[c])) {
        int n = C.kind == CellKind::NOT ? 1 : int(C.kind) - int(CellKind::ALUT2) + 2;
        uint64_t m = C.kind == CellKind::NOT ? 1 : nl.lut_mask(c);
        if (n < 6)
          m &= (uint64_t(1) << (1 << n)) - 1;
        std::vector<int32_t> in(n);
        for (int i = 0; i < n; i++) {
          bool inv = false;
          int32_t net = ctx.resolve(pin(c, lut_pins[i]), inv);
          if (inv)
            m = m_flip(m, n, i);
          if (net < NET_FIRST_REAL) {
            m = m_cof(m, n, i, net == NET_CONST1);
            net = -1;
          }
          in[i] = net;
        }
        for (int i = 0; i < n; i++)
          for (int j = i + 1; j < n; j++)
            if (in[j] >= 0 && in[j] == in[i]) {
              m = m_merge(m, n, j, i);
              in[j] = -1;
            }
        if (pushed[c])
          m = m_not(m, n);
        m_compact(m, in);
        H.cell = int32_t(c);
        H.mask = m;
        H.in = in;
        H.out = pushed[c] ? pin(uint32_t(pushed_by[c]), "Q") : pin(c, "Q");
      } else if (C.kind == CellKind::ALUT_ARITH) {
        uint64_t l0 = nl.param_bits(c, "LUT0") & 0xffff, l1 = nl.param_bits(c, "LUT1") & 0xffff;
        std::vector<int32_t> in(5);
        for (int i = 0; i < 5; i++) {
          bool inv = false;
          int32_t net = ctx.resolve(pin(c, arith_pins[i]), inv);
          bool in0 = i != 4, in1 = i != 3;
          int var = i < 3 ? i : 3;
          if (inv) {
            if (in0)
              l0 = m_flip(l0, 4, var);
            if (in1)
              l1 = m_flip(l1, 4, var);
          }
          if (net < NET_FIRST_REAL) {
            if (in0)
              l0 = m_cof(l0, 4, var, net == NET_CONST1);
            if (in1)
              l1 = m_cof(l1, 4, var, net == NET_CONST1);
            net = -1;
          }
          in[i] = net;
        }
        H.cell = int32_t(c);
        H.mask = l0 | l1 << 16;
        H.in = in;
        H.out = pin(c, "SO");
      }
    }
  }

  void index_ffs() {
    ff_done.assign(nl.cells.size(), 0);
    for (uint32_t c = 0; c < nl.cells.size(); c++)
      if (nl.cells[c].kind == CellKind::FF) {
        st.regs++;
        int32_t d = pin(c, "DATAIN");
        if (d >= NET_FIRST_REAL)
          ffs_by_d[d].push_back(c);
      }
  }

  int add_alm(const ProtoAlm &p, bool arith) {
    int idx = int(alms.size());
    alms.push_back(p);
    alm_arith.push_back(arith);
    for (int h = 0; h < 2; h++)
      if (p.h[h].cell >= 0)
        alm_of[p.h[h].cell] = idx;
    for (int i = 0; i < 4; i++)
      if (p.ff[i] >= 0) {
        alm_of[p.ff[i]] = idx;
        ff_done[p.ff[i]] = 1;
      }
    return idx;
  }

  // Carry chains sit in fixed LAB windows (ALMs 10k..10k+9 of the chain when
  // the head is at ALM 0), so registers added to a chain ALM must keep that
  // window LAB-legal, not only the ALM (K3: chains with two sync clears in
  // one window could not be placed). chain_of/chain_idx: per ALM.
  std::vector<int32_t> chain_of, chain_idx;
  // `base`: p before the register being added. A chain's window may exceed
  // the LAB input limit with its adders alone (two variable operands per bit:
  // the 22-bit curl sums of 8703173 have 39-41 inputs per 10 ALMs against
  // build's 36), and then no register could join it, not even one fed by
  // its own adder, which adds no input (T1: the curl's last two registers
  // landed 1-3 rows away on every failing path). With a base, the register
  // may join if the window stays legal with the limit raised to the
  // window's input count without it, i.e. it adds no external input.
  bool window_ok(const std::vector<int> &ch, size_t k, const ProtoAlm &p, const ProtoAlm *base = nullptr) {
    auto fill = [&](const ProtoAlm &q, LabState &lab) {
      size_t w0 = k / 10 * 10;
      for (size_t j = w0; j < std::min(ch.size(), w0 + 10); j++) {
        AlmResult r;
        if (!check_alm(make_req(ctx, j == k ? q : alms[ch[j]]), r))
          return false;
        lab.add(r.sum);
      }
      if (k >= ch.size()) { // q is being appended
        AlmResult r;
        if (!check_alm(make_req(ctx, q), r))
          return false;
        lab.add(r.sum);
      }
      return true;
    };
    LabState lab(false);
    if (!fill(p, lab))
      return false;
    if (lab.legal() || !base)
      return lab.legal();
    LabState lab0(false);
    if (!fill(*base, lab0))
      return false;
    LabLimits lim;
    if (lab0.ext_inputs() <= lim.ext_inputs)
      return false; // the window was within the limit: the register breaks it
    lim.ext_inputs = lab0.ext_inputs();
    LabState lab2(false, lim);
    return fill(p, lab2) && lab2.legal();
  }
  bool chain_window_ok(int ai, const ProtoAlm &p) {
    if (ai < 0 || ai >= int(chain_of.size()) || chain_of[ai] < 0)
      return true;
    return window_ok(chains[chain_of[ai]], size_t(chain_idx[ai]), p);
  }

  // Registers fed by the half's output, into its free slots.
  void attach_comb(ProtoAlm &p, int h, const std::vector<int> *chain = nullptr) {
    int32_t out = p.h[h].out;
    if (out < 0)
      return;
    auto it = ffs_by_d.find(out);
    if (it == ffs_by_d.end())
      return;
    for (uint32_t ff : it->second) {
      if (ff_done[ff])
        continue;
      for (int f = 0; f < 2; f++) {
        int i = h * 2 + f;
        if (p.ff[i] >= 0)
          continue;
        ProtoAlm before = p;
        p.ff[i] = int32_t(ff);
        p.ffpin[i] = false;
        if (legal(p) && (!chain || window_ok(*chain, chain->size(), p, &before))) {
          ff_done[ff] = 1;
          break;
        }
        p.ff[i] = -1;
      }
    }
  }

  // ---- 2. carry chains
  void pack_chains() {
    std::vector<int32_t> next(nl.cells.size(), -1);
    std::vector<uint8_t> has_prev(nl.cells.size(), 0);
    for (uint32_t c = 0; c < nl.cells.size(); c++) {
      if (nl.cells[c].kind != CellKind::ALUT_ARITH)
        continue;
      int32_t co = pin(c, "CO");
      if (co < 0)
        continue;
      const qcv::Net &N = nl.nets[co];
      for (uint32_t s = N.sink_begin; s < N.sink_end; s++) {
        uint32_t p = nl.sinks[s];
        uint32_t d = nl.pins[p].cell;
        if (nl.cells[d].kind == CellKind::ALUT_ARITH && port_of(p) == "CI") {
          next[c] = int32_t(d);
          has_prev[d] = 1;
        } else {
          throw Error("carry-out of " + nl.cells[c].name + " drives " + nl.cells[d].name + "." + port_of(p) +
                      "; prepack expects CO to feed only the next adder's CI");
        }
      }
    }
    for (uint32_t c = 0; c < nl.cells.size(); c++) {
      if (nl.cells[c].kind != CellKind::ALUT_ARITH || has_prev[c])
        continue;
      int32_t ci = pin(c, "CI");
      if (ci != NET_CONST0 && ci != -1)
        throw Error("carry chain head " + nl.cells[c].name +
                    " has a carry-in other than constant 0 (not supported: needs a carry injector)");
      std::vector<uint32_t> cells;
      for (int32_t x = int32_t(c); x >= 0; x = next[x])
        cells.push_back(uint32_t(x));
      std::vector<int> ch;
      for (size_t i = 0; i < cells.size(); i += 2) {
        ProtoAlm p;
        p.h[0] = fn[cells[i]];
        if (i + 1 < cells.size())
          p.h[1] = fn[cells[i + 1]];
        if (!legal(p))
          throw Error("adder pair " + nl.cells[cells[i]].name + " does not fit one ALM");
        attach_comb(p, 0, &ch);
        attach_comb(p, 1, &ch);
        ch.push_back(add_alm(p, true));
      }
      st.chain_len[int(ch.size())]++;
      st.chain_alms += ch.size();
      chains.push_back(ch);
    }
    st.chains = chains.size();
    chain_of.assign(alms.size(), -1);
    chain_idx.assign(alms.size(), -1);
    for (size_t c = 0; c < chains.size(); c++)
      for (size_t k = 0; k < chains[c].size(); k++) {
        chain_of[chains[c][k]] = int32_t(c);
        chain_idx[chains[c][k]] = int32_t(k);
      }
  }

  // ---- 3./4. LUTs
  struct Unit {
    uint32_t cell;
    ProtoAlm p; // the LUT in the top half with its registers
    bool done = false;
  };

  ProtoAlm combine(const Unit &u, const Unit &v, bool &ok) {
    ProtoAlm p = u.p;
    p.h[1] = v.p.h[0];
    int vf[2] = {v.p.ff[0], v.p.ff[1]};
    int n = (vf[0] >= 0) + (vf[1] >= 0);
    std::vector<std::array<int, 2>> variants;
    if (n == 0)
      variants = {{-1, -1}};
    else if (n == 1) {
      int f = vf[0] >= 0 ? vf[0] : vf[1];
      variants = {{f, -1}, {-1, f}};
    } else {
      variants = {{vf[0], vf[1]}, {vf[1], vf[0]}};
    }
    for (auto &var : variants) {
      p.ff[2] = var[0];
      p.ff[3] = var[1];
      p.ffpin[2] = p.ffpin[3] = false;
      if (legal(p)) {
        ok = true;
        return p;
      }
    }
    ok = false;
    return p;
  }

  void pack_luts() {
    std::vector<Unit> units;
    std::vector<int32_t> unit_of(nl.cells.size(), -1);
    for (uint32_t c = 0; c < nl.cells.size(); c++) {
      if (fn[c].cell < 0 || nl.cells[c].kind == CellKind::ALUT_ARITH)
        continue;
      st.luts++;
      Unit u;
      u.cell = c;
      u.p.h[0] = fn[c];
      if (fn[c].in.size() == 6) {
        u.p.lut6 = true;
        st.luts_6++;
      }
      attach_comb(u.p, 0);
      if (pushed[c]) {
        bool ok = false;
        for (int i = 0; i < 2; i++)
          ok |= u.p.ff[i] >= 0 && pin(uint32_t(u.p.ff[i]), "DATAIN") == u.p.h[0].out;
        if (!ok)
          throw Error("internal: register behind folded inverter of " + nl.cells[c].name + " not packed");
        u.p.absorbed.push_back(uint32_t(pushed_by[c]));
      }
      if (u.p.lut6) {
        add_alm(u.p, false);
        st.alm_lut6++;
        continue;
      }
      unit_of[c] = int32_t(units.size());
      units.push_back(u);
    }
    // Connectivity pairing.
    std::vector<uint32_t> stamp(units.size(), 0);
    uint32_t cur = 0;
    std::vector<int> cand;
    auto consider = [&](int32_t net) {
      if (net < NET_FIRST_REAL)
        return;
      const qcv::Net &N = nl.nets[net];
      if (N.sink_end - N.sink_begin > (opt.local ? 16u : 64u))
        return;
      for (uint32_t s = N.sink_begin; s < N.sink_end; s++) {
        int32_t v = unit_of[nl.pins[nl.sinks[s]].cell];
        if (v >= 0 && stamp[v] != cur && !units[v].done) {
          stamp[v] = cur;
          cand.push_back(v);
        }
      }
      int32_t d = ctx.driver_cell[net];
      if (d >= 0 && unit_of[d] >= 0 && stamp[unit_of[d]] != cur && !units[unit_of[d]].done) {
        stamp[unit_of[d]] = cur;
        cand.push_back(unit_of[d]);
      }
    };
    std::vector<int> singles;
    for (size_t ui = 0; ui < units.size(); ui++) {
      Unit &u = units[ui];
      if (u.done)
        continue;
      u.done = true;
      cur++;
      cand.clear();
      stamp[ui] = cur;
      for (int32_t n : u.p.h[0].in)
        consider(n);
      consider(u.p.h[0].out);
      // Score: shared inputs, then a direct connection, then order.
      std::vector<std::pair<int, int>> scored;
      for (int v : cand) {
        const auto &vi = units[v].p.h[0].in;
        int shared = 0;
        for (int32_t a : u.p.h[0].in)
          shared += std::count(vi.begin(), vi.end(), a) > 0 &&
                    (!opt.local || a < NET_FIRST_REAL || nl.nets[a].sink_end - nl.nets[a].sink_begin <= 16);
        bool conn = std::count(vi.begin(), vi.end(), u.p.h[0].out) > 0 ||
                    std::count(u.p.h[0].in.begin(), u.p.h[0].in.end(), units[v].p.h[0].out) > 0;
        scored.emplace_back(-(shared * 2 + conn), v);
      }
      std::sort(scored.begin(), scored.end());
      bool paired = false;
      for (size_t k = 0; k < scored.size() && k < 24 && !paired; k++) {
        int v = scored[k].second;
        bool ok;
        ProtoAlm p = combine(u, units[v], ok);
        if (ok) {
          units[v].done = true;
          add_alm(p, false);
          st.alm_lut2++;
          paired = true;
        }
      }
      if (!paired)
        singles.push_back(int(ui));
    }
    // Dense: any legal pair among the leftovers, nearest in netlist order first
    // (local: the nearest leftovers in the netlist, breadth first over nets of
    // at most 16 sinks, up to 64 cells).
    std::vector<uint8_t> used(singles.size(), 0);
    std::vector<int32_t> single_idx(units.size(), -1), cstamp(nl.cells.size(), -1);
    for (size_t i = 0; i < singles.size(); i++)
      single_idx[size_t(singles[i])] = int32_t(i);
    std::vector<uint32_t> bfs;
    for (size_t i = 0; i < singles.size(); i++) {
      if (used[i])
        continue;
      used[i] = 1;
      const Unit &u = units[singles[i]];
      bool paired = false;
      if (opt.dense && opt.local) {
        bfs.clear();
        auto visit_net = [&](int32_t n) {
          if (n < NET_FIRST_REAL)
            return;
          const qcv::Net &N = nl.nets[n];
          if (N.sink_end - N.sink_begin > 16)
            return;
          auto add = [&](int32_t c) {
            if (c >= 0 && cstamp[size_t(c)] != int32_t(i)) {
              cstamp[size_t(c)] = int32_t(i);
              bfs.push_back(uint32_t(c));
            }
          };
          add(ctx.driver_cell[n]);
          for (uint32_t k = N.sink_begin; k < N.sink_end; k++)
            add(int32_t(nl.pins[nl.sinks[k]].cell));
        };
        for (int32_t n : u.p.h[0].in)
          visit_net(n);
        visit_net(u.p.h[0].out);
        for (size_t k = 0; k < bfs.size() && k < 64 && !paired; k++) {
          uint32_t c = bfs[k];
          int32_t v = unit_of[c];
          int32_t j = v >= 0 ? single_idx[size_t(v)] : -1;
          if (j >= 0 && !used[size_t(j)]) {
            bool ok;
            ProtoAlm p = combine(u, units[size_t(v)], ok);
            if (ok) {
              used[size_t(j)] = 1;
              add_alm(p, false);
              st.alm_lut2++;
              paired = true;
              break;
            }
          }
          if (bfs.size() < 256)
            for (uint32_t pk = nl.cells[c].pin_begin; pk < nl.cells[c].pin_end; pk++)
              visit_net(nl.pins[pk].net);
        }
      } else if (opt.dense)
        for (size_t j = i + 1; j < singles.size() && j < i + 48 && !paired; j++) {
          if (used[j])
            continue;
          bool ok;
          ProtoAlm p = combine(u, units[singles[j]], ok);
          if (ok) {
            used[j] = 1;
            add_alm(p, false);
            st.alm_lut2++;
            paired = true;
          }
        }
      if (!paired) {
        add_alm(u.p, false);
        st.alm_lut1++;
      }
    }
  }

  // ---- 5./6. lone registers
  CtlKey ctl_key(uint32_t ff) const {
    CtlKey k;
    const char *ports[5] = {"CLK", "ENA", "ACLR", "SCLR", "SLOAD"};
    for (int i = 0; i < 5; i++) {
      Sig s = ctx.ctl(ff, ports[i]);
      k[2 * i] = s.net;
      k[2 * i + 1] = s.inv;
    }
    return k;
  }

  // The net a half puts on its output: the cell's (or folded inverter's)
  // output, or a route-through LUT's single input.
  static bool half_drives(const ProtoHalf &H, int32_t d) {
    if (d < NET_FIRST_REAL)
      return false;
    if (H.rt)
      return H.mask == 2 && H.in.size() == 1 && H.in[0] == d;
    return H.cell >= 0 && H.out == d;
  }

  bool try_pin_slot(int ai, uint32_t ff) {
    if (alm_arith[ai] && !opt.chain_fill)
      return false;
    ProtoAlm &p = alms[ai];
    if (p.h[0].cell >= 0 && nl.cells[p.h[0].cell].kind == CellKind::MLAB)
      return false;
    for (int i = 0; i < 4; i++) {
      if (p.ff[i] >= 0)
        continue;
      p.ff[i] = int32_t(ff);
      // A register whose D is what its half already computes (a second
      // register on the same net, e.g. a sign-extension copy) takes the
      // half's output, not another copy of the net on the pin path: asm
      // derives L for it, and the pin stays free.
      p.ffpin[i] = !half_drives(p.h[i / 2], pin(ff, "DATAIN"));
      if (legal(p) && chain_window_ok(ai, p)) {
        alm_of[ff] = ai;
        ff_done[ff] = 1;
        return true;
      }
      p.ff[i] = -1;
      p.ffpin[i] = false;
    }
    return false;
  }

  void pack_lone_regs() {
    // ALMs that carry a net on a pin (LUT inputs), and ALMs with free slots per control set.
    std::unordered_map<int32_t, std::vector<int>> alm_by_in;
    std::map<CtlKey, std::vector<int>> alm_by_ctl;
    std::vector<int> nofree;   // ALMs without registers yet (any control set fits), in order
    auto nff_of = [&](int ai) {
      int n = 0;
      for (int i = 0; i < 4; i++)
        n += alms[ai].ff[i] >= 0;
      return n;
    };
    auto eligible = [&](int ai) {
      const ProtoAlm &p = alms[ai];
      return !(alm_arith[ai] && !opt.chain_fill) && !(p.h[0].cell >= 0 && nl.cells[p.h[0].cell].kind == CellKind::MLAB);
    };
    for (size_t ai = 0; ai < alms.size(); ai++) {
      const ProtoAlm &p = alms[ai];
      for (int h = 0; h < 2; h++)
        for (int32_t n : p.h[h].in)
          if (n >= 0) {
            auto &v = alm_by_in[n];
            if (v.empty() || v.back() != int(ai))
              v.push_back(int(ai));
          }
      if (!eligible(int(ai)))
        continue;
      int nff = nff_of(int(ai));
      if (nff == 0)
        nofree.push_back(int(ai));
      else if (nff < 4)
        alm_by_ctl[ctl_key(uint32_t(p.ff[0] >= 0 ? p.ff[0] : p.ff[1] >= 0 ? p.ff[1] : p.ff[2] >= 0 ? p.ff[2] : p.ff[3]))]
            .push_back(int(ai));
    }
    size_t nofree_pos = 0;
    std::vector<uint8_t> in_ctl_list(alms.size(), 0);
    for (auto &g : alm_by_ctl)
      for (int ai : g.second)
        in_ctl_list[ai] = 1;
    // After a register lands in an ALM, later registers with its control set find it there.
    auto note = [&](int ai, uint32_t ff) {
      if (!in_ctl_list[ai] && nff_of(ai) < 4 && eligible(ai)) {
        alm_by_ctl[ctl_key(ff)].push_back(ai);
        in_ctl_list[ai] = 1;
      }
    };
    std::vector<uint8_t> fails(alms.size(), 0);
    std::vector<uint32_t> rest;
    std::vector<int32_t> near_stamp(alms.size(), -1);
    std::vector<int> near1;
    for (uint32_t c = 0; c < nl.cells.size(); c++) {
      if (nl.cells[c].kind != CellKind::FF || ff_done[c])
        continue;
      int32_t d = pin(c, "DATAIN");
      bool placed = false;
      if (d >= NET_FIRST_REAL) {
        auto it = alm_by_in.find(d);
        if (it != alm_by_in.end())
          for (size_t k = 0; k < it->second.size() && k < 16 && !placed; k++)
            if ((placed = try_pin_slot(it->second[k], c)))
              note(it->second[k], c);
        int32_t drv = ctx.driver_cell[d];
        if (!placed && drv >= 0 && alm_of[drv] >= 0 && (placed = try_pin_slot(alm_of[drv], c)))
          note(alm_of[drv], c);
      }
      if (!placed && opt.local) {
        // Connected ALMs: readers of Q, ALMs of D's other sinks, then their
        // neighbours over nets of at most 16 sinks.
        int32_t q = pin(c, "Q");
        near1.clear();
        auto add_near = [&](std::vector<int> &v, int ai) {
          if (ai >= 0 && near_stamp[ai] != int32_t(c)) {
            near_stamp[ai] = int32_t(c);
            v.push_back(ai);
          }
        };
        auto net_alms = [&](int32_t n, std::vector<int> &v) {
          if (n < NET_FIRST_REAL)
            return;
          const qcv::Net &N = nl.nets[n];
          if (N.sink_end - N.sink_begin > 16)
            return;
          int32_t dc = ctx.driver_cell[n];
          if (dc >= 0)
            add_near(v, alm_of[dc]);
          for (uint32_t k = N.sink_begin; k < N.sink_end; k++)
            add_near(v, alm_of[nl.pins[nl.sinks[k]].cell]);
        };
        net_alms(q, near1);
        net_alms(d, near1);
        // Breadth first over ALMs sharing small nets, up to 4 hops / 96 tries.
        size_t tries = 0;
        for (size_t k = 0; k < near1.size() && tries < 96 && !placed; k++) {
          int ai = near1[k];
          if (nff_of(ai) < 4 && fails[ai] < 4 && eligible(ai)) {
            tries++;
            if ((placed = try_pin_slot(ai, c)))
              note(ai, c);
            else
              fails[ai]++;
          }
          if (!placed && near1.size() < 400 && k < 160) {
            const ProtoAlm &pa = alms[ai];
            for (int h = 0; h < 2; h++)
              for (int32_t n : pa.h[h].in)
                net_alms(n, near1);
            for (int h = 0; h < 2; h++)
              net_alms(pa.h[h].out, near1);
            for (int i = 0; i < 4; i++)
              if (pa.ff[i] >= 0)
                net_alms(pin(uint32_t(pa.ff[i]), "Q"), near1);
          }
        }
      }
      if (!placed && opt.dense && !opt.local) {
        auto it = alm_by_ctl.find(ctl_key(c));
        if (it != alm_by_ctl.end()) {
          auto &v = it->second;
          // Most recent ALMs first; drop full ones as we go.
          for (int k = int(v.size()) - 1, tries = 0; k >= 0 && tries < 8 && !placed; k--, tries++) {
            placed = try_pin_slot(v[k], c);
            if (!placed)
              fails[v[k]]++;
            if (nff_of(v[k]) == 4 || fails[v[k]] >= 4) // full, or its pins rarely take another register
              v.erase(v.begin() + k);
          }
        }
        // ALMs without registers take any control set.
        for (int tries = 0; !placed && nofree_pos < nofree.size() && tries < 4; tries++) {
          int ai = nofree[nofree_pos];
          if (nff_of(ai) > 0) {
            nofree_pos++;
            continue;
          }
          if ((placed = try_pin_slot(ai, c))) {
            nofree_pos++;
            note(ai, c);
          } else {
            nofree_pos++; // this one cannot take a pin-path register; skip it for good
          }
        }
      }
      if (placed)
        st.regs_pin_logic++;
      else
        rest.push_back(c);
    }
    // Register-only ALMs, grouped by control set.
    std::map<CtlKey, std::vector<uint32_t>> groups;
    for (uint32_t c : rest)
      groups[ctl_key(c)].push_back(c);
    if (opt.local) {
      // Within a control set, registers next to the ALM their D comes from
      // (else the first ALM reading Q), so each register-only ALM holds
      // related registers.
      auto key = [&](uint32_t c) -> int64_t {
        int32_t d = pin(c, "DATAIN");
        if (d >= NET_FIRST_REAL && ctx.driver_cell[d] >= 0 && alm_of[ctx.driver_cell[d]] >= 0)
          return alm_of[ctx.driver_cell[d]];
        int32_t q = pin(c, "Q");
        if (q >= NET_FIRST_REAL)
          for (uint32_t k = nl.nets[q].sink_begin; k < nl.nets[q].sink_end; k++)
            if (alm_of[nl.pins[nl.sinks[k]].cell] >= 0)
              return alm_of[nl.pins[nl.sinks[k]].cell];
        return int64_t(alms.size()) + c;
      };
      for (auto &g : groups)
        std::stable_sort(g.second.begin(), g.second.end(), [&](uint32_t a, uint32_t b) { return key(a) < key(b); });
    }
    for (auto &g : groups) {
      ProtoAlm cur;
      bool open = false;
      auto flush = [&]() {
        if (open) {
          add_alm(cur, false);
          st.alm_reg++;
        }
        cur = ProtoAlm();
        open = false;
      };
      for (uint32_t ff : g.second) {
        bool placed = false;
        for (int attempt = 0; attempt < 2 && !placed; attempt++) {
          for (int i = 0; i < 4 && !placed; i++) {
            if (cur.ff[i] >= 0)
              continue;
            int h = i / 2;
            ProtoAlm t = cur;
            t.ff[i] = int32_t(ff);
            int32_t d = pin(ff, "DATAIN");
            bool const0 = d < NET_FIRST_REAL && d != NET_CONST1; // needs a LUT even without route-throughs
            if (i % 2 == 0 && (opt.route_through || const0) && t.h[h].empty()) {
              ProtoHalf rt;
              rt.rt = true;
              if (d >= NET_FIRST_REAL) {
                rt.mask = 2;
                rt.in = {d};
              } else {
                rt.mask = d == NET_CONST1 ? 1 : 0;
              }
              t.h[h] = rt;
              t.ffpin[i] = false;
            } else {
              t.ffpin[i] = !half_drives(t.h[h], d); // same net as the half's output: take it there
            }
            if (legal(t)) {
              cur = t;
              open = true;
              placed = true;
              st.regs_pin_alone += t.ffpin[i];
              st.regs_rt += !t.ffpin[i];
            }
          }
          if (!placed) {
            if (!open)
              throw Error("register " + nl.cells[ff].name + " does not fit an empty ALM");
            flush();
          }
        }
      }
      flush();
    }
  }
};

} // namespace

PackedNetlist prepack(const Netlist &nl, const PrepackOptions &opt, PrepackStats &st) {
  Timer t;
  st = PrepackStats();
  Packer P(nl, opt, st);
  P.alm_of.assign(nl.cells.size(), -1);
  dsp::PrepackResult dspr = dsp::prepack_blocks(nl, opt.dsp_regs); // B3: blocks, and the FFs/NOTs they absorb
  flow::PadPack padp = flow::prepack_pads(nl, opt.qsf);             // F2a: I/O registers, open drain, PLL buffers
  if (!padp.errors.empty())
    throw Error("prepack: " + padp.errors[0]);
  std::vector<uint8_t> pad_taken(nl.cells.size(), 0);
  for (uint32_t c : padp.taken) pad_taken[c] = 1;
  // F2c: the soc_system block holds its waitrequest port inverters and the DDR3
  // pads (configured by the shell, never placed or routed by the fabric flow).
  std::string soc_err;
  int32_t soc = hps::find_soc_cell(nl, &soc_err);
  if (!soc_err.empty())
    throw Error("prepack: " + soc_err);
  std::vector<std::pair<std::string, std::string>> soc_roles;
  if (soc >= 0) {
    P.hps_not.assign(nl.cells.size(), 0);
    for (int k = 0; k < 2; k++)
      if (int32_t c = hps::port_inverter(nl, uint32_t(soc), k); c >= 0) {
        P.hps_not[size_t(c)] = 1;
        soc_roles.push_back({"not" + std::to_string(k), nl.cells[size_t(c)].name});
      }
    for (uint32_t c : hps::ddr_pads(nl, uint32_t(soc))) {
      if (pad_taken[c])
        throw Error("prepack: DDR3 pad " + nl.cells[c].name + " taken by the I/O packer");
      pad_taken[c] = 1;
      soc_roles.push_back({"ddr", nl.cells[c].name});
    }
  }
  P.fold_inverters();
  for (uint32_t c : dspr.taken) if (nl.cells[c].kind == CellKind::NOT) P.ctx.absorbed[c] = 1, st.not_kept--; // B3: DATA_INV
  P.build_functions();
  P.index_ffs();
  for (uint32_t c : dspr.taken) if (nl.cells[c].kind == CellKind::FF) P.ff_done[c] = 1; // B3
  for (uint32_t c : padp.taken) if (nl.cells[c].kind == CellKind::FF) P.ff_done[c] = 1; // F2a
  P.pack_chains();
  st.alm_arith = P.alms.size();
  P.pack_luts();
  mlab::PackGroups mlg = mlab::prepack_groups(nl, true, &P.ff_done); // B2: memory LABs and their read registers
  for (uint32_t c : mlg.regs)
    P.ff_done[c] = 1;
  P.pack_lone_regs();
  for (const ProtoAlm &p : P.alms)
    for (int i = 0; i < 4; i++)
      if (p.ff[i] >= 0 && !p.ffpin[i] && p.h[i / 2].cell >= 0)
        st.regs_comb++;

  PackedNetlist out;
  out.header.kind = "pack";
  out.header.netlist = fmt_hex64(nl.hash);
  out.header.device = DEFAULT_MODEL;

  // MLAB memory (B2, docs/mlab.md): groups and read registers from mlab::prepack_groups.
  std::vector<std::pair<uint32_t, std::vector<int>>> mlab_labs; // first cell, ALMs
  for (auto &lab : mlg.labs) {
    std::vector<int> labalms;
    for (auto &pa : lab) {
      ProtoAlm p;
      for (int h = 0; h < 2; h++)
        if (pa.cell[h] >= 0) {
          p.h[h].cell = pa.cell[h];
          p.h[h].out = nl.pin_net(uint32_t(pa.cell[h]), "B1DATA");
          p.ff[h ? 3 : 0] = pa.rreg[h]; // read register: t.ff0 / b.ff1
        }
      labalms.push_back(P.add_alm(p, false));
      st.alm_mlab++;
    }
    mlab_labs.emplace_back(uint32_t(lab[0].cell[0]), labalms);
  }
  // Inverters folded on the sink side: listed in the ALM of their first sink.
  for (uint32_t c = 0; c < nl.cells.size(); c++) {
    if (nl.cells[c].kind != CellKind::NOT || !P.ctx.absorbed[c] || P.ctx.not_in[nl.pin_net(c, "Q")] < 0)
      continue;
    int target = -1;
    std::vector<uint32_t> sinks;
    P.ctx.phys_sinks(nl.pin_net(c, "Q"), sinks);
    for (uint32_t s : sinks) {
      int a = P.alm_of[nl.pins[s].cell];
      if (a >= 0 && (target < 0 || a < target))
        target = a;
    }
    if (target < 0)
      throw Error("internal: folded inverter " + nl.cells[c].name + " has no ALM sink");
    P.alms[target].absorbed.push_back(c);
  }
  out.alms.resize(P.alms.size());
  for (size_t i = 0; i < P.alms.size(); i++) {
    std::sort(P.alms[i].absorbed.begin(), P.alms[i].absorbed.end());
    proto_to_pack(P.ctx, P.alms[i], out.alms[i]);
  }
  for (auto &ch : P.chains) {
    PackedChain c;
    for (int a : ch)
      c.alms.push_back(out.alms[a].name);
    c.name = nl.cells[P.alms[ch[0]].h[0].cell].name + "$chain";
    out.chains.push_back(c);
  }
  for (auto &ml : mlab_labs) {
    PackedLab l;
    l.mlab = true;
    l.name = nl.cells[ml.first].name + "$lab";
    for (int a : ml.second)
      l.alms.push_back(out.alms[a].name);
    out.labs.push_back(l);
    st.labs_mlab++;
  }

  // Blocks.
  for (uint32_t c = 0; c < nl.cells.size(); c++) {
    const Cell &C = nl.cells[c];
    if (pad_taken[c]) continue; // F2a: inside a pad block
    PackedBlock b;
    b.name = C.name;
    switch (C.kind) {
    case CellKind::M10K: b.type = "M10K"; b.roles = {{"ram", C.name}}; break; // MISTRAL_M10K, QCV_M10K
    case CellKind::MUL27X27:
    case CellKind::MUL18X18:
    case CellKind::MUL9X9: continue; // B3: dsp::prepack_blocks
    case CellKind::IB:
    case CellKind::OB:
    case CellKind::IO: b.type = "GPIO"; b.roles = {{"pad", C.name}}; break;
    case CellKind::CLKBUF: b.type = "CMUXHG"; b.roles = {{"buf", C.name}}; break;
    case CellKind::BLACKBOX:
    case CellKind::OTHER: {
      const std::string &ty = nl.type_name(C);
      if (ty.find("altera_pll") != std::string::npos)
        b.type = "FPLL", b.roles = {{"pll", C.name}};
      else if (ty.find("soc_system") != std::string::npos) {
        b = hps::prepack_block(C.name); // H2: type HPS_FPGA2SDRAM, fixed site hps::fixed_site()
        b.roles.insert(b.roles.end(), soc_roles.begin(), soc_roles.end()); // F2c: port inverters, DDR3 pads
      }
      else if (ty == "cyclonev_jtag") // B5: hard JTAG block (src/blocks/jtag)
        b.type = "CTRL", b.roles = {{"jtag", C.name}};
      else if (ty.find("sld_virtual_jtag") != std::string::npos)
        b.type = "JTAG", b.roles = {{"vjtag", C.name}};
      else if (m10k::is_m10k_type(ty)) // B1: QCV_M10K
        b.type = "M10K", b.roles = {{"ram", C.name}};
      else if (ty.find("altsource_probe") != std::string::npos)
        b.type = "JTAG", b.roles = {{"probe", C.name}};
      else
        b.type = "BNONE", b.roles = {{"bb", C.name}};
      break;
    }
    default: continue;
    }
    if (auto pr = padp.pad_roles.find(c); pr != padp.pad_roles.end()) // F2a
      b.roles.insert(b.roles.end(), pr->second.begin(), pr->second.end());
    out.blocks.push_back(b);
  }
  out.blocks.insert(out.blocks.end(), padp.blocks.begin(), padp.blocks.end()); // F2a: cell-less PLL output buffers
  for (auto &n : padp.notes) st.pad_text += n + "\n";
  out.blocks.insert(out.blocks.end(), dspr.blocks.begin(), dspr.blocks.end()); // B3: pairing rule, docs/dsp.md
  st.dsp_text = dspr.st.text();
  st.blocks = out.blocks.size();
  st.alms = out.alms.size();
  st.cells = nl.cells.size();

  // Accounting: every cell exactly once.
  std::vector<uint8_t> seen(nl.cells.size(), 0);
  auto mark = [&](const std::string &name) {
    int32_t c = nl.find_cell(name);
    if (c < 0)
      throw Error("internal: pack names unknown cell " + name);
    if (seen[c]++)
      throw Error("internal: cell " + name + " packed twice");
  };
  for (const PackedAlm &a : out.alms) {
    for (int s = 0; s < SLOT_COUNT; s++)
      if (!a.cell[s].empty())
        mark(a.cell[s]);
    for (const auto &c : a.absorbed)
      mark(c);
  }
  for (const PackedBlock &b : out.blocks)
    for (const auto &r : b.roles)
      if (r.first.compare(0, 2, "x.") != 0) // x.* values are keys, not cells
        mark(r.second);
  for (uint32_t c = 0; c < nl.cells.size(); c++)
    if (!seen[c])
      throw Error("internal: cell " + nl.cells[c].name + " (" + nl.type_name(nl.cells[c]) + ") not packed");
  st.cells_accounted = nl.cells.size();
  st.secs = t.secs();
  return out;
}

std::string PrepackStats::text() const {
  std::string s;
  char b[512];
  snprintf(b, sizeof b,
           "cells     %zu, each in exactly one object\n"
           "ALMs      %zu: %zu LUT pairs, %zu single LUTs, %zu 6-LUTs, %zu adder, %zu register-only, %zu MLAB memory\n"
           "LUTs      %zu (%zu with 6 inputs); inverters %zu: %zu folded into sinks, %zu into the driving LUT, %zu kept "
           "as LUTs\n"
           "registers %zu: %zu with their LUT/adder, %zu in logic ALMs via the pin path, %zu in register-only ALMs (%zu "
           "through a route-through LUT)\n"
           "chains    %zu, %zu ALMs; length in ALMs:",
           cells, alms, alm_lut2, alm_lut1, alm_lut6, alm_arith, alm_reg, alm_mlab, luts, luts_6, not_total, not_sink,
           not_out, not_kept, regs, regs_comb, regs_pin_logic, regs_pin_alone + regs_rt, regs_rt, chains, chain_alms);
  s += b;
  int edges[] = {1, 2, 3, 5, 9, 17, 33, 65, 1 << 30};
  for (int i = 0; i + 1 < int(sizeof edges / sizeof *edges); i++) {
    size_t n = 0;
    for (auto &p : chain_len)
      if (p.first >= edges[i] && p.first < edges[i + 1])
        n += p.second;
    if (n) {
      if (edges[i + 1] - edges[i] == 1)
        snprintf(b, sizeof b, " %d:%zu", edges[i], n);
      else if (edges[i + 1] == 1 << 30)
        snprintf(b, sizeof b, " %d+:%zu", edges[i], n);
      else
        snprintf(b, sizeof b, " %d-%d:%zu", edges[i], edges[i + 1] - 1, n);
      s += b;
    }
  }
  size_t logic_alms = alms - alm_mlab;
  snprintf(b, sizeof b, "\nLABs      %zu estimated (%zu logic ALMs / 10, plus %zu MLAB memory LABs); %zu blocks\n",
           size_t((logic_alms + 9) / 10) + labs_mlab, logic_alms, labs_mlab, blocks);
  s += b;
  s += dsp_text;
  s += pad_text;
  return s;
}

FitReportNumbers read_fit_report(const std::string &path) {
  FitReportNumbers r;
  std::string txt;
  try {
    txt = read_file(path);
  } catch (const std::exception &) {
    return r;
  }
  auto num = [&](const char *label) -> long {
    size_t p = txt.find(label);
    if (p == std::string::npos)
      return 0;
    p = txt.find(';', p + strlen(label));
    if (p == std::string::npos)
      return 0;
    long v = 0;
    bool any = false;
    for (size_t i = p + 1; i < txt.size() && txt[i] != ';' && txt[i] != '/' && txt[i] != '\n'; i++) {
      if (txt[i] >= '0' && txt[i] <= '9') {
        v = v * 10 + (txt[i] - '0');
        any = true;
      }
    }
    return any ? v : 0;
  };
  r.alms_needed = num("; ALMs needed [=A-B+C]");
  r.alms_used = num("[A] ALMs used in final placement");
  r.alms_lut_reg = num("[a] ALMs used for LUT logic and registers");
  r.alms_lut = num("[b] ALMs used for LUT logic ");
  r.alms_reg = num("[c] ALMs used for registers");
  r.alms_mem = num("[d] ALMs used for memory");
  r.labs = num("; Total LABs:  partially or completely used");
  r.registers = num("; Dedicated logic registers");
  r.route_through = num("; Combinational ALUT usage for route-throughs");
  r.luts_logic = num("; Combinational ALUT usage for logic");
  r.ok = r.alms_used > 0;
  return r;
}

} // namespace qcv
