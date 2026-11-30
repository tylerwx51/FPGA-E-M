// Built-in timing estimate for the placer when no .sta is given: arrival and
// required times over the netlist's combinational cells, with a wire delay of
// WIRE_BASE + WIRE_PER_TILE * half-perimeter on every net. Criticality of a
// net = 1 - slack / longest path. Delays are rough Cyclone V -7 figures; the
// estimate only ranks nets, absolute numbers come from qcvfitter sta (K5).
#include "place/model.h"

#include <algorithm>

namespace qcv::place {

namespace {
constexpr float WIRE_BASE = 100, WIRE_PER_TILE = 40, WIRE_LOCAL = 30;
constexpr int16_t D_LUT = 350, D_CARRY = 40, D_MUL = 1800, D_MLAB = 600, D_NOT = 0;
constexpr int32_t A_FF = 250, A_M10K = 1500, A_PORT = 0;

bool comb(CellKind k) {
  switch (k) {
  case CellKind::ALUT2: case CellKind::ALUT3: case CellKind::ALUT4: case CellKind::ALUT5: case CellKind::ALUT6:
  case CellKind::ALUT_ARITH: case CellKind::NOT: case CellKind::MLAB:
  case CellKind::MUL9X9: case CellKind::MUL18X18: case CellKind::MUL27X27:
    return true;
  default:
    return false;
  }
}
} // namespace

void TimingEst::build(const Model &m) {
  const Netlist &nl = m.nl;
  size_t nn = nl.nets.size(), nc = nl.cells.size();
  src_arr.assign(nn, -1);
  endpoint.assign(nn, 0);
  std::vector<int32_t> indeg(nc, 0);
  std::vector<uint8_t> is_comb(nc, 0);
  for (size_t c = 0; c < nc; c++)
    is_comb[c] = m.cell_atom[c] >= 0 && comb(nl.cells[c].kind);
  for (size_t n = NET_FIRST_REAL; n < nn; n++) {
    const qcv::Net &N = nl.nets[n];
    if (N.dkind == DriverKind::PORT) {
      src_arr[n] = A_PORT;
    } else if (N.dkind == DriverKind::CELL) {
      uint32_t c = nl.pins[N.driver].cell;
      if (!is_comb[c])
        src_arr[n] = nl.cells[c].kind == CellKind::FF ? A_FF : nl.cells[c].kind == CellKind::M10K ? A_M10K : 0;
    } else {
      src_arr[n] = 0;
    }
    for (uint32_t s = N.sink_begin; s < N.sink_end; s++) {
      const Pin &p = nl.pins[nl.sinks[s]];
      if (!is_comb[p.cell]) {
        endpoint[n] = 1;
      } else if (N.dkind == DriverKind::CELL && is_comb[nl.pins[N.driver].cell]) {
        indeg[p.cell]++;
      }
    }
  }
  for (const TopPort &p : nl.ports)
    if (p.dir != PinDir::IN)
      for (int32_t n : p.nets)
        if (n >= NET_FIRST_REAL)
          endpoint[n] = 1;
  // Kahn's order; cells in combinational loops are left out (their outputs act as sources).
  std::vector<int32_t> work;
  for (size_t c = 0; c < nc; c++)
    if (is_comb[c] && indeg[c] == 0)
      work.push_back(int32_t(c));
  order.clear();
  in_begin.assign(1, 0);
  out_begin.assign(1, 0);
  ins.clear();
  outs.clear();
  std::vector<uint8_t> done(nc, 0);
  for (size_t w = 0; w < work.size(); w++) {
    int32_t c = work[w];
    done[c] = 1;
    order.push_back(c);
    const Cell &C = nl.cells[c];
    for (uint32_t pi = C.pin_begin; pi < C.pin_end; pi++) {
      const Pin &p = nl.pins[pi];
      if (p.net < NET_FIRST_REAL)
        continue;
      if (p.dir == PinDir::OUT) {
        outs.push_back(p.net);
        const qcv::Net &N = nl.nets[p.net];
        for (uint32_t s = N.sink_begin; s < N.sink_end; s++) {
          uint32_t sc = nl.pins[nl.sinks[s]].cell;
          if (is_comb[sc] && --indeg[sc] == 0)
            work.push_back(int32_t(sc));
        }
      } else {
        int16_t d = D_LUT;
        switch (C.kind) {
        case CellKind::ALUT_ARITH: d = nl.port_names[p.port] == "CI" ? D_CARRY : D_LUT; break;
        case CellKind::NOT: d = D_NOT; break;
        case CellKind::MLAB: d = D_MLAB; break;
        case CellKind::MUL9X9: case CellKind::MUL18X18: case CellKind::MUL27X27: d = D_MUL; break;
        default: break;
        }
        ins.push_back({p.net, d});
      }
    }
    in_begin.push_back(uint32_t(ins.size()));
    out_begin.push_back(uint32_t(outs.size()));
  }
  for (size_t c = 0; c < nc; c++)
    if (is_comb[c] && !done[c]) {
      const Cell &C = nl.cells[c];
      for (uint32_t pi = C.pin_begin; pi < C.pin_end; pi++)
        if (nl.pins[pi].dir == PinDir::OUT && nl.pins[pi].net >= NET_FIRST_REAL)
          src_arr[nl.pins[pi].net] = 0;
    }
  arr.assign(nn, 0);
  req.assign(nn, 0);
}

double TimingEst::update(const Model &m, const std::vector<int32_t> &hp, std::vector<float> &crit) {
  size_t nn = arr.size();
  auto wire = [&](int32_t n) {
    int32_t pn = m.raw_pnet[n];
    return pn >= 0 ? WIRE_BASE + WIRE_PER_TILE * float(hp[pn]) : WIRE_LOCAL;
  };
  for (size_t n = 0; n < nn; n++)
    arr[n] = src_arr[n] >= 0 ? float(src_arr[n]) : 0.f;
  for (size_t i = 0; i < order.size(); i++) {
    float a = 0;
    for (uint32_t k = in_begin[i]; k < in_begin[i + 1]; k++)
      a = std::max(a, arr[ins[k].net] + wire(ins[k].net) + ins[k].delay);
    for (uint32_t k = out_begin[i]; k < out_begin[i + 1]; k++)
      arr[outs[k]] = a;
  }
  float dmax = 0;
  for (size_t n = NET_FIRST_REAL; n < nn; n++)
    if (endpoint[n])
      dmax = std::max(dmax, arr[n] + wire(int32_t(n)));
  crit.assign(m.net_raw.size(), 0.f);
  if (dmax <= 0)
    return 0;
  const float INF = 1e30f;
  for (size_t n = 0; n < nn; n++)
    req[n] = endpoint[n] ? dmax - wire(int32_t(n)) : INF;
  for (size_t i = order.size(); i-- > 0;) {
    float r = INF;
    for (uint32_t k = out_begin[i]; k < out_begin[i + 1]; k++)
      r = std::min(r, req[outs[k]]);
    if (r >= INF)
      continue;
    for (uint32_t k = in_begin[i]; k < in_begin[i + 1]; k++) {
      int32_t n = ins[k].net;
      req[n] = std::min(req[n], r - ins[k].delay - wire(n));
    }
  }
  for (size_t n = NET_FIRST_REAL; n < nn; n++) {
    int32_t pn = m.raw_pnet[n];
    if (pn < 0 || req[n] >= INF)
      continue;
    float c = 1.f - (req[n] - arr[n]) / dmax;
    c = std::min(1.f, std::max(0.f, c));
    crit[pn] = std::max(crit[pn], c);
  }
  return dmax;
}

} // namespace qcv::place
