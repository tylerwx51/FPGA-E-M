// Built-in timing estimate for the placer when no .sta is given: arrival and
// required times over the netlist's combinational cells. Each connection
// (driver atom -> sink atom) gets K5's placement estimate of its routing
// delay (sta::DelayModel::estimate over the tile distance, times the fitted
// route_scale; docs/sta.md 3), cells K5's default delays (sta::CellTiming).
// Criticality of a net = 1 - slack / longest path, over its connections. It
// ranks nets for the cost function; the absolute numbers come from
// `qcvfitter sta`, which analyses the same placement per clock.
#include "place/model.h"

#include "sta/delay.h"

#include <algorithm>

namespace qcv::place {

namespace {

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
  sta::CellTiming ct; // K5 defaults
  int lut = 0;
  for (int d : ct.lut_max)
    lut += d;
  lut /= int(ct.lut_max.size());                 // mean over the physical inputs
  int arith = (ct.arith_co[0] + ct.arith_so[0]) / 2;
  int carry = ct.arith_co[5];
  const int mul = 3000, mlab = 600;              // K5 placeholders (docs/sta.md 3)
  size_t nn = nl.nets.size(), nc = nl.cells.size();
  src_arr.assign(nn, -1);
  drv_atom.assign(nn, -1);
  std::vector<int32_t> indeg(nc, 0);
  std::vector<uint8_t> is_comb(nc, 0);
  for (size_t c = 0; c < nc; c++)
    is_comb[c] = m.cell_atom[c] >= 0 && comb(nl.cells[c].kind);
  ends.clear();
  for (size_t n = NET_FIRST_REAL; n < nn; n++) {
    const qcv::Net &N = nl.nets[n];
    if (N.dkind == DriverKind::PORT) {
      src_arr[n] = 0;
    } else if (N.dkind == DriverKind::CELL) {
      uint32_t c = nl.pins[N.driver].cell;
      drv_atom[n] = m.cell_atom[c];
      if (!is_comb[c])
        src_arr[n] = nl.cells[c].kind == CellKind::FF ? ct.ff_tco : ct.opaque_tco;
    } else {
      src_arr[n] = 0;
    }
    for (uint32_t s = N.sink_begin; s < N.sink_end; s++) {
      const Pin &p = nl.pins[nl.sinks[s]];
      if (!is_comb[p.cell]) {
        CellKind k = nl.cells[p.cell].kind;
        int tsu = k == CellKind::FF ? ct.ff_tsu : ct.opaque_tsu;
        if (k == CellKind::FF && nl.port_names[p.port].compare(0, 3, "CLK") == 0)
          continue; // clock pins are not data endpoints
        ends.push_back({int32_t(n), m.cell_atom[p.cell], int16_t(tsu)});
      } else if (N.dkind == DriverKind::CELL && is_comb[nl.pins[N.driver].cell]) {
        indeg[p.cell]++;
      }
    }
  }
  for (const TopPort &p : nl.ports)
    if (p.dir != PinDir::IN)
      for (int32_t n : p.nets)
        if (n >= NET_FIRST_REAL)
          ends.push_back({n, -1, 0});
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
        int d = lut;
        switch (C.kind) {
        case CellKind::ALUT_ARITH: d = nl.port_names[p.port] == "CI" ? carry : arith; break;
        case CellKind::NOT: d = 0; break;
        case CellKind::MLAB: d = mlab; break;
        case CellKind::MUL9X9: case CellKind::MUL18X18: case CellKind::MUL27X27: d = mul; break;
        default: break;
        }
        ins.push_back({p.net, m.cell_atom[c], int16_t(d)});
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
  // K5's placement estimate as a table over (|dx|, |dy|), scaled.
  sta::DelayModel dm(m.dev.cv());
  est_w = m.W;
  est_h = m.H;
  est.assign(size_t(est_w) * est_h, 0);
  for (int dx = 0; dx < est_w; dx++)
    for (int dy = 0; dy < est_h; dy++)
      est[size_t(dx) * est_h + dy] = int16_t(std::min(30000.0, dm.estimate(0, 0, dx, dy) * ct.route_scale));
  arr.assign(nn, 0);
  req.assign(nn, 0);
}

double TimingEst::update(const Model &m, const std::vector<int16_t> &px, const std::vector<int16_t> &py,
                         const std::vector<int32_t> &loc, std::vector<float> &crit) {
  size_t nn = arr.size();
  // Routing delay of the connection from net n's driver to atom `sink`.
  auto wire = [&](int32_t n, int32_t sink) -> float {
    int32_t d = drv_atom[n];
    if (d < 0 || sink < 0 || d == sink || loc[d] < 0 || loc[sink] < 0)
      return 0.f; // inside one ALM or block, or no position
    int dx = std::abs(px[d] - px[sink]), dy = std::abs(py[d] - py[sink]);
    return float(est[size_t(std::min(dx, est_w - 1)) * est_h + std::min(dy, est_h - 1)]);
  };
  for (size_t n = 0; n < nn; n++)
    arr[n] = src_arr[n] >= 0 ? float(src_arr[n]) : 0.f;
  for (size_t i = 0; i < order.size(); i++) {
    float a = 0;
    for (uint32_t k = in_begin[i]; k < in_begin[i + 1]; k++)
      a = std::max(a, arr[ins[k].net] + wire(ins[k].net, ins[k].sink) + ins[k].delay);
    for (uint32_t k = out_begin[i]; k < out_begin[i + 1]; k++)
      arr[outs[k]] = a;
  }
  float dmax = 0;
  for (const End &e : ends)
    dmax = std::max(dmax, arr[e.net] + wire(e.net, e.sink) + e.tsu);
  crit.assign(m.net_raw.size(), 0.f);
  if (dmax <= 0)
    return 0;
  const float INF = 1e30f;
  // Slack per connection: required at the sink minus arrival there.
  auto note = [&](int32_t n, float slack) {
    int32_t pn = m.raw_pnet[n];
    if (pn < 0)
      return;
    float c = std::min(1.f, std::max(0.f, 1.f - slack / dmax));
    crit[pn] = std::max(crit[pn], c);
  };
  std::fill(req.begin(), req.end(), INF);
  for (const End &e : ends) {
    float w = wire(e.net, e.sink);
    float r = dmax - e.tsu - w;
    req[e.net] = std::min(req[e.net], r);
    note(e.net, dmax - e.tsu - (arr[e.net] + w));
  }
  for (size_t i = order.size(); i-- > 0;) {
    float r = INF;
    for (uint32_t k = out_begin[i]; k < out_begin[i + 1]; k++)
      r = std::min(r, req[outs[k]]);
    if (r >= INF)
      continue;
    for (uint32_t k = in_begin[i]; k < in_begin[i + 1]; k++) {
      int32_t n = ins[k].net;
      float w = wire(n, ins[k].sink);
      req[n] = std::min(req[n], r - ins[k].delay - w);
      note(n, r - ins[k].delay - (arr[n] + w));
    }
  }
  return dmax;
}

} // namespace qcv::place
