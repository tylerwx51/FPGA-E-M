// B2: MLAB memory legality and packing (docs/mlab.md section 5).
#include "alm/alm.h"
#include "blocks/mlab/mlab.h"
#include "blocks/mlab/mlab_legal.h"
#include "netlist/netlist.h"

#include <algorithm>

namespace qcv {
namespace mlab {

using namespace alm;

namespace {
alm::Net net_or_none(const Netlist &nl, uint32_t c, const char *port, int bit = 0) {
  int32_t n = nl.pin_net(c, port, bit);
  return n >= NET_FIRST_REAL ? n : NO_NET;
}
} // namespace

void fill_half_req(const Netlist &nl, uint32_t c, std::vector<int32_t> &in0, std::vector<int32_t> &in1) {
  in0.clear();
  in1.clear();
  for (int i = 0; i < ABITS; i++)
    in0.push_back(net_or_none(nl, c, "B1ADDR", i));
  in1.push_back(net_or_none(nl, c, "A1DATA"));
  for (int i = 0; i < ABITS; i++)
    in1.push_back(net_or_none(nl, c, "A1ADDR", i));
  in1.push_back(net_or_none(nl, c, "A1EN"));
  in1.push_back(net_or_none(nl, c, "CLK1"));
}

bool check_alm(const AlmReq &req, const int32_t pind[2], AlmResult &res) {
  (void)pind;
  auto fail = [&](const std::string &w) {
    res.ok = false;
    res.why = w;
    return false;
  };
  if (req.topo != AlmReq::HALVES)
    return fail("MLAB memory ALM with a 6-LUT");
  const std::vector<alm::Net> *ra = nullptr, *wp = nullptr;
  for (int h = 0; h < 2; h++) {
    const HalfReq &H = req.h[h];
    if (H.kind == HalfKind::LUT || H.kind == HalfKind::ARITH)
      return fail("logic and MLAB memory in one ALM (all ALMs of a memory LAB are in RAM mode)");
    if (H.kind != HalfKind::MLAB)
      continue;
    if (H.in0.size() == ABITS) {
      if (ra && *ra != H.in0)
        return fail("the two halves of an MLAB ALM read different addresses (pins A B C D F0 are shared)");
      ra = &H.in0;
    }
    if (H.in1.size() == 3 + ABITS) {
      if (wp && !std::equal(wp->begin() + 1, wp->end(), H.in1.begin() + 1))
        return fail("the two halves of an MLAB ALM have different write ports");
      wp = &H.in1;
    }
  }
  for (int i = 0; i < 4; i++) {
    const RegReq &r = req.r[i];
    if (!r.used)
      continue;
    int h = i / 2;
    if (i == 1 || i == 2)
      return fail(std::string(i == 1 ? "t.ff1" : "b.ff0") + " holds the MLAB's write data (pin path, clock line 0)");
    if (r.pin)
      return fail("pin-path register in an MLAB ALM (E0/E1 carry the write data)");
    if (req.h[h].kind != HalfKind::MLAB)
      return fail("read register without a memory bit in its half");
    if (!r.ctl.ena.none() || !r.ctl.aclr.none() || !r.ctl.sclr.none() || !r.ctl.sload.none())
      return fail("MLAB read register with an enable, clear or load (clock line 2 has none)");
    if (r.ctl.clk.inv)
      return fail("MLAB read register on an inverted clock");
    if (wp && r.ctl.clk.net != (*wp)[2 + ABITS])
      return fail("MLAB read register on another clock than the write clock");
  }
  res.mode[0] = res.mode[1] = HalfMode::ANY;
  if (ra)
    for (int k = 0; k < ABITS; k++)
      if ((*ra)[k] >= 0)
        res.pin[size_t(raddr_pin[k])] = (*ra)[k]; // lab::Pin and alm::Pin share the order
  for (int h = 0; h < 2; h++)
    if (req.h[h].kind == HalfKind::MLAB && req.h[h].in1.size() == 3 + ABITS && req.h[h].in1[0] >= 0)
      res.pin[h ? PE1 : PE0] = req.h[h].in1[0];
  return true;
}

void summarize(const AlmReq &req, AlmSummary &s) {
  const std::vector<alm::Net> *wp = nullptr;
  for (int h = 0; h < 2; h++)
    if (req.h[h].kind == HalfKind::MLAB && req.h[h].in1.size() == 3 + ABITS)
      wp = &req.h[h].in1;
  if (!wp)
    return;
  alm::Net we = (*wp)[1 + ABITS], clk = (*wp)[2 + ABITS];
  Sig c;
  c.net = clk;
  c.global = true; // the encoder takes the write clock from CLKIN only
  Line w{c, Sig{}};
  if (we >= 0) {
    w.ena.net = we;
  }
  bool have = false;
  for (int i = 0; i < s.nlines; i++)
    have |= s.line[i] == w;
  if (!have && s.nlines < 2)
    s.line[s.nlines++] = w;
  for (int i = 1; i <= 1 + ABITS; i++)
    if ((*wp)[size_t(i)] >= 0)
      s.in.push_back((*wp)[size_t(i)]);
  std::sort(s.in.begin(), s.in.end());
  s.in.erase(std::unique(s.in.begin(), s.in.end()), s.in.end());
}

PackGroups prepack_groups(const Netlist &nl, bool regs, const std::vector<uint8_t> *taken) {
  PackGroups G;
  std::map<std::vector<int32_t>, std::vector<uint32_t>> groups;
  for (uint32_t c = 0; c < nl.cells.size(); c++) {
    if (nl.cells[c].kind != CellKind::MLAB)
      continue;
    std::vector<int32_t> key;
    for (const char *port : {"A1ADDR", "B1ADDR"})
      for (int b = 0; b < ABITS; b++)
        key.push_back(nl.pin_net(c, port, b));
    for (const char *port : {"A1EN", "CLK1"})
      key.push_back(nl.pin_net(c, port));
    groups[key].push_back(c);
  }
  // Read registers: FFs by D net.
  std::map<int32_t, std::vector<uint32_t>> ff_by_d;
  if (regs)
    for (uint32_t c = 0; c < nl.cells.size(); c++)
      if (nl.cells[c].kind == CellKind::FF && !(taken && (*taken)[c]))
        ff_by_d[nl.pin_net(c, "DATAIN")].push_back(c);
  std::vector<uint8_t> used(nl.cells.size(), 0);
  auto rreg_for = [&](uint32_t cell) -> int32_t {
    int32_t rd = nl.pin_net(cell, "B1DATA");
    auto it = ff_by_d.find(rd);
    if (rd < NET_FIRST_REAL || it == ff_by_d.end())
      return -1;
    int32_t clk = nl.pin_net(cell, "CLK1");
    for (uint32_t f : it->second) {
      auto pinv = [&](const char *p, int32_t dflt) {
        int32_t n = nl.pin_net(f, p);
        return n < 0 ? dflt : n;
      };
      if (used[f] || pinv("CLK", -1) != clk || pinv("ENA", NET_CONST1) != NET_CONST1 ||
          pinv("ACLR", NET_CONST1) != NET_CONST1 || pinv("SCLR", NET_CONST0) != NET_CONST0 ||
          pinv("SLOAD", NET_CONST0) != NET_CONST0 || nl.pin_net(f, "Q") < NET_FIRST_REAL)
        continue;
      used[f] = 1;
      G.regs.push_back(f);
      return int32_t(f);
    }
    return -1;
  };
  for (auto &g : groups) {
    auto &cells = g.second;
    for (size_t i = 0; i < cells.size(); i += 2 * ALMS_PER_LAB) {
      std::vector<PackAlm> lab;
      for (size_t j = i; j < cells.size() && j < i + 2 * ALMS_PER_LAB; j += 2) {
        PackAlm p;
        for (int h = 0; h < 2 && j + size_t(h) < cells.size() && j + size_t(h) < i + 2 * ALMS_PER_LAB; h++) {
          p.cell[h] = int32_t(cells[j + size_t(h)]);
          if (regs)
            p.rreg[h] = rreg_for(cells[j + size_t(h)]);
        }
        lab.push_back(p);
      }
      G.labs.push_back(lab);
    }
  }
  return G;
}

} // namespace mlab
} // namespace qcv
