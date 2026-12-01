// K5: timing graph construction (see sta.h).
#include "asm/devextra.h"
#include "sta/sta.h"
#include "util/text.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <unordered_map>

namespace qcv::sta {

namespace {
double secs_since(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

bool is_alm_bt(block_type_t bt) { return bt == CV::LAB || bt == CV::MLAB; }

// Physical ALM input class of a port: 0..5 = A B C D E F, -1 otherwise.
int phys_class(port_type_t pt) {
  switch (pt) {
  case CV::A: return 0;
  case CV::B: return 1;
  case CV::C: return 2;
  case CV::D: return 3;
  case CV::E0: case CV::E1: return 4;
  case CV::F0: case CV::F1: return 5;
  default: return -1;
  }
}
// Whether a LUT of `nin` inputs (bit v = output for input value v, input 0
// the LSB) depends on input i. Inputs it ignores get no timing arc.
bool lut_depends(uint64_t mask, int nin, int i) {
  for (uint32_t v = 0; v < (1u << nin); v++)
    if (!(v >> i & 1) && ((mask >> v) & 1) != ((mask >> (v | (1u << i))) & 1))
      return true;
  return false;
}
bool is_lab_wide(port_type_t pt) { return pt == CV::DATAIN || pt == CV::CLKIN || pt == CV::ACLR; }

} // namespace

Sta::Sta(const Netlist &nl, const PackedNetlist &pack, const PlaceFile &place, const RouteFile *route,
         const Sdc &sdc, Device &dev, const StaOptions &opt)
    : nl_(nl), pack_(pack), place_(place), route_(route), sdc_(sdc), dev_(dev), opt_(opt) {}

// ------------------------------------------------------------------ cells

void Sta::map_cells() {
  cell_site_.assign(nl_.cells.size(), -1);
  cell_obj_.assign(nl_.cells.size(), std::string());
  std::unordered_map<std::string, int32_t> obj_site;
  for (const auto &p : place_.objs) {
    if (!p.placed)
      continue;
    Site s = p.site;
    if (place_.header.relative)
      continue; // relative files must be translated by the caller
    sites_.push_back(s);
    obj_site[p.obj] = int32_t(sites_.size() - 1);
  }
  auto bind = [&](const std::string &cell, const std::string &obj) {
    if (cell.empty())
      return;
    int32_t c = nl_.find_cell(cell);
    if (c < 0)
      return;
    cell_obj_[size_t(c)] = obj;
    auto it = obj_site.find(obj);
    if (it != obj_site.end())
      cell_site_[size_t(c)] = it->second;
  };
  for (const auto &a : pack_.alms) {
    for (const auto &c : a.cell)
      bind(c, a.name);
    for (const auto &c : a.absorbed)
      bind(c, a.name);
  }
  for (const auto &b : pack_.blocks)
    for (const auto &r : b.roles)
      if (r.first.rfind("x.", 0) != 0)
        bind(r.second, b.name);
}

// ------------------------------------------------------------------ routing delays

void Sta::route_delays(DelayModel &model, const RouteFile &route, const std::vector<int32_t> *only) {
  auto t0 = std::chrono::steady_clock::now();
  CV &cv = dev_.cv();
  if (!only) {
    cv.clear();
    node_owner_.clear();
    net_nodes_.assign(nl_.nets.size(), {});
  }
  net_pins_.resize(nl_.nets.size());
  net_routed_.resize(nl_.nets.size(), 0);
  std::vector<uint8_t> want;
  if (only) {
    want.assign(nl_.nets.size(), 0);
    for (int32_t n : *only)
      want[size_t(n)] = 1;
  }
  // Pass 1: configure the routing muxes, collect the links.
  struct NetWork {
    int32_t net;
    const RoutedNet *rn;
    size_t link0, pin0;
    std::vector<rnode_t> nodes;
  };
  std::vector<NetWork> work;
  std::vector<DelayModel::LinkReq> reqs;
  size_t unknown_nets = 0, bad_links = 0;
  for (const auto &rnet : route.nets) {
    int32_t net = nl_.find_net(rnet.name);
    if (net < 0) {
      unknown_nets++;
      continue;
    }
    if (only && !want[size_t(net)])
      continue;
    NetWork w{net, &rnet, reqs.size(), 0, {}};
    w.nodes.resize(rnet.nodes.size());
    for (size_t i = 0; i < rnet.nodes.size(); i++)
      w.nodes[i] = rnet.nodes[i].rnode();
    if (!only || !configured_) {
      for (size_t i = 0; i < rnet.nodes.size(); i++)
        if (rnet.parent[i] >= 0 && !try_link(cv, w.nodes[size_t(rnet.parent[i])], w.nodes[i]))
          bad_links++;
    }
    net_nodes_.resize(nl_.nets.size());
    net_nodes_[size_t(net)] = w.nodes;
    for (rnode_t r : w.nodes)
      node_owner_[r] = net;
    work.push_back(std::move(w));
  }
  // The root's input wave: the LAB output stage of a register or of a LUT,
  // known from the netlist driver rather than the (unset) LAB bits.
  auto root_wave = [&](int32_t net, rnode_t rn) {
    pnode_t pn = cv.rnode_to_pnode(rn);
    if (!pn || !is_alm_bt(CV::pn2bt(pn)))
      return InWave::NONE;
    port_type_t pt = CV::pn2pt(pn);
    bool local = pt == CV::FFT1L || pt == CV::FFB1L;
    if (pt != CV::FFT0 && pt != CV::FFT1 && pt != CV::FFT1L && pt != CV::FFB0 && pt != CV::FFB1 && pt != CV::FFB1L)
      return InWave::NONE;
    const Net &n = nl_.nets[size_t(net)];
    bool ff = n.dkind == DriverKind::CELL && nl_.cells[nl_.pins[size_t(n.driver)].cell].kind == CellKind::FF;
    return ff ? (local ? InWave::LAB_FF_L : InWave::LAB_FF_G) : (local ? InWave::LAB_COMB_L : InWave::LAB_COMB_G);
  };
  for (auto &w : work) {
    const RoutedNet &rnet = *w.rn;
    w.link0 = reqs.size();
    for (size_t i = 0; i < rnet.nodes.size(); i++) {
      int32_t p = rnet.parent[i];
      if (p >= 0)
        reqs.push_back({w.nodes[size_t(p)], w.nodes[i], rnet.parent[size_t(p)] < 0 ? root_wave(w.net, w.nodes[size_t(p)]) : InWave::NONE});
    }
    w.pin0 = reqs.size();
    for (const auto &pin : rnet.pins) {
      rnode_t x = cv.pnode_to_rnode(pin.pnode());
      // the pin's own node: its delay to the block input
      bool root = false;
      for (size_t i = 0; i < rnet.nodes.size(); i++)
        if (w.nodes[i] == x) {
          root = rnet.parent[i] < 0;
          break;
        }
      reqs.push_back({x, 0, root ? root_wave(w.net, x) : InWave::NONE});
    }
  }
  std::vector<LinkDelay> ld;
  model.links(reqs, ld, opt_.threads);
  // Pass 2: arrival at each tree node's input, then at each pin.
  size_t missing = 0;
  for (auto &w : work) {
    const RoutedNet &rnet = *w.rn;
    size_t n = rnet.nodes.size();
    std::vector<int32_t> dmax(n, 0), dmin(n, 0);
    std::unordered_map<rnode_t, uint32_t> idx;
    idx.reserve(n * 2);
    size_t li = w.link0;
    for (size_t i = 0; i < n; i++) {
      idx[w.nodes[i]] = uint32_t(i);
      int32_t p = rnet.parent[i];
      if (p >= 0) {
        dmax[i] = dmax[size_t(p)] + ld[li].max();
        dmin[i] = dmin[size_t(p)] + ld[li].min();
        li++;
      }
    }
    auto &pins = net_pins_[size_t(w.net)];
    pins.clear();
    for (size_t k = 0; k < rnet.pins.size(); k++) {
      const PortNode &pn = rnet.pins[k];
      rnode_t x = cv.pnode_to_rnode(pn.pnode());
      auto it = idx.find(x);
      const LinkDelay &own = ld[w.pin0 + k];
      if (it == idx.end()) {
        // Dedicated connection (no routing node): zero delay.
        if (x)
          missing++;
        pins.push_back(RoutePin{pn, 0, 0});
        continue;
      }
      pins.push_back(RoutePin{pn, dmax[it->second] + own.max(), dmin[it->second] + own.min()});
    }
    net_routed_[size_t(w.net)] = 1;
  }
  if (!only)
    configured_ = true;
  counts.missing_pins += missing;
  if (unknown_nets)
    notes.push_back(std::to_string(unknown_nets) + " routed nets are not netlist nets (ignored)");
  if (bad_links)
    notes.push_back(std::to_string(bad_links) + " route links could not be set in the device model");
  t_route += secs_since(t0);
}

// ------------------------------------------------------------------ net sink delays

std::vector<int64_t> Sta::pin_slacks(int32_t net, const std::vector<PortNode> &pins) const {
  std::vector<int64_t> r(pins.size(), INT64_MAX);
  std::vector<uint8_t> hit(pins.size(), 0);
  int64_t worst = INT64_MAX;
  if (net < 0 || size_t(net) >= nl_.nets.size())
    return r;
  const Net &n = nl_.nets[size_t(net)];
  for (uint32_t k = n.sink_begin; k < n.sink_end; k++) {
    uint32_t sp = nl_.sinks[k];
    if (sp >= nl_.pins.size())
      continue;
    int64_t sl = node_slack(sp);
    worst = std::min(worst, sl);
    const Pin &p = nl_.pins[sp];
    const Cell &sc = nl_.cells[p.cell];
    int32_t ss = cell_site_[p.cell];
    if (ss < 0)
      continue;
    const Site &s = sites_[size_t(ss)];
    const std::string &port = nl_.port_names[p.port];
    bool alm = is_alm_bt(s.bt);
    bool ctrl = sc.kind == CellKind::FF && (port == "ENA" || port == "SCLR" || port == "SLOAD" || port == "ACLR" || port == "CLK");
    for (size_t i = 0; i < pins.size(); i++) {
      const PortNode &pn = pins[i];
      if (pn.x != s.x || pn.y != s.y)
        continue;
      if (alm && is_alm_bt(pn.bt)) {
        if (ctrl ? !is_lab_wide(pn.port.pt) : (pn.bindex != s.z || phys_class(pn.port.pt) < 0))
          continue;
      } else if (pn.bt != s.bt)
        continue;
      hit[i] = 1;
      r[i] = std::min(r[i], sl);
    }
  }
  for (size_t i = 0; i < pins.size(); i++)
    if (!hit[i])
      r[i] = worst;
  return r;
}

void Sta::sink_delay(DelayModel &model, int32_t net, uint32_t sink_pin, int32_t &dmax, int32_t &dmin, int &phys) {
  const Pin &sp = nl_.pins[sink_pin];
  const Cell &sc = nl_.cells[sp.cell];
  const std::string &port = nl_.port_names[sp.port];
  phys = -1;
  dmax = dmin = 0;
  const Net &n = nl_.nets[size_t(net)];
  int32_t dcell = n.dkind == DriverKind::CELL ? int32_t(nl_.pins[size_t(n.driver)].cell) : -1;
  int32_t ss = cell_site_[sp.cell];
  int32_t ds = dcell >= 0 ? cell_site_[size_t(dcell)] : -1;
  // Same ALM, or inside one block (DSP input/output registers and multipliers).
  bool same_alm = ss >= 0 && ds >= 0 && sites_[size_t(ss)] == sites_[size_t(ds)];
  // Carry and other ALM-internal connections.
  if (dcell >= 0 && nl_.port_names[nl_.pins[size_t(n.driver)].port] == "CO" && port == "CI") {
    if (ss >= 0 && ds >= 0 && (sites_[size_t(ss)].x != sites_[size_t(ds)].x || sites_[size_t(ss)].y != sites_[size_t(ds)].y))
      dmax = dmin = ct_.carry_lab;
    counts.internal_conns++;
    return;
  }
  const double rs = ct_.route_scale;
  if (net_routed_.size() > size_t(net) && net_routed_[size_t(net)] && ss >= 0) {
    const Site &s = sites_[size_t(ss)];
    const auto &pins = net_pins_[size_t(net)];
    bool alm = is_alm_bt(s.bt);
    bool ctrl = sc.kind == CellKind::FF && (port == "ENA" || port == "SCLR" || port == "SLOAD" || port == "ACLR" || port == "CLK");
    bool lut = sc.kind >= CellKind::ALUT2 && sc.kind <= CellKind::ALUT6;
    bool opaque_exact = sc.kind == CellKind::OTHER || sc.kind == CellKind::BLACKBOX;
    int best = -1;
    int64_t best_cost = INT64_MIN;
    for (size_t i = 0; i < pins.size(); i++) {
      const PortNode &pn = pins[i].pn;
      if (pn.x != s.x || pn.y != s.y)
        continue;
      if (alm && is_alm_bt(pn.bt)) {
        if (ctrl) {
          if (!is_lab_wide(pn.port.pt))
            continue;
        } else {
          if (pn.bindex != s.z || phys_class(pn.port.pt) < 0)
            continue;
        }
      } else if (opaque_exact) {
        // QCV_OPAQUE_* ports are named PORT[.b<bindex>], bit = pindex.
        std::string want = CV::port_type_names[pn.port.pt];
        if (pn.bindex >= 0)
          want += ".b" + std::to_string(pn.bindex);
        if (want != port || (pn.port.index >= 0 ? pn.port.index : 0) != sp.bit)
          continue;
      } else if (pn.bt != s.bt) {
        continue;
      }
      int pc = phys_class(pn.port.pt);
      int64_t cost = pins[i].dmax + (lut && pc >= 0 ? ct_.lut_max[size_t(pc)] : 0);
      if (cost > best_cost) {
        best_cost = cost;
        best = int(i);
      }
    }
    if (best < 0 && !alm && !pins.empty()) {
      // Pads behind the hard memory controller, blocks reached through another tile.
      for (size_t i = 0; i < pins.size(); i++)
        if (pins[i].dmax > best_cost) {
          best_cost = pins[i].dmax;
          best = int(i);
        }
    }
    if (best >= 0) {
      dmax = int32_t(pins[size_t(best)].dmax * rs);
      dmin = int32_t(pins[size_t(best)].dmin * rs);
      phys = phys_class(pins[size_t(best)].pn.port.pt);
      counts.routed_conns++;
      return;
    }
  }
  if (same_alm || n.dkind == DriverKind::CONST) {
    counts.internal_conns++;
    return;
  }
  // Not routed: placement estimate. A global clock tree has no meaningful
  // distance estimate (its insertion is common to all registers): zero.
  if (net_clock_.size() > size_t(net) && net_clock_[size_t(net)] >= 0) {
    counts.est_conns++;
    return;
  }
  if (ss >= 0 && ds >= 0) {
    const Site &a = sites_[size_t(ds)], &b = sites_[size_t(ss)];
    dmax = int32_t(model.estimate(a.x, a.y, b.x, b.y) * rs);
    dmin = int32_t(dmax * 0.9);
  }
  counts.est_conns++;
}

// ------------------------------------------------------------------ graph

void Sta::build(DelayModel &model) {
  ct_ = model.cells;
  if (!opt_.timing.empty()) {
    ct_.set(opt_.timing);
    model.cells = ct_;
  }
  map_cells();
  if (route_)
    route_delays(model, *route_, nullptr);
  auto t0 = std::chrono::steady_clock::now();
  build_clocks();
  tag_clock_nets();
  build_graph(model);
  clock_arrivals(model);
  apply_exceptions();
  topo_sort();
  t_graph += secs_since(t0);
}

int32_t Sta::port_node(int port, int bit) const { return port_node_base_[size_t(port)] + bit; }

void Sta::build_graph(DelayModel &model) {
  size_t npins = nl_.pins.size();
  port_node_base_.clear();
  uint32_t nn = uint32_t(npins);
  for (const auto &p : nl_.ports) {
    port_node_base_.push_back(int32_t(nn));
    nn += uint32_t(p.nets.size());
  }
  n_nodes_ = nn;
  pin_phys_.assign(npins, -1);
  edges_.clear();
  // Input-port bit driving each net; output-port bits read by each net.
  std::unordered_map<int32_t, std::vector<uint32_t>> out_ports;
  std::vector<int32_t> net_in_port(nl_.nets.size(), -1);
  for (size_t p = 0; p < nl_.ports.size(); p++)
    for (size_t b = 0; b < nl_.ports[p].nets.size(); b++) {
      int32_t net = nl_.ports[p].nets[b];
      if (net < NET_FIRST_REAL)
        continue;
      uint32_t node = uint32_t(port_node_base_[p]) + uint32_t(b);
      if (nl_.ports[p].dir == PinDir::IN || nl_.ports[p].dir == PinDir::INOUT)
        net_in_port[size_t(net)] = int32_t(node);
      if (nl_.ports[p].dir == PinDir::OUT || nl_.ports[p].dir == PinDir::INOUT)
        out_ports[net].push_back(node);
    }

  auto pname = [&](const Pin &p) -> const std::string & { return nl_.port_names[p.port]; };
  // Net edges.
  for (size_t net = NET_FIRST_REAL; net < nl_.nets.size(); net++) {
    const Net &n = nl_.nets[net];
    uint32_t from;
    if (n.dkind == DriverKind::CELL) {
      // A clock buffer output may also be listed as an opaque clock mux's
      // output; take the driver the netlist chose.
      from = uint32_t(n.driver);
    } else if (net_in_port[net] >= 0) {
      from = uint32_t(net_in_port[net]);
    } else {
      continue;
    }
    if (net_clock_[net] >= 0 && n.dkind == DriverKind::CELL &&
        nl_.cells[nl_.pins[size_t(n.driver)].cell].kind == CellKind::CLKBUF)
      continue; // clock tree: handled by clock_arrivals()
    for (uint32_t si = n.sink_begin; si < n.sink_end; si++) {
      uint32_t sp = nl_.sinks[si];
      const Pin &pin = nl_.pins[sp];
      const Cell &c = nl_.cells[pin.cell];
      if (pin.dir == PinDir::OUT)
        continue;
      if ((c.kind == CellKind::FF && pname(pin) == "CLK") || c.kind == CellKind::CLKBUF)
        continue;
      int32_t dmax, dmin;
      int phys;
      sink_delay(model, int32_t(net), sp, dmax, dmin, phys);
      pin_phys_[sp] = int8_t(phys);
      bool carry = pname(pin) == "CI";
      edges_.push_back(TEdge{from, sp, dmax, dmin, carry ? EdgeKind::CARRY : EdgeKind::NET, int32_t(net)});
    }
    auto it = out_ports.find(int32_t(net));
    if (it != out_ports.end())
      for (uint32_t node : it->second)
        edges_.push_back(TEdge{from, node, 0, 0, EdgeKind::NET, int32_t(net)});
  }

  // Cell arcs.
  const double cs = ct_.cell_scale;
  auto arc = [&](uint32_t a, uint32_t b, int dmax, int dmin) {
    edges_.push_back(TEdge{a, b, int32_t(dmax * cs), int32_t(dmin * cs), EdgeKind::CELL, -1});
  };
  for (size_t ci = 0; ci < nl_.cells.size(); ci++) {
    const Cell &c = nl_.cells[ci];
    auto find_pin = [&](const char *port, int bit = 0) -> int32_t {
      for (uint32_t p = c.pin_begin; p < c.pin_end; p++)
        if (pname(nl_.pins[p]) == port && nl_.pins[p].bit == bit)
          return int32_t(p);
      return -1;
    };
    auto live = [&](uint32_t p) { return nl_.pins[p].net >= NET_FIRST_REAL; };
    switch (c.kind) {
    case CellKind::ALUT2: case CellKind::ALUT3: case CellKind::ALUT4: case CellKind::ALUT5: case CellKind::ALUT6: {
      int nin = int(c.kind) - int(CellKind::ALUT2) + 2;
      int32_t q = find_pin("Q");
      if (q < 0)
        break;
      static const char *in_names[] = {"A", "B", "C", "D", "E", "F"};
      uint64_t mask = nl_.lut_mask(uint32_t(ci));
      for (int i = 0; i < nin; i++) {
        int32_t p = find_pin(in_names[i]);
        if (p < 0 || !live(uint32_t(p)) || !lut_depends(mask, nin, i))
          continue;
        int dmax, dmin;
        lut_arc(uint32_t(p), dmax, dmin);
        arc(uint32_t(p), uint32_t(q), dmax, dmin);
      }
      break;
    }
    case CellKind::NOT: {
      // Absorbed inversion of a LAB control line (or an unpacked inverter).
      int32_t a = find_pin("A"), q = find_pin("Q");
      if (a >= 0 && q >= 0)
        arc(uint32_t(a), uint32_t(q), cell_site_[ci] >= 0 ? 0 : ct_.lut_max[5], 0);
      break;
    }
    case CellKind::ALUT_ARITH: {
      static const char *in_names[] = {"A", "B", "C", "D0", "D1", "CI"};
      int32_t co = find_pin("CO"), so = find_pin("SO");
      // q0 = LUT0 >> {D0, C, B, A}, q1 = LUT1 >> {D1, C, B, A} (Yosys alm_sim.v)
      uint64_t l0 = nl_.param_bits(uint32_t(ci), "LUT0"), l1 = nl_.param_bits(uint32_t(ci), "LUT1");
      bool dep[6];
      for (int i = 0; i < 3; i++)
        dep[i] = lut_depends(l0, 4, i) || lut_depends(l1, 4, i);
      dep[3] = lut_depends(l0, 4, 3);
      dep[4] = lut_depends(l1, 4, 3);
      dep[5] = true;
      for (int i = 0; i < 6; i++) {
        int32_t p = find_pin(in_names[i]);
        if (p < 0 || !live(uint32_t(p)) || !dep[i])
          continue;
        if (co >= 0 && live(uint32_t(co)))
          arc(uint32_t(p), uint32_t(co), ct_.arith_co[size_t(i)], int(ct_.arith_co[size_t(i)] * 0.93));
        if (so >= 0)
          arc(uint32_t(p), uint32_t(so), ct_.arith_so[size_t(i)], int(ct_.arith_so[size_t(i)] * 0.93));
      }
      break;
    }
    case CellKind::IB: case CellKind::IO: {
      int32_t pad = find_pin("PAD"), o = find_pin("O");
      if (pad >= 0 && o >= 0)
        arc(uint32_t(pad), uint32_t(o), ct_.io_in, int(ct_.io_in * 0.9));
      if (c.kind == CellKind::IB)
        break;
      [[fallthrough]];
    }
    case CellKind::OB: {
      int32_t i = find_pin("I"), pad = find_pin("PAD");
      if (i >= 0 && pad >= 0)
        arc(uint32_t(i), uint32_t(pad), ct_.io_out, int(ct_.io_out * 0.9));
      break;
    }
    case CellKind::MLAB: {
      // Read port: asynchronous address -> data (nextpnr-mistral's numbers);
      // the write port is a registered boundary (checks added with the clocks).
      int32_t q = find_pin("B1DATA");
      static const int rd[5] = {487, 475, 382, 284, 96};
      for (int b = 0; b < 5 && q >= 0; b++) {
        int32_t p = find_pin("B1ADDR", b);
        if (p >= 0 && live(uint32_t(p)))
          arc(uint32_t(p), uint32_t(q), rd[b], int(rd[b] * 0.9));
      }
      break;
    }
    case CellKind::MUL9X9: case CellKind::MUL18X18: case CellKind::MUL27X27: {
      // Placeholder: combinational multiplier, every input to every output.
      std::vector<uint32_t> ins, outs;
      for (uint32_t p = c.pin_begin; p < c.pin_end; p++) {
        if (!live(p))
          continue;
        (nl_.pins[p].dir == PinDir::OUT ? outs : ins).push_back(p);
      }
      for (uint32_t a : ins)
        for (uint32_t b : outs)
          edges_.push_back(TEdge{a, b, 3000, 2000, EdgeKind::PLACEHOLDER, -1});
      break;
    }
    default:
      break;
    }
  }
  counts.nodes = n_nodes_;
  counts.edges = edges_.size();
}

// LUT input -> output delay of an ALUTn input pin: by the physical ALM input
// the routing used; an ALM-internal input (7-input mux, share) gets
// lut_internal; an unrouted one sits on physical input 6 - n + i (logical
// input i of an n-input LUT, nextpnr's packing). Unscaled (cell_scale applies).
void Sta::lut_arc(uint32_t p, int &dmax, int &dmin) const {
  const Pin &pin = nl_.pins[p];
  const Cell &c = nl_.cells[pin.cell];
  int nin = int(c.kind) - int(CellKind::ALUT2) + 2;
  int ph = pin_phys_[p];
  if (ph >= 0) {
    dmax = ct_.lut_max[size_t(ph)];
    dmin = ct_.lut_min[size_t(ph)];
    return;
  }
  const Net &in = nl_.nets[size_t(pin.net)];
  bool internal = in.dkind == DriverKind::CELL && cell_site_[pin.cell] >= 0 &&
                  cell_site_[nl_.pins[size_t(in.driver)].cell] == cell_site_[pin.cell];
  if (internal) {
    dmax = dmin = ct_.lut_internal;
    return;
  }
  int i = nl_.port_names[pin.port][0] - 'A';
  int k = std::max(0, std::min(5, 6 - nin + i));
  dmax = ct_.lut_max[size_t(k)];
  dmin = ct_.lut_min[size_t(k)];
}

void Sta::topo_sort() {
  // CSR both ways.
  in_beg_.assign(n_nodes_ + 1, 0);
  out_beg_.assign(n_nodes_ + 1, 0);
  for (const auto &e : edges_) {
    in_beg_[e.to + 1]++;
    out_beg_[e.from + 1]++;
  }
  for (uint32_t i = 0; i < n_nodes_; i++) {
    in_beg_[i + 1] += in_beg_[i];
    out_beg_[i + 1] += out_beg_[i];
  }
  in_idx_.assign(edges_.size(), 0);
  out_idx_.assign(edges_.size(), 0);
  {
    std::vector<uint32_t> fi(in_beg_.begin(), in_beg_.end() - 1), fo(out_beg_.begin(), out_beg_.end() - 1);
    for (uint32_t e = 0; e < edges_.size(); e++) {
      in_idx_[fi[edges_[e].to]++] = e;
      out_idx_[fo[edges_[e].from]++] = e;
    }
  }
  // Kahn; nodes left over sit on combinational loops: break their
  // remaining in-edges (counted) and continue.
  std::vector<uint32_t> indeg(n_nodes_);
  for (uint32_t i = 0; i < n_nodes_; i++)
    indeg[i] = in_beg_[i + 1] - in_beg_[i];
  topo_.clear();
  topo_.reserve(n_nodes_);
  level_.assign(n_nodes_, 0);
  std::vector<uint8_t> done(n_nodes_, 0);
  std::vector<uint32_t> stack;
  for (uint32_t i = 0; i < n_nodes_; i++)
    if (!indeg[i])
      stack.push_back(i);
  std::vector<uint8_t> broken(edges_.size(), 0);
  size_t nbroken = 0;
  size_t head = 0;
  for (;;) {
    while (!stack.empty()) {
      uint32_t v = stack.back();
      stack.pop_back();
      topo_.push_back(v);
      done[v] = 1;
    }
    while (head < topo_.size()) {
      uint32_t v = topo_[head++];
      for (uint32_t k = out_beg_[v]; k < out_beg_[v + 1]; k++) {
        uint32_t e = out_idx_[k];
        if (broken[e])
          continue;
        uint32_t w = edges_[e].to;
        level_[w] = std::max(level_[w], level_[v] + 1);
        if (--indeg[w] == 0) {
          topo_.push_back(w);
          done[w] = 1;
        }
      }
    }
    if (topo_.size() == n_nodes_)
      break;
    // break a loop: the first unfinished node's unfinished in-edges
    uint32_t v = 0;
    while (done[v])
      v++;
    for (uint32_t k = in_beg_[v]; k < in_beg_[v + 1]; k++) {
      uint32_t e = in_idx_[k];
      if (!done[edges_[e].from] && !broken[e]) {
        broken[e] = 1;
        nbroken++;
        indeg[v]--;
      }
    }
    if (indeg[v] == 0)
      stack.push_back(v);
  }
  if (nbroken) {
    counts.loops_broken += nbroken;
    // Drop broken edges from the graph so propagation stays acyclic.
    std::vector<TEdge> kept;
    for (uint32_t e = 0; e < edges_.size(); e++)
      if (!broken[e])
        kept.push_back(edges_[e]);
    edges_.swap(kept);
    notes.push_back(std::to_string(nbroken) + " edges cut to break combinational loops");
    topo_sort(); // acyclic now: no further recursion
    return;
  }
  counts.edges = edges_.size();
}

} // namespace qcv::sta
