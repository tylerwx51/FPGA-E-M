// K5: clocks, clock arrival at registers, startpoints and checks, timing
// exceptions (see sta.h).
#include "sta/sta.h"
#include "util/text.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <numeric>
#include <unordered_map>

namespace qcv::sta {

namespace {

// Glob with * and ?; brackets are literal (Quartus get_ports {KEY[*]}).
bool glob(const char *p, const char *s) {
  for (;;) {
    if (*p == '*') {
      while (*p == '*')
        p++;
      if (!*p)
        return true;
      for (; *s; s++)
        if (glob(p, s))
          return true;
      return false;
    }
    if (!*s)
      return !*p;
    if (*p != '?' && *p != *s)
      return false;
    p++;
    s++;
  }
}
bool name_match(const std::string &pat, const std::string &name) {
  if (glob(pat.c_str(), name.c_str()))
    return true;
  // Quartus hierarchy separators against Yosys dotted names.
  if (pat.find('|') != std::string::npos) {
    std::string p2 = pat;
    std::replace(p2.begin(), p2.end(), '|', '.');
    return glob(p2.c_str(), name.c_str());
  }
  return false;
}

int64_t ns_to_ps(double ns) { return int64_t(std::llround(ns * 1000.0)); }

double parse_freq_mhz(const std::string &v) {
  // "74.250000 MHz", "50.0 MHz", "1000 kHz"
  double x = atof(v.c_str());
  if (v.find("kHz") != std::string::npos || v.find("KHz") != std::string::npos)
    return x / 1000.0;
  if (v.find("GHz") != std::string::npos)
    return x * 1000.0;
  return x;
}
} // namespace

// ------------------------------------------------------------------ FPLL bits

std::vector<PllCounters> read_fpll_bits(const std::string &path) {
  std::vector<PllCounters> out;
  std::string text;
  try {
    text = read_file(path);
  } catch (const std::exception &) {
    return out;
  }
  std::unordered_map<std::string, std::string> g;           // global muxes
  std::unordered_map<std::string, std::unordered_map<int, std::string>> c; // per counter
  std::string blk;
  auto flush = [&] {
    if (blk.empty() || blk.rfind("FPLL", 0) != 0)
      return;
    PllCounters pc;
    pc.block = blk;
    auto num = [](const std::string &s) { return s.empty() ? 0.0 : double(strtoull(s.c_str(), nullptr, 0)); };
    auto gv = [&](const char *k) { auto it = g.find(k); return it == g.end() ? std::string() : it->second; };
    double m = g.count("M_CNT_BYPASS_EN") && gv("M_CNT_BYPASS_EN") == "1" ? 1.0 : num(gv("M_CNT_HI_DIV_SETTING")) + num(gv("M_CNT_LO_DIV_SETTING"));
    double n = gv("N_CNT_BYPASS_EN") == "1" ? 1.0 : num(gv("N_CNT_HI_DIV_SETTING")) + num(gv("N_CNT_LO_DIV_SETTING"));
    if (n <= 0)
      n = 1;
    if (num(gv("DSM_OUT_SEL")) != 0)
      m += num(gv("FRACTIONAL_DIVISION_SETTING")) / 4294967296.0;
    pc.vco_mult = m / n;
    pc.vco_div = num(gv("VCO_DIV")) != 0 ? 2 : 1;
    for (int k = 0; k < 9; k++) {
      if (gv(("C" + std::to_string(k) + "_COUT_EN").c_str()) != "1")
        continue;
      auto &ck = c[std::to_string(k)];
      (void)ck;
      int div;
      auto cv = [&](const char *mux) {
        auto it = c.find(mux);
        if (it == c.end())
          return std::string();
        auto jt = it->second.find(k);
        return jt == it->second.end() ? std::string() : jt->second;
      };
      if (cv("BYPASS_EN") == "1")
        div = 1;
      else
        div = int(num(cv("DPRIO0_CNT_HI_DIV")) + num(cv("DPRIO0_CNT_LO_DIV")));
      if (div <= 0)
        div = 1;
      pc.counters.push_back({k, div});
    }
    out.push_back(pc);
  };
  for (auto line : split(text, '\n')) {
    auto f = split(line, ' ');
    if (f.size() >= 2 && f[0] == "block") {
      flush();
      blk = std::string(f[1]);
      g.clear();
      c.clear();
    } else if (f.size() >= 4 && f[0] == "bmux") {
      std::string mux(f[1]);
      if (f[2] == "-")
        g[mux] = std::string(f[3]);
      else
        c[mux][atoi(std::string(f[2]).c_str())] = std::string(f[3]);
    }
  }
  flush();
  return out;
}

// ------------------------------------------------------------------ clocks

void Sta::build_clocks() {
  clocks_.clear();
  n_base_clocks_ = -1;
  auto port_nets = [&](const SdcCollection &col, std::vector<int32_t> &nets) {
    for (const auto &pat : col.patterns) {
      bool found = false;
      for (const auto &p : nl_.ports)
        for (size_t b = 0; b < p.nets.size(); b++) {
          std::string bn = p.nets.size() == 1 ? p.name : p.name + "[" + std::to_string(b) + "]";
          if (name_match(pat, bn) || name_match(pat, p.name)) {
            nets.push_back(p.nets[b]);
            found = true;
          }
        }
      if (!found && (col.kind == "get_ports" || col.kind.empty())) {
        // The JTAG clock is not a top-level port after unfit or synthesis:
        // it is the TCK output of the JTAG block (CTRL TCKUTAP).
        if (pat == "altera_reserved_tck") {
          for (size_t pi = 0; pi < nl_.pins.size(); pi++) {
            const Pin &pin = nl_.pins[pi];
            const std::string &pn = nl_.port_names[pin.port];
            // TCKUTAP from unfit, tckutap on the cyclonev_jtag cell of synthesis (Q1: was missed)
            if (pin.dir == PinDir::OUT && (pn == "TCKUTAP" || pn == "tckutap" || pn == "tck") &&
                pin.net >= NET_FIRST_REAL) {
              nets.push_back(pin.net);
              found = true;
            }
          }
        }
      }
      if (!found && (col.kind == "get_nets" || col.kind == "get_pins")) {
        for (size_t n = NET_FIRST_REAL; n < nl_.nets.size(); n++)
          if (name_match(pat, nl_.nets[n].name)) {
            nets.push_back(int32_t(n));
            found = true;
          }
      }
      if (!found)
        notes.push_back("clock target '" + pat + "' matches nothing");
    }
  };
  for (const auto &c : sdc_.clocks) {
    ClockDef d;
    d.name = c.name;
    d.period = ns_to_ps(c.period_ns);
    d.rise = c.waveform.size() >= 1 ? ns_to_ps(c.waveform[0]) : 0;
    d.fall = c.waveform.size() >= 2 ? ns_to_ps(c.waveform[1]) : d.period / 2;
    port_nets(c.targets, d.nets);
    d.is_virtual = c.targets.patterns.empty();
    d.origin = sdc_.file + ":" + std::to_string(c.line) + " create_clock";
    clocks_.push_back(d);
  }
  auto clock_of_net = [&](int32_t net) -> int {
    for (size_t i = 0; i < clocks_.size(); i++)
      for (int32_t n : clocks_[i].nets)
        if (n == net)
          return int(i);
    return -1;
  };
  if (sdc_.derive_pll_clocks) {
    // Reference clock of a PLL: the clock on its refclk input when the
    // netlist shows it, else the only non-JTAG clock defined on a port.
    int ref_default = -1, nref = 0;
    for (size_t i = 0; i < clocks_.size(); i++)
      if (!clocks_[i].is_virtual && clocks_[i].name != "altera_reserved_tck") {
        ref_default = int(i);
        nref++;
      }
    if (nref > 1)
      notes.push_back("derive_pll_clocks: several candidate reference clocks; using " + clocks_[size_t(ref_default)].name);
    for (size_t ci = 0; ci < nl_.cells.size(); ci++) {
      const Cell &c = nl_.cells[ci];
      const std::string &type = nl_.type_names[c.type];
      if (type == "altera_pll") {
        int ref = ref_default;
        int32_t rn = nl_.pin_net(uint32_t(ci), "refclk");
        if (rn >= 0 && clock_of_net(rn) >= 0)
          ref = clock_of_net(rn);
        for (int k = 0; k < 18; k++) {
          int32_t on = nl_.pin_net(uint32_t(ci), "outclk", k);
          const Param *f = nl_.param(uint32_t(ci), "output_clock_frequency" + std::to_string(k));
          if (on < NET_FIRST_REAL || !f)
            continue;
          double mhz = parse_freq_mhz(f->value);
          if (mhz <= 0)
            continue;
          ClockDef d;
          d.name = c.name + "|outclk[" + std::to_string(k) + "]";
          d.period = int64_t(std::llround(1e6 / mhz));
          int64_t ph = 0;
          if (const Param *p = nl_.param(uint32_t(ci), "phase_shift" + std::to_string(k)))
            ph = atoll(p->value.c_str());
          d.rise = ph % std::max<int64_t>(1, d.period);
          d.fall = d.rise + d.period / 2;
          d.pll = true;
          d.nets.push_back(on);
          d.origin = "derive_pll_clocks " + c.name + " output " + std::to_string(k);
          clocks_.push_back(d);
        }
      } else if (type == "QCV_OPAQUE_FPLL") {
        if (opt_.bits.empty()) {
          notes.push_back("derive_pll_clocks: " + c.name + " has no side file (.bits) to read its counters");
          continue;
        }
        auto plls = read_fpll_bits(opt_.bits);
        const PllCounters *pc = nullptr;
        for (const auto &p : plls)
          if (p.block == c.name)
            pc = &p;
        if (!pc || ref_default < 0) {
          notes.push_back("derive_pll_clocks: no counter settings or reference clock for " + c.name);
          continue;
        }
        // Like Quartus: the VCO period truncated to 1 ps, outputs as multiples
        // (445.5 MHz -> 2.244 ns -> 13.464 ns for a divide by 6).
        double ref_ps = double(clocks_[size_t(ref_default)].period);
        int64_t vco_ps = int64_t(std::floor(ref_ps / pc->vco_mult * pc->vco_div));
        for (auto [k, div] : pc->counters) {
          int32_t on = nl_.pin_net(uint32_t(ci), "PLLCOUT", k);
          if (on < NET_FIRST_REAL)
            continue;
          ClockDef d;
          d.name = c.name + "|C" + std::to_string(k);
          d.period = vco_ps * div;
          d.rise = 0;  // phase presets are not decoded (docs/sta.md)
          d.fall = d.period / 2;
          d.pll = true;
          d.nets.push_back(on);
          d.origin = "derive_pll_clocks " + c.name + " counter C" + std::to_string(k) + " (VCO " +
                     std::to_string(vco_ps) + " ps / " + std::to_string(div) + ")";
          clocks_.push_back(d);
        }
      }
    }
  }
  for (const auto &g : sdc_.generated) {
    std::vector<int32_t> src;
    port_nets(g.source, src);
    int master = -1;
    for (size_t i = 0; i < clocks_.size(); i++)
      if (clocks_[i].name == g.master)
        master = int(i);
    for (int32_t n : src)
      if (master < 0)
        master = clock_of_net(n);
    if (master < 0) {
      notes.push_back(sdc_.file + ":" + std::to_string(g.line) + ": create_generated_clock: master clock not found");
      continue;
    }
    ClockDef d;
    d.name = g.name;
    const ClockDef &m = clocks_[size_t(master)];
    d.period = m.period * g.divide_by / std::max(1, g.multiply_by);
    d.rise = int64_t(std::llround(g.phase / 360.0 * double(d.period)));
    d.fall = d.rise + int64_t(std::llround(d.period * g.duty_cycle / 100.0));
    if (g.invert)
      std::swap(d.rise, d.fall);
    d.pll = m.pll;
    port_nets(g.targets, d.nets);
    d.origin = sdc_.file + ":" + std::to_string(g.line) + " create_generated_clock";
    clocks_.push_back(d);
  }
  if (clocks_.empty())
    notes.push_back("no clocks defined: nothing is constrained");
}

void Sta::tag_clock_nets() {
  net_clock_.assign(nl_.nets.size(), -1);
  net_clock_inv_.assign(nl_.nets.size(), 0);
  std::deque<int32_t> q;
  for (size_t c = 0; c < clocks_.size(); c++)
    for (int32_t n : clocks_[c].nets)
      if (n >= NET_FIRST_REAL && net_clock_[size_t(n)] < 0) {
        net_clock_[size_t(n)] = int16_t(c);
        q.push_back(n);
      }
  while (!q.empty()) {
    int32_t n = q.front();
    q.pop_front();
    const Net &net = nl_.nets[size_t(n)];
    for (uint32_t si = net.sink_begin; si < net.sink_end; si++) {
      const Pin &p = nl_.pins[nl_.sinks[si]];
      const Cell &c = nl_.cells[p.cell];
      const char *outp = nullptr;
      bool inv = false;
      if (c.kind == CellKind::CLKBUF)
        outp = "Q";
      else if ((c.kind == CellKind::IB || c.kind == CellKind::IO) && nl_.port_names[p.port] == "PAD")
        outp = "O";
      else if (c.kind == CellKind::NOT)
        outp = "Q", inv = true;
      if (!outp)
        continue;
      int32_t o = nl_.pin_net(p.cell, outp);
      if (o < NET_FIRST_REAL || net_clock_[size_t(o)] >= 0)
        continue;
      net_clock_[size_t(o)] = net_clock_[size_t(n)];
      net_clock_inv_[size_t(o)] = uint8_t(net_clock_inv_[size_t(n)] ^ inv);
      q.push_back(o);
    }
  }
}

void Sta::clock_arrivals(DelayModel &model) {
  // Inverted clocks are derived here; a second call (a clock net rerouted,
  // update_nets) must not add them again (Q1: 64 copies of TCK~fall ended a
  // timing-driven route of 8703173).
  if (n_base_clocks_ < 0)
    n_base_clocks_ = int(clocks_.size());
  else
    clocks_.resize(size_t(n_base_clocks_));
  size_t nc = nl_.cells.size();
  ff_clk_max_.assign(nc, T_NONE);
  ff_clk_min_.assign(nc, T_NONE);
  std::vector<int16_t> cell_clock(nc, -1);
  std::vector<int32_t> net_arr_max(nl_.nets.size(), T_NONE), net_arr_min(nl_.nets.size(), T_NONE);
  std::deque<int32_t> q;
  for (size_t c = 0; c < clocks_.size(); c++)
    for (int32_t n : clocks_[c].nets)
      if (n >= NET_FIRST_REAL && net_arr_max[size_t(n)] == T_NONE) {
        net_arr_max[size_t(n)] = net_arr_min[size_t(n)] = 0;
        q.push_back(n);
      }
  // Inverted uses of a clock get their own clock entry (the falling edge).
  std::unordered_map<int, int> inv_clock;
  auto inv_of = [&](int c) -> int {
    auto it = inv_clock.find(c);
    if (it != inv_clock.end())
      return it->second;
    ClockDef d = clocks_[size_t(c)];
    d.name += "~fall";
    std::swap(d.rise, d.fall);
    if (d.fall < d.rise)
      d.fall += d.period;
    d.nets.clear();
    d.origin += " (inverted)";
    clocks_.push_back(d);
    inv_clock[c] = int(clocks_.size() - 1);
    return int(clocks_.size() - 1);
  };
  auto clock_for = [&](int32_t net) -> int {
    int c = net_clock_[size_t(net)];
    if (c < 0 || !net_clock_inv_[size_t(net)])
      return c;
    return inv_of(c);
  };
  while (!q.empty()) {
    int32_t n = q.front();
    q.pop_front();
    const Net &net = nl_.nets[size_t(n)];
    for (uint32_t si = net.sink_begin; si < net.sink_end; si++) {
      uint32_t sp = nl_.sinks[si];
      const Pin &p = nl_.pins[sp];
      if (p.dir == PinDir::OUT)
        continue;
      const Cell &c = nl_.cells[p.cell];
      int32_t dmax, dmin;
      int phys;
      sink_delay(model, n, sp, dmax, dmin, phys);
      int32_t amax = net_arr_max[size_t(n)] + dmax, amin = net_arr_min[size_t(n)] + dmin;
      const char *outp = nullptr;
      int add = 0;
      if (c.kind == CellKind::CLKBUF)
        outp = "Q";
      else if ((c.kind == CellKind::IB || c.kind == CellKind::IO) && nl_.port_names[p.port] == "PAD")
        outp = "O", add = ct_.io_in;
      else if (c.kind == CellKind::NOT)
        outp = "Q";
      if (outp) {
        int32_t o = nl_.pin_net(p.cell, outp);
        if (o >= NET_FIRST_REAL && net_arr_max[size_t(o)] == T_NONE && net_clock_[size_t(o)] >= 0) {
          net_arr_max[size_t(o)] = amax + add;
          net_arr_min[size_t(o)] = amin + add;
          q.push_back(o);
        }
        continue;
      }
      // A clocked cell (register or opaque block): keep the latest arrival.
      if (ff_clk_max_[p.cell] == T_NONE || amax + ct_.lab_clk > ff_clk_max_[p.cell]) {
        ff_clk_max_[p.cell] = amax + ct_.lab_clk;
        ff_clk_min_[p.cell] = amin + ct_.lab_clk;
        cell_clock[p.cell] = int16_t(clock_for(n));
      }
    }
  }

  // Startpoints and checks.
  launch_clk_.assign(n_nodes_, -1);
  launch_t_.assign(n_nodes_, T_NONE);
  launch_tmin_.assign(n_nodes_, T_NONE);
  checks_.clear();
  const double cs = ct_.cell_scale;
  int tco = int(ct_.ff_tco * cs), tsu = int(ct_.ff_tsu * cs), th = int(ct_.ff_th * cs);
  auto unc = [&](int clk) { return clocks_[size_t(clk)].pll ? ct_.unc_pll : ct_.unc_pin; };
  (void)unc;
  for (size_t ci = 0; ci < nc; ci++) {
    const Cell &c = nl_.cells[ci];
    if (c.kind == CellKind::FF) {
      int32_t clkn = nl_.pin_net(uint32_t(ci), "CLK");
      int clk = cell_clock[ci];
      if (clk < 0 || clkn < NET_FIRST_REAL) {
        counts.unclocked_ffs++;
        continue;
      }
      for (uint32_t p = c.pin_begin; p < c.pin_end; p++) {
        const Pin &pin = nl_.pins[p];
        const std::string &pn = nl_.port_names[pin.port];
        if (pn == "Q") {
          launch_clk_[p] = clk;
          launch_t_[p] = ff_clk_max_[ci] + tco;
          launch_tmin_[p] = ff_clk_min_[ci] + tco;
        } else if (pin.net >= NET_FIRST_REAL && (pn == "DATAIN" || pn == "ENA" || pn == "SCLR" || pn == "SLOAD" || pn == "SDATA")) {
          checks_.push_back(Check{p, int16_t(clk), false, ff_clk_max_[ci], ff_clk_min_[ci], tsu, th, 0});
        }
      }
      continue;
    }
    bool opaque = c.kind == CellKind::OTHER || c.kind == CellKind::BLACKBOX || c.kind == CellKind::M10K ||
                  c.kind == CellKind::MLAB;
    if (!opaque)
      continue;
    const std::string &type = nl_.type_names[c.type];
    if (type == "QCV_OPAQUE_FPLL" || type == "altera_pll" || type.rfind("QCV_OPAQUE_CMUX", 0) == 0)
      continue; // clock generation, not data
    counts.opaque_cells++;
    int clk = cell_clock[ci];
    int32_t cmax = ff_clk_max_[ci], cmin = ff_clk_min_[ci];
    if (clk < 0) {
      // A block that generates a clock (JTAG TCK) times its other ports by it.
      for (uint32_t p = c.pin_begin; p < c.pin_end && clk < 0; p++)
        if (nl_.pins[p].dir == PinDir::OUT && nl_.pins[p].net >= NET_FIRST_REAL && net_clock_[size_t(nl_.pins[p].net)] >= 0) {
          clk = net_clock_[size_t(nl_.pins[p].net)];
          cmax = cmin = 0;
        }
    }
    if (clk < 0) {
      counts.opaque_unclocked++;
      continue;
    }
    // The hard JTAG block (Q1, docs/timing.md 4): its TMS/TDI outputs are the
    // pins, which the JTAG controller changes on the falling edge of TCK, and
    // the TAP takes TDO from tdoutap on the falling edge (IEEE 1149.1). So
    // both sides of the block are timed by TCK's falling edge; the delays
    // are still the placeholder ones.
    if (type == "cyclonev_jtag" || type == "QCV_OPAQUE_CTRL")
      clk = inv_of(clk);
    for (uint32_t p = c.pin_begin; p < c.pin_end; p++) {
      const Pin &pin = nl_.pins[p];
      if (pin.net < NET_FIRST_REAL || net_clock_[size_t(pin.net)] >= 0)
        continue;
      bool mlab_read = c.kind == CellKind::MLAB && nl_.port_names[pin.port].rfind("B1ADDR", 0) == 0;
      if (pin.dir == PinDir::OUT) {
        if (c.kind == CellKind::MLAB)
          continue; // asynchronous read output (comb arc)
        launch_clk_[p] = clk;
        launch_t_[p] = cmax + ct_.opaque_tco;
        launch_tmin_[p] = cmin + ct_.opaque_tco;
        placeholder_start_.push_back(p);
      } else if (!mlab_read) {
        checks_.push_back(Check{p, int16_t(clk), false, cmax, cmin, ct_.opaque_tsu, ct_.opaque_th, 0, true});
      }
    }
  }
  // I/O delays.
  for (const auto &io : sdc_.io_delays) {
    int clk = -1;
    for (size_t i = 0; i < clocks_.size(); i++)
      if (clocks_[i].name == io.clock)
        clk = int(i);
    if (clk < 0) {
      notes.push_back(sdc_.file + ":" + std::to_string(io.line) + ": I/O delay clock '" + io.clock + "' unknown");
      continue;
    }
    for (const auto &pat : io.targets.patterns)
      for (size_t pi = 0; pi < nl_.ports.size(); pi++) {
        const auto &p = nl_.ports[pi];
        for (size_t b = 0; b < p.nets.size(); b++) {
          std::string bn = p.nets.size() == 1 ? p.name : p.name + "[" + std::to_string(b) + "]";
          if (!name_match(pat, bn) && !name_match(pat, p.name))
            continue;
          uint32_t node = uint32_t(port_node(int(pi), int(b)));
          int32_t d = int32_t(ns_to_ps(io.delay_ns));
          if (io.input) {
            launch_clk_[node] = clk;
            if (!io.min)
              launch_t_[node] = d;
            if (!io.max)
              launch_tmin_[node] = d;
            if (launch_t_[node] == T_NONE)
              launch_t_[node] = d;
            if (launch_tmin_[node] == T_NONE)
              launch_tmin_[node] = d;
          } else {
            checks_.push_back(Check{node, int16_t(clk), false, 0, 0, 0, 0, d});
          }
        }
      }
  }
  counts.checks = checks_.size();
  if (counts.unclocked_ffs)
    notes.push_back(std::to_string(counts.unclocked_ffs) + " registers have no defined clock (not analysed)");
  if (counts.opaque_unclocked)
    notes.push_back(std::to_string(counts.opaque_unclocked) + " placeholder blocks have no clock found (not analysed)");
  size_t unconstrained_out = 0;
  for (size_t pi = 0; pi < nl_.ports.size(); pi++)
    if (nl_.ports[pi].dir != PinDir::IN)
      unconstrained_out += nl_.ports[pi].nets.size();
  for (const auto &c : checks_)
    if (c.node >= nl_.pins.size())
      unconstrained_out--;
  if (unconstrained_out)
    notes.push_back(std::to_string(unconstrained_out) + " output port bits have no output delay (unconstrained)");
}

// ------------------------------------------------------------------ relationships

int64_t Sta::setup_rel(int l, int c) const {
  const ClockDef &L = clocks_[size_t(l)], &C = clocks_[size_t(c)];
  int64_t pl = std::max<int64_t>(1, L.period), pc = std::max<int64_t>(1, C.period);
  int64_t lcm = pl / std::gcd(pl, pc) * pc;
  int64_t n = std::min<int64_t>(lcm / pl, 20000);
  int64_t best = INT64_MAX;
  for (int64_t i = 0; i < n; i++) {
    int64_t el = L.rise + i * pl;
    // first capture edge strictly after el
    int64_t j = (el - C.rise) >= 0 ? (el - C.rise) / pc + 1 : -((C.rise - el) / pc) + ((C.rise - el) % pc == 0 ? 1 : 0);
    int64_t ec = C.rise + j * pc;
    while (ec <= el)
      ec += pc;
    while (ec - pc > el)
      ec -= pc;
    best = std::min(best, ec - el);
  }
  int mc = mc_setup_.empty() ? 1 : mc_setup_[size_t(l)][size_t(c)];
  return best + int64_t(mc - 1) * pc;
}

int64_t Sta::hold_rel(int l, int c) const {
  const ClockDef &L = clocks_[size_t(l)], &C = clocks_[size_t(c)];
  int64_t pl = std::max<int64_t>(1, L.period), pc = std::max<int64_t>(1, C.period);
  int64_t lcm = pl / std::gcd(pl, pc) * pc;
  int64_t n = std::min<int64_t>(lcm / pl, 20000);
  int mcs = mc_setup_.empty() ? 1 : mc_setup_[size_t(l)][size_t(c)];
  int mch = mc_hold_.empty() ? 0 : mc_hold_[size_t(l)][size_t(c)];
  int64_t worst = INT64_MIN;
  for (int64_t i = 0; i < n; i++) {
    int64_t el = L.rise + i * pl;
    int64_t ec = C.rise + ((el - C.rise) / pc) * pc;
    while (ec <= el)
      ec += pc;
    while (ec - pc > el)
      ec -= pc;
    int64_t eh = ec + int64_t(mcs - 1) * pc - pc - int64_t(mch) * pc;
    worst = std::max(worst, eh - el);
  }
  return worst;
}

// ------------------------------------------------------------------ exceptions

void Sta::apply_exceptions() {
  size_t K = clocks_.size();
  cut_.assign(K, std::vector<uint8_t>(K, 0));
  mc_setup_.assign(K, std::vector<int32_t>(K, 1));
  mc_hold_.assign(K, std::vector<int32_t>(K, 0));
  no_start_.assign(n_nodes_, 0);
  no_end_.assign(n_nodes_, 0);
  // set_clock_groups: one group is unrelated to every other clock; several
  // groups are unrelated to each other (unlisted clocks stay related).
  for (const auto &cg : sdc_.groups) {
    std::vector<int> gof(K, -1);
    for (size_t g = 0; g < cg.groups.size(); g++)
      for (const auto &pat : cg.groups[g].patterns)
        for (size_t i = 0; i < K; i++)
          if (name_match(pat, clocks_[i].name) || name_match(pat + "~fall", clocks_[i].name))
            gof[i] = int(g);
    for (size_t a = 0; a < K; a++)
      for (size_t b = 0; b < K; b++) {
        bool cut = cg.groups.size() == 1 ? (gof[a] >= 0) != (gof[b] >= 0)
                                          : gof[a] >= 0 && gof[b] >= 0 && gof[a] != gof[b];
        if (cut)
          cut_[a][b] = 1;
      }
  }
  // Resolve a collection list into clocks / start or end nodes.
  struct Sel {
    std::vector<int> clocks;
    std::vector<uint32_t> nodes;
    bool any = false;
  };
  auto resolve = [&](const std::vector<SdcCollection> &cols, bool from) {
    Sel s;
    for (const auto &col : cols) {
      s.any = true;
      for (const auto &pat : col.patterns) {
        if (col.kind == "get_clocks") {
          for (size_t i = 0; i < K; i++)
            if (name_match(pat, clocks_[i].name) || name_match(pat + "~fall", clocks_[i].name))
              s.clocks.push_back(int(i));
          continue;
        }
        if (col.kind == "get_ports") {
          for (size_t pi = 0; pi < nl_.ports.size(); pi++) {
            const auto &p = nl_.ports[pi];
            for (size_t b = 0; b < p.nets.size(); b++) {
              std::string bn = p.nets.size() == 1 ? p.name : p.name + "[" + std::to_string(b) + "]";
              if (name_match(pat, bn) || name_match(pat, p.name))
                s.nodes.push_back(uint32_t(port_node(int(pi), int(b))));
            }
          }
          continue;
        }
        // Cells (registers, keepers, pins): match cell names.
        for (size_t ci = 0; ci < nl_.cells.size(); ci++) {
          if (!name_match(pat, nl_.cells[ci].name))
            continue;
          const Cell &c = nl_.cells[ci];
          for (uint32_t p = c.pin_begin; p < c.pin_end; p++)
            if (from ? launch_clk_[p] >= 0 : true)
              s.nodes.push_back(p);
        }
      }
    }
    return s;
  };
  for (const auto &ex : sdc_.exceptions) {
    std::string where = sdc_.file + ":" + std::to_string(ex.line);
    if (!ex.through.empty()) {
      notes.push_back(where + ": -through is not supported; exception ignored");
      continue;
    }
    Sel f = resolve(ex.from, true), t = resolve(ex.to, false);
    bool fclk = !f.clocks.empty() || !f.any, tclk = !t.clocks.empty() || !t.any;
    std::vector<int> fl = f.clocks, tl = t.clocks;
    if (!f.any)
      for (size_t i = 0; i < K; i++)
        fl.push_back(int(i));
    if (!t.any)
      for (size_t i = 0; i < K; i++)
        tl.push_back(int(i));
    if (ex.kind == SdcException::FALSE_PATH) {
      if (fclk && tclk && f.nodes.empty() && t.nodes.empty()) {
        for (int a : fl)
          for (int b : tl)
            cut_[size_t(a)][size_t(b)] = 1;
      } else if (!f.nodes.empty() && !t.any) {
        for (uint32_t n : f.nodes)
          no_start_[n] = 1;
      } else if (!t.nodes.empty() && !f.any) {
        for (uint32_t n : t.nodes)
          no_end_[n] = 1;
      } else {
        notes.push_back(where + ": false path between specific objects on both ends is not supported; ignored");
      }
    } else if (ex.kind == SdcException::MULTICYCLE) {
      if (!f.nodes.empty() || !t.nodes.empty()) {
        notes.push_back(where + ": multicycle on objects (not clocks) is not supported; ignored");
        continue;
      }
      int v = int(std::lround(ex.value));
      for (int a : fl)
        for (int b : tl) {
          if (ex.hold)
            mc_hold_[size_t(a)][size_t(b)] = v;
          else
            mc_setup_[size_t(a)][size_t(b)] = v;
        }
    } else {
      notes.push_back(where + ": set_max_delay/set_min_delay are not supported; ignored");
    }
  }
  for (const auto &u : sdc_.uncertainties)
    notes.push_back(sdc_.file + ":" + std::to_string(u.line) + ": set_clock_uncertainty ignored (derived defaults used)");
  for (const auto &u : sdc_.unknown)
    notes.push_back("not understood: " + u);
  K_ = std::max<size_t>(1, K);
}

} // namespace qcv::sta
