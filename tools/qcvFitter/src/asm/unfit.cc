#include "asm/unfit.h"
#include "asm/asm.h"
#include "asm/bitclass.h"
#include "asm/devextra.h"
#include "asm/labcodec.h"
#include "asm/lnetlist.h"
#include "asm/periph.h"
#include "blocks/pll/pll_hooks.h"
#include "blocks/hps/hps_hooks.h"
#include "blocks/dsp/dsp.h"
#include "blocks/m10k/m10k.h"
#include "blocks/mlab/mlab.h"
#include "blocks/jtag/jtag.h"
#include "netlist/netlist.h"
#include "physnet.h"
#include "util/text.h"

#include <algorithm>
#include <cstdlib>
#include <cstdio>
#include <functional>
#include <map>
#include <set>
#include <unordered_map>
#include <unordered_set>

namespace qcv {

using namespace lab;

namespace {

std::string xy(int x, int y) { return std::to_string(x) + "_" + std::to_string(y); }

bool is_cmux(block_type_t bt) {
  return bt == CV::CMUXHG || bt == CV::CMUXVG || bt == CV::CMUXCR || bt == CV::CMUXHR || bt == CV::CMUXVR;
}

// Ball name -> port name from a Quartus .pin file ("name : ball : dir : ...").
std::map<std::string, std::string> read_pin_file(const std::string &path) {
  std::map<std::string, std::string> m;
  if (path.empty())
    return m;
  std::string text = read_file(path);
  size_t p = 0;
  while (p < text.size()) {
    size_t e = text.find('\n', p);
    if (e == std::string::npos)
      e = text.size();
    std::string line = text.substr(p, e - p);
    p = e + 1;
    auto f = split(line, ':');
    if (f.size() < 4)
      continue;
    auto trim = [](std::string_view s) {
      while (!s.empty() && (s.front() == ' ' || s.front() == '\t'))
        s.remove_prefix(1);
      while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r'))
        s.remove_suffix(1);
      return std::string(s);
    };
    std::string name = trim(f[0]), ball = trim(f[1]), dir = trim(f[2]);
    if (dir != "input" && dir != "output" && dir != "bidir")
      continue;
    if (name.empty() || name.find(' ') != std::string::npos || name.find(',') != std::string::npos)
      continue;
    m[ball] = name;
  }
  return m;
}

struct OpaqueBlock {
  std::string name;
  block_type_t bt;
  pos_t pos;
  int z = 0;
  OpaqueBits bits;
  int32_t cell = -1;
};

struct Pad {
  pos_t pos;
  int z;
  bool in = false, out = false;
  int32_t din_net = -1;        // input source net (pad -> fabric / clock pin)
  int32_t dout_net = -1;       // DATAOUT.0 net
  int32_t oe_net = -1;
  std::vector<std::pair<std::string, std::string>> opts; // "io.MUX" / "dqs.MUX" / "inv.PORT" -> value
  bool complex = false;        // ports beyond DATAOUT.0 / DATAIN.0 / OEIN: opaque
  std::string port;            // top-level port bit name
};

struct ClkBuf {
  block_type_t bt;
  pos_t pos;
  int k;
  int kind, n;
  int32_t in = -1, out = -1;
  std::vector<std::pair<std::string, std::string>> opts;
  pnode_t in_pin = 0;          // dedicated input port (CLKPIN/PLLIN) for the .route pin line
};

} // namespace

UnfitResult unfit(const CV &cv, const UnfitOptions &opt) {
  UnfitResult R;
  UnfitStats &st = R.stats;
  Periph PH(cv);
  LNetlist NL;
  auto pin_names = read_pin_file(opt.pin_file);

  qfit::PhysNetlist pn;
  pn.extract(cv);
  for (auto &n : pn.nets) // B3: ports Mistral does not map (the top DSPs' upper tile)
    if (!n.driver_port)
      n.driver_port = dsp::rnode_to_pnode(cv, n.driver);
  std::unordered_map<rnode_t, rnode_t> src;
  for (const auto &l : cv.route_all_active_links())
    src[l.second] = l.first;

  // ---- block settings ------------------------------------------------------
  std::map<std::pair<int, pos_t>, std::vector<CV::bmux_setting_t>> nondef; // non-LAB blocks
  std::map<pos_t, std::vector<CV::bmux_setting_t>> labset;
  std::map<pos_t, block_type_t> labbt;
  for (auto &s : cv.bmux_get()) {
    if (s.btype == CV::LAB || s.btype == CV::MLAB) {
      labset[s.pos].push_back(s);
      labbt[s.pos] = s.btype;
    } else if (!s.def)
      nondef[{int(s.btype), s.pos}].push_back(s);
  }
  std::map<pos_t, Lab> labs;
  std::set<pos_t> opaque_lab;
  for (auto &e : labset) {
    Lab L = Lab::from_settings(labbt[e.first], e.first, e.second);
    if (L.any_ram() || !L.other.empty())
      opaque_lab.insert(e.first);
    labs.emplace(e.first, std::move(L));
  }
  std::set<pos_t> mem_lab; // B2: memory LABs decoded into MISTRAL_MLAB cells (src/blocks/mlab)
  for (pos_t p : opaque_lab)
    if (labbt[p] == CV::MLAB && mlab::is_memory_lab(cv, p))
      mem_lab.insert(p);

  std::map<std::pair<int, pos_t>, OpaqueBlock> opaque;
  auto get_opaque = [&](block_type_t bt, pos_t pos) -> OpaqueBlock & {
    auto key = std::make_pair(int(bt), pos);
    auto it = opaque.find(key);
    if (it != opaque.end())
      return it->second;
    OpaqueBlock &o = opaque[key];
    o.name = std::string(CV::block_type_names[bt]) + "_" + xy(CV::pos2x(pos), CV::pos2y(pos));
    o.bt = bt;
    o.pos = pos;
    return o;
  };
  auto add_raw = [&](OpaqueBlock &o, const CV::bmux_setting_t &s) {
    OpaqueBits::Mux m;
    m.mux = s.mux;
    m.midx = s.midx;
    m.type = s.type;
    m.value = s.s;
    m.ram = s.r;
    o.bits.muxes.push_back(m);
  };
  for (pos_t p : opaque_lab) {
    OpaqueBlock &o = get_opaque(labbt[p], p);
    for (auto &s : labset[p])
      if (!s.def)
        add_raw(o, s);
    if (labbt[p] == CV::MLAB)
      o.bits.mlab_ram = mlab_ram_bit(cv, p);
  }

  // ---- pads, DQS16, clock muxes, other periphery ----------------------------
  std::map<std::pair<pos_t, int>, Pad> pads;
  auto get_pad = [&](pos_t pos, int z) -> Pad & {
    Pad &p = pads[{pos, z}];
    p.pos = pos;
    p.z = z;
    return p;
  };
  std::vector<ClkBuf> clkbufs;
  for (auto &e : nondef) {
    block_type_t bt = block_type_t(e.first.first);
    pos_t pos = e.first.second;
    for (auto &s : e.second) {
      if (bt == CV::GPIO && s.midx >= 0) {
        get_pad(pos, s.midx).opts.push_back({std::string("io.") + CV::bmux_type_names[s.mux], bmux_value_text(s)});
        continue;
      }
      if (bt == CV::DQS16 && s.midx >= 0) {
        pos_t g;
        int z;
        if (PH.dqs16_pad(pos, s.midx, g, z)) {
          get_pad(g, z).opts.push_back({std::string("dqs.") + CV::bmux_type_names[s.mux], bmux_value_text(s)});
          continue;
        }
      }
      if (is_cmux(bt) && s.mux == CV::INPUT_SEL && s.midx >= 0) {
        int v = s.r.empty() ? 0 : s.r[0];
        int kind, n;
        if (Periph::cmux_entry(bt, s.midx, v, kind, n) &&
            (kind == CV::CMUX_CLKPIN || kind == CV::CMUX_CLKIN || kind == CV::CMUX_PLLIN)) {
          ClkBuf c;
          c.bt = bt;
          c.pos = pos;
          c.k = s.midx;
          c.kind = kind;
          c.n = n;
          clkbufs.push_back(c);
          continue;
        }
      }
      add_raw(get_opaque(bt, pos), s);
    }
  }
  // Other per-output clock mux settings go with their clock buffer.
  for (auto &e : opaque) {
    OpaqueBlock &o = e.second;
    if (!is_cmux(o.bt))
      continue;
    std::vector<OpaqueBits::Mux> keep;
    for (auto &m : o.bits.muxes) {
      ClkBuf *cb = nullptr;
      for (auto &c : clkbufs)
        if (c.bt == o.bt && c.pos == o.pos && c.k == m.midx)
          cb = &c;
      if (!cb) {
        keep.push_back(m);
        continue;
      }
      CV::bmux_setting_t s;
      s.type = m.type;
      s.s = m.value;
      s.r = m.ram;
      cb->opts.push_back({std::string("cm.") + CV::bmux_type_names[m.mux], bmux_value_text(s)});
    }
    o.bits.muxes = keep;
  }
  // Pads whose DQS16 slot is set for a pad that is otherwise unused stay with
  // the pad all the same (it is a used pad).

  // Inverters.
  for (auto &i : cv.inv_get()) {
    if (i.def)
      continue;
    pnode_t p = cv.rnode_to_pnode(i.node);
    pnode_t g = p ? PH.gpio_of(p) : 0;
    if (g && CV::pn2bi(g) >= 0) {
      std::string port = std::string(CV::port_type_names[CV::pn2pt(g)]);
      if (CV::pn2pi(g) >= 0)
        port += "." + std::to_string(CV::pn2pi(g));
      get_pad(CV::pn2p(g), CV::pn2bi(g)).opts.push_back({"inv." + port, i.value ? "1" : "0"});
      continue;
    }
    if (!p) {
      st.problems.push_back("inverter on " + rnode_name(i.node) + " has no block port");
      continue;
    }
    get_opaque(CV::pn2bt(p), CV::pn2p(p)).bits.invs.push_back({i.node, i.value});
  }

  // ---- logical nets ----------------------------------------------------------
  // Sources: LAB (lab pos, alm, half, what), pad input, clock buffer output,
  // opaque output port, undriven root.
  std::unordered_map<std::string, int32_t> src_net;
  auto net_for = [&](const std::string &key, const std::string &name) -> int32_t {
    auto it = src_net.find(key);
    if (it != src_net.end())
      return it->second;
    int32_t n = NL.add_net(name);
    src_net[key] = n;
    return n;
  };
  auto alm_name = [&](pos_t pos, int a) {
    return std::string("a") + xy(CV::pos2x(pos), CV::pos2y(pos)) + "_" + std::to_string(a);
  };
  static const char *const what_sfx[5] = {"", ".q0", ".q1", ".co", ".sh"};
  auto lab_src = [&](pos_t pos, int a, int h, int what) {
    std::string base = alm_name(pos, a) + (h ? ".b" : ".t") + what_sfx[what];
    return net_for("L" + base, base);
  };
  auto port_label = [&](pnode_t p) {
    std::string s = CV::port_type_names[CV::pn2pt(p)];
    if (CV::pn2bi(p) >= 0)
      s += ".b" + std::to_string(CV::pn2bi(p));
    return s;
  };

  std::vector<int32_t> phys_net(pn.nets.size(), -1);
  // used[lab][alm][half][what] from routed outputs.
  std::map<pos_t, std::array<std::array<std::array<bool, 3>, 2>, ALMS_PER_LAB>> used;
  std::map<pos_t, LabPins> pins;
  auto lab_decoded = [&](pnode_t p) {
    block_type_t bt = CV::pn2bt(p);
    return (bt == CV::LAB || bt == CV::MLAB) && labs.count(CV::pn2p(p)) &&
           (!opaque_lab.count(CV::pn2p(p)) || mem_lab.count(CV::pn2p(p))); // B2
  };
  auto out_index = [](port_type_t pt) {
    for (int i = 0; i < O_COUNT; i++)
      if (out_ports[i] == pt)
        return i;
    return -1;
  };
  for (size_t i = 0; i < pn.nets.size(); i++) {
    const auto &N = pn.nets[i];
    pnode_t p = N.driver_port;
    if (!p) {
      phys_net[i] = net_for("U" + rnode_name(N.driver), "$undriven:" + rnode_name(N.driver));
      continue;
    }
    block_type_t bt = CV::pn2bt(p);
    pos_t pos = CV::pn2p(p);
    if (lab_decoded(p)) {
      int oi = out_index(CV::pn2pt(p));
      int a = CV::pn2bi(p);
      if (oi >= 0 && a >= 0) {
        int h = oi / 3, k = oi % 3;
        const Lab &L = labs.at(pos);
        int what = L.a[a].h[h].reg[k] ? (k == 0 ? 1 : 2) : 0;
        phys_net[i] = lab_src(pos, a, h, what);
        used[pos][a][h][what] = true;
        pins[pos].out[a][oi] = phys_net[i];
        continue;
      }
    }
    pnode_t g = PH.gpio_of(p);
    // BS: an input pad's data reaches the fabric on DATAIN.0 or DATAIN.1 (both
    // the pad value when no input register is configured: fdtd2d's KEY, SW
    // and HDMI_TX_INT pads use DATAIN.1, directly or through the HMC bypass,
    // with the same fabric register depth as the DATAIN.0 pads, and Quartus's
    // fit report lists no input register). A pad with DQS16 settings may have
    // input registers: DATAIN.1 stays an opaque port there.
    auto plain_input = [&](pnode_t gp) {
      if (CV::pn2pi(gp) == 0)
        return true;
      if (CV::pn2pi(gp) != 1)
        return false;
      for (auto &o : get_pad(CV::pn2p(gp), CV::pn2bi(gp)).opts)
        if (o.first.rfind("dqs.", 0) == 0)
          return false;
      return true;
    };
    if (g && CV::pn2bt(g) == CV::GPIO && CV::pn2bi(g) >= 0 && CV::pn2pt(g) == CV::DATAIN && plain_input(g)) {
      Pad &pd = get_pad(CV::pn2p(g), CV::pn2bi(g));
      pd.in = true;
      std::string key = "P" + std::to_string(CV::pn2p(g)) + "." + std::to_string(CV::pn2bi(g));
      phys_net[i] = net_for(key, "$pad:" + xy(CV::pos2x(pd.pos), CV::pos2y(pd.pos)) + "_" + std::to_string(pd.z));
      pd.din_net = phys_net[i];
      continue;
    }
    if (is_cmux(bt) && CV::pn2pt(p) == CV::CLKOUT) {
      bool found = false;
      for (auto &c : clkbufs)
        if (c.bt == bt && c.pos == pos && c.k == CV::pn2bi(p)) {
          std::string nm = std::string("clk_") + CV::block_type_names[bt] + "_" + xy(CV::pos2x(pos), CV::pos2y(pos)) +
                           "_" + std::to_string(c.k);
          phys_net[i] = net_for("C" + nm, nm);
          c.out = phys_net[i];
          found = true;
        }
      if (found)
        continue;
    }
    OpaqueBlock &o = get_opaque(bt, pos);
    std::string nm = o.name + "." + port_label(p) + (CV::pn2pi(p) >= 0 ? "." + std::to_string(CV::pn2pi(p)) : "");
    phys_net[i] = net_for("O" + std::to_string(p), nm);
  }

  // Sinks.
  struct SinkRef {
    pnode_t p;
    int32_t net;
  };
  std::vector<SinkRef> opaque_in;
  std::map<pnode_t, int32_t> cmux_clkin;
  for (size_t i = 0; i < pn.nets.size(); i++) {
    const auto &N = pn.nets[i];
    for (rnode_t w : N.wires) {
      pnode_t p = dsp::rnode_to_pnode(cv, w); // B3
      if (!p || w == N.driver)
        continue;
      int32_t net = phys_net[i];
      block_type_t bt = CV::pn2bt(p);
      pos_t pos = CV::pn2p(p);
      port_type_t pt = CV::pn2pt(p);
      if (lab_decoded(p)) {
        LabPins &P = pins[pos];
        int a = CV::pn2bi(p), pi = CV::pn2pi(p);
        bool done = true;
        if (a >= 0) {
          int k = -1;
          for (int q = 0; q < P_COUNT; q++)
            if (pin_ports[q] == pt)
              k = q;
          if (k >= 0)
            P.pin[a][k] = net;
          else
            done = false;
        } else if (pt == CV::DATAIN && pi >= 0 && pi < 4)
          P.din[pi] = net;
        else if (pt == CV::CLKIN && pi >= 0 && pi < 2)
          P.cin[pi] = net;
        else if (pt == CV::ACLR && pi >= 0 && pi < 2)
          P.aclr[pi] = net;
        else
          done = false;
        if (done)
          continue;
      }
      pnode_t g = PH.gpio_of(p);
      if (g && CV::pn2bt(g) == CV::GPIO && CV::pn2bi(g) >= 0) {
        Pad &pd = get_pad(CV::pn2p(g), CV::pn2bi(g));
        if (CV::pn2pt(g) == CV::DATAOUT && CV::pn2pi(g) == 0) {
          pd.out = true;
          pd.dout_net = net;
        } else if (CV::pn2pt(g) == CV::OEIN && CV::pn2pi(g) == 0) {
          pd.oe_net = net;
        } else
          pd.complex = true;
        // Pin lines name the fabric-side port (p); the pad keeps track via gpio_of.
        continue;
      }
      if (is_cmux(bt) && pt == CV::CLKIN) {
        cmux_clkin[p] = net;
        bool used_by_buf = false;
        for (auto &c : clkbufs)
          if (c.bt == bt && c.pos == pos && c.kind == CV::CMUX_CLKIN && c.n == CV::pn2pi(p))
            used_by_buf = true;
        if (used_by_buf)
          continue;
      }
      opaque_in.push_back({p, net});
    }
  }

  // ---- pads -------------------------------------------------------------------
  for (auto &e : pads) {
    Pad &pd = e.second;
    const CV::pin_info_t *pi = cv.pin_find_pos(pd.pos, pd.z);
    std::string ball = pi ? pi->name : ("X" + xy(CV::pos2x(pd.pos), CV::pos2y(pd.pos)) + "_" + std::to_string(pd.z));
    auto it = pin_names.find(ball);
    pd.port = it != pin_names.end() ? it->second : "PIN_" + ball;
  }
  // Clock buffer inputs.
  for (auto &c : clkbufs) {
    if (c.kind == CV::CMUX_CLKPIN) {
      pnode_t cp = CV::pnode(c.bt, c.pos, CV::CLKPIN, -1, c.n);
      pnode_t g = PH.p2p_source(cp);
      c.in_pin = cp;
      if (g && CV::pn2bt(g) == CV::GPIO && CV::pn2bi(g) >= 0) {
        Pad &pd = get_pad(CV::pn2p(g), CV::pn2bi(g));
        pd.in = true;
        if (pd.din_net < 0) {
          std::string key = "P" + std::to_string(pd.pos) + "." + std::to_string(pd.z);
          pd.din_net = net_for(key, "$pad:" + xy(CV::pos2x(pd.pos), CV::pos2y(pd.pos)) + "_" + std::to_string(pd.z));
        }
        c.in = pd.din_net;
      } else
        st.problems.push_back("clock pin input of " + CV::pn2s(cp) + " has no pad");
    } else if (c.kind == CV::CMUX_CLKIN) {
      pnode_t cp = CV::pnode(c.bt, c.pos, CV::CLKIN, -1, c.n);
      auto it = cmux_clkin.find(cp);
      c.in = it == cmux_clkin.end() ? int32_t(LNetlist::C0) : it->second;
    } else { // PLLIN: dedicated from a PLL (opaque) output
      pnode_t cp = CV::pnode(c.bt, c.pos, CV::PLLIN, -1, c.n);
      c.in_pin = cp;
      pnode_t s = PH.p2p_source(cp);
      if (s) {
        OpaqueBlock &o = get_opaque(CV::pn2bt(s), CV::pn2p(s));
        std::string nm = o.name + "." + port_label(s) + (CV::pn2pi(s) >= 0 ? "." + std::to_string(CV::pn2pi(s)) : "");
        c.in = net_for("O" + std::to_string(s), nm);
      } else {
        st.problems.push_back("PLL input of " + CV::pn2s(cp) + " has no source");
        c.in = LNetlist::C0;
      }
    }
    if (c.out < 0) {
      std::string nm = std::string("clk_") + CV::block_type_names[c.bt] + "_" + xy(CV::pos2x(c.pos), CV::pos2y(c.pos)) +
                       "_" + std::to_string(c.k);
      c.out = net_for("C" + nm, nm);
    }
  }

  // ---- LAB decode (per column, bottom LAB first: carries run downwards) -------
  struct Nets : DecodeNets {
    std::function<int32_t(int, int, int)> f;
    int32_t source(int a, int h, int w) override { return f(a, h, w); }
  };
  std::vector<pos_t> order;
  for (auto &e : labs)
    if (!opaque_lab.count(e.first))
      order.push_back(e.first);
  std::sort(order.begin(), order.end(), [](pos_t a, pos_t b) {
    return CV::pos2x(a) != CV::pos2x(b) ? CV::pos2x(a) < CV::pos2x(b) : CV::pos2y(a) < CV::pos2y(b);
  });
  std::map<pos_t, DecodeResult> dec;
  std::map<pos_t, std::pair<int32_t, int32_t>> carry_in_of; // (carry, share) net into ALM 0
  for (pos_t pos : order) {
    const Lab &L = labs.at(pos);
    bool any = false;
    for (auto &s : labset[pos])
      any |= !s.def;
    if (!any && !pins.count(pos))
      continue;
    pos_t above = CV::xy2pos(CV::pos2x(pos), CV::pos2y(pos) + 1);
    bool above_ok = labs.count(above) && !opaque_lab.count(above);
    int32_t cin = NONE, sin = NONE;
    bool takes_in = L.tto_dis || (L.bt == CV::LAB && !L.bypass_dis && L.bto_dis);
    if (above_ok && takes_in) {
      const Lab &A = labs.at(above);
      int out_alm = A.bt == CV::MLAB && !A.bypass_dis ? 4 : 9; // MLAB carry bypass: ALM 4 drives the carry out
      if (A.a[out_alm].arith) {
        cin = lab_src(above, out_alm, 1, 3);
        sin = lab_src(above, out_alm, 1, 4);
      } else if (L.a[0].arith)
        // As within a LAB: a LUT-mode ALM is taken to pass carry 0.
        st.notes.push_back(std::string(CV::block_type_names[L.bt]) + "(" + xy(L.x(), L.y()) +
                           "): carry in from a LUT-mode ALM in the LAB above taken as 0");
    }
    carry_in_of[pos] = {cin, sin};
    bool u[ALMS_PER_LAB][2][3] = {};
    auto ui = used.find(pos);
    if (ui != used.end())
      for (int a = 0; a < ALMS_PER_LAB; a++)
        for (int h = 0; h < 2; h++)
          for (int w = 0; w < 3; w++)
            u[a][h][w] = ui->second[a][h][w];
    // The LAB below continues this LAB's chain?
    pos_t below = CV::xy2pos(CV::pos2x(pos), CV::pos2y(pos) - 1);
    auto bi = dec.find(below);
    if (bi != dec.end()) {
      int out_alm = L.bt == CV::MLAB && !L.bypass_dis ? 4 : 9;
      for (int a : {0, 5}) {
        const HalfLogic &H = bi->second.alm[a].h[0];
        if (H.kind == HK_ARITH &&
            (H.ci == lab_src(pos, out_alm, 1, 3) || (H.share && H.ain[4] == lab_src(pos, out_alm, 1, 4))))
          u[out_alm][1][0] = true;
      }
    }
    Nets nets;
    nets.f = [&](int a, int h, int w) { return lab_src(pos, a, h, w); };
    LabPins &P = pins[pos];
    dec[pos] = decode_lab(L, P, nets, cin, sin, u);
    for (auto &p : dec[pos].problems)
      st.problems.push_back(std::string(CV::block_type_names[L.bt]) + "(" + xy(L.x(), L.y()) + "): " + p);
    for (auto &p : dec[pos].notes)
      st.notes.push_back(std::string(CV::block_type_names[L.bt]) + "(" + xy(L.x(), L.y()) + "): " + p);
  }

  // ---- cells ------------------------------------------------------------------
  auto lit = [&](int32_t n) -> int32_t { return n; }; // lab:: net ids are LNetlist ids (0/1 constants)
  static_assert(LNetlist::C0 == K0 && LNetlist::C1 == K1, "constant ids");
  // NOT cells for inverted control signals, one per (LAB, net).
  std::map<std::pair<pos_t, int32_t>, int32_t> notnet;
  std::map<pos_t, std::vector<std::string>> lab_nots;
  auto sig_net = [&](pos_t pos, const Sig &s) -> int32_t {
    if (s.net == K0 || s.net == K1)
      return (s.net == K1) ^ s.inv ? LNetlist::C1 : LNetlist::C0;
    if (!s.inv)
      return s.net;
    auto key = std::make_pair(pos, s.net);
    auto it = notnet.find(key);
    if (it != notnet.end())
      return it->second;
    std::string nm = "l" + xy(CV::pos2x(pos), CV::pos2y(pos)) + ".n" + std::to_string(lab_nots[pos].size());
    int32_t o = NL.add_net(nm);
    auto &c = NL.add_cell(nm + ".not", "MISTRAL_NOT"); // cells and nets share Yosys's name space
    c.conn("A", s.net);
    c.conn("Q", o, true);
    lab_nots[pos].push_back(nm + ".not");
    notnet[key] = o;
    return o;
  };

  PackedNetlist &PK = R.pack;
  PlaceFile &PL = R.place;
  RouteFile &RT = R.route;
  for (pos_t pos : order) {
    auto di = dec.find(pos);
    if (di == dec.end())
      continue;
    const Lab &L = labs.at(pos);
    const DecodeResult &D = di->second;
    st.labs++;
    // Self-check: encode again and compare.
    std::vector<Hint> hints;
    EncodeResult E;
    if (opt.verify) {
      bool out4 = false;
      {
        pos_t below = CV::xy2pos(CV::pos2x(pos), CV::pos2y(pos) - 1);
        auto bi2 = dec.find(below);
        const HalfLogic &B4 = D.alm[4].h[1];
        if (L.bt == CV::MLAB && bi2 != dec.end() && B4.kind == HK_ARITH)
          for (int a : {0, 5})
            out4 |= bi2->second.alm[a].h[0].kind == HK_ARITH && bi2->second.alm[a].h[0].ci == B4.co;
      }
      E = encode_lab(L.bt, pos, D.alm, pins[pos], carry_in_of[pos].first, carry_in_of[pos].second, nullptr, out4);
      std::vector<std::string> unexpl;
      hints = diff_hints(E, L, unexpl);
      // Where Quartus chose another LUT arrangement than the encoder's first
      // feasible one, record its choice as a mode hint and encode again.
      std::vector<Hint> modes;
      for (int a = 0; a < ALMS_PER_LAB; a++) {
        const Alm &x = L.a[a], &y = E.lab.a[a];
        if (x.h[0].mode == y.h[0].mode && x.h[1].mode == y.h[1].mode && x.h[0].fb == y.h[0].fb && x.h[1].fb == y.h[1].fb)
          continue;
        if (x.h[0].mode == HM_RAM || x.h[1].mode == HM_RAM)
          continue;
        static const CV::bmux_type_t tv[4] = {CV::E_0, CV::F_0, CV::D_E, CV::D_F};
        static const CV::bmux_type_t bv[4] = {CV::E_1, CV::F_1, CV::C_E, CV::C_F};
        modes.push_back({CV::TMODE, a, uint32_t(tv[x.h[0].mode])});
        modes.push_back({CV::BMODE, a, uint32_t(bv[x.h[1].mode])});
        modes.push_back({CV::T_FEEDBACK_SEL, a, x.h[0].fb});
        modes.push_back({CV::B_FEEDBACK_SEL, a, x.h[1].fb});
      }
      if (!modes.empty()) {
        E = encode_lab(L.bt, pos, D.alm, pins[pos], carry_in_of[pos].first, carry_in_of[pos].second, &modes, out4);
        unexpl.clear();
        hints = diff_hints(E, L, unexpl);
        std::set<std::pair<int, int>> fr;
        for (auto &f : E.free_settings)
          fr.insert({int(f.first), f.second});
        for (auto &m : modes)
          if (fr.count({int(m.mux), m.midx}))
            hints.push_back(m);
      }
      for (auto &e : E.errors)
        st.problems.push_back(std::string(CV::block_type_names[L.bt]) + "(" + xy(L.x(), L.y()) + ") encode: " + e);
      for (auto &u : unexpl)
        st.problems.push_back(std::string(CV::block_type_names[L.bt]) + "(" + xy(L.x(), L.y()) + ") differs: " + u);
      static const char *dbg = getenv("QCV_DEBUG_LAB");
      if (dbg && (std::string(dbg) == "all" ? !unexpl.empty() : std::string(dbg) == xy(L.x(), L.y()))) {
        fprintf(stderr, "LAB %d,%d actual / encoded:\n", L.x(), L.y());
        for (auto &u : unexpl)
          fprintf(stderr, "  differs: %s\n", u.c_str());
        for (int a = 0; a < ALMS_PER_LAB; a++) {
          fprintf(stderr, "%s", dump_alm(L, a, pins[pos], &D.alm[a]).c_str());
          fprintf(stderr, "  enc%s", dump_alm(E.lab, a, pins[pos], nullptr).c_str() + 1);
        }
      }
    }
    std::vector<size_t> alm_objs;
    std::vector<std::string> nots_left = lab_nots[pos];
    for (int a = 0; a < ALMS_PER_LAB; a++) {
      const AlmLogic &AL = D.alm[a];
      if (!AL.used())
        continue;
      st.alms++;
      PackedAlm PA;
      PA.name = alm_name(pos, a);
      std::string base = PA.name;
      for (int h = 0; h < 2; h++) {
        const HalfLogic &H = AL.h[h];
        std::string hb = base + (h ? ".b" : ".t");
        // A LUT cell for a function of up to 6 nets.
        auto lut_cell = [&](const std::string &name, const std::vector<int32_t> &in, uint64_t mask, int32_t out) {
          size_t n = in.size();
          int ni = n < 2 ? 2 : int(n);
          auto &c = NL.add_cell(name, "MISTRAL_ALUT" + std::to_string(ni));
          static const char *const in_names[6] = {"A", "B", "C", "D", "E", "F"};
          for (int k = 0; k < ni; k++)
            c.conn(in_names[k], k < int(n) ? lit(in[size_t(k)]) : LNetlist::C0);
          for (int k = int(n); k < ni; k++) // padded inputs: function independent of them
            mask |= mask << (1u << k);
          c.param_bits("LUT", mask, 1 << ni);
          c.conn("Q", out, true);
          return c.name;
        };
        if (H.kind == HK_LUT && H.lut.in.size() > 7) {
          st.problems.push_back(hb + ": LUT with " + std::to_string(H.lut.in.size()) + " inputs");
        } else if (H.kind == HK_LUT && H.lut.in.size() == 7) {
          // Extended LUT: out = s ? g1 : g0 with s the last input; the two
          // cofactors are absorbed 6-input cells, the slot holds the mux.
          st.luts++;
          std::vector<int32_t> in6(H.lut.in.begin(), H.lut.in.begin() + 6);
          uint64_t c0 = H.lut.tt[0], c1 = H.lut.tt[1];
          int32_t n0 = NL.add_net(hb + ".c0"), n1 = NL.add_net(hb + ".c1");
          PA.absorbed.push_back(lut_cell(hb + ".lut.c0", in6, c0, n0));
          PA.absorbed.push_back(lut_cell(hb + ".lut.c1", in6, c1, n1));
          PA.cell[h ? SLOT_B_LUT : SLOT_T_LUT] = lut_cell(hb + ".lut", {n0, n1, H.lut.in[6]}, 0xca, H.out);
        } else if (H.kind == HK_LUT) {
          st.luts++;
          std::string cn = lut_cell(hb + ".lut", H.lut.in, H.lut.tt[0], H.out);
          if (AL.lut6)
            PA.cell[SLOT_LUT6] = cn;
          else
            PA.cell[h ? SLOT_B_LUT : SLOT_T_LUT] = cn;
        } else if (H.kind == HK_ARITH) {
          st.ariths++;
          auto &c = NL.add_cell(hb + ".arith", "MISTRAL_ALUT_ARITH");
          static const char *const an[5] = {"A", "B", "C", "D0", "D1"};
          for (int k = 0; k < 5; k++)
            c.conn(an[k], lit(H.ain[k]));
          c.conn("CI", lit(H.ci));
          c.param_bits("LUT0", H.lut0, 16);
          c.param_bits("LUT1", H.lut1, 16);
          c.conn("SO", H.out, true);
          c.conn("CO", H.co, true);
          PA.cell[h ? SLOT_B_ARITH : SLOT_T_ARITH] = c.name;
          if (H.share) {
            auto &s = NL.add_cell(hb + ".share", "MISTRAL_ALUT4");
            static const char *const sn[4] = {"A", "B", "C", "D"};
            for (int k = 0; k < 4; k++)
              s.conn(sn[k], lit(H.ain[k]));
            s.param_bits("LUT", H.share_lut, 16);
            s.conn("Q", H.share_out, true);
            PA.absorbed.push_back(s.name);
          }
        }
        for (int f = 0; f < 2; f++) {
          const FF &F = H.ff[f];
          if (!F.used)
            continue;
          st.ffs++;
          // sig_net may add NOT cells: take the nets before holding a cell reference.
          int32_t s_clk = sig_net(pos, F.clk), s_ena = sig_net(pos, F.ena), s_aclr = sig_net(pos, F.aclr),
                  s_sclr = sig_net(pos, F.sclr), s_sload = sig_net(pos, F.sload);
          auto &c = NL.add_cell(hb + ".ff" + std::to_string(f), "MISTRAL_FF");
          c.conn("DATAIN", lit(F.d));
          c.conn("CLK", s_clk);
          c.conn("ENA", s_ena);
          c.conn("ACLR", s_aclr);
          c.conn("SCLR", s_sclr);
          c.conn("SLOAD", s_sload);
          c.conn("SDATA", lit(F.sdata));
          c.conn("Q", F.q, true);
          PA.cell[h ? (f ? SLOT_B_FF1 : SLOT_B_FF0) : (f ? SLOT_T_FF1 : SLOT_T_FF0)] = c.name;
        }
      }
      alm_objs.push_back(PK.alms.size());
      PK.alms.push_back(std::move(PA));
      Placement pl;
      pl.obj = PK.alms.back().name;
      pl.placed = true;
      pl.site = Site{L.bt, L.x(), L.y(), a};
      PL.objs.push_back(pl);
    }
    // NOT cells created for this LAB: absorbed by its first ALM.
    if (!alm_objs.empty()) {
      PackedAlm &first = PK.alms[alm_objs[0]];
      for (auto &n : lab_nots[pos])
        first.absorbed.push_back(n);
      for (auto &h : hints) {
        first.ext.push_back({"", ""});
        std::string t = hint_text(h, L.bt);
        auto eq = t.find('=');
        first.ext.back() = {t.substr(0, eq), t.substr(eq + 1)};
        st.hints++;
        st.hint_kinds[CV::bmux_type_names[h.mux]]++;
      }
      if (opt.verify)
        for (int a = 0; a < ALMS_PER_LAB; a++) {
          uint64_t dc = E.dc[a];
          uint64_t want = L.a[a].mask & dc, got = E.lab.a[a].mask & dc;
          if (want != got) {
            first.ext.push_back({"x.dc." + std::to_string(a), fmt_hex64(want)});

            st.dc_luts++;
          }
        }
    } else {
      if (!lab_nots[pos].empty())
        st.problems.push_back("LAB with inverters but no ALM");
      // No logic, but settings left at non-default values: carry them raw.
      OpaqueBlock *o = nullptr;
      for (auto &s : labset[pos])
        if (!s.def) {
          if (!o)
            o = &get_opaque(L.bt, pos);
          add_raw(*o, s);
        }
    }
  }

  // ---- pads -------------------------------------------------------------------
  for (auto &e : pads) {
    Pad &pd = e.second;
    if (!pd.in && !pd.out && pd.opts.empty() && pd.oe_net < 0)
      continue;
    auto [base, bit] = split_bit_name(pd.port);
    int dir = pd.in && pd.out ? 2 : pd.out ? 1 : 0;
    if (pd.complex || (!pd.in && !pd.out)) {
      // Opaque pad: raw settings in the side file, ports kept on an opaque cell.
      OpaqueBlock &o = get_opaque(CV::GPIO, pd.pos);
      (void)o;
    }
    std::string pname = pd.port;
    int32_t padnet = NL.add_net(pname + "$padnet");
    NL.port_bit(base, dir, bit < 0 ? 0 : bit, padnet);
    std::string type = dir == 2 ? "MISTRAL_IO" : dir == 1 ? "MISTRAL_OB" : "MISTRAL_IB";
    auto &c = NL.add_cell(pname + "$pad", type);
    c.conn("PAD", padnet, dir == 1);
    if (dir == 2)
      c.ports.back().inout = true;
    if (pd.out)
      c.conn("I", pd.dout_net < 0 ? int32_t(LNetlist::C0) : pd.dout_net);
    if (dir == 2)
      c.conn("OE", pd.oe_net < 0 ? int32_t(LNetlist::C1) : pd.oe_net);
    if (pd.in) {
      if (pd.din_net < 0) {
        std::string key = "P" + std::to_string(pd.pos) + "." + std::to_string(pd.z);
        pd.din_net = net_for(key, "$pad:" + xy(CV::pos2x(pd.pos), CV::pos2y(pd.pos)) + "_" + std::to_string(pd.z));
      }
      c.conn("O", pd.din_net, true);
    }
    st.pads++;
    PackedBlock B;
    B.name = pname + "$pad";
    B.type = "GPIO";
    B.roles.push_back({"pad", c.name});
    // Options beyond the defaults for its direction.
    auto defs = default_pad_options(pd.out, pd.in);
    std::map<std::string, std::string> have(pd.opts.begin(), pd.opts.end());
    for (auto &d : defs) {
      std::string key = std::string(d.where == PadOption::GPIO_MUX ? "io." : d.where == PadOption::DQS_MUX ? "dqs." : "inv.") + d.name;
      auto it = have.find(key);
      if (it != have.end() && it->second == d.value) {
        have.erase(it);
        continue;
      }
      if (it == have.end()) {
        // The pad lacks a default option: state the Mistral default explicitly.
        have[key] = "default";
      }
    }
    for (auto &h : have)
      B.roles.push_back({"x." + h.first, h.second});
    if (pd.complex)
      B.roles.push_back({"x.complex", "1"});
    PK.blocks.push_back(B);
    Placement pl;
    pl.obj = B.name;
    pl.placed = true;
    pl.site = Site{CV::GPIO, int(CV::pos2x(pd.pos)), int(CV::pos2y(pd.pos)), pd.z};
    PL.objs.push_back(pl);
    if (pd.complex)
      st.notes.push_back("pad " + pname + " uses I/O registers or other ports (carried as raw options only)");
  }

  // ---- clock buffers -------------------------------------------------------------
  for (auto &c : clkbufs) {
    std::string nm = std::string("clkbuf_") + CV::block_type_names[c.bt] + "_" + xy(CV::pos2x(c.pos), CV::pos2y(c.pos)) +
                     "_" + std::to_string(c.k);
    auto &cell = NL.add_cell(nm, "MISTRAL_CLKBUF");
    cell.conn("A", c.in);
    cell.conn("Q", c.out, true);
    PackedBlock B;
    B.name = nm;
    B.type = CV::block_type_names[c.bt];
    B.roles.push_back({"buf", nm});
    for (auto &o : c.opts)
      B.roles.push_back({"x." + o.first, o.second});
    PK.blocks.push_back(B);
    Placement pl;
    pl.obj = nm;
    pl.placed = true;
    pl.site = Site{c.bt, int(CV::pos2x(c.pos)), int(CV::pos2y(c.pos)), c.k};
    PL.objs.push_back(pl);
    st.clkbufs++;
  }

  // ---- opaque blocks ------------------------------------------------------------
  // Ports: inputs (sinks) and outputs (drivers) at its pnodes.
  std::map<std::pair<int, pos_t>, std::vector<std::pair<pnode_t, int32_t>>> oin, oout;
  for (auto &s : opaque_in) {
    block_type_t bt = CV::pn2bt(s.p);
    pos_t pos = CV::pn2p(s.p);
    if (bt == CV::LAB || bt == CV::MLAB) {
      if (!opaque_lab.count(pos)) {
        st.problems.push_back("sink " + CV::pn2s(s.p) + " on a decoded LAB not understood");
        continue;
      }
    }
    get_opaque(bt, pos);
    oin[{int(bt), pos}].push_back({s.p, s.net});
  }
  for (size_t i = 0; i < pn.nets.size(); i++) {
    pnode_t p = pn.nets[i].driver_port;
    if (!p)
      continue;
    auto key = std::make_pair(int(CV::pn2bt(p)), CV::pn2p(p));
    auto it = opaque.find(key);
    if (it == opaque.end())
      continue;
    if (lab_decoded(p))
      continue;
    if (CV::pn2bt(p) == CV::GPIO && CV::pn2pt(p) == CV::DATAIN && CV::pn2pi(p) == 0) {
      // A decoded pad's input in a GPIO tile that is opaque for another pad
      // (e.g. an unused input next to it): the pad cell drives the net (INT).
      auto pi = pads.find({CV::pn2p(p), CV::pn2bi(p)});
      if (pi != pads.end() && pi->second.in && !pi->second.complex)
        continue;
    }
    oout[key].push_back({p, phys_net[i]});
  }
  // Dedicated PLL outputs used by clock buffers.
  for (auto &c : clkbufs)
    if (c.kind == CV::CMUX_PLLIN) {
      pnode_t s = PH.p2p_source(CV::pnode(c.bt, c.pos, CV::PLLIN, -1, c.n));
      if (s)
        oout[{int(CV::pn2bt(s)), CV::pn2p(s)}].push_back({s, c.in});
    }
  BitsFile BF;
  BF.has_oram = true;
  for (int s = 0; s < 32; s++)
    BF.oram[s] = oram_strip(cv, s);
  for (auto &e : opaque) {
    OpaqueBlock &o = e.second;
    if (o.bits.muxes.empty() && o.bits.invs.empty() && o.bits.mlab_ram < 0 && !oin.count(e.first) &&
        !oout.count(e.first))
      continue;
    if (o.bt == CV::DSP) { // B3: multiplier cells instead of an opaque block when the model covers it
      dsp::UnfitOut du;
      std::string why;
      if (dsp::unfit_block(cv, o.pos, o.bits, oin[e.first], oout[e.first], NL, du, why)) {
        PK.blocks.push_back(du.block), PL.objs.push_back(du.place), st.decoded_kinds["DSP"]++, st.hints += du.hints.size();
        continue;
      }
      st.notes.push_back(o.name + " kept opaque: " + why);
    }
    if (o.bt == CV::MLAB && mem_lab.count(o.pos)) { // B2: memory LAB -> MISTRAL_MLAB cells, else opaque
      std::string why;
      auto src = [&](int a, int h, int w) { return lab_src(o.pos, a, h, w); };
      if (mlab::unfit_lab(cv, o.pos, pins[o.pos], oin[e.first], src, NL, PK, PL, st, why))
        continue;
      st.notes.push_back(o.name + " left opaque: " + why);
      mlab::pins_as_ports(o.pos, pins[o.pos], oin[e.first], oout[e.first]);
    }
    std::string m10k_why; // B1: an M10K block becomes a cell when it decodes
    if (o.bt == CV::M10K && m10k::unfit_block(cv, o.pos, o.name, o.bits.invs, oin[e.first], oout[e.first], NL, PK, PL, m10k_why))
      continue;
    if (o.bt == CV::M10K)
      st.notes.push_back(o.name + " left opaque: " + m10k_why);
    std::string jtag_why; // B5: the hard JTAG block becomes a cyclonev_jtag cell (src/blocks/jtag)
    if (o.bt == CV::CTRL && jtag::unfit_ctrl(o.name, o.pos, o.bits, oin[e.first], oout[e.first], NL, PK, PL, jtag_why))
      continue;
    std::string type = std::string("QCV_OPAQUE_") + CV::block_type_names[o.bt];
    bool ports = oin.count(e.first) || oout.count(e.first);
    LNetlist::Cell dummy;
    auto &c = ports ? NL.add_cell(o.name, type) : dummy; // no ports: settings only, no netlist cell
    std::set<pnode_t> seen;
    for (auto &pp : oin[e.first]) {
      if (!seen.insert(pp.first).second)
        continue;
      c.conn(port_label(pp.first), pp.second, false, std::max(0, int(CV::pn2pi(pp.first))));
    }
    for (auto &pp : oout[e.first]) {
      if (!seen.insert(pp.first).second)
        continue;
      c.conn(port_label(pp.first), pp.second, true, std::max(0, int(CV::pn2pi(pp.first))));
    }
    PackedBlock B;
    B.name = o.name;
    B.type = CV::block_type_names[o.bt];
    if (ports)
      B.roles.push_back({"cell", o.name});
    B.roles.push_back({"x.opaque", "1"});
    PK.blocks.push_back(B);
    Placement pl;
    pl.obj = o.name;
    pl.placed = true;
    pl.site = Site{o.bt, int(CV::pos2x(o.pos)), int(CV::pos2y(o.pos)), 0};
    PL.objs.push_back(pl);
    BF.blocks[o.name] = o.bits;
    st.opaque++;
    st.opaque_kinds[CV::block_type_names[o.bt]]++;
  }

  pll::unfit_hook(cv, NL, PK, PL, BF, st); // B4: FPLL -> altera_pll cell
  hps::unfit_hook(cv, NL, PK, PL, BF, st, opt.pin_file, opt.bits_ref, R.shell); // H1/H2: soc_system cell + shell

  // ---- routes ---------------------------------------------------------------------
  NL.finalize_port_names();
  std::map<int32_t, size_t> route_of;
  auto route_for = [&](int32_t net) -> RoutedNet & {
    auto it = route_of.find(net);
    if (it != route_of.end())
      return RT.nets[it->second];
    route_of[net] = RT.nets.size();
    RT.nets.emplace_back();
    RT.nets.back().name = NL.net_names[size_t(net)];
    return RT.nets.back();
  };
  for (size_t i = 0; i < pn.nets.size(); i++) {
    const auto &N = pn.nets[i];
    RoutedNet &rn = route_for(phys_net[i]);
    std::unordered_map<rnode_t, int32_t> idx;
    for (rnode_t w : N.wires) {
      int32_t par = -1;
      if (w != N.driver) {
        auto it = src.find(w);
        if (it != src.end()) {
          auto pi = idx.find(it->second);
          par = pi == idx.end() ? -1 : pi->second;
        }
      }
      idx[w] = rn.add(Node::from(w), par);
      pnode_t p = dsp::rnode_to_pnode(cv, w); // B3
      if (p && w != N.driver)
        rn.pins.push_back(PortNode::from(p));
    }
  }
  for (auto &c : clkbufs)
    if (c.in_pin && c.in >= 3)
      route_for(c.in).pins.push_back(PortNode::from(c.in_pin));
  st.nets = NL.net_names.size() - 3;

  // ---- headers ----------------------------------------------------------------------
  R.json = NL.to_json();
  Netlist back = read_yosys_json_buffer(R.json.data(), R.json.size(), "unfit");
  std::string hash = fmt_hex64(back.hash);
  for (auto &rn : RT.nets)
    if (back.find_net(rn.name) < 0)
      st.problems.push_back("route net " + rn.name + " is not a netlist net");
  for (Header *h : {&PK.header, &PL.header, &RT.header}) {
    h->netlist = hash;
    h->device = DEFAULT_MODEL;
  }
  PK.header.kind = "pack";
  PL.header.kind = "place";
  RT.header.kind = "route";
  if (!opt.bits_ref.empty())
    PK.header.meta.push_back({"bits", escape_name(opt.bits_ref)});
  BF.netlist = hash;
  // Raw bits: assemble these files and keep, for opaque blocks only, the
  // bits of their muxes that still differ from the source (Mistral reads a
  // multi-bit bool as "any bit set" and writes all its bits).
  if (opt.verify) {
    Device scratch;
    AsmOptions ao;
    ao.verify = false;
    ao.shell_text = R.shell; // H1
    AsmResult ar = assemble(scratch.cv(), back, PK, PL, RT, &BF, ao);
    for (auto &e : ar.errors)
      st.problems.push_back("asm of the unfit files: " + e);
    std::vector<std::pair<int, pos_t>> keys;
    std::map<std::pair<int, pos_t>, std::string> name_of;
    for (auto &e : opaque)
      if (BF.blocks.count(e.second.name)) {
        keys.push_back(e.first);
        name_of[e.first] = e.second.name;
      }
    for (auto &d : block_bit_diffs(cv, scratch.cv(), keys)) {
      BF.blocks[name_of[d.first]].raw.push_back(d.second);
      st.raw_bits++;
    }
  }
  R.bits = write_bits(BF);
  for (auto &p : PK.validate())
    st.problems.push_back("pack: " + p);
  return R;
}

std::string format_unfit_stats(const UnfitStats &s) {
  char b[512];
  snprintf(b, sizeof b,
           "unfit: %zu LABs, %zu ALMs (%zu LUTs, %zu adder bits, %zu registers), %zu pads, %zu clock buffers, "
           "%zu opaque blocks, %zu nets\n"
           "       hints %zu, ALMs with a don't-care fill %zu, raw bits %zu, problems %zu, notes %zu\n",
           s.labs, s.alms, s.luts, s.ariths, s.ffs, s.pads, s.clkbufs, s.opaque, s.nets, s.hints, s.dc_luts,
           s.raw_bits, s.problems.size(), s.notes.size());
  std::string o = b;
  for (auto &e : s.hint_kinds)
    o += "  hint " + e.first + " " + std::to_string(e.second) + "\n";
  for (auto &e : s.opaque_kinds)
    o += "  opaque " + e.first + " " + std::to_string(e.second) + "\n";
  for (auto &e : s.decoded_kinds)
    o += "  decoded " + e.first + " " + std::to_string(e.second) + "\n";
  size_t lim = getenv("QCV_ALL_PROBLEMS") ? s.problems.size() : 60;
  for (size_t i = 0; i < s.problems.size() && i < lim; i++)
    o += "  problem: " + s.problems[i] + "\n";
  for (size_t i = 0; i < s.notes.size() && i < (getenv("QCV_ALL_PROBLEMS") ? s.notes.size() : 10); i++)
    o += "  note: " + s.notes[i] + "\n";
  if (s.problems.size() > lim)
    o += "  ... " + std::to_string(s.problems.size() - 60) + " more problems\n";
  return o;
}

// ---- side file -------------------------------------------------------------------

std::string write_bits(const BitsFile &b) {
  std::string o = "qcv-bits 1\nnetlist " + b.netlist + "\n";
  char buf[64];
  if (b.has_oram)
    for (int s = 0; s < 32; s++) {
      snprintf(buf, sizeof buf, "oram %d %010llx\n", s, (unsigned long long)b.oram[s]);
      o += buf;
    }
  for (auto &e : b.blocks) {
    o += "block " + escape_name(e.first) + "\n";
    for (auto &m : e.second.muxes) {
      CV::bmux_setting_t s;
      s.type = m.type;
      s.s = m.value;
      s.r = m.ram;
      o += std::string("bmux ") + CV::bmux_type_names[m.mux] + " " + (m.midx < 0 ? "-" : std::to_string(m.midx)) + " " +
           bmux_value_text(s) + "\n";
    }
    for (auto &i : e.second.invs)
      o += "inv " + rnode_name(i.first) + " " + (i.second ? "1" : "0") + "\n";
    if (e.second.mlab_ram >= 0)
      o += "mlab_ram " + std::to_string(e.second.mlab_ram) + "\n";
    for (auto &r : e.second.raw)
      o += std::string(r.pram ? "pbit " : "cbit ") + std::to_string(r.a) + " " + std::to_string(r.b) + " " +
           (r.value ? "1" : "0") + "\n";
  }
  return o;
}

BitsFile parse_bits(std::string_view text, const std::string &file) {
  BitsFile b;
  LineReader lr(text, file);
  OpaqueBits *cur = nullptr;
  static std::unordered_map<std::string, int> mux_by_name;
  if (mux_by_name.empty())
    for (int i = 0; CV::bmux_type_names[i]; i++)
      mux_by_name[CV::bmux_type_names[i]] = i;
  bool magic = false;
  while (lr.next()) {
    const auto &t = lr.tok();
    if (!magic) {
      if (t[0] != "qcv-bits")
        lr.error("not a qcv-bits file");
      magic = true;
      continue;
    }
    if (t[0] == "netlist" && t.size() == 2)
      b.netlist = std::string(t[1]);
    else if (t[0] == "oram" && t.size() == 3) {
      int s = int(to_int(lr, t[1]));
      if (s < 0 || s >= 32)
        lr.error("bad strip");
      b.oram[s] = std::stoull(std::string(t[2]), nullptr, 16);
      b.has_oram = true;
    } else if (t[0] == "block" && t.size() == 2)
      cur = &b.blocks[unescape_name(t[1])];
    else if (t[0] == "bmux" && t.size() == 4 && cur) {
      auto it = mux_by_name.find(std::string(t[1]));
      if (it == mux_by_name.end())
        lr.error("unknown mux " + std::string(t[1]));
      OpaqueBits::Mux m;
      m.mux = CV::bmux_type_t(it->second);
      m.midx = t[2] == "-" ? -1 : int(to_int(lr, t[2]));
      std::string v(t[3]);
      if (v.size() > 2 && v[0] == '0' && v[1] == 'x') {
        m.type = CV::MT_RAM;
        std::string hex = v.substr(2);
        if (hex.size() % 2)
          hex = "0" + hex;
        for (int i = int(hex.size()) - 2; i >= 0; i -= 2)
          m.ram.push_back(uint8_t(std::stoul(hex.substr(size_t(i), 2), nullptr, 16)));
        m.value = uint32_t(m.ram.size() * 8);
      } else {
        auto mi = mux_by_name.find(v);
        int64_t num;
        if (mi != mux_by_name.end()) {
          m.type = CV::MT_MUX;
          m.value = uint32_t(mi->second);
        } else if (parse_int(v, num)) {
          m.type = -1; // number or bool: resolved against the block's mux type when applied
          m.value = uint32_t(num);
        } else
          lr.error("bad value " + v);
      }
      cur->muxes.push_back(m);
    } else if (t[0] == "inv" && t.size() == 3 && cur) {
      rnode_t rn;
      if (!parse_rnode(t[1], rn))
        lr.error("bad routing node");
      cur->invs.push_back({rn, t[2] == "1"});
    } else if (t[0] == "mlab_ram" && t.size() == 2 && cur)
      cur->mlab_ram = t[1] == "1";
    else if ((t[0] == "pbit" || t[0] == "cbit") && t.size() == 4 && cur)
      cur->raw.push_back(RawBit{t[0] == "pbit", uint32_t(to_int(lr, t[1])), uint32_t(to_int(lr, t[2])), t[3] == "1"});
    else
      lr.error("unknown line");
  }
  return b;
}

} // namespace qcv
