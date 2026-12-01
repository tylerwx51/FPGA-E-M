#include "flow/drc_gate.h"

#include "asm/asm.h"
#include "asm/devextra.h"
#include "asm/drc.h"
#include "asm/periph.h"
#include "blocks/hps/shell.h"
#include "device/device.h"
#include "flow/padpack.h"
#include "netlist/netlist.h"
#include "physnet.h"
#include "util/text.h"

#include <algorithm>
#include <memory>
#include <set>
#include <unordered_map>
#include <unordered_set>

namespace qcv::flow {

namespace {

std::string setting_text(const CV::bmux_setting_t &s) {
  switch (s.type) {
  case CV::MT_MUX: return CV::bmux_type_names[s.s];
  case CV::MT_NUM: return std::to_string(s.s);
  case CV::MT_BOOL: return s.s ? "1" : "0";
  default: {
    std::string h = "0x";
    static const char *hx = "0123456789abcdef";
    for (size_t i = s.r.size(); i-- > 0;) {
      h += hx[s.r[i] >> 4];
      h += hx[s.r[i] & 15];
    }
    return h;
  }
  }
}

// Everything that belongs to one pad: its GPIO muxes, its DQS16 slot, and the
// inverters on the fabric side of its ports. key -> value text.
using PadState = std::map<std::string, std::string>;

struct PadIndex {
  // (GPIO pos, pad) -> state, for one configuration.
  std::map<std::pair<pos_t, int>, PadState> pads;
};

struct PadPorts {
  // (GPIO pos, pad) -> fabric-side rnodes of its input ports (DATAOUT, OEIN, ...).
  std::map<std::pair<pos_t, int>, std::vector<std::pair<std::string, rnode_t>>> in_ports;
};

PadPorts pad_ports(const Device &dev, const Periph &PH) {
  PadPorts P;
  const CV &cv = dev.cv();
  for (const Site &s : dev.sites(CV::GPIO)) {
    auto key = std::make_pair(CV::xy2pos(s.x, s.y), s.z);
    for (const auto &pr : dev.block_ports(CV::GPIO, s.x, s.y)) {
      pnode_t pn = pr.first;
      if (CV::pn2bi(pn) != s.z)
        continue;
      port_type_t pt = CV::pn2pt(pn);
      if (pt != CV::DATAOUT && pt != CV::OEIN)
        continue;
      pnode_t f = PH.fabric_port(pn);
      rnode_t rn = cv.pnode_to_rnode(f);
      if (rn)
        P.in_ports[key].push_back({CV::pn2s(pn), rn});
    }
  }
  return P;
}

PadIndex pad_index(const CV &cv, const Periph &PH, const PadPorts &PP) {
  PadIndex I;
  std::unordered_map<rnode_t, bool> inv;
  for (const auto &s : cv.inv_get())
    inv[s.node] = s.value;
  for (const auto &s : cv.bmux_get()) {
    if (s.btype == CV::GPIO && s.midx >= 0) {
      I.pads[{s.pos, s.midx}][std::string("GPIO.") + CV::bmux_type_names[s.mux]] = setting_text(s);
    } else if (s.btype == CV::DQS16 && s.midx >= 0) {
      pos_t g;
      int pad;
      if (PH.dqs16_pad(s.pos, s.midx, g, pad))
        I.pads[{g, pad}][std::string("DQS16.") + CV::bmux_type_names[s.mux]] = setting_text(s);
    }
  }
  for (const auto &e : PP.in_ports)
    for (const auto &p : e.second) {
      auto it = inv.find(p.second);
      if (it != inv.end())
        I.pads[e.first]["inv." + p.first] = it->second ? "1" : "0";
    }
  return I;
}

std::string pad_label(const CV &cv, pos_t pos, int z) {
  const CV::pin_info_t *pi = cv.pin_find_pos(pos, z);
  return std::string(pi ? pi->name : "?") + " (GPIO." + std::to_string(CV::pos2x(pos)) + "." +
         std::to_string(CV::pos2y(pos)) + "." + std::to_string(z) + ")";
}

// The options asm gives a pad of that direction plus .pack-style keys
// (x.io.<MUX>, x.dqs.<MUX>, x.inv.<PORT>), merged as asm merges them (a key
// overrides a default; "default" leaves Mistral's default), applied to a
// cleared reference device.
bool apply_pad_options(CV &cv, const Periph &PH, pos_t pos, int z, bool out, bool in, const KeyValues &keys) {
  std::map<std::string, std::string> fin;
  for (const auto &o : default_pad_options(out, in))
    fin[std::string(o.where == PadOption::GPIO_MUX ? "x.io." : o.where == PadOption::DQS_MUX ? "x.dqs." : "x.inv.") +
        o.name] = o.value;
  for (const auto &kv : keys)
    if (kv.first.rfind("x.io.", 0) == 0 || kv.first.rfind("x.dqs.", 0) == 0 || kv.first.rfind("x.inv.", 0) == 0)
      fin[kv.first] = kv.second;
  bool ok = true;
  for (const auto &kv : fin) {
    const std::string &k = kv.first, &v = kv.second;
    if (v == "default")
      continue;
    if (k.rfind("x.io.", 0) == 0) {
      CV::bmux_type_t m;
      ok &= bmux_from_name(k.substr(5), m) && set_bmux_text(cv, CV::GPIO, pos, m, z, v);
    } else if (k.rfind("x.dqs.", 0) == 0) {
      pos_t dq;
      int idx;
      CV::bmux_type_t m;
      ok &= PH.dqs16_slot(pos, z, dq, idx) && bmux_from_name(k.substr(6), m) && set_bmux_text(cv, CV::DQS16, dq, m, idx, v);
    } else {
      PortRef pr;
      if (!parse_port(k.substr(6), pr)) {
        ok = false;
        continue;
      }
      rnode_t rn = cv.pnode_to_rnode(PH.fabric_port(CV::pnode(CV::GPIO, pos, pr.pt, z, pr.index)));
      ok &= rn && cv.inv_set(rn, v == "1");
    }
  }
  return ok;
}

std::string ball_of(const std::string &loc) { return loc.rfind("PIN_", 0) == 0 ? loc.substr(4) : loc; }

} // namespace

const std::map<std::string, std::string> &board_driven_pins() {
  // From hw/fdtd2d/fdtd2d.qsf and hw/hps_ddr/ddr_test.qsf (inputs on the
  // board), plus the DE10-Nano's two other 50 MHz oscillator inputs (user
  // manual: FPGA_CLK2_50 PIN_Y13, FPGA_CLK3_50 PIN_E11).
  static const std::map<std::string, std::string> m = {
      {"V11", "FPGA_CLK1_50"}, {"Y13", "FPGA_CLK2_50"}, {"E11", "FPGA_CLK3_50"}, {"AH17", "KEY[0]"},
      {"AH16", "KEY[1]"},      {"Y24", "SW[0]"},        {"W24", "SW[1]"},        {"W21", "SW[2]"},
      {"W20", "SW[3]"},        {"AF11", "HDMI_TX_INT"},
  };
  return m;
}

std::map<std::string, std::string> read_quartus_pins(const std::string &path) {
  std::map<std::string, std::string> m;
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
    if (dir == "input" || dir == "output" || dir == "bidir")
      m[name] = ball;
  }
  return m;
}

std::vector<DrcRule> run_drc(Device &dev, const DrcInput &in) {
  std::vector<DrcRule> R;
  R.reserve(24); // rules are filled through references
  auto rule = [&](const char *id, const char *title) -> DrcRule & {
    DrcRule r;
    r.id = id;
    r.title = title;
    R.push_back(r);
    return R.back();
  };
  CV &cv = dev.cv();
  Periph PH(cv);

  // ---- D1/D2: device and framing --------------------------------------------
  DrcRule &d1 = rule("D1", "bitstream framing: Mistral re-serialises the file byte for byte, at this die's size");
  DrcRule &d2 = rule("D2", "device: the option RAM is the 5CSEBA6's (as asm writes it)");
  std::vector<uint8_t> ref_bytes;
  {
    Device ref;
    ref.cv().clear();
    apply_quartus_constants(ref.cv());
    ref_bytes = save_rbf(ref.cv());
    // option RAM of a clean file
    cv.clear();
    if (in.rbf.size() != ref_bytes.size() && !in.compressed_ok) {
      d1.ran = true;
      d1.errors.push_back("size " + std::to_string(in.rbf.size()) + " bytes, this die's uncompressed bitstream is " +
                          std::to_string(ref_bytes.size()));
      if (in.rbf.size() < ref_bytes.size() / 2) {
        d1.errors.push_back("file too short to load; no other rule can run");
        for (auto &r : R)
          r.ran = true;
        return R;
      }
    }
    cv.rbf_load(in.rbf.data(), uint32_t(in.rbf.size()));
    CV::opt_setting_t comp;
    cv.opt_get(CV::COMPRESSION_DIS, comp);
    d1.ran = true;
    d1.checked = in.rbf.size();
    if (!comp.s && in.compressed_ok)
      d1.notes.push_back("compressed reference file: re-serialisation not compared");
    else if (!comp.s)
      d1.errors.push_back("compressed bitstream (asm writes uncompressed ones)");
    else {
      Device copy;
      copy.cv().rbf_load(in.rbf.data(), uint32_t(in.rbf.size()));
      std::vector<uint8_t> again = save_rbf(copy.cv());
      if (again.size() != in.rbf.size())
        d1.errors.push_back("re-serialised size differs");
      else {
        size_t nd = 0, first = 0;
        for (size_t i = 0; i < again.size(); i++)
          if (again[i] != in.rbf[i]) {
            if (!nd)
              first = i;
            nd++;
          }
        if (nd)
          d1.errors.push_back(std::to_string(nd) + " bytes differ from Mistral's framing of the same content (first at " +
                              std::to_string(first) + "): framing, CRC or padding is not Mistral's");
      }
    }
    d2.ran = true;
    Device norm;
    const CV *ocv = &cv;
    if (!comp.s && in.compressed_ok) {
      // A compressed reference file: compare it as asm writes it, uncompressed
      // (Mistral regenerates the option RAM when it saves).
      Device tmp;
      tmp.cv().rbf_load(in.rbf.data(), uint32_t(in.rbf.size()));
      std::vector<uint8_t> u = save_rbf(tmp.cv());
      norm.cv().rbf_load(u.data(), uint32_t(u.size()));
      ocv = &norm.cv();
      d2.notes.push_back("compressed file: option RAM compared after re-saving it uncompressed");
    }
    for (int s = 0; s < 32; s++) {
      d2.checked++;
      uint64_t a = oram_strip(*ocv, s), b = oram_strip(ref.cv(), s);
      if (a == b)
        continue;
      if (in.compressed_ok && !comp.s && (s == 4 || s == 5 || s == 7))
        d2.notes.push_back("option RAM strip " + std::to_string(s) +
                           " differs: COMPRESSION_DIS / the compressed-stream field (G3) or the per-design field (strip 7)"
                           " of a Quartus file, not compared for references");
      else
        d2.errors.push_back("option RAM strip " + std::to_string(s) + " differs from this device's");
    }
  }

  // ---- D3/D4/D6: muxes and drivers ------------------------------------------
  DrcRule &d3 = rule("D3", "every routing mux holds a value Mistral lists for it");
  DrcRule &d4 = rule("D4", "every block mux holds a value Mistral lists for it");
  DrcRule &d5 = rule("D5", "no routing node is driven twice or used by two nets");
  DrcRule &d6 = rule("D6", "every used block input has exactly one driver, a block output");
  {
    DrcResult c = drc_config(cv);
    d3.ran = d4.ran = d6.ran = true;
    d3.checked = d4.checked = d6.checked = c.checked;
    for (auto &e : c.errors) {
      if (e.rfind("routing mux", 0) == 0)
        d3.errors.push_back(e);
      else if (e.rfind("block mux", 0) == 0)
        d4.errors.push_back(e);
      else
        d6.errors.push_back(e);
    }
    // Each wire in one tree only (the routing muxes form a forest).
    qfit::PhysNetlist pn;
    pn.extract(cv);
    d5.ran = true;
    std::unordered_map<rnode_t, size_t> owner;
    for (size_t i = 0; i < pn.nets.size(); i++)
      for (rnode_t w : pn.nets[i].wires) {
        d5.checked++;
        auto it = owner.find(w);
        if (it != owner.end() && it->second != i)
          d5.errors.push_back("wire " + rnode_name(w) + " in the trees of " + rnode_name(pn.nets[it->second].driver) +
                              " and " + rnode_name(pn.nets[i].driver));
        owner[w] = i;
      }
    if (in.route) {
      DrcResult r = drc_route(cv, *in.route, true, in.netlist);
      d5.checked += r.checked;
      for (auto &e : r.errors)
        d5.errors.push_back(".route: " + e);
    }
  }

  // ---- D7: the bitstream's routing is the .route ------------------------------
  DrcRule &d7 = rule("D7", "the bitstream's routing is exactly the .route (no wire added or missing)");
  if (!in.route)
    d7.not_run = "no .route given";
  else {
    d7.ran = true;
    qfit::PhysNetlist pn;
    pn.extract(cv);
    std::unordered_set<rnode_t> rset;
    for (const auto &n : in.route->nets)
      for (size_t i = 0; i < n.nodes.size(); i++) {
        rnode_t rn = n.nodes[i].rnode();
        rset.insert(rn);
        d7.checked++;
        if (n.parent[i] < 0)
          continue;
        rnode_t par = n.nodes[size_t(n.parent[i])].rnode();
        auto a = pn.wire_net.find(rn), b = pn.wire_net.find(par);
        if (a == pn.wire_net.end() || b == pn.wire_net.end() || a->second != b->second)
          d7.errors.push_back("net " + n.name + ": link " + rnode_name(par) + " -> " + rnode_name(rn) +
                              " not set in the bitstream");
      }
    for (const auto &n : pn.nets) {
      if (n.wires.size() < 2)
        continue;
      for (rnode_t w : n.wires)
        if (!rset.count(w) && w != n.driver)
          d7.errors.push_back("wire " + rnode_name(w) + " (tree of " + rnode_name(n.driver) + ") is not in the .route");
    }
  }

  // ---- D8/D9/D10: pads ------------------------------------------------------
  DrcRule &d8 = rule("D8", "every pin the .qsf assigns is configured with its port's direction, I/O standard, I/O register "
                           "(FAST_OUTPUT_REGISTER) and open drain (inout ports)");
  DrcRule &d9 = rule("D9", "no pad outside the .qsf is configured or reached by routing (Quartus's unused-pin state)");
  DrcRule &d10 = rule("D10", "no output on a pin the board drives");
  {
    // Assigned pads: ball -> (port, direction 0 in / 1 out / 2 inout / -1 unknown, standard)
    struct Want {
      std::string port;
      int dir = -1;
      std::string std;
      int kind = 0; // 0 plain, 1 open drain (an inout port), 2 output register (FAST_OUTPUT_REGISTER ON)
    };
    std::map<std::string, Want> want;
    std::map<std::string, int> port_dir;
    if (in.netlist)
      for (const auto &p : in.netlist->ports)
        for (int32_t n : p.nets)
          if (n >= 0)
            port_dir[in.netlist->nets[size_t(n)].name] =
                p.dir == PinDir::IN ? 0 : p.dir == PinDir::OUT ? 1 : 2;
    if (!in.qsf)
      d8.not_run = "no .qsf given";
    else {
      d8.ran = true;
      std::set<std::string> ports;
      for (const auto &a : in.qsf->locations)
        ports.insert(a.to);
      for (auto &e : port_dir)
        ports.insert(e.first);
      for (auto &e : in.extra_locations)
        ports.insert(e.first);
      for (const auto &port : ports) {
        std::string loc = in.qsf->location(port);
        auto ex = in.extra_locations.find(port);
        if (loc.empty() && ex != in.extra_locations.end())
          loc = ex->second;
        if (loc.empty())
          continue;
        auto pd = port_dir.find(port);
        if (in.netlist && pd == port_dir.end())
          continue; // a board pin the design does not use: must be unused (D9)
        Want w;
        w.port = port;
        w.dir = pd == port_dir.end() ? -1 : pd->second;
        auto as = in.qsf->assignments(port);
        auto io = as.find("IO_STANDARD");
        w.std = io == as.end() ? "" : io->second;
        auto fo = as.find("FAST_OUTPUT_REGISTER");
        if (w.dir == 2)
          w.kind = 1;
        else if (fo != as.end() && (fo->second == "ON" || fo->second == "on"))
          w.kind = 2;
        want[ball_of(loc)] = w;
      }
      if (!in.netlist)
        d8.notes.push_back("no netlist: directions not checked, only that assigned pads are configured");
    }
    d9.ran = d10.ran = true;
    // Reference: Mistral's defaults plus the options asm gives each assigned pad.
    Device refd;
    CV &ref = refd.cv();
    ref.clear();
    apply_quartus_constants(ref);
    Periph PHr(ref);
    std::set<std::pair<pos_t, int>> assigned;
    for (auto &e : want) {
      const CV::pin_info_t *pi = cv.pin_find_name(e.first);
      if (!pi) {
        d8.errors.push_back("port " + e.second.port + ": no package pin " + e.first);
        continue;
      }
      pos_t pos = pi->pad & 0x3fff;
      int z = int(pi->pad >> 14);
      assigned.insert({pos, z});
      d8.checked++;
      if (!e.second.std.empty() && e.second.std != "3.3-V LVTTL") {
        d8.errors.push_back("port " + e.second.port + ": I/O standard " + e.second.std +
                            " (the flow configures 3.3-V LVTTL only)");
        continue;
      }
      if (e.second.kind == 1) {
        // The flow's only bidirectional pad is open drain (flow/padpack.h):
        // exactly Quartus's I2C pads of fdtd2d (unfit of base.rbf).
        if (!apply_pad_options(ref, PHr, pos, z, true, true, open_drain_pad_keys()))
          d8.errors.push_back("port " + e.second.port + ": cannot build the open-drain reference");
        continue;
      }
      if (e.second.kind == 2 && e.second.dir == 0) {
        d8.errors.push_back("port " + e.second.port + ": FAST_OUTPUT_REGISTER on an input");
        continue;
      }
      int dir = e.second.dir;
      if (dir < 0) {
        // No netlist: an output is a pad with an output's drive strength.
        CV::bmux_setting_t ds;
        dir = cv.bmux_get(CV::GPIO, pos, CV::DRIVE_STRENGTH, z, ds) && !ds.def ? 1 : 0;
      }
      e.second.dir = dir;
      // A plain pad: as before F2a, an option the pad does not have (the
      // dedicated JTAG pins of a Quartus .pin) is left out of the reference.
      bool ok = apply_pad_options(ref, PHr, pos, z, dir == 1, dir == 0, e.second.kind == 2 ? oreg_pad_keys() : KeyValues{});
      if (!ok && e.second.kind == 2)
        d8.errors.push_back("port " + e.second.port + ": cannot build the output-register reference");
    }
    // F2c: the shell's pads (DDR3, reference voltages) are the shell's, D15/D17.
    std::set<pos_t> shell_pad_blocks;
    if (!in.shell_path.empty()) {
      hps::Shell sh = hps::read_shell(in.shell_path);
      for (pos_t g : sh.gpio)
        shell_pad_blocks.insert(g);
      for (const auto &p : sh.pins)
        shell_pad_blocks.insert(CV::xy2pos(p.x, p.y));
    }
    PadPorts PP = pad_ports(dev, PH);
    PadIndex A = pad_index(cv, PH, PP), B = pad_index(ref, PHr, PP);
    // Routing into pad inputs.
    qfit::PhysNetlist pn;
    pn.extract(cv);
    for (const Site &s : dev.sites(CV::GPIO)) {
      auto key = std::make_pair(CV::xy2pos(s.x, s.y), s.z);
      if (shell_pad_blocks.count(key.first))
        continue;
      std::string lab = pad_label(cv, key.first, key.second);
      const CV::pin_info_t *pi = cv.pin_find_pos(key.first, key.second);
      std::string ball = pi ? pi->name : "";
      bool is_assigned = assigned.count(key) > 0;
      const PadState &a = A.pads[key], &b = B.pads[key];
      std::vector<std::string> diffs;
      std::set<std::string> keys;
      for (auto &kv : a)
        keys.insert(kv.first);
      for (auto &kv : b)
        keys.insert(kv.first);
      for (auto &k : keys) {
        auto ia = a.find(k), ib = b.find(k);
        std::string va = ia == a.end() ? "?" : ia->second, vb = ib == b.end() ? "?" : ib->second;
        if (va != vb)
          diffs.push_back(k + "=" + va + " (expected " + vb + ")");
      }
      std::vector<std::string> routed;
      for (auto &p : PP.in_ports[key])
        if (pn.wire_net.count(p.second))
          routed.push_back(p.first);
      DrcRule &r = is_assigned ? d8 : d9;
      r.checked++;
      if (!is_assigned)
        d9.checked += keys.size();
      for (auto &d : diffs)
        r.errors.push_back("pad " + lab + (is_assigned ? " (" + want[ball].port + ")" : "") + ": " + d);
      bool out_wanted = is_assigned && (want[ball].dir == 1 || want[ball].kind == 1);
      if (is_assigned && want[ball].kind == 1)
        for (auto &p : routed)
          if (p.find("OEIN") != std::string::npos)
            d8.errors.push_back("pad " + lab + " (" + want[ball].port + ", open drain): " + p +
                                " reached by routing (its output enable is the DATAOUT level)");
      // An output register needs its clock on CLKOUT.0; no other pad has one.
      if (is_assigned) {
        rnode_t ck = cv.pnode_to_rnode(CV::pnode(CV::GPIO, key.first, CV::CLKOUT, key.second, 0));
        bool clocked = ck && pn.wire_net.count(ck);
        if (want[ball].kind == 2 && !clocked)
          d8.errors.push_back("pad " + lab + " (" + want[ball].port + "): output register without a clock on CLKOUT.0");
        if (want[ball].kind != 2 && clocked)
          d8.errors.push_back("pad " + lab + " (" + want[ball].port + "): CLKOUT.0 routed, but the .qsf asks for no I/O register");
      }
      if (!is_assigned)
        for (auto &p : routed)
          d9.errors.push_back("pad " + lab + ": input port " + p + " reached by routing");
      if (is_assigned && !out_wanted)
        for (auto &p : routed)
          if (p.find("DATAOUT") != std::string::npos || p.find("OEIN") != std::string::npos)
            d8.errors.push_back("pad " + lab + " (" + want[ball].port + ", input): " + p + " reached by routing");
      // D10: a board-driven pin must look like an unused pad or an input.
      auto bd = board_driven_pins().find(ball);
      if (bd != board_driven_pins().end()) {
        d10.checked++;
        bool drives = out_wanted;
        for (auto &p : routed)
          drives |= p.find("DATAOUT") != std::string::npos || p.find("OEIN") != std::string::npos;
        // An output's drive strength, or an output-enable inverter changed
        // from the input/unused state (B), turns the output buffer on.
        auto ds = a.find("GPIO.DRIVE_STRENGTH");
        for (const auto &o : default_pad_options(true, false))
          if (o.where == PadOption::GPIO_MUX && o.name == "DRIVE_STRENGTH" && ds != a.end() && ds->second == o.value)
            drives = true;
        for (auto &kv : a)
          if (kv.first.rfind("inv.", 0) == 0 && kv.first.find("OEIN") != std::string::npos) {
            auto rv = b.find(kv.first);
            if (rv != b.end() && rv->second != kv.second)
              drives = true;
          }
        if (drives)
          d10.errors.push_back("pad " + lab + " is driven by the board (" + bd->second + ") but configured as an output");
      }
    }
  }

  drc_blocks(dev, in, R); // F2a: D12-D14 (flow/drc_blocks.cc)
  drc_hps(dev, in, R);    // F2c: D15-D17 (flow/drc_hps.cc)

  // ---- D11: timing ----------------------------------------------------------
  DrcRule &d11 = rule("D11", "no failing constrained setup path, hold slack >= 300 ps (fast-corner margin) in the timing report (.sta)");
  if (in.sta_text.empty())
    d11.not_run = "no .sta given";
  else {
    d11.ran = true;
    LineReader lr(in.sta_text, "sta");
    while (lr.next()) {
      const auto &t = lr.tok();
      if (t.size() >= 6 && t[0] == "summary") {
        d11.checked++;
        long wns = std::stol(std::string(t[2]));
        long failing = std::stol(std::string(t[5]));
        std::string line = "clock " + std::string(t[1]) + ": worst slack " + std::string(t[2]) + " ps, " +
                           std::string(t[5]) + " failing endpoints";
        if (wns < 0 || failing > 0) {
          if (in.allow_timing_fail)
            d11.notes.push_back(line + " (allowed by --allow-timing-fail)");
          else
            d11.errors.push_back(line);
        } else
          d11.notes.push_back(line);
      }
      // Hold (Q1): `meta hold <clock> <WHS> <THS> <endpoints> <failing>`.
      // sta models the slow 1100 mV 100 C corner only; hold is worst at the
      // fast corners. Quartus's own fit of fdtd2d (qfit-base sta.rpt) loses
      // 0.139-0.274 ns of worst hold slack per clock from slow 100 C to fast
      // -40 C (u_pll 0.256 -> 0.117, clk50 0.368 -> 0.168, TCK 0.440 ->
      // 0.166), so the slow-corner hold slack must be at least kHoldMargin
      // (T1, docs/timing.md 7).
      constexpr long kHoldMargin = 300;
      if (t.size() >= 7 && t[0] == "meta" && t[1] == "hold") {
        d11.checked++;
        long whs = std::stol(std::string(t[3]));
        long failing = std::stol(std::string(t[6]));
        long nend = std::stol(std::string(t[5]));
        std::string line = "clock " + std::string(t[2]) + ": worst hold slack " + std::string(t[3]) + " ps, " +
                           std::string(t[6]) + " failing hold endpoints";
        if (whs < 0 || failing > 0 || (nend > 0 && whs < kHoldMargin)) {
          if (failing == 0 && whs >= 0)
            line += " (below the " + std::to_string(kHoldMargin) + " ps margin for the fast corner)";
          if (in.allow_timing_fail)
            d11.notes.push_back(line + " (allowed by --allow-timing-fail)");
          else
            d11.errors.push_back(line);
        } else
          d11.notes.push_back(line);
      }
    }
    if (!d11.checked)
      d11.errors.push_back("the .sta has no summary line (no constrained clock)");
  }
  return R;
}

} // namespace qcv::flow
