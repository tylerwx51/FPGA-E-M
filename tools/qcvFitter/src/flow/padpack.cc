#include "flow/padpack.h"

#include "constraints/constraints.h"

#include <algorithm>
#include <set>

namespace qcv::flow {

const KeyValues &oreg_pad_keys() {
  // unfit of base.rbf (Quartus, FAST_OUTPUT_REGISTER ON), the 27 HDMI pins.
  static const KeyValues k = {{"x.dqs.OEREG_HR_CLK_EN", "1"},
                              {"x.dqs.OUTREG_OUTPUT_SEL", "SEL_SDR"},
                              {"x.dqs.RBOE_LVL_FR_CLK_EN", "1"},
                              {"x.dqs.RB_T9_SEL_EREG_CFF_DELAY", "default"},
                              {"x.complex", "1"}};
  return k;
}

const KeyValues &open_drain_pad_keys() {
  // unfit of base.rbf, HDMI_I2C_SCL and HDMI_I2C_SDA.
  static const KeyValues k = {
      {"x.inv.DATAOUT.0", "1"}, {"x.io.IOCSR_STD", "default"}, {"x.io.USE_OPEN_DRAIN", "1"}};
  return k;
}

std::string implicit_buf_net(const PackedBlock &B) {
  const std::string *n = B.get("x.net");
  return n ? *n : std::string();
}

PadPack prepack_pads(const Netlist &nl, const Qsf *qsf) {
  PadPack R;
  auto sinks_of = [&](int32_t net) {
    std::vector<uint32_t> v;
    if (net >= NET_FIRST_REAL)
      for (uint32_t s = nl.nets[size_t(net)].sink_begin; s < nl.nets[size_t(net)].sink_end; s++)
        v.push_back(nl.sinks[s]);
    return v;
  };
  auto driver = [&](int32_t net) -> int32_t {
    if (net < NET_FIRST_REAL || nl.nets[size_t(net)].dkind != DriverKind::CELL)
      return -1;
    return int32_t(nl.pins[size_t(nl.nets[size_t(net)].driver)].cell);
  };
  auto port_of = [&](uint32_t pad) -> std::string {
    int32_t n = nl.pin_net(pad, "PAD");
    return n >= 0 ? nl.nets[size_t(n)].name : std::string();
  };
  std::set<uint32_t> taken;

  for (uint32_t c = 0; c < nl.cells.size(); c++) {
    const Cell &C = nl.cells[c];
    // ---- output registers --------------------------------------------------
    if (C.kind == CellKind::OB && qsf) {
      std::string port = port_of(c);
      auto as = qsf->assignments(port);
      auto it = as.find("FAST_OUTPUT_REGISTER");
      if (it == as.end() || (it->second != "ON" && it->second != "on"))
        continue;
      int32_t i = nl.pin_net(c, "I");
      int32_t ff = driver(i);
      auto refuse = [&](const std::string &why) {
        R.notes.push_back("pad " + port + ": FAST_OUTPUT_REGISTER not packed: " + why);
      };
      if (ff < 0 || nl.cells[size_t(ff)].kind != CellKind::FF) {
        refuse("not driven by a register");
        continue;
      }
      uint32_t f = uint32_t(ff);
      if (sinks_of(i).size() != 1) {
        refuse("the register has other sinks");
        continue;
      }
      if (nl.pin_net(f, "ENA") != NET_CONST1 || nl.pin_net(f, "ACLR") != NET_CONST1 ||
          nl.pin_net(f, "SCLR") != NET_CONST0 || nl.pin_net(f, "SLOAD") != NET_CONST0) {
        refuse("the register has an enable, clear or load");
        continue;
      }
      int32_t d = nl.pin_net(f, "DATAIN"), clk = nl.pin_net(f, "CLK");
      if (d < NET_FIRST_REAL || clk < NET_FIRST_REAL) {
        refuse("constant data or clock");
        continue;
      }
      int32_t dn = driver(d);
      if (dn >= 0 && nl.cells[size_t(dn)].kind == CellKind::NOT) {
        refuse("its data comes through an inverter"); // prepack would fold it into a sink that is no ALM
        continue;
      }
      int32_t dd = driver(clk);
      if (dd < 0 || nl.cells[size_t(dd)].kind != CellKind::CLKBUF) {
        refuse("its clock is not on a clock buffer");
        continue;
      }
      if (taken.count(f))
        continue;
      taken.insert(f);
      KeyValues &kv = R.pad_roles[c];
      kv.push_back({"ff.out", nl.cells[f].name});
      for (auto &k : oreg_pad_keys())
        kv.push_back(k);
      continue;
    }
    // ---- tristate in front of a bidirectional pad: open drain ----------------
    if (C.kind == CellKind::IO) {
      int32_t i = nl.pin_net(c, "I"), oe = nl.pin_net(c, "OE");
      int32_t t = driver(i);
      if (t < 0 || nl.type_name(nl.cells[size_t(t)]) != "$_TBUF_")
        continue; // a plain bidirectional pad: physmap decides
      std::string port = port_of(c);
      uint32_t tb = uint32_t(t);
      int32_t a = nl.pin_net(tb, "A"), e = nl.pin_net(tb, "E");
      // The tristate's output net is the pin itself: Yosys connects the
      // design's reads of the pin (sda_s <= HDMI_I2C_SDA) to it, so those
      // sinks read the pad's input buffer (physmap roots the net at the pad's
      // DATAIN). The pad's own O must then be unused.
      int32_t o = nl.pin_net(c, "O");
      bool o_used = o >= NET_FIRST_REAL && !sinks_of(o).empty();
      size_t other_readers = sinks_of(i).size() - 1;
      if (a != NET_CONST0 || oe != NET_CONST1 || e < NET_FIRST_REAL || (o_used && other_readers)) {
        R.errors.push_back("pad " + port + ": a tristate driver other than 'enable ? 0 : z' (open drain) is not "
                           "supported");
        continue;
      }
      taken.insert(tb);
      KeyValues &kv = R.pad_roles[c];
      kv.push_back({"tbuf", nl.cells[tb].name});
      for (auto &k : open_drain_pad_keys())
        kv.push_back(k);
    }
  }
  // Every other $_TBUF_ is refused (the pad check above names the pads).
  for (uint32_t c = 0; c < nl.cells.size(); c++)
    if (nl.type_name(nl.cells[c]) == "$_TBUF_" && !taken.count(c)) {
      bool named = false;
      int32_t y = nl.pin_net(c, "Y");
      for (uint32_t s : sinks_of(y))
        named |= nl.cells[nl.pins[s].cell].kind == CellKind::IO;
      if (!named)
        R.errors.push_back("tristate driver " + nl.cells[c].name + " does not drive a pad (not supported)");
    }

  // ---- PLL outputs without a clock buffer --------------------------------------
  for (uint32_t c = 0; c < nl.cells.size(); c++) {
    const Cell &C = nl.cells[c];
    if (nl.type_name(C).find("altera_pll") == std::string::npos)
      continue;
    for (uint32_t p = C.pin_begin; p < C.pin_end; p++) {
      const Pin &P = nl.pins[p];
      if (nl.port_names[P.port] != "outclk" || P.net < NET_FIRST_REAL)
        continue;
      auto s = sinks_of(P.net);
      if (s.empty())
        continue;
      size_t bufs = 0;
      for (uint32_t k : s)
        bufs += nl.cells[nl.pins[k].cell].kind == CellKind::CLKBUF;
      if (bufs == s.size())
        continue;
      const std::string &net = nl.nets[size_t(P.net)].name;
      if (bufs) {
        R.errors.push_back("PLL output " + net + " feeds clock buffers and other logic directly (not supported)");
        continue;
      }
      PackedBlock B;
      B.name = net + "$gbuf";
      B.type = "CMUXHG";
      B.roles = {{"x.net", net}};
      R.blocks.push_back(B);
      R.notes.push_back("PLL output " + net + ": global clock buffer without a cell (" + std::to_string(s.size()) +
                        " sinks)");
    }
  }
  R.taken.assign(taken.begin(), taken.end());
  return R;
}

} // namespace qcv::flow
