// drc rules for blocks (work package F2a, docs/flow.md 4 and 8): D12, D13, D14.
// They read the bitstream through decoders that are independent of the
// encoder's input (unfit, pll::decode, the routing trees), and compare with
// the netlist where one is given.
#include "flow/drc_gate.h"

#include "asm/periph.h"
#include "asm/unfit.h"
#include "blocks/dsp/dsp.h"
#include "blocks/hps/hps_map.h"
#include "blocks/pll/pll.h"
#include "blocks/pll/pll_place.h"
#include "device/device.h"
#include "netlist/netlist.h"
#include "physnet.h"
#include "util/text.h"

#include <cmath>
#include <map>
#include <set>

namespace qcv::flow {

namespace {

size_t count_type(const std::string &json, const std::string &type) {
  size_t n = 0;
  std::string pat = "\"type\": \"" + type + "\"";
  for (size_t p = json.find(pat); p != std::string::npos; p = json.find(pat, p + 1))
    n++;
  return n;
}

std::map<std::string, std::string> cell_params(const Netlist &nl, uint32_t cell) {
  std::map<std::string, std::string> p;
  const Cell &c = nl.cells[cell];
  for (uint32_t i = c.param_begin; i < c.param_end; i++)
    p[nl.param_names[nl.params[i].key]] = nl.params[i].value;
  return p;
}

bool is_cmux(block_type_t bt) {
  return bt == CV::CMUXHG || bt == CV::CMUXVG || bt == CV::CMUXCR || bt == CV::CMUXHR || bt == CV::CMUXVR;
}

} // namespace

void drc_blocks(Device &dev, const DrcInput &in, std::vector<DrcRule> &R) {
  auto rule = [&](const char *id, const char *title) -> DrcRule & {
    DrcRule r;
    r.id = id;
    r.title = title;
    R.push_back(r);
    return R.back();
  };
  CV &cv = dev.cv();
  Periph PH(cv);
  DrcRule &d12 = rule("D12", "every M10K, DSP, FPLL, JTAG block and memory LAB decodes into cells, as many as the "
                             "netlist has");
  DrcRule &d13 = rule("D13", "every block clock input (LAB, M10K, DSP global, I/O register, PLL feedback) is on a "
                             "global clock network");
  DrcRule &d14 = rule("D14", "every FPLL setting is computed, fitted or copied (docs/pll.md), the PLL implements the "
                             "netlist's request, every counter a clock mux takes is enabled");

  // ---- D12 ------------------------------------------------------------------
  {
    d12.ran = true;
    UnfitOptions uo;
    uo.verify = false;
    UnfitResult u;
    BitsFile bf;
    try {
      u = unfit(cv, uo);
      bf = parse_bits(u.bits, "unfit");
    } catch (const std::exception &e) {
      d12.errors.push_back(std::string("the blocks cannot be decoded: ") + e.what());
      u = UnfitResult();
    }
    static const char *const kinds[] = {"M10K", "DSP", "FPLL", "CTRL", "MLAB"}; // MLAB: memory LABs (F2c)
    for (const auto &b : u.pack.blocks) {
      if (!b.get("x.opaque"))
        continue;
      bool watched = false;
      for (const char *k : kinds)
        watched |= b.type == k;
      if (!watched)
        continue;
      d12.checked++;
      // FPLL(0,73) with only the aux bandgap bit Quartus sets with any fabric
      // PLL (docs/pll.md 6) is not a PLL in use.
      auto bi = bf.blocks.find(b.name);
      if (b.type == "FPLL" && bi != bf.blocks.end() && bi->second.muxes.size() == 1 && bi->second.invs.empty() &&
          std::string(CV::bmux_type_names[bi->second.muxes[0].mux]) == "PL_AUX_BG_POWERDOWN")
        continue;
      std::string why;
      for (const auto &n : u.stats.notes)
        if (n.find(b.name) != std::string::npos || n.find(b.name.substr(0, b.name.find('_'))) == 0)
          why = n;
      d12.errors.push_back(b.type + " block " + b.name + " does not decode into cells" + (why.empty() ? "" : ": " + why));
    }
    for (const auto &k : u.stats.decoded_kinds)
      d12.checked += k.second;
    if (!d12.errors.empty() && u.json.empty())
      ; // decoding failed: nothing to count
    else if (!in.netlist)
      d12.notes.push_back("no netlist: block counts not compared");
    else {
      const Netlist &nl = *in.netlist;
      size_t m10k = 0, mul = 0, pll = 0, jtag = 0, mlab = 0;
      for (const auto &c : nl.cells) {
        const std::string &t = nl.type_name(c);
        m10k += c.kind == CellKind::M10K || t == "QCV_M10K";
        mul += c.kind == CellKind::MUL9X9 || c.kind == CellKind::MUL18X18 || c.kind == CellKind::MUL27X27;
        pll += t.find("altera_pll") != std::string::npos;
        jtag += t == "cyclonev_jtag";
        mlab += c.kind == CellKind::MLAB;
      }
      size_t dm10k = count_type(u.json, "MISTRAL_M10K") + count_type(u.json, "QCV_M10K");
      size_t dmul = count_type(u.json, "MISTRAL_MUL9X9") + count_type(u.json, "MISTRAL_MUL18X18") +
                    count_type(u.json, "MISTRAL_MUL27X27");
      size_t dpll = count_type(u.json, "altera_pll"), djtag = count_type(u.json, "cyclonev_jtag");
      auto cmp = [&](const char *what, size_t a, size_t b) {
        d12.notes.push_back(std::string(what) + ": netlist " + std::to_string(a) + ", decoded " + std::to_string(b));
        if (a != b)
          d12.errors.push_back(std::string(what) + ": the netlist has " + std::to_string(a) + ", the bitstream " +
                               std::to_string(b));
      };
      cmp("M10K blocks", m10k, dm10k);
      cmp("multipliers", mul, dmul);
      cmp("PLLs", pll, dpll);
      cmp("JTAG blocks", jtag, djtag);
      cmp("MLAB memory bits", mlab, count_type(u.json, "MISTRAL_MLAB")); // F2c
    }
  }

  // ---- D13 ------------------------------------------------------------------
  qfit::PhysNetlist pn;
  pn.extract(cv);
  {
    d13.ran = true;
    for (const auto &n : pn.nets) {
      pnode_t drv = n.driver_port ? n.driver_port : dsp::rnode_to_pnode(cv, n.driver);
      bool global = drv && is_cmux(CV::pn2bt(drv)) && CV::pn2pt(drv) == CV::CLKOUT;
      bool feedback = drv && is_cmux(CV::pn2bt(drv)) && CV::pn2pt(drv) == CV::CLKFBOUT;
      for (size_t i = 0; i < n.sinks.size(); i++) {
        pnode_t sp = i < n.sink_ports.size() && n.sink_ports[i] ? n.sink_ports[i] : dsp::rnode_to_pnode(cv, n.sinks[i]);
        if (!sp)
          continue;
        block_type_t bt = CV::pn2bt(sp);
        port_type_t pt = CV::pn2pt(sp);
        int pi = CV::pn2pi(sp);
        std::string what;
        bool need_fb = false;
        if ((bt == CV::LAB || bt == CV::MLAB) && pt == CV::CLKIN)
          what = "LAB clock";
        else if (bt == CV::M10K && pt == CV::CLKIN) {
          what = "M10K clock";
          if (pi > 1) {
            d13.checked++;
            d13.errors.push_back(CV::pn2s(sp) + ": an M10K clock from local routing (the encoder supports CLKIN.0/1)");
            continue;
          }
        } else if (bt == CV::DSP && pt == CV::CLKIN && pi <= 2)
          what = "DSP global clock";
        else if (bt == CV::GPIO && pt == CV::CLKOUT)
          what = "I/O register clock";
        else if (bt == CV::FPLL && (pt == CV::FBCLK_IN_L0 || pt == CV::FBCLK_IN_R0)) {
          what = "PLL feedback";
          need_fb = true;
        } else
          continue;
        d13.checked++;
        if (need_fb ? !feedback : !global)
          d13.errors.push_back(CV::pn2s(sp) + " (" + what + ") is fed from " +
                               (drv ? CV::pn2s(drv) : rnode_name(n.driver)) + ", not a " +
                               (need_fb ? "clock mux feedback output" : "global clock mux output"));
      }
    }
  }

  // ---- D14 ------------------------------------------------------------------
  {
    d14.ran = true;
    std::vector<pll::Request> wanted;
    if (in.netlist)
      for (uint32_t c = 0; c < in.netlist->cells.size(); c++)
        if (in.netlist->type_name(in.netlist->cells[c]).find("altera_pll") != std::string::npos) {
          pll::Request rq;
          std::string e = pll::parse_request(cell_params(*in.netlist, c), rq);
          if (!e.empty())
            d14.errors.push_back("netlist PLL " + in.netlist->cells[c].name + ": " + e);
          else
            wanted.push_back(rq);
        }
    std::map<pos_t, pll::Config> used;
    for (pos_t pos : pll::sites(cv)) {
      // Only FPLLs with settings beyond the aux bit.
      bool any = false;
      for (const auto &s : cv.bmux_get())
        if (s.btype == CV::FPLL && s.pos == pos && std::string(CV::bmux_type_names[s.mux]) != "PL_AUX_BG_POWERDOWN" &&
            !s.def)
          any = true;
      if (!any)
        continue;
      d14.checked++;
      double fref = wanted.empty() ? 50.0 : wanted[0].fref;
      pll::Config cfg;
      std::string why;
      std::string where = "FPLL(" + std::to_string(CV::pos2x(pos)) + "," + std::to_string(CV::pos2y(pos)) + ")";
      bool dec = false;
      try {
        dec = pll::decode(cv, pos, fref, cfg, why);
      } catch (const std::exception &e) {
        why = e.what();
      }
      if (!dec) {
        d14.errors.push_back(where + ": a setting outside the model: " + why);
        continue;
      }
      std::map<std::string, size_t> prov;
      for (const auto &s : pll::settings(cfg)) {
        d14.checked++;
        const char *p = pll::provenance(s.mux);
        if (!p)
          d14.errors.push_back(where + ": setting " + s.mux + " has no provenance in docs/pll.md");
        else
          prov[p]++;
      }
      std::string pt;
      for (auto &e : prov)
        pt += " " + e.first + " " + std::to_string(e.second);
      d14.notes.push_back(where + ": " + pll::describe(cfg) + ";" + pt);
      pll::Request got = pll::to_request(cfg);
      bool match = false;
      for (const auto &w : wanted) {
        if (w.out.size() != got.out.size())
          continue;
        bool ok = true;
        for (size_t i = 0; i < w.out.size(); i++)
          ok &= std::fabs(w.out[i].freq - got.out[i].freq) <= pll::FREQ_TOL &&
                std::fabs(w.out[i].phase - got.out[i].phase) <= pll::PHASE_TOL && w.out[i].duty == got.out[i].duty;
        match |= ok;
      }
      if (in.netlist && !match)
        d14.errors.push_back(where + ": implements no altera_pll request of the netlist (" + pll::describe(cfg) + ")");
      used[pos] = cfg;
    }
    if (in.netlist && used.size() != wanted.size())
      d14.errors.push_back(std::to_string(wanted.size()) + " PLLs in the netlist, " + std::to_string(used.size()) +
                           " configured FPLLs");
    // Every clock mux output in use that selects a PLL counter: that counter is enabled.
    for (block_type_t bt : {CV::CMUXHG, CV::CMUXVG})
      for (pos_t pos : dev.tiles(bt))
        for (int k = 0; k < Periph::cmux_outputs(bt); k++) {
          rnode_t out = cv.pnode_to_rnode(CV::pnode(bt, pos, CV::CLKOUT, int8_t(k), -1));
          if (!out || !pn.wire_net.count(out))
            continue;
          CV::bmux_setting_t st;
          if (!cv.bmux_get(bt, pos, CV::INPUT_SEL, k, st))
            continue;
          uint64_t v = 0;
          for (size_t i = 0; i < st.r.size() && i < 8; i++)
            v |= uint64_t(st.r[i]) << (8 * i);
          if (st.type != CV::MT_RAM)
            v = st.s;
          int kind, n;
          if (!Periph::cmux_entry(bt, k, int(v), kind, n) || kind != CV::CMUX_PLLIN)
            continue;
          d14.checked++;
          pnode_t src = PH.p2p_source(CV::pnode(bt, pos, CV::PLLIN, -1, int16_t(n)));
          if (src && src == hps::port_map().h2f_reset_src)
            continue; // F2c: h2f_reset from the HPS, not a PLL counter (D16 checks it)
          std::string w = std::string(CV::block_type_names[bt]) + "(" + std::to_string(CV::pos2x(pos)) + "," +
                          std::to_string(CV::pos2y(pos)) + ") output " + std::to_string(k);
          auto u = src ? used.find(CV::pn2p(src)) : used.end();
          bool on = false;
          if (u != used.end())
            for (const auto &o : u->second.out)
              on |= o.c == int(CV::pn2pi(src));
          if (!on)
            d14.errors.push_back(w + " takes PLLIN." + std::to_string(n) + " (" + (src ? CV::pn2s(src) : "nothing") +
                                 "), a counter that is not enabled");
        }
  }
}

} // namespace qcv::flow
