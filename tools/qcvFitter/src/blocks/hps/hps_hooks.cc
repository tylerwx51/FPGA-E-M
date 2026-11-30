#include "blocks/hps/hps_hooks.h"
#include "asm/bitclass.h"
#include "blocks/hps/hps_map.h"
#include "blocks/hps/sha256.h"
#include "formats/common.h"
#include "util/text.h"

#include <algorithm>
#include <cstring>
#include <map>
#include <set>
#include <tuple>

namespace qcv {
namespace hps {

namespace {

std::string bit_name(const std::string &port, int bit) { return port + "[" + std::to_string(bit) + "]"; }

// Map entries by (block, port type, bindex, bit as unfit numbers it = max(0, pindex)).
using PKey = std::tuple<int, pos_t, int, int, int>;
PKey pkey(pnode_t p) {
  return PKey{int(CV::pn2bt(p)), CV::pn2p(p), int(CV::pn2pt(p)), int(CV::pn2bi(p)), std::max(0, int(CV::pn2pi(p)))};
}

// "CMD_DATA.b1" -> (CMD_DATA, 1); "RD_VALID.b3"; "S2F_CLK_R" -> (S2F_CLK_R, -1).
bool parse_label(const std::string &l, port_type_t &pt, int &bi) {
  auto d = l.find(".b");
  bi = -1;
  std::string name = l;
  if (d != std::string::npos) {
    name = l.substr(0, d);
    bi = std::stoi(l.substr(d + 2));
  }
  return port_type_from_name(name, pt);
}

} // namespace

// =====================================================================================
// unfit
// =====================================================================================

void unfit_hook(const CV &cv, LNetlist &NL, PackedNetlist &PK, PlaceFile &PL, BitsFile &BF, UnfitStats &st,
                const std::string &pin_file, const std::string &bits_ref, std::string &shell_text) {
  // Opaque blocks of the HPS.
  std::vector<std::string> hps_blocks;
  for (auto &b : PK.blocks) {
    const std::string *o = b.get("x.opaque");
    if (o && *o == "1" && b.type.rfind("HPS_", 0) == 0)
      hps_blocks.push_back(b.name);
  }
  if (hps_blocks.empty())
    return; // no HPS configured: blank state, nothing to do
  auto keep = [&](const std::string &why) { st.notes.push_back("HPS kept opaque: " + why); };

  // ---- the shell ----------------------------------------------------------------
  std::vector<std::string> errs;
  std::string pin_text = pin_file.empty() ? std::string() : read_file(pin_file);
  std::vector<ShellPin> pins = shell_pins(cv, pin_text, errs);
  Shell shell;
  if (errs.empty())
    shell = extract_shell(cv, pins, errs);
  if (!errs.empty()) {
    for (auto &e : errs)
      keep("shell: " + e);
    return;
  }
  shell.prov.push_back({"source", "- (decoded by qcvfitter unfit; the bitstream's path is not recorded)"});
  shell.prov.push_back({"qsys", "-"});
  if (!pin_file.empty())
    shell.prov.push_back({"pins", pin_file.substr(pin_file.rfind('/') + 1) + " sha256 " + sha256_hex(pin_text)});
  else
    shell.prov.push_back({"pins", "- (qcvFitter's built-in list of this device's HPS DDR3 balls)"});
  Membership M(cv, shell);

  // ---- the HPS blocks' settings ----------------------------------------------------
  const PortMap &PM = port_map();
  std::unordered_map<rnode_t, bool> invv;
  for (auto &i : cv.inv_get())
    invv[i.node] = i.value;
  std::map<PKey, std::vector<size_t>> in_of, out_of;
  for (size_t i = 0; i < PM.in.size(); i++)
    in_of[pkey(PM.in[i].pn)].push_back(i);
  for (size_t i = 0; i < PM.out.size(); i++)
    out_of[pkey(PM.out[i].pn)].push_back(i);
  std::map<PKey, const Tie *> tie_of;
  for (auto &t : PM.ties)
    tie_of[pkey(t.pn)] = &t;

  int clock_sel = PM.clock_sel_default;
  std::set<rnode_t> explained_inv; // inverters accounted for (map inputs, ties, shell)
  for (auto &name : hps_blocks) {
    auto bi = BF.blocks.find(name);
    if (bi == BF.blocks.end())
      continue;
    for (auto &m : bi->second.muxes) {
      if (name == "HPS_CLOCKS_" + std::to_string(CLOCKS_X) + "_" + std::to_string(CLOCKS_Y) && m.mux == CV::RIGHT_CLOCK_SEL &&
          m.midx == PM.h2f_reset_sel_idx) {
        clock_sel = m.ram.empty() ? 0 : m.ram[0];
        continue;
      }
      return keep(name + " setting " + CV::bmux_type_names[m.mux] + "[" + std::to_string(m.midx) +
                  "] is not modelled");
    }
    if (!bi->second.raw.empty())
      return keep(name + " has raw bits");
  }
  if (clock_sel != PM.clock_sel_default && clock_sel != PM.h2f_reset_sel)
    return keep("RIGHT_CLOCK_SEL[0] = " + std::to_string(clock_sel) + " (only 2, h2f_reset, is modelled)");

  // ---- the fabric side: nets on the HPS ports ----------------------------------------
  std::map<std::string, LNetlist::Cell *> cell_of;
  for (auto &c : NL.cells)
    cell_of[c.name] = &c;
  std::map<std::pair<std::string, int>, std::set<int32_t>> in_nets; // stub bit -> nets (routed pnodes)
  std::map<size_t, int32_t> in_routed;                               // map index -> net
  std::map<size_t, int32_t> out_net;                                  // map index -> net
  int32_t h2f_net = -1;
  for (auto &name : hps_blocks) {
    auto ci = cell_of.find(name);
    if (ci == cell_of.end())
      continue;
    std::string bt_name = name.substr(0, name.rfind('_', name.rfind('_') - 1));
    block_type_t bt;
    if (!block_type_from_name(bt_name, bt))
      return keep("block " + name + ": type " + bt_name);
    int x = std::stoi(name.substr(bt_name.size() + 1)), y = std::stoi(name.substr(name.rfind('_') + 1));
    pos_t pos = CV::xy2pos(x, y);
    for (auto &p : ci->second->ports) {
      port_type_t pt;
      int bidx;
      if (!parse_label(p.name, pt, bidx))
        return keep(name + ": port " + p.name);
      for (size_t b = 0; b < p.bits.size(); b++) {
        int32_t n = p.bits[b];
        if (n == LNetlist::CX)
          continue;
        PKey k{int(bt), pos, int(pt), bidx, int(b)};
        if (p.out) {
          if (bt == CV::HPS_CLOCKS && pt == CV::S2F_CLK_R && b == 0 && x == CLOCKS_P_X && y == CLOCKS_P_Y) {
            h2f_net = n;
            continue;
          }
          auto it = out_of.find(k);
          if (it == out_of.end())
            return keep(name + ": output " + p.name + "." + std::to_string(b) + " is not a soc_system port");
          for (size_t i : it->second)
            out_net[i] = n;
        } else {
          auto it = in_of.find(k);
          if (it == in_of.end())
            return keep(name + ": input " + p.name + "." + std::to_string(b) + " is driven but is not a soc_system port");
          for (size_t i : it->second)
            in_routed[i] = n;
        }
      }
    }
  }
  if (clock_sel == PM.h2f_reset_sel && h2f_net < 0)
    return keep("RIGHT_CLOCK_SEL[0] selects h2f_reset but S2F_CLK_R.0 is not used");
  if (clock_sel != PM.h2f_reset_sel && h2f_net >= 0)
    return keep("S2F_CLK_R.0 is used but RIGHT_CLOCK_SEL[0] does not select h2f_reset");

  // Inputs: routed (inverter 0) or a constant (unrouted; inverter set = 0).
  std::map<std::pair<std::string, int>, int32_t> in_value;
  for (size_t i = 0; i < PM.in.size(); i++) {
    const Conn &c = PM.in[i];
    rnode_t rn = cv.pnode_to_rnode(c.pn);
    auto iv = invv.find(rn);
    bool inv = iv != invv.end() && iv->second;
    explained_inv.insert(rn);
    int32_t v;
    auto r = in_routed.find(i);
    if (r != in_routed.end()) {
      if (inv)
        return keep(pn_text(c.pn) + " is routed and inverted");
      v = r->second;
    } else
      v = inv ? LNetlist::C0 : LNetlist::C1;
    auto key = std::make_pair(c.port, c.bit);
    auto e = in_value.find(key);
    if (e != in_value.end() && e->second != v)
      return keep(bit_name(c.port, c.bit) + " reaches its HPS ports with different signals");
    in_value[key] = v;
  }
  for (auto &t : PM.ties) {
    rnode_t rn = cv.pnode_to_rnode(t.pn);
    explained_inv.insert(rn);
    auto iv = invv.find(rn);
    bool inv = iv != invv.end() && iv->second;
    if (inv == t.value)
      return keep("tie " + pn_text(t.pn) + " = " + std::to_string(t.value) + " in the generated HDL, but the bitstream says " +
                  std::to_string(!inv));
    if (in_of.count(pkey(t.pn)))
      return keep("internal: tie on a mapped input");
  }
  // Any other non-default inverter on an HPS input is unexplained.
  for (auto &i : cv.inv_get()) {
    if (i.def || explained_inv.count(i.node))
      continue;
    pnode_t p = cv.rnode_to_pnode(i.node);
    if (p && is_hps_block(CV::pn2bt(p)))
      return keep("inverter on " + pn_text(p) + " is not explained by the port map");
    if (!p && clock_sel == PM.h2f_reset_sel && rnode_name(i.node) == "GOUT.51.80.45")
      continue; // the same CRAM bit as RIGHT_CLOCK_SEL[0] bit 0 (Mistral lists both)
  }

  // ---- the shell's blocks and pads: everything in them must be the shell's ------------
  std::set<std::string> drop; // pack objects (blocks) to drop
  for (auto &name : hps_blocks)
    drop.insert(name);
  std::map<std::string, const PackedBlock *> blk;
  for (auto &b : PK.blocks)
    blk[b.name] = &b;
  std::map<std::string, Site> site_of;
  for (auto &p : PL.objs)
    if (p.placed)
      site_of[p.obj] = p.site;
  for (auto &b : PK.blocks) {
    const std::string *o = b.get("x.opaque");
    if (!o || *o != "1" || drop.count(b.name))
      continue;
    auto si = site_of.find(b.name);
    if (si == site_of.end())
      continue;
    pos_t pos = CV::xy2pos(si->second.x, si->second.y);
    block_type_t bt = si->second.bt;
    bool is_shell_site = bt == CV::GPIO ? std::count(shell.gpio.begin(), shell.gpio.end(), pos) > 0
                                        : std::count(shell.whole.begin(), shell.whole.end(), std::make_pair(bt, pos)) > 0;
    if (!is_shell_site)
      continue;
    auto bi = BF.blocks.find(b.name);
    if (bi != BF.blocks.end()) {
      for (auto &m : bi->second.muxes)
        if (!M.bmux(bt, pos, m.midx))
          return keep(b.name + ": " + CV::bmux_type_names[m.mux] + " is not the shell's");
      for (auto &iv : bi->second.invs)
        if (!M.node(iv.first))
          return keep(b.name + ": inverter " + rnode_name(iv.first) + " is not the shell's");
      for (auto &r : bi->second.raw)
        if (!M.raw(r))
          return keep(b.name + ": a raw bit is not the shell's");
    }
    if (cell_of.count(b.name))
      return keep(b.name + ": has ports in use (fabric connections into the DDR periphery)");
    drop.insert(b.name);
  }
  // Pads of the shell pins.
  std::map<std::pair<pos_t, int>, const ShellPin *> pin_at;
  for (auto &p : shell.pins)
    pin_at[{CV::xy2pos(p.x, p.y), p.z}] = &p;
  std::map<std::string, int32_t> mem_net; // memory port bit -> top port net
  std::set<std::string> drop_cells;
  std::set<int32_t> vref_nets;
  size_t pads_dropped = 0;
  for (auto &b : PK.blocks) {
    if (b.type != "GPIO" || drop.count(b.name))
      continue;
    auto si = site_of.find(b.name);
    if (si == site_of.end())
      continue;
    auto pi = pin_at.find({CV::xy2pos(si->second.x, si->second.y), si->second.z});
    if (pi == pin_at.end())
      continue;
    for (auto &r : b.roles)
      if (r.first != "pad" && r.first.rfind("x.io.", 0) != 0 && r.first.rfind("x.dqs.", 0) != 0 &&
          r.first.rfind("x.inv.", 0) != 0)
        return keep("DDR pad " + b.name + ": key " + r.first);
    const std::string *pc = b.get("pad");
    auto ci = pc ? cell_of.find(*pc) : cell_of.end();
    if (ci == cell_of.end())
      return keep("DDR pad " + b.name + ": no pad cell");
    int32_t padnet = -1;
    for (auto &p : ci->second->ports) {
      if (p.name == "PAD")
        padnet = p.bits.empty() ? -1 : p.bits[0];
      else
        for (int32_t n : p.bits)
          if (n != LNetlist::CX && n != LNetlist::C0 && n != LNetlist::C1)
            return keep("DDR pad " + b.name + ": port " + p.name + " is connected to the fabric");
    }
    if (pi->second->port == "-")
      vref_nets.insert(padnet);
    else
      mem_net[pi->second->port] = padnet;
    drop.insert(b.name);
    drop_cells.insert(*pc);
    pads_dropped++;
  }

  // ---- commit ---------------------------------------------------------------------------
  for (auto &name : drop)
    if (cell_of.count(name))
      drop_cells.insert(name);
  // Top-level ports: DDR pins get the stub's direction; reference pins go.
  for (auto &tp : NL.ports) {
    for (int32_t &n : tp.bits)
      if (vref_nets.count(n))
        n = LNetlist::CX;
    for (auto &sp : stub_ports())
      if (sp.name.rfind("memory_", 0) == 0)
        for (int b = 0; b < sp.width; b++) {
          auto it = mem_net.find(bit_name(sp.name, b));
          if (it != mem_net.end() && std::count(tp.bits.begin(), tp.bits.end(), it->second))
            tp.dir = sp.dir;
        }
  }
  NL.ports.erase(std::remove_if(NL.ports.begin(), NL.ports.end(),
                                [](const LNetlist::TopPort &p) {
                                  return std::all_of(p.bits.begin(), p.bits.end(),
                                                     [](int32_t n) { return n == LNetlist::CX; });
                                }),
                 NL.ports.end());
  NL.cells.erase(std::remove_if(NL.cells.begin(), NL.cells.end(),
                                [&](const LNetlist::Cell &c) { return drop_cells.count(c.name) > 0; }),
                 NL.cells.end());
  // The soc_system cell.
  LNetlist::Cell sc;
  sc.name = "u_soc";
  sc.type = "soc_system";
  std::map<std::pair<std::string, int>, int32_t> outv;
  for (auto &e : out_net)
    outv[{PM.out[e.first].port, PM.out[e.first].bit}] = e.second;
  std::vector<LNetlist::Cell> nots;
  size_t routed_in = 0, tied_in = 0, used_out = 0;
  for (auto &sp : stub_ports()) {
    for (int b = 0; b < sp.width; b++) {
      int32_t n = LNetlist::CX;
      if (sp.name.rfind("memory_", 0) == 0) {
        auto it = mem_net.find(bit_name(sp.name, b));
        n = it != mem_net.end() ? it->second : NL.add_net("u_soc." + bit_name(sp.name, b));
      } else if (sp.dir == 0) {
        auto it = in_value.find({sp.name, b});
        n = it != in_value.end() ? it->second : LNetlist::C1; // reset_reset_n: not in the bitstream (tied 1 in both designs)
        (n == LNetlist::C0 || n == LNetlist::C1 ? tied_in : routed_in)++;
      } else if (sp.name == "h2f_reset_reset_n") {
        n = h2f_net >= 0 ? h2f_net : NL.add_net("u_soc.h2f_reset_reset_n");
        used_out += h2f_net >= 0;
      } else if (sp.name.size() > 12 && sp.name.compare(sp.name.size() - 11, 11, "waitrequest") == 0) {
        n = NL.add_net("u_soc." + sp.name);
        auto it = outv.find({sp.name, b});
        if (it != outv.end()) { // the routed net is cmd_ready = !waitrequest
          LNetlist::Cell nc;
          nc.name = "u_soc$" + sp.name + "$not";
          nc.type = "MISTRAL_NOT";
          nc.conn("A", n);
          nc.conn("Q", it->second, true);
          nots.push_back(nc);
          used_out++;
        }
      } else {
        auto it = outv.find({sp.name, b});
        if (it != outv.end())
          n = it->second, used_out++;
        else
          n = NL.add_net("u_soc." + bit_name(sp.name, b));
      }
      sc.conn(sp.name, n, sp.dir == 1, b);
    }
    if (sp.dir == 2)
      for (auto &p : sc.ports)
        if (p.name == sp.name)
          p.inout = true;
  }
  NL.cells.push_back(sc);
  PackedBlock nb;
  nb.name = "u_soc";
  nb.type = CV::block_type_names[CV::HPS_FPGA2SDRAM];
  nb.roles.push_back({"hps", "u_soc"});
  for (size_t i = 0; i < nots.size(); i++) {
    nb.roles.push_back({"not" + std::to_string(i), nots[i].name});
    NL.cells.push_back(nots[i]);
  }
  // Pack and place: drop the shell's objects, add the soc_system block.
  for (auto &name : drop) {
    auto bi = BF.blocks.find(name);
    if (bi != BF.blocks.end())
      BF.blocks.erase(bi);
  }
  size_t opaque_dropped = 0;
  for (auto &b : PK.blocks)
    if (drop.count(b.name)) {
      const std::string *o = b.get("x.opaque");
      if (o && *o == "1") {
        opaque_dropped++;
        auto it = st.opaque_kinds.find(b.type);
        if (it != st.opaque_kinds.end() && --it->second == 0)
          st.opaque_kinds.erase(it);
      }
    }
  PK.blocks.erase(std::remove_if(PK.blocks.begin(), PK.blocks.end(),
                                 [&](const PackedBlock &b) { return drop.count(b.name) > 0; }),
                  PK.blocks.end());
  PL.objs.erase(std::remove_if(PL.objs.begin(), PL.objs.end(),
                               [&](const Placement &p) { return drop.count(p.obj) > 0; }),
                PL.objs.end());
  PK.blocks.push_back(nb);
  Placement pl;
  pl.obj = "u_soc";
  pl.placed = true;
  pl.site = fixed_site();
  PL.objs.push_back(pl);
  st.opaque -= opaque_dropped;
  st.pads -= pads_dropped;
  st.decoded_kinds["soc_system"]++;
  // The inverter Mistral cannot place on a block port is RIGHT_CLOCK_SEL's bit.
  if (clock_sel == PM.h2f_reset_sel)
    st.problems.erase(std::remove(st.problems.begin(), st.problems.end(),
                                  std::string("inverter on GOUT.51.80.45 has no block port")),
                      st.problems.end());
  shell_text = write_shell(shell);
  std::string ref = bits_ref;
  if (ref.size() > 5 && ref.compare(ref.size() - 5, 5, ".bits") == 0)
    ref = ref.substr(0, ref.size() - 5);
  PK.header.meta.push_back({"shell", escape_name(ref + ".shell")});
  PK.header.meta.push_back({"shell-key", shell.key()});
  st.notes.push_back("soc_system u_soc: " + std::to_string(routed_in) + " input bits routed, " +
                     std::to_string(tied_in) + " tied, " + std::to_string(used_out) + " output bits used, h2f_reset " +
                     (h2f_net >= 0 ? "used" : "unused") + "; shell " + shell.key() + ": " +
                     std::to_string(shell.pins.size()) + " pins, " + std::to_string(shell.muxes.size()) + " settings, " +
                     std::to_string(shell.invs.size()) + " inverters, " + std::to_string(shell.raw.size()) +
                     " raw bits; " + std::to_string(opaque_dropped) + " opaque blocks and " +
                     std::to_string(pads_dropped) + " pads moved into it");
}

// =====================================================================================
// asm
// =====================================================================================

void asm_begin(AsmState &S, const Netlist &nl, const PackedNetlist &pk, const AsmOptions &opt,
               std::vector<std::string> &errors, std::vector<std::string> &warnings) {
  S = AsmState();
  for (uint32_t c = 0; c < nl.cells.size(); c++)
    if ((nl.cells[c].kind == CellKind::BLACKBOX || nl.cells[c].kind == CellKind::OTHER) &&
        is_soc_system_type(nl.type_name(nl.cells[c]))) {
      if (S.cell >= 0) {
        errors.push_back("two soc_system cells (" + nl.cells[size_t(S.cell)].name + ", " + nl.cells[c].name + ")");
        return;
      }
      S.cell = int32_t(c);
    }
  bool have_shell = !opt.shell_text.empty() || !opt.shell.empty();
  if (S.cell < 0) {
    if (have_shell)
      errors.push_back("--shell: the design has no soc_system; a design without the HPS gets the blank state "
                       "(Mistral's defaults, as Quartus writes them for such designs; docs/hps.md)");
    return;
  }
  if (!have_shell) {
    errors.push_back("the design instantiates soc_system (" + nl.cells[size_t(S.cell)].name +
                     "): give the HPS/DDR shell image with --shell (tools/qcvFitter/shell/, docs/hps.md)");
    return;
  }
  try {
    S.shell = opt.shell_text.empty() ? read_shell(opt.shell) : parse_shell(opt.shell_text, "shell");
  } catch (const std::exception &e) {
    errors.push_back(std::string("--shell: ") + e.what());
    return;
  }
  // Does the shell belong to this design?
  std::string key = S.shell.key(), pack_key;
  for (auto &m : pk.header.meta)
    if (m.first == "shell-key")
      pack_key = m.second;
  bool bound = false;
  if (!pack_key.empty()) {
    if (pack_key != key) {
      errors.push_back("--shell: its key " + key + " differs from the shell these stage files were decoded with (" +
                       pack_key + "): a different .qsys, pin set or HPS configuration");
      return;
    }
    bound = true;
  }
  std::string qsys = opt.qsys;
  if (qsys.empty() && opt.qsf) // the .qsf names soc_system/synthesis/soc_system.qip; the .qsys sits beside that directory
    for (auto &g : opt.qsf->globals)
      if (g.name == "QIP_FILE" && g.value.find("/synthesis/") != std::string::npos) {
        std::string dir = opt.qsf->file.substr(0, opt.qsf->file.rfind('/') + 1);
        std::string top = g.value.substr(0, g.value.find('/'));
        qsys = dir + top + ".qsys";
      }
  if (!qsys.empty()) {
    std::string have = sha256_file(qsys), want = S.shell.prov_sha("qsys");
    if (have.empty())
      errors.push_back("--qsys: cannot read " + qsys);
    else if (want.empty())
      warnings.push_back("the shell records no .qsys sha256; " + qsys + " not checked");
    else if (have != want) {
      errors.push_back("--shell: recorded from a .qsys with sha256 " + want + ", but " + qsys + " has " + have);
      return;
    } else
      bound = true;
  }
  if (!bound) {
    errors.push_back("--shell: cannot check that the shell belongs to this design: pass --qsys <soc_system.qsys> "
                     "(or --qsf naming its .qip)");
    return;
  }
  // DDR pins: each memory port bit of the cell reaches a top-level port; with a
  // .qsf, its location (if any) is the shell's ball.
  for (auto &p : S.shell.pins) {
    if (p.port == "-")
      continue;
    auto [base, bit] = split_bit_name(p.port);
    int32_t n = nl.pin_net(uint32_t(S.cell), base, bit < 0 ? 0 : bit);
    if (n < NET_FIRST_REAL) {
      errors.push_back("soc_system " + p.port + " is not connected (the shell drives pin " + p.ball + ")");
      continue;
    }
    // The top-level port: on the net itself (unfit's netlists), or behind the
    // MISTRAL_IB/OB/IO pad cell Yosys puts in front of it (F2c).
    std::vector<int32_t> cands{n};
    for (uint32_t c = 0; c < nl.cells.size(); c++) {
      CellKind k = nl.cells[c].kind;
      if (k != CellKind::IB && k != CellKind::OB && k != CellKind::IO)
        continue;
      bool on = false;
      for (uint32_t i = nl.cells[c].pin_begin; i < nl.cells[c].pin_end; i++)
        on |= nl.port_names[nl.pins[i].port] != "PAD" && nl.pins[i].net == n;
      if (on && nl.pin_net(c, "PAD") >= NET_FIRST_REAL)
        cands.push_back(nl.pin_net(c, "PAD"));
    }
    std::string top;
    for (auto &tp : nl.ports)
      for (size_t b = 0; b < tp.nets.size(); b++)
        for (int32_t cn : cands)
          if (tp.nets[b] == cn)
            top = tp.nets.size() > 1 ? tp.name + "[" + std::to_string(b) + "]" : tp.name;
    if (top.empty()) {
      errors.push_back("soc_system " + p.port + " does not reach a top-level port (the shell's pin " + p.ball + ")");
      continue;
    }
    if (opt.qsf) {
      std::string loc = opt.qsf->location(top);
      if (!loc.empty() && loc != "PIN_" + p.ball)
        errors.push_back(".qsf puts " + top + " on " + loc + ", the shell has " + p.port + " on " + p.ball);
    }
  }
  S.active = true;
}

void asm_defaults(CV &cv, const AsmState &S) {
  if (S.active)
    apply_shell_oram(cv, S.shell);
}

void asm_block(CV &cv, const AsmState &S, const Netlist &nl, const PackedBlock &B, const Site &s,
               const std::unordered_map<pnode_t, int32_t> &pin_net, const std::unordered_map<pnode_t, int32_t> &root_net,
               std::vector<std::string> &errors) {
  const std::string *cn = B.get("hps");
  int32_t cell = cn ? nl.find_cell(*cn) : -1;
  if (cell < 0 || cell != S.cell) {
    errors.push_back("block " + B.name + ": role hps does not name the soc_system cell");
    return;
  }
  if (s != fixed_site()) {
    errors.push_back("block " + B.name + ": placed on " + site_name(s) + ", the soc_system block's only site is " +
                     site_name(fixed_site()));
    return;
  }
  const PortMap &PM = port_map();
  auto err = [&](const std::string &m) { errors.push_back("soc_system " + m); };
  auto port_net = [&](const std::string &port, int bit) {
    int32_t n = nl.pin_net(uint32_t(cell), port, bit);
    return n == NET_CONSTX || n == NET_CONSTZ ? -2 : n;
  };
  // Inputs.
  for (auto &c : PM.in) {
    int32_t n = port_net(c.port, c.bit);
    rnode_t rn = cv.pnode_to_rnode(c.pn);
    auto it = pin_net.find(c.pn);
    if (n == -1 || n == -2) {
      err(bit_name(c.port, c.bit) + " is unconnected or x (tie it to a constant)");
      continue;
    }
    if (n == NET_CONST0 || n == NET_CONST1) {
      if (it != pin_net.end())
        err(bit_name(c.port, c.bit) + " is constant but " + pn_text(c.pn) + " is routed");
      if (!cv.inv_set(rn, n == NET_CONST0))
        err("no inverter on " + pn_text(c.pn));
      continue;
    }
    if (it == pin_net.end() || it->second != n) {
      err(bit_name(c.port, c.bit) + " (" + nl.nets[size_t(n)].name + ") is not routed to " + pn_text(c.pn) +
          " (routing node " + rnode_name(rn) + ")");
      continue;
    }
    cv.inv_set(rn, false);
  }
  for (auto &t : PM.ties) {
    if (t.shell)
      continue;
    rnode_t rn = cv.pnode_to_rnode(t.pn);
    if (pin_net.count(t.pn))
      err(pn_text(t.pn) + " is tied to " + std::to_string(t.value) + " by the generated HDL but is routed");
    if (!rn || !cv.inv_set(rn, !t.value))
      err("no inverter on " + pn_text(t.pn));
  }
  // Outputs.
  for (auto &c : PM.out) {
    int32_t n = port_net(c.port, c.bit);
    auto it = root_net.find(c.pn);
    if (it == root_net.end() || n < NET_FIRST_REAL)
      continue;
    if (!c.inv) {
      if (it->second != n)
        err(bit_name(c.port, c.bit) + ": " + pn_text(c.pn) + " carries " + nl.nets[size_t(it->second)].name);
      continue;
    }
    // waitrequest = !cmd_ready: the routed net must be NOT(waitrequest).
    if (it->second == n) {
      err(bit_name(c.port, c.bit) + " is routed from " + pn_text(c.pn) +
          ", which carries its complement (cmd_ready); the LUTs reading it must take the inversion "
          "(a MISTRAL_NOT between them, as unfit writes it)");
      continue;
    }
    const Net &N = nl.nets[size_t(it->second)];
    bool ok = false;
    if (N.dkind == DriverKind::CELL) {
      uint32_t d = nl.pins[size_t(N.driver)].cell;
      ok = nl.cells[d].kind == CellKind::NOT && nl.pin_net(d, "A") == n;
    }
    if (!ok)
      err(bit_name(c.port, c.bit) + ": " + pn_text(c.pn) + " carries " + N.name + ", not NOT(" + nl.nets[size_t(n)].name +
          ")");
  }
  // h2f_reset: dedicated from HPS_CLOCKS(56,79).S2F_CLK_R.0 to a clock mux PLLIN.0.
  int32_t hn = port_net("h2f_reset_reset_n", 0);
  bool used = false;
  if (hn >= NET_FIRST_REAL) {
    std::set<pnode_t> dests;
    for (pnode_t d : cv.p2p_from(PM.h2f_reset_src))
      dests.insert(d);
    for (auto &e : pin_net)
      if (e.second == hn) {
        if (dests.count(e.first))
          used = true;
        else
          err("h2f_reset_reset_n reaches " + pn_text(e.first) + "; it leaves the HPS only through " +
              pn_text(PM.h2f_reset_src) + " into a clock mux (CMUXHG/CMUXHR(89,35) PLLIN.0)");
      }
  }
  if (used && !cv.bmux_r_set(CV::HPS_CLOCKS, CV::xy2pos(CLOCKS_X, CLOCKS_Y), CV::RIGHT_CLOCK_SEL, PM.h2f_reset_sel_idx,
                             uint64_t(PM.h2f_reset_sel)))
    err("cannot set HPS_CLOCKS RIGHT_CLOCK_SEL");
}

void asm_end(CV &cv, const AsmState &S, std::vector<std::string> &errors) {
  if (!S.active)
    return;
  auto touched = shell_touched(cv, S.shell);
  for (size_t i = 0; i < touched.size() && i < 50; i++)
    errors.push_back("the design configures a shell-owned setting: " + touched[i]);
  if (touched.size() > 50)
    errors.push_back(std::to_string(touched.size() - 50) + " more shell-owned settings configured by the design");
  apply_shell(cv, S.shell, errors);
}

// =====================================================================================
// prepack
// =====================================================================================

PackedBlock prepack_block(const std::string &cell) {
  PackedBlock b;
  b.name = cell;
  b.type = CV::block_type_names[CV::HPS_FPGA2SDRAM];
  b.roles = {{"hps", cell}};
  return b;
}

} // namespace hps
} // namespace qcv
