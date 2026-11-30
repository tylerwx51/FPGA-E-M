// M10K hooks for unfit, asm and placement (docs/m10k.md section 6).
#include "asm/lnetlist.h"
#include "blocks/m10k/m10k.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "netlist/netlist.h"

namespace qcv {
namespace m10k {

bool unfit_block(const CV &cv, pos_t pos, const std::string &name, const std::vector<std::pair<rnode_t, bool>> &invs,
                 const std::vector<std::pair<pnode_t, int32_t>> &ins, const std::vector<std::pair<pnode_t, int32_t>> &outs,
                 LNetlist &nl, PackedNetlist &pk, PlaceFile &pl, std::string &why) {
  std::set<Port> inv;
  for (auto &i : invs) {
    pnode_t p = cv.rnode_to_pnode(i.first);
    if (!i.second || !p || CV::pn2bi(p) != -1) {
      why = "inverter on " + rnode_name(i.first) + " not modelled";
      return false;
    }
    inv.insert(Port{CV::pn2pt(p), CV::pn2pi(p)});
  }
  std::map<Port, int32_t> in, out;
  for (int k = 0; k < 2; k++)
    for (auto &e : k ? outs : ins) {
      if (CV::pn2bi(e.first) != -1) {
        why = "port " + CV::pn2s(e.first) + " is not block-wide";
        return false;
      }
      Port p{CV::pn2pt(e.first), CV::pn2pi(e.first)};
      auto &m = k ? out : in;
      auto it = m.find(p);
      if (it != m.end() && it->second != e.second) {
        why = "port " + port_text(p) + " on two nets";
        return false;
      }
      m[p] = e.second;
    }
  Settings s = read_settings(cv, pos);
  s.inv = inv;
  Cell c;
  PinChoice pc;
  if (!decode(s, in, out, c, pc, why))
    return false;
  add_to_lnetlist(c, name, nl);
  PackedBlock B;
  B.name = name;
  B.type = "M10K";
  B.roles.push_back({"ram", name});
  pk.blocks.push_back(B);
  Placement p;
  p.obj = name;
  p.placed = true;
  p.site = Site{CV::M10K, int(CV::pos2x(pos)), int(CV::pos2y(pos)), 0};
  pl.objs.push_back(p);
  return true;
}

void asm_block(CV &cv, const Netlist &nl, const PackedBlock &B, const Site &s,
               const std::unordered_map<pnode_t, int32_t> &pin_net, const std::unordered_map<pnode_t, int32_t> &root_net,
               std::vector<std::string> &errors, std::vector<std::string> &warnings) {
  const std::string *rc = B.get("ram");
  int32_t ci = rc ? nl.find_cell(*rc) : -1;
  if (ci < 0) {
    errors.push_back("M10K " + B.name + ": no ram cell");
    return;
  }
  std::string where = "M10K " + B.name + " (" + site_name(s) + ")";
  Cell c;
  std::string err;
  if (!cell_from_netlist(nl, uint32_t(ci), c, err)) {
    errors.push_back(where + ": " + err);
    return;
  }
  pos_t pos = CV::xy2pos(s.x, s.y);
  auto pn = [&](const Port &p) { return CV::pnode(CV::M10K, pos, p.pt, -1, p.pi); };
  auto pin_of = [&](const Port &p) -> int32_t {
    auto it = pin_net.find(pn(p));
    return it == pin_net.end() ? NOPIN : it->second;
  };
  auto net_name = [&](int32_t n) { return n >= 0 && size_t(n) < nl.nets.size() ? nl.nets[size_t(n)].name : "?"; };
  PinChoice pc;
  std::map<Port, int32_t> want; // input port -> net the cell puts there
  for (const auto &u : pin_uses(c)) {
    int32_t n = pin_value(c, u.pin, u.bit);
    bool real = n != NOPIN && n != K0 && n != K1;
    if (u.output) {
      auto it = root_net.find(pn(u.ports[0]));
      if (it != root_net.end() && (!real || it->second != n))
        errors.push_back(where + ": output " + port_text(u.ports[0]) + " drives " + net_name(it->second) +
                         " in the route, the cell says " + (real ? net_name(n) : "nothing"));
      continue;
    }
    if (!real)
      continue;
    if (u.choice) {
      int which = -1;
      for (const auto &p : u.ports)
        if (pin_of(p) == n) {
          if (which >= 0)
            errors.push_back(where + ": " + u.pin + " on two inputs");
          which = p.pi;
          want[p] = n;
        }
      if (which < 0) {
        errors.push_back(where + ": " + u.pin + " (" + net_name(n) + ") reaches none of its inputs");
        continue;
      }
      if (u.pin == "A_WE") pc.we = which;
      else if (u.pin == "B_RE") pc.re = which;
      else pc.ce = which;
      continue;
    }
    for (const auto &p : u.ports) {
      want[p] = n;
      if (pin_of(p) != n)
        errors.push_back(where + ": " + u.pin + "[" + std::to_string(u.bit) + "] (" + net_name(n) +
                         ") does not reach " + port_text(p));
    }
  }
  // Nothing else may arrive at the block's inputs.
  static const std::pair<port_type_t, int> inputs[] = {
      {CV::ADDRA, 12},  {CV::ADDRB, 12},       {CV::DATAAIN, 20},     {CV::DATABIN, 20},
      {CV::CLKIN, 8},   {CV::WREN, 2},         {CV::RDEN, 2},         {CV::ENABLE, 4},
      {CV::ACLR, 2},    {CV::BYTEENABLEA, 2},  {CV::BYTEENABLEB, 2}};
  for (auto &e : inputs)
    for (int i = 0; i < e.second; i++) {
      Port p{e.first, i};
      int32_t n = pin_of(p);
      if (n != NOPIN && !want.count(p))
        errors.push_back(where + ": net " + net_name(n) + " reaches " + port_text(p) + ", which the cell does not use");
    }
  for (port_type_t pt : {CV::ADDRSTALLA, CV::ADDRSTALLB}) {
    Port p{pt, -1};
    int32_t n = pin_of(p);
    if (n != NOPIN)
      errors.push_back(where + ": net " + net_name(n) + " reaches " + port_text(p) + ", which the cell does not use");
  }
  Settings S;
  bool extra = false;
  if (!encode(c, pc, S, err, &extra)) {
    errors.push_back(where + ": " + err);
    return;
  }
  if (extra)
    warnings.push_back(where + ": configuration not seen in a Quartus bitstream (settings extrapolated, docs/m10k.md)");
  if (!write_settings(cv, pos, S, &err))
    errors.push_back(where + ": " + err);
}

std::vector<Site> sites(const CV &cv) {
  std::vector<Site> v;
  for (pos_t p : cv.m10k_get_pos())
    v.push_back(Site{CV::M10K, int(CV::pos2x(p)), int(CV::pos2y(p)), 0});
  return v;
}

} // namespace m10k
} // namespace qcv
