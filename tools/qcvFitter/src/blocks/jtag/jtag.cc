// B5: the hard JTAG block (CTRL) as a cyclonev_jtag cell. docs/jtag.md.
#include "blocks/jtag/jtag.h"

#include <set>

namespace qcv {
namespace jtag {

const char *const CELL_TYPE = "cyclonev_jtag";
const char *const ROLE = "jtag";

const std::vector<PortDef> &ports() {
  static const std::vector<PortDef> p = {
      {"tdoutap", "TDOUTAP", true},       {"tckutap", "TCKUTAP", false},   {"tmsutap", "TMSUTAP", false},
      {"tdiutap", "TDIUTAP", false},      {"shiftuser", "SHIFTUSER", false}, {"clkdruser", "CLKDRUSER", false},
      {"updateuser", "UPDATEUSER", false}, {"runidleuser", "RUNIDLEUSER", false}, {"usr1user", "USR1USER", false},
  };
  return p;
}

const PortDef *port_by_mistral(const std::string &name) {
  for (auto &p : ports())
    if (name == p.mistral)
      return &p;
  return nullptr;
}

const PortDef *port_by_cell(const std::string &name) {
  for (auto &p : ports())
    if (name == p.cell)
      return &p;
  return nullptr;
}

Site ctrl_site(const CV &cv) {
  Site s;
  s.bt = CV::CTRL;
  const auto &v = cv.ctrl_get_pos();
  if (!v.empty()) {
    s.x = int(CV::pos2x(v[0]));
    s.y = int(CV::pos2y(v[0]));
  }
  return s;
}

bool unfit_ctrl(const std::string &name, pos_t pos, const OpaqueBits &bits,
                const std::vector<std::pair<pnode_t, int32_t>> &in,
                const std::vector<std::pair<pnode_t, int32_t>> &out, LNetlist &NL, PackedNetlist &PK,
                PlaceFile &PL, std::string &why) {
  if (!bits.muxes.empty() || !bits.invs.empty() || !bits.raw.empty()) {
    why = "has configuration bits of its own";
    return false;
  }
  for (auto *v : {&in, &out})
    for (auto &pp : *v) {
      const PortDef *d = port_by_mistral(CV::port_type_names[CV::pn2pt(pp.first)]);
      if (!d || CV::pn2bi(pp.first) >= 0 || CV::pn2pi(pp.first) > 0 || d->input != (v == &in)) {
        why = std::string("port ") + CV::pn2s(pp.first) + " is not one of cyclonev_jtag's";
        return false;
      }
    }
  auto &c = NL.add_cell(name, CELL_TYPE);
  std::set<std::string> seen;
  for (auto *v : {&in, &out})
    for (auto &pp : *v) {
      const PortDef *d = port_by_mistral(CV::port_type_names[CV::pn2pt(pp.first)]);
      if (seen.insert(d->cell).second)
        c.conn(d->cell, pp.second, !d->input, 0);
    }
  PackedBlock B;
  B.name = name;
  B.type = CV::block_type_names[CV::CTRL];
  B.roles.push_back({ROLE, name});
  PK.blocks.push_back(B);
  Placement pl;
  pl.obj = name;
  pl.placed = true;
  pl.site = Site{CV::CTRL, int(CV::pos2x(pos)), int(CV::pos2y(pos)), 0};
  PL.objs.push_back(pl);
  return true;
}

void asm_ctrl(const CV &cv, const Netlist &nl, const PackedBlock &B, const Site &s,
              std::vector<std::string> &errors) {
  Site want = ctrl_site(cv);
  if (s.bt != CV::CTRL || s.x != want.x || s.y != want.y)
    errors.push_back("block " + B.name + ": the hard JTAG block has one site, CTRL(" + std::to_string(want.x) +
                     "," + std::to_string(want.y) + ")");
  const std::string *cn = B.get(ROLE);
  if (!cn) {
    errors.push_back("block " + B.name + ": CTRL block without a '" + std::string(ROLE) + "' cell");
    return;
  }
  int32_t c = nl.find_cell(*cn);
  if (c < 0 || nl.type_name(nl.cells[size_t(c)]) != CELL_TYPE)
    errors.push_back("block " + B.name + ": cell " + *cn + " is not a " + CELL_TYPE);
}

} // namespace jtag
} // namespace qcv
