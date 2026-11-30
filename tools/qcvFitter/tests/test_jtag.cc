// B5: the hard JTAG block as a cell (src/blocks/jtag). Port table, prepack
// mapping of cyclonev_jtag to a CTRL block, the CTRL site, and asm's checks.
// The decode from a Quartus bitstream and the bit-exact round trip with it
// are ctest b5_unfit_ctrl and k6_roundtrip_fdtd2d.
#include "blocks/jtag/jtag.h"
#include "check.h"
#include "device/device.h"
#include "formats/pack.h"
#include "netlist/netlist.h"
#include "prepack/prepack.h"

#include <cstring>

using namespace qcv;

static const char *const netlist_json = R"({
 "modules": { "top": {
  "attributes": { "top": "00000000000000000000000000000001" },
  "ports": { "tdo_in": { "direction": "input", "bits": [2] },
             "tck_o": { "direction": "output", "bits": [3] },
             "tms_o": { "direction": "output", "bits": [4] },
             "tdi_o": { "direction": "output", "bits": [5] } },
  "cells": {
   "u_jtag": { "type": "cyclonev_jtag", "parameters": {}, "attributes": {},
     "port_directions": { "tdoutap": "input", "tckutap": "output", "tmsutap": "output", "tdiutap": "output" },
     "connections": { "tdoutap": [2], "tckutap": [3], "tmsutap": [4], "tdiutap": [5] } } },
  "netnames": {} } } })";

int main() {
  // Ports: the four the hub uses plus the hard TAP's user decodes; one input.
  CHECK_EQ(jtag::ports().size(), size_t(9));
  int inputs = 0;
  for (auto &p : jtag::ports())
    inputs += p.input;
  CHECK_EQ(inputs, 1);
  const jtag::PortDef *d = jtag::port_by_mistral("TCKUTAP");
  CHECK(d && std::string(d->cell) == "tckutap" && !d->input);
  d = jtag::port_by_cell("tdoutap");
  CHECK(d && std::string(d->mistral) == "TDOUTAP" && d->input);
  CHECK(jtag::port_by_mistral("TDOCORE") == nullptr);

  // Prepack: the cell becomes a CTRL block with role jtag.
  Netlist nl = read_yosys_json_buffer(netlist_json, strlen(netlist_json), "jtag.json");
  PrepackOptions opt;
  PrepackStats st;
  PackedNetlist pk = prepack(nl, opt, st);
  const PackedBlock *b = nullptr;
  for (auto &x : pk.blocks)
    if (x.name == "u_jtag")
      b = &x;
  CHECK(b != nullptr);
  if (b) {
    CHECK_EQ(b->type, std::string("CTRL"));
    CHECK(b->get(jtag::ROLE) && *b->get(jtag::ROLE) == "u_jtag");
  }

  // The device's CTRL site, and asm's checks of a CTRL block.
  Device dev;
  Site s = jtag::ctrl_site(dev.cv());
  CHECK(s.bt == CV::CTRL && s.x == 0 && s.y == 2);
  if (b) {
    std::vector<std::string> errs;
    jtag::asm_ctrl(dev.cv(), nl, *b, s, errs);
    CHECK(errs.empty());
    Site wrong = s;
    wrong.y = 3;
    errs.clear();
    jtag::asm_ctrl(dev.cv(), nl, *b, wrong, errs);
    CHECK_EQ(errs.size(), size_t(1));
    PackedBlock nob = *b;
    nob.roles.clear();
    errs.clear();
    jtag::asm_ctrl(dev.cv(), nl, nob, s, errs);
    CHECK_EQ(errs.size(), size_t(1));
  }
  return check_failures ? 1 : 0;
}
