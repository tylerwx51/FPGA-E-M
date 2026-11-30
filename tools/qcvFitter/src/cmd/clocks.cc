// qcvfitter clocks -- step 3 of `qcvfitter build` as a command of its own, so
// that a script can run the stages separately (work package M1, docs/m1.md):
// clock buffers onto the global clock mux their pad (or logic) reaches, the
// .pack and .place updated in place, and a Quartus-style .pin file.
//
//   qcvfitter clocks <netlist.json> <in.pack> <in.place> [--pin out.pin]
//
// Same code as build.cc step 3 (flow::place_clock_buffers); kept separate
// because build.cc belongs to the flow package.
#include "cmd/commands.h"
#include "device/device.h"
#include "flow/physmap.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "netlist/netlist.h"
#include "util/text.h"

#include <cstdio>

namespace qcv {

int cmd_clocks(int argc, char **argv) {
  std::vector<std::string> pos;
  std::string pinf;
  for (int i = 0; i < argc; i++) {
    std::string a = argv[i];
    if (a == "--pin" && i + 1 < argc)
      pinf = argv[++i];
    else if (a[0] != '-')
      pos.push_back(a);
    else
      pos.clear(), i = argc;
  }
  if (pos.size() != 3) {
    fputs("usage: qcvfitter clocks <netlist.json> <in.pack> <in.place> [--pin out.pin]\n", stderr);
    return 1;
  }
  Timer t;
  Netlist nl = read_yosys_json(pos[0]);
  PackedNetlist pk = read_pack(pos[1]);
  PlaceFile pl = read_place(pos[2]);
  Device dev;
  std::vector<std::string> errs;
  for (auto &m : flow::place_clock_buffers(dev, nl, pk, pl, errs))
    printf("%s\n", m.c_str());
  for (auto &e : errs)
    fprintf(stderr, "clocks: %s\n", e.c_str());
  if (!errs.empty())
    return 1;
  write_file(pos[1], write_pack(pk));
  write_file(pos[2], write_place(pl));
  if (!pinf.empty()) {
    std::string pf = "-- written by qcvfitter clocks\n";
    for (const auto &B : pk.blocks) {
      const std::string *pc = B.get("pad");
      const Placement *p = pl.find(B.name);
      if (!pc || !p || !p->placed || p->site.bt != CV::GPIO)
        continue;
      int32_t c = nl.find_cell(*pc);
      if (c < 0)
        continue;
      CellKind k = nl.cells[size_t(c)].kind;
      int32_t pn = nl.pin_net(uint32_t(c), "PAD");
      if (pn < 0)
        continue;
      const CV::pin_info_t *pi = dev.cv().pin_find_pos(CV::xy2pos(p->site.x, p->site.y), p->site.z);
      if (!pi)
        continue;
      pf += nl.nets[size_t(pn)].name + " : " + pi->name + " : " +
            (k == CellKind::IB ? "input" : k == CellKind::OB ? "output" : "bidir") + " : 3.3-V LVTTL : : : Y\n";
    }
    write_file(pinf, pf);
  }
  printf("clocks: %.2f s\n", t.secs());
  return 0;
}

} // namespace qcv
