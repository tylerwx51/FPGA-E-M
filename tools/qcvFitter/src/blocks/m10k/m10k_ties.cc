// F2c: constant-0 write data of an M10K gets a real driver (docs/m10k.md 4.4).
//
// The encoder used to write a data bit tied to 0 as an unrouted pin (reads 1)
// with its input inverter set. Quartus never does that, it is not verified
// on hardware, and in 40-bit mode Mistral has no inverter on DATAAIN.9, .13,
// .16 and .17 (board finding, docs/board.md 4.2), so asm stopped. The reader
// now gives every such bit a driver: one MISTRAL_NOT of constant 1 per block
// (`<cell>$k0`), which prepack turns into a constant-0 LUT. Only for ports
// that can write (write enable a net); a port that never writes needs no pin.
#include "blocks/m10k/m10k.h"
#include "netlist/netlist.h"
#include "util/text.h"

#include <unordered_set>

namespace qcv {
namespace m10k {

void tie_constant_data(Netlist &nl, std::vector<std::string> &notes) {
  struct Port {
    const char *data, *we;
  };
  static const Port yosys[] = {{"A1DATA", "A1EN"}};
  static const Port qcv[] = {{"A_DATA", "A_WE"}, {"B_DATA", "B_WE"}};
  std::unordered_set<std::string> names;
  bool names_built = false;
  size_t ncells = nl.cells.size(), bits = 0, blocks = 0;
  for (uint32_t c = 0; c < ncells; c++) {
    const std::string &ty = nl.type_names[nl.cells[c].type];
    bool y = ty == "MISTRAL_M10K", q = ty == "QCV_M10K";
    if (!y && !q)
      continue;
    std::vector<uint32_t> pins;
    for (const Port &p : y ? std::vector<Port>(yosys, yosys + 1) : std::vector<Port>(qcv, qcv + 2)) {
      bool we_net = false;
      for (uint32_t i = nl.cells[c].pin_begin; i < nl.cells[c].pin_end; i++)
        if (nl.port_names[nl.pins[i].port] == p.we && nl.pins[i].net >= NET_FIRST_REAL)
          we_net = true;
      if (!we_net)
        continue;
      for (uint32_t i = nl.cells[c].pin_begin; i < nl.cells[c].pin_end; i++)
        if (nl.port_names[nl.pins[i].port] == p.data && nl.pins[i].net == NET_CONST0)
          pins.push_back(i);
    }
    if (pins.empty())
      continue;
    if (!names_built) {
      for (const Net &n : nl.nets)
        names.insert(n.name);
      for (const qcv::Cell &x : nl.cells)
        names.insert(x.name);
      names_built = true;
    }
    std::string base = nl.cells[c].name + "$k0";
    for (int k = 1; names.count(base); k++)
      base = nl.cells[c].name + "$k0$" + std::to_string(k);
    names.insert(base);
    Net n;
    n.name = base;
    n.minst = nl.cells[c].minst;
    nl.nets.push_back(n);
    int32_t net = int32_t(nl.nets.size() - 1);
    for (uint32_t i : pins)
      nl.pins[i].net = net;
    qcv::Cell t;
    t.name = base;
    t.type = nl.intern_type("MISTRAL_NOT");
    t.kind = CellKind::NOT;
    t.inst = nl.cells[c].inst;
    t.minst = nl.cells[c].minst;
    uint32_t ti = uint32_t(nl.cells.size());
    t.pin_begin = uint32_t(nl.pins.size());
    nl.pins.push_back({ti, nl.intern_port("A"), 0, PinDir::IN, NET_CONST1});
    nl.pins.push_back({ti, nl.intern_port("Q"), 0, PinDir::OUT, net});
    t.pin_end = uint32_t(nl.pins.size());
    t.param_begin = t.param_end = uint32_t(nl.params.size());
    nl.cells.push_back(t);
    bits += pins.size();
    blocks++;
  }
  if (blocks)
    notes.push_back("M10K: " + std::to_string(bits) + " write data bits tied to 0 in " + std::to_string(blocks) +
                    " blocks get a constant-0 driver (<cell>$k0, docs/m10k.md 4.4)");
}

} // namespace m10k
} // namespace qcv
