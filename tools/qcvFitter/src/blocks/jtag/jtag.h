// B5: the hard JTAG block (Mistral CTRL, one site at (0,2)) as the netlist
// cell cyclonev_jtag (ip/jtag/cyclonev_jtag.v). docs/jtag.md section 5.
#pragma once
#include <string>
#include <utility>
#include <vector>

#include "asm/lnetlist.h"
#include "asm/unfit.h"
#include "device/device.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "netlist/netlist.h"

namespace qcv {
namespace jtag {

extern const char *const CELL_TYPE; // "cyclonev_jtag"
extern const char *const ROLE;      // pack role of the cell in a CTRL block: "jtag"

// The cell's ports, lower case of the Mistral CTRL ports (TCKUTAP -> tckutap),
// and whether each is an input of the block.
struct PortDef {
  const char *cell;    // tckutap
  const char *mistral; // TCKUTAP
  bool input;          // into the block (from the fabric)
};
const std::vector<PortDef> &ports();
const PortDef *port_by_mistral(const std::string &name);
const PortDef *port_by_cell(const std::string &name);

// unfit: a CTRL block with no configuration bits of its own and ports only
// among ports() becomes a cyclonev_jtag cell and a CTRL block (role jtag) at
// its site. Otherwise returns false and says why (the block stays opaque).
bool unfit_ctrl(const std::string &name, pos_t pos, const OpaqueBits &bits,
                const std::vector<std::pair<pnode_t, int32_t>> &in,
                const std::vector<std::pair<pnode_t, int32_t>> &out, LNetlist &NL, PackedNetlist &PK,
                PlaceFile &PL, std::string &why);

// asm: a CTRL block. Nothing to configure (Quartus leaves every CTRL setting
// at its default for the SLD hub); checks the site and the cell.
void asm_ctrl(const CV &cv, const Netlist &nl, const PackedBlock &B, const Site &s,
              std::vector<std::string> &errors);

// The CTRL site of the device.
Site ctrl_site(const CV &cv);

} // namespace jtag
} // namespace qcv
