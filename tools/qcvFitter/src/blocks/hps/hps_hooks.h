// H1/H2 hooks called from the shared stages (src/asm/asm.cc, src/asm/unfit.cc,
// src/prepack/prepack.cc). docs/hps.md.
#pragma once
#include "asm/asm.h"
#include "asm/lnetlist.h"
#include "asm/unfit.h"
#include "blocks/hps/shell.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "netlist/netlist.h"

#include <string>
#include <unordered_map>
#include <vector>

namespace qcv {
namespace hps {

// ---- unfit ---------------------------------------------------------------------
// Turns the HPS blocks' fabric side into one soc_system cell (`u_soc`, the
// stub's ports; waitrequest through a MISTRAL_NOT, as the generated HDL
// inverts cmd_ready), the DDR3 pads and the HPS/DDR periphery into a shell
// image (`shell_text`, written as <prefix>.shell), and names that file and
// its key in the .pack header (meta shell / shell-key). Leaves everything
// opaque, with a note, when any HPS setting is not explained by the port map
// and the shell. Call after the opaque blocks are made, before the routes.
void unfit_hook(const CV &cv, LNetlist &NL, PackedNetlist &PK, PlaceFile &PL, BitsFile &BF, UnfitStats &st,
                const std::string &pin_file, const std::string &bits_ref, std::string &shell_text);

// ---- asm -----------------------------------------------------------------------
struct AsmState {
  bool active = false; // a soc_system cell and a shell
  Shell shell;
  int32_t cell = -1;
};
// Before anything is written: finds the soc_system cell, loads the shell
// (opt.shell_text, else the file opt.shell), checks that the shell belongs to
// the design (the .pack's shell-key, else the .qsys's sha256; the DDR pins).
// A design with soc_system and no shell, or a shell and no soc_system, is an
// error.
void asm_begin(AsmState &S, const Netlist &nl, const PackedNetlist &pk, const AsmOptions &opt,
               std::vector<std::string> &errors, std::vector<std::string> &warnings);
// After the device defaults: the shell's option RAM (a .bits side file's
// option RAM still overrides it).
void asm_defaults(CV &cv, const AsmState &S);
// The soc_system block (role hps): checks that every port bit is on its HPS
// port in the routing, writes the constant ties (inverters) and
// RIGHT_CLOCK_SEL for h2f_reset.
void asm_block(CV &cv, const AsmState &S, const Netlist &nl, const PackedBlock &B, const Site &s,
               const std::unordered_map<pnode_t, int32_t> &pin_net, const std::unordered_map<pnode_t, int32_t> &root_net,
               std::vector<std::string> &errors);
// After every block: the design must have left the shell's bits alone; then
// the shell is copied in.
void asm_end(CV &cv, const AsmState &S, std::vector<std::string> &errors);

// ---- prepack -------------------------------------------------------------------
// The block of a soc_system cell: type HPS_FPGA2SDRAM, role hps; its only
// site is fixed_site() (the placer must put it there, `L`).
PackedBlock prepack_block(const std::string &cell);

} // namespace hps
} // namespace qcv
