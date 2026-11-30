// B3: the Cyclone V variable-precision DSP block. Geometry (which block input
// carries which operand bit, which output carries which product bit), the
// configuration model and its settings, and the entry points for unfit, asm
// and prepack. Design, evidence and open points: docs/dsp.md.
//
// Names used here (docs/dsp.md section 2): a block holds two 18x19
// multiplier slots m0 and m1 (mode "two independent 18x18"), or one 27x27
// (slot 0). m0 is the one Quartus calls A: data inputs DATAIN.0-5, product
// on RESULT 0-36. Mistral's mux names have the opposite letters: m0 is set
// by BX_SIGNED, INREG_CTRL_BX, CLK_BX17_SEL ...; m1 (DATAIN.6-11, RESULT
// 37-73) by the A* muxes. Operand X is the cell's A port, Y its B port.
#pragma once

#include "device/device.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "netlist/netlist.h"

#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

namespace qcv {

struct LNetlist;
struct OpaqueBits;

namespace dsp {

// ---- ports -------------------------------------------------------------------

// cv.rnode_to_pnode, plus the DSP ports Mistral does not map: the upper tile
// (y+1) of the two DSP blocks at y = 79 (columns 20 and 32) lies outside
// Mistral's DSP column span (33..79), so its GOUT/GIN nodes (DATAIN.0-5,
// ENABLE, CLKIN.3-5, RESULT 0-17 and 36-54) come back as no port.
// pnode_to_rnode works for them.
pnode_t rnode_to_pnode(const CV &cv, rnode_t rn);

// ---- geometry ------------------------------------------------------------------

enum Mode { TWO = 0, ONE27 = 1 };
constexpr int DATA_PINS = 108;      // DATAIN.<block 0-11>.<bit 0-8>, pin = block * 9 + bit

// Hardware operand widths: TWO: X 18, Y 19 (Y[18] is DATAIN.5.8 / 11.8); ONE27: 27, 27.
int operand_width(Mode mode, int op);
// Pin of operand bit i (op 0 = X, 1 = Y) of slot m, or -1.
int operand_pin(Mode mode, int m, int op, int i);
// RESULT index of product bit k of slot m, or -1 (TWO: 37 bits per slot; ONE27: 0-73).
int result_index(Mode mode, int m, int k);
// Product bits a netlist cell can show: MUL18X18 36, MUL27X27 54.
int cell_product_width(Mode mode);
inline pnode_t data_pnode(pos_t pos, int pin) { return CV::pnode(CV::DSP, pos, CV::DATAIN, int8_t(pin / 9), int16_t(pin % 9)); }

// ---- configuration ------------------------------------------------------------

struct Reg {
  bool on = false;
  int slot = 0;                     // clock slot 0-2 (clock k with enable k)
};
struct Mul {
  bool used = false;
  bool xs = false, ys = false;      // X / Y signed
  Reg x, y;                         // input registers
};
struct Slot {
  bool gout = false;                // clock from CLKIN.k+3 (general routing) instead of CLKIN.k (global)
  bool clk_inv = false, en_force = false, en_inv = false;
};
struct Config {
  Mode mode = TWO;
  Mul m[2];
  Reg out;                          // output register (one for the block)
  Slot slot[3];
  bool data_inv[DATA_PINS] = {};    // DATA_INV, per pin
  bool slot_used(int k) const;
};

// Every DSP mux of a block: (mux, index) -> value. DATA_INV is kept per pin
// (index = pin). MT_MUX values are bmux_type_t, numbers and bools as is,
// RAM values as an integer (LSB = bit 0).
using Key = std::pair<int, int>;
using Settings = std::map<Key, uint64_t>;
Settings read_settings(const CV &cv, pos_t pos);
void write_settings(CV &cv, pos_t pos, const Settings &s, std::vector<std::string> &err);
std::string key_text(const Key &k);                        // "MODE", "DATA_INV.47"
bool parse_key(const std::string &t, Key &k);
std::string value_text(const Key &k, uint64_t v);          // "M27X27", "2", "1"
bool parse_value(const Key &k, const std::string &t, uint64_t &v);

// Canonical settings of a configuration (Quartus's choices where the
// samples show them). `free`, if given, receives the settings the logic
// leaves open (asm applies hints only to those).
Settings encode_config(const Config &c, std::set<Key> *free);
// Reads the modelled fields (mode, signs, registers, clocks, DATA_INV).
// m[].used is the caller's (from the pins). Whether the rest is canonical is
// found by comparing with encode_config.
bool parse_config(const Settings &s, Config &c, std::string &why);

// ---- netlist side ---------------------------------------------------------------

// What one packed DSP block asks of the hardware: its configuration (slot
// sources from the pins, see asm), the net on every DATAIN pin it uses, the
// clock and enable net of each used clock slot, and the net on each RESULT
// output it drives. This is also what the router needs: plan.data are the
// block inputs each cell pin uses (a sign-extended operand bit reaches
// several pins). Errors when the cells do not fit one block.
struct Plan {
  Config cfg;
  std::vector<std::pair<int, int32_t>> data;       // DATAIN pin -> net
  std::vector<std::pair<int, int32_t>> result;     // RESULT index -> net
  int32_t clk[3] = {-1, -1, -1}, ena[3] = {-1, -1, -1}; // used slots: clock net; enable net (-1: always on)
  std::vector<std::string> errors;
};
Plan plan_block(const Netlist &nl, const PackedBlock &b);

// asm: configure the block at `site` from the pack block and the route's
// pin lines (port pnode -> net). Applies x.h.* hints to free settings.
void assemble_block(CV &cv, const Netlist &nl, const PackedBlock &b, const Site &site,
                    const std::unordered_map<pnode_t, int32_t> &pin_net, std::vector<std::string> &errors);

// unfit: decode the DSP block at pos into cells (MISTRAL_MUL18X18 /
// MISTRAL_MUL27X27, MISTRAL_FF for its registers, MISTRAL_NOT for inverted
// inputs) and a pack block with placement. `ins`/`outs` are the routed block
// ports with their nets. Returns false (with the reason in `why`) when the
// block uses something outside the model; the caller keeps it opaque.
struct UnfitOut {
  PackedBlock block;
  Placement place;
  std::vector<std::string> hints;   // "x.h.KEY=value" written (for statistics)
};
bool unfit_block(const CV &cv, pos_t pos, const OpaqueBits &bits,
                 const std::vector<std::pair<pnode_t, int32_t>> &ins,
                 const std::vector<std::pair<pnode_t, int32_t>> &outs, LNetlist &nl, UnfitOut &out,
                 std::string &why);

// prepack: DSP blocks for the netlist's multipliers (pairing rule, register
// and inverter absorption; docs/dsp.md section 5). `taken` lists the FF and
// NOT cells the blocks absorb, which the ALM packer must leave alone.
struct PrepackStats {
  size_t mul18 = 0, mul9 = 0, mul27 = 0, blocks = 0, pairs = 0, pairs_shared = 0, singles = 0;
  size_t in_regs = 0, out_regs = 0, nots = 0;          // cells absorbed
  size_t ops_registered = 0, ops_reg_refused = 0;      // operands with all-register sources
  size_t outs_registered = 0, outs_reg_refused = 0;    // multipliers with registered products
  std::map<std::string, size_t> refused;               // reason -> operands/products
  std::string text() const;
};
struct PrepackResult {
  std::vector<PackedBlock> blocks;
  std::vector<uint32_t> taken;
  PrepackStats st;
};
PrepackResult prepack_blocks(const Netlist &nl, bool absorb_regs);

} // namespace dsp
} // namespace qcv
