// B1: the M10K block RAM. A semantic cell (Yosys's MISTRAL_M10K, or the
// extension QCV_M10K for what Quartus's blocks do beyond it), the mapping of
// its pins to the block's routing ports, and the block's settings and
// contents. Encoding, its evidence and its limits: docs/m10k.md.
//
// Net ids in this layer belong to the caller's netlist. Conventions for an
// input pin: NOPIN = not connected, which the block reads as 1 (an unrouted
// M10K input is 1); K0 / K1 = the constants; anything else a net. An output
// pin is NOPIN when unused.
#pragma once
#include "device/device.h"

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

namespace qcv {
struct Netlist;
struct LNetlist;
struct PackedBlock;
struct PackedNetlist;
struct PlaceFile;

namespace m10k {

constexpr int32_t NOPIN = -1, K0 = 0, K1 = 1;

// A block port, block-wide (bindex -1): port type and pindex.
struct Port {
  port_type_t pt;
  int pi;
  bool operator<(const Port &o) const { return pt != o.pt ? pt < o.pt : pi < o.pi; }
  bool operator==(const Port &o) const { return pt == o.pt && pi == o.pi; }
};
std::string port_text(const Port &p);

// ---- settings ----------------------------------------------------------------
// The non-default muxes of one M10K block (value: number for MT_NUM, 0/1 for
// MT_BOOL, the bmux_type_t for MT_MUX, the integer for MT_RAM fields), and its
// 256 contents rows (40 bits each, as stored: inverted and permuted).
struct Settings {
  std::map<CV::bmux_type_t, uint64_t> mux;
  std::array<uint64_t, 256> ram{};
  std::set<Port> inv;  // inputs whose programmable inverter is set (an unrouted pin then reads 0)
};
// All M10K mux names Mistral knows (except RAM) with their defaults.
struct MuxInfo {
  CV::bmux_type_t mux;
  int type;            // CV::MT_*
  uint64_t def;
};
const std::vector<MuxInfo> &mux_table();
Settings read_settings(const CV &cv, pos_t pos);
// Sets every mux of the table (default where S has no entry), the contents and
// the inverters in S.inv (the others are left as they are: asm starts cleared).
bool write_settings(CV &cv, pos_t pos, const Settings &s, std::string *err = nullptr);
std::string mux_text(CV::bmux_type_t m, uint64_t v);   // "A_FAST_WRITE=SLOW"
// Differences a vs b as "MUX=va/vb" (contents rows as "RAM[r]").
std::vector<std::string> diff(const Settings &a, const Settings &b);

// ---- contents ------------------------------------------------------------------
// Hardware data widths and the address bits of each (8192x1 is not supported:
// no reference data, and its address LSB enters through a data pin).
int abits_of(int dbits);                 // 40->8 20->9 10->10 5->11 2->12; -1 otherwise
bool width_supported(int dbits);
// Logical contents (word a bit i at a*dbits + i, 2^abits words) <-> stored rows.
std::array<uint64_t, 256> contents_to_rows(int dbits, const std::vector<uint8_t> &init);
std::vector<uint8_t> rows_to_contents(int dbits, const std::array<uint64_t, 256> &rows, bool *canonical = nullptr);

// ---- the cell ----------------------------------------------------------------------
// One block's worth of memory. Port A is the write port, port B the read
// port (logically; a ROM may use the block's physical port A to read).
//   MODE SDP: simple dual port. MODE ROM: no write port.
//   Clocks: CLK0 clocks the write port; the read port is clocked by CLK0
//   (RDCLK 0) or CLK1 (RDCLK 1). CE is the clock enable of everything CLK0
//   clocks. WE writes (active high, or low with WE_INV); RE enables the read
//   (when low the read data holds). OUTREG: read data through the output
//   register (one more cycle of latency). RDW: what a read of the address
//   written in the same cycle returns ("OLD" data, or "DONTCARE").
struct Cell {
  bool rom = false;
  int dbits = 20;
  bool outreg = false;
  int rdclk = 0;
  bool rdw_old = true;
  bool we_inv = false;
  std::vector<uint8_t> init;               // 2^abits * dbits bits
  int32_t clk0 = NOPIN, clk1 = NOPIN, we = NOPIN, ce = NOPIN, re = NOPIN;
  std::vector<int32_t> waddr, wdata, raddr, rdata;   // abits / dbits wide
  int abits() const { return abits_of(dbits); }
  void resize();                                   // ports and init to the width (NOPIN, 0)
};

// Which WREN / RDEN / ENABLE input carries WE / RE / CE (-1: none).
struct PinChoice {
  int we = -1, re = -1, ce = -1;
};


// How a cell pin reaches the block. Inputs: `ports` all carry the pin's net
// (data lanes are replicated in the narrow modes); when `choice` is set the
// router picks exactly one of `ports` instead (WE, RE, CE). Outputs: one port.
struct PinUse {
  std::string pin;     // cell pin, e.g. "A_DATA"
  int bit;
  bool output = false;
  bool choice = false;
  std::vector<Port> ports;
};
std::vector<PinUse> pin_uses(const Cell &c);
int32_t pin_value(const Cell &c, const std::string &pin, int bit); // the net on a cell pin
// The block ports a cell uses with these choices, and their nets (inputs
// tied to a constant or unconnected are absent: they stay unrouted).
void block_pins(const Cell &c, const PinChoice &pc, std::map<Port, int32_t> &in, std::map<Port, int32_t> &out);

// Settings of a cell with the given pin choices. False (and err) for a
// configuration outside the table of docs/m10k.md section 4. `extrapolated`
// is set when the configuration was not seen in a Quartus bitstream.
bool encode(const Cell &c, const PinChoice &pc, Settings &out, std::string &err, bool *extrapolated = nullptr);

// The block as a cell, from its settings and the nets on its ports. False
// (and why) when the settings are not exactly what encode() gives for the
// cell found, or a port in use has no meaning in that cell.
bool decode(const Settings &s, const std::map<Port, int32_t> &in, const std::map<Port, int32_t> &out, Cell &c,
            PinChoice &pc, std::string &why);

// ---- netlist cells ----------------------------------------------------------------------
bool is_m10k_type(const std::string &type);   // MISTRAL_M10K or QCV_M10K
// A MISTRAL_M10K / QCV_M10K netlist cell as a Cell. Constants are folded:
// address bits tied to 0 are left unrouted (they read 1) with the contents
// moved to match; a write enable that never writes makes the cell a ROM.
bool cell_from_netlist(const Netlist &nl, uint32_t cell, Cell &c, std::string &err);
// True if the cell is exactly a Yosys MISTRAL_M10K (else it needs QCV_M10K).
bool is_mistral(const Cell &c);
// Adds the cell to an unfit netlist (net ids: LNetlist ids, NOPIN -> 1 for
// inputs, x for outputs).
void add_to_lnetlist(const Cell &c, const std::string &name, LNetlist &nl);
// Same logic? (normalised: unused write port of a ROM ignored)
std::vector<std::string> compare(const Cell &a, const Cell &b);

// ---- stage hooks ----------------------------------------------------------------------
// unfit: the M10K block at pos as a cell (adds it to nl, pack, place). ins /
// outs: block ports in use and their nets; invs: non-default inverters on its
// inputs. False (and why) leaves the block opaque.
bool unfit_block(const CV &cv, pos_t pos, const std::string &name, const std::vector<std::pair<rnode_t, bool>> &invs,
                 const std::vector<std::pair<pnode_t, int32_t>> &ins, const std::vector<std::pair<pnode_t, int32_t>> &outs,
                 LNetlist &nl, PackedNetlist &pk, PlaceFile &pl, std::string &why);
// asm: encodes block B (role ram=<cell>) at its site. pin_net / root_net:
// the .route's pin lines and roots (port pnode -> net).
void asm_block(CV &cv, const Netlist &nl, const PackedBlock &B, const Site &s,
               const std::unordered_map<pnode_t, int32_t> &pin_net, const std::unordered_map<pnode_t, int32_t> &root_net,
               std::vector<std::string> &errors, std::vector<std::string> &warnings);
// Placement: every M10K site can hold every supported configuration.
std::vector<Site> sites(const CV &cv);

} // namespace m10k
} // namespace qcv
