// Packed netlist (.pack): the output of prepack. Objects refer back to
// netlist cells by name; the netlist itself is not repeated.
//
//   alm   NAME key=CELL ...         one ALM: LUT halves, adder bits, registers
//   chain NAME ALM ALM ...          carry chain, ALMs in carry order (rigid)
//   lab   NAME [mlab] ALM ALM ...   ALMs that must share one LAB (MLAB memory: an MLAB-capable LAB)
//   block NAME TYPE role=CELL ...   M10K, DSP, GPIO, CLKBUF, PLL, HPS, JTAG, ... (one site each)
//
// See docs/formats.md for the keys and roles.
#pragma once

#include "formats/common.h"

#include <array>
#include <string>
#include <unordered_map>
#include <vector>

namespace qcv {

// Cell slots of an ALM. Half t (top) = 0, b (bottom) = 1.
enum AlmSlot : uint8_t {
  SLOT_LUT6,          // lut6:    MISTRAL_ALUT6 using the whole ALM
  SLOT_T_LUT,         // t.lut:   MISTRAL_ALUT2..5 or MISTRAL_NOT in the top half
  SLOT_B_LUT,         // b.lut
  SLOT_T_ARITH,       // t.arith: MISTRAL_ALUT_ARITH (adder bit) in the top half
  SLOT_B_ARITH,       // b.arith
  SLOT_T_MLAB,        // t.mlab:  MISTRAL_MLAB bit in the top half
  SLOT_B_MLAB,        // b.mlab
  SLOT_T_FF0, SLOT_T_FF1, SLOT_B_FF0, SLOT_B_FF1, // t.ff0 ... b.ff1: MISTRAL_FF
  SLOT_COUNT
};
extern const char *const alm_slot_names[SLOT_COUNT];

using KeyValues = std::vector<std::pair<std::string, std::string>>;

struct PackedAlm {
  std::string name;
  std::array<std::string, SLOT_COUNT> cell; // "" = empty slot
  // Optional, written only when set (see docs/formats.md):
  std::array<std::string, 2> mask;            // t.mask / b.mask: final LUT function in hex, overrides the cell's LUT
  std::array<std::vector<std::string>, 2> in; // t.in / b.in: logical input nets A,B,C,...; "-" = unused
  std::vector<std::string> absorbed;          // absorbed=: cells folded into this ALM (e.g. MISTRAL_NOT)
  KeyValues ext;                              // extension keys "x.*", value kept verbatim
  const std::string *get_ext(const std::string &key) const;
};

struct PackedChain {
  std::string name;
  std::vector<std::string> alms; // carry order
};

struct PackedLab {
  std::string name;
  bool mlab = false;
  std::vector<std::string> alms;
};

struct PackedBlock {
  std::string name;
  std::string type;   // Mistral block type name of its site: M10K, DSP, GPIO, FPLL, CMUXHG, HPS_..., JTAG, ...
  KeyValues roles;    // role -> cell (or extension "x.key" -> value)
  const std::string *get(const std::string &role) const;
};

struct PackedNetlist {
  Header header;
  std::vector<PackedAlm> alms;
  std::vector<PackedChain> chains;
  std::vector<PackedLab> labs;
  std::vector<PackedBlock> blocks;

  // Consistency: unique object names, each cell used once, no conflicting
  // slots (lut6 with t.lut/b.lut; lut and arith in one half), chain and lab
  // members exist, an ALM in at most one chain. Returns problems found.
  std::vector<std::string> validate() const;
};

PackedNetlist read_pack(const std::string &path);
PackedNetlist parse_pack(std::string_view text, const std::string &file);
std::string write_pack(const PackedNetlist &p);

// Comma lists inside one token: items are escaped like names, and ',' in an
// item is written %2C.
void append_list(std::string &o, const std::vector<std::string> &items);
std::vector<std::string> parse_list(std::string_view token);

} // namespace qcv
