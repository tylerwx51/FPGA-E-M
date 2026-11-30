// Configuration-bit ownership and comparison by class (G3's classes).
//
// Every bit of the configuration (CRAM, peripheral RAM, option RAM) is
// attributed to an owner: a block mux, a routing mux, a programmable
// inverter, a forced-1 bit, or nobody. The walk follows Mistral's own tables
// the way gates/G3/shellbits.cc does. Ownership depends only on the die, so
// one map serves every bitstream of the device.
//
// Classes: a = LAB/MLAB/M10K/DSP block muxes, b = routing muxes, c = GPIO
// block muxes and inverters on GPIO inputs, d = every other periphery block
// mux, inverter, forced-1 bit and option bit, e = unattributed.
#pragma once
#include "device/device.h"

#include <cstdint>
#include <string>
#include <vector>

namespace qcv {

enum BitClass : uint8_t { BC_LOGIC, BC_ROUTE, BC_IO, BC_PERIPH, BC_UNATTR, BC_COUNT };
extern const char *const bit_class_names[BC_COUNT]; // "a:logic", ...

struct BitOwner {
  enum Kind : uint8_t { BMUX, RMUX, INV, FORCED1, OPT };
  BitClass cls;
  Kind kind;
  block_type_t bt = CV::BNONE;
  pos_t pos = 0;
  CV::bmux_type_t mux = CV::bmux_type_t(0);
  int midx = -1;
  rnode_t rn = 0;
};

class BitOwnership {
public:
  explicit BitOwnership(const CV &cv);
  // Owner index of a bit, -1 if unattributed.
  int32_t cram_owner(uint32_t pos) const { return cram_[pos]; }
  int32_t pram_owner(int strip, uint32_t i) const { return pram_[pram_base_[strip] + i]; }
  int32_t oram_owner(int strip, int bit) const { return oram_[strip * 64 + bit]; }
  const BitOwner &owner(int32_t o) const { return owners_[o]; }
  BitClass cls(int32_t o) const { return o < 0 ? BC_UNATTR : owners_[o].cls; }
  std::string owner_name(const CV &cv, int32_t o) const;

private:
  friend struct OwnershipBuilder;
  std::vector<BitOwner> owners_;
  std::vector<int32_t> cram_, pram_, oram_;
  uint32_t pram_base_[33];
};

// Shared map for the default model (built on first use, about 1 s).
const BitOwnership &bit_ownership(const CV &cv);

struct BitDiff {
  uint64_t differing[BC_COUNT] = {};
  uint64_t set_a[BC_COUNT] = {}, set_b[BC_COUNT] = {};
  // One line per differing owner: "class owner A=.. B=.. [bits]" (at most `max_lines`).
  std::vector<std::string> lines;
  size_t owners_differing = 0;
  uint64_t total() const {
    uint64_t t = 0;
    for (int k = 0; k < BC_COUNT; k++)
      t += differing[k];
    return t;
  }
};

// Compares two loaded models over the bits a .rbf carries: CRAM rows 32 and
// up, all peripheral RAM, and the option RAM (40 bits per strip). With
// `with_oram` false the option RAM is skipped.
BitDiff compare_bits(const CV &a, const CV &b, size_t max_lines = 200, bool with_oram = true);
std::string format_bitdiff(const BitDiff &d);

// Mistral declares bmux_set(setting) and opt_set(setting) but does not
// define them; these apply a setting through the typed setters.
bool bmux_apply(CV &cv, const CV::bmux_setting_t &s);
bool opt_apply(CV &cv, const CV::opt_setting_t &s);

// Value of one block mux as text (mux name, number, 0/1, or 0x.. for RAM).
std::string bmux_value_text(const CV::bmux_setting_t &s);

} // namespace qcv
