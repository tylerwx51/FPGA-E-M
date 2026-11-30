// Configuration state outside Mistral's public mux API that the assembler
// still has to write: bits no Mistral table owns (G3 class e) and the raw
// option RAM.
#pragma once
#include "device/device.h"

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace qcv {

// MLAB memory-mode bit: MLAB tile bit dx=43, dy=45, equal to !RAM_DIS in
// every MLAB of every Quartus file (G3, results/mlabbit.txt).
bool mlab_ram_bit(const CV &cv, pos_t pos);
void set_mlab_ram_bit(CV &cv, pos_t pos, bool v);

// Peripheral-RAM bits no Mistral table owns that are set in a bitstream, as
// (strip, index). G3: 60 set bits in strip 5 and 60 in strip 12, the same
// in every Quartus file, HPS or not.
std::vector<std::pair<int, uint32_t>> unattributed_pram_set(const CV &cv);
// The option RAM, 32 strips of 40 bits.
uint64_t oram_strip(const CV &cv, int s);
void set_oram_strip(CV &cv, int s, uint64_t v);

// Device defaults the assembler starts from, beyond Mistral's clear():
// the constant unattributed PRAM bits above, and the option RAM of an
// uncompressed Quartus file of this device (hw/fdtd2d's base.rbf: Mistral's
// defaults plus COMPRESSION_DIS and the constant unattributed option bits).
// Tables in devextra.cc, extracted with `qcvfitter unfit --consts <rbf>`.
void apply_quartus_constants(CV &cv);
// Strip 5, bits 22..39 of the option RAM in an uncompressed Quartus file
// (G3: a field tied to the compressed stream; constant when uncompressed).
void set_uncompressed_option_field(CV &cv);

// Routing: sets node `to`'s mux to select `from`. False (and nothing set)
// when `from` is not one of `to`'s sources. Mistral's rnode_link exits instead.
bool try_link(CV &cv, rnode_t from, rnode_t to);
bool rnode_exists(const CV &cv, rnode_t rn);
// Sources Mistral lists for a routing node (empty for a node without a mux).
std::vector<rnode_t> rnode_sources_of(const CV &cv, rnode_t to);
// Routing muxes whose bits match none of Mistral's values for them.
std::vector<rnode_t> invalid_rmux_values(const CV &cv);
std::string dump_constants(const CV &cv); // C++ source for the tables

// Raw configuration bits, for the few settings Mistral's mux API cannot
// reproduce (a multi-bit bool read as "any bit set").
struct RawBit {
  bool pram;        // peripheral RAM (strip, index) or CRAM (x, y)
  uint32_t a, b;
  bool value;
};
void set_raw_bit(CV &cv, const RawBit &r);
// Bits owned by block muxes of the given blocks that differ between `want`
// and `got`, with want's value.
std::vector<std::pair<std::pair<int, pos_t>, RawBit>>
block_bit_diffs(const CV &want, const CV &got, const std::vector<std::pair<int, pos_t>> &blocks);

} // namespace qcv
