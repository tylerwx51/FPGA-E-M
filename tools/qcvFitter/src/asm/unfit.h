// unfit: a configured device (a Quartus bitstream loaded into Mistral) back
// to qcvFitter's stage files: a Yosys-JSON netlist of MISTRAL_* cells, and
// .pack, .place, .route and a side file of opaque block bits (.bits) that
// all refer to it. `asm` of these files must give the same configuration.
// Format and decisions: docs/formats.md, docs/asm.md.
#pragma once
#include "asm/devextra.h"
#include "device/device.h"
#include "formats/pack.h"
#include "formats/place.h"
#include "formats/route.h"

#include <map>
#include <string>
#include <vector>

namespace qcv {

struct UnfitOptions {
  std::string pin_file;     // Quartus .pin: names for the top-level ports (else PIN_<ball>)
  std::string bits_ref;     // what the .pack's `meta bits` line names (the side file, relative)
  bool verify = true;       // encode every LAB again and require equality up to hints
};

struct UnfitStats {
  size_t labs = 0, alms = 0, luts = 0, ariths = 0, ffs = 0, pads = 0, clkbufs = 0, opaque = 0, nets = 0;
  size_t hints = 0, dc_luts = 0;          // hint keys written; ALMs with a don't-care fill key
  size_t raw_bits = 0;                    // raw bits of opaque blocks in the side file
  std::map<std::string, size_t> hint_kinds; // per mux name
  std::map<std::string, size_t> opaque_kinds; // per block type
  std::map<std::string, size_t> decoded_kinds; // B1-B5: blocks decoded into cells, per type
  std::vector<std::string> problems;      // logic the files cannot express exactly (should be empty)
  std::vector<std::string> notes;         // assumptions taken, parts carried only as raw settings
};

struct UnfitResult {
  std::string json;        // netlist
  PackedNetlist pack;
  PlaceFile place;
  RouteFile route;
  std::string bits;        // side file text
  std::string shell;       // H1: HPS/DDR shell image (<prefix>.shell), "" when the device has no HPS configured
  UnfitStats stats;
};

UnfitResult unfit(const CV &cv, const UnfitOptions &opt);
std::string format_unfit_stats(const UnfitStats &s);

// ---- side file (.bits) ---------------------------------------------------------
//   qcv-bits 1
//   netlist <hash>
//   oram <strip> <40-bit hex>              option RAM of the source bitstream
//   block <pack object name>               raw settings of one opaque block
//   bmux <MUX> <midx|-> <value>            value: mux name, number, 0/1, 0x<hex> (RAM)
//   inv <routing node> <0|1>               programmable inverter on one of its inputs
//   mlab_ram <0|1>                         MLAB memory-mode bit (G3 class e)
//   pbit <strip> <index> <0|1>             raw peripheral-RAM bit of one of its muxes
//   cbit <x> <y> <0|1>                     raw CRAM bit of one of its muxes
// Raw bits are written only where the mux settings alone do not give the
// source's bits (Mistral reads a multi-bit bool as "any bit set").
struct OpaqueBits {
  struct Mux {
    CV::bmux_type_t mux;
    int midx;
    int type;
    uint32_t value;
    std::vector<uint8_t> ram;
  };
  std::vector<Mux> muxes;
  std::vector<std::pair<rnode_t, bool>> invs;
  int mlab_ram = -1;
  std::vector<RawBit> raw;
};
struct BitsFile {
  std::string netlist = "-";
  bool has_oram = false;
  uint64_t oram[32] = {};
  std::map<std::string, OpaqueBits> blocks;
};
BitsFile parse_bits(std::string_view text, const std::string &file);
std::string write_bits(const BitsFile &b);

} // namespace qcv
