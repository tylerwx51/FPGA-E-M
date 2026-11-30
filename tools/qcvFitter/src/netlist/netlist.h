// In-memory netlist of one flattened Yosys module after synth_intel_alm.
//
// Everything is bit-level: a Net is one Yosys bit. Cells keep their Yosys
// name, type, parameters and pins; pins point at nets; each net has at most
// one driver pin (violations are recorded in `issues`, not fatal) and a list
// of sink pins. Constants are the four fixed nets 0..3.
//
// Names are stable: a cell is named by Yosys; a net is named by the best
// `netnames` entry covering its bit (see yosys_json.cc), so the same netlist
// always gives the same names. `hash` identifies the netlist's structure
// (types, parameters, connectivity, names; not attributes or source
// locations) and is what the stage files record in their `netlist` line.
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace qcv {

enum class CellKind : uint8_t {
  ALUT2, ALUT3, ALUT4, ALUT5, ALUT6, // MISTRAL_ALUTn, parameter LUT
  ALUT_ARITH,                        // one adder bit: LUT0, LUT1, A B C D0 D1 CI -> SO CO
  NOT,                               // MISTRAL_NOT
  FF,                                // MISTRAL_FF: DATAIN CLK ENA ACLR SCLR SLOAD SDATA -> Q
  MLAB,                              // MISTRAL_MLAB 32x1 LUTRAM
  M10K,                              // MISTRAL_M10K, QCV_M10K
  MUL9X9, MUL18X18, MUL27X27,        // MISTRAL_MULnXn
  IB, OB, IO,                        // MISTRAL_IB/OB/IO pads (PAD pin is the top-level port)
  CLKBUF,                            // MISTRAL_CLKBUF
  BLACKBOX,                          // instance of a module the JSON marks blackbox (soc_system, altera_pll, ...)
  OTHER,                             // anything else ($_TBUF_, unknown types): kept generically
  COUNT
};
const char *cell_kind_name(CellKind k);
CellKind cell_kind_from_type(std::string_view type, bool is_blackbox);

enum class PinDir : uint8_t { IN, OUT, INOUT, UNKNOWN };

// Fixed net indices.
enum : int32_t { NET_CONST0 = 0, NET_CONST1 = 1, NET_CONSTX = 2, NET_CONSTZ = 3, NET_FIRST_REAL = 4 };

struct Pin {
  uint32_t cell;
  uint16_t port;   // index into Netlist::port_names
  uint16_t bit;    // bit within the port
  PinDir dir;
  int32_t net;
};

struct Param {
  uint16_t key;    // index into Netlist::param_names
  std::string value; // as in the JSON: bit string MSB first ("0101"), or text
};

struct Cell {
  std::string name;
  uint16_t type;   // index into Netlist::type_names
  CellKind kind;
  int32_t inst;    // index into Netlist::instances (0 = top)
  int32_t minst = -1; // D1: innermost kept-module instance (Netlist::modinsts) holding the cell, -1 = glue
  uint32_t pin_begin = 0, pin_end = 0;     // range in Netlist::pins
  uint32_t param_begin = 0, param_end = 0; // range in Netlist::params
};

struct TopPort {
  std::string name;
  PinDir dir;
  std::vector<int32_t> nets; // one per bit, LSB first
};

enum class DriverKind : uint8_t { NONE, CELL, PORT, CONST };

struct Net {
  std::string name;
  DriverKind dkind = DriverKind::NONE;
  int32_t driver = -1;        // pin index (CELL) or top port index (PORT)
  uint32_t sink_begin = 0, sink_end = 0; // range in Netlist::sinks (pin indices)
  bool inout = false;         // touches an inout pin or port (pads)
  int32_t minst = -1;         // D1: kept-module instance the net is internal to; -1 = glue or a port net
};

struct Netlist;
struct Hasher; // util/text.h

// D1 (docs/modules.md): a module the hierarchical Yosys flow kept as a unit.
// Its instances are expanded into the flat netlist; this records which cells
// and nets came from which instance, under which module-local name.
struct ModuleDef {
  std::string name;           // Yosys module name (fdtd_engine, mac$h4fc508a3, ...)
  uint64_t hash = 0;          // module_hash(*def): content, not the module's name
  std::shared_ptr<const Netlist> def; // the definition read as a netlist of its own (local names; ports = module ports)
  std::vector<int32_t> instances;     // indices into Netlist::modinsts
};

struct ModInstance {
  std::string path;           // instance path, "u_core.g_eng[3].u_eng"; cells are named path + "." + local name
  int32_t module;             // index into Netlist::modules
  int32_t parent = -1;        // enclosing kept instance, -1 = in the top module
  std::vector<uint32_t> cells; // local cell index (in def) -> global cell
  std::vector<int32_t> nets;   // local net index (in def) -> global net; port nets map to the outer net
  // Global name of a local cell / net (inverse lookups via the vectors above).
};

// A node of the instance hierarchy: path "u_core.g_eng[3].u_eng"; 0 is the top.
struct Instance {
  std::string path;
  int32_t parent;
  int depth;
};

struct Netlist {
  std::string top;
  std::string source;         // file it was read from
  std::vector<Cell> cells;
  std::vector<Pin> pins;
  std::vector<Param> params;
  std::vector<Net> nets;
  std::vector<uint32_t> sinks;
  std::vector<TopPort> ports;
  std::vector<Instance> instances;
  std::vector<std::string> type_names, port_names, param_names;
  // D1: kept modules and their instances (empty for a flat netlist). Every
  // kept module that is instantiated anywhere is listed, nested ones too.
  std::vector<ModuleDef> modules;
  std::vector<ModInstance> modinsts;
  int32_t find_module(std::string_view name) const;
  // Outermost kept instance holding instance i (i itself if it sits in the top).
  int32_t root_modinst(int32_t i) const {
    while (i >= 0 && modinsts[i].parent >= 0)
      i = modinsts[i].parent;
    return i;
  }
  uint64_t hash = 0;
  std::vector<std::string> issues; // invariant violations found on load
  size_t n_multi_driven = 0, n_undriven = 0, n_x_sinks = 0;

  // Lookups (built on load).
  std::unordered_map<std::string, uint32_t> cell_by_name;
  std::unordered_map<std::string, int32_t> net_by_name;

  int32_t find_cell(std::string_view name) const;
  int32_t find_net(std::string_view name) const;
  // Net of a cell's pin, or -1 if the port/bit is absent.
  int32_t pin_net(uint32_t cell, std::string_view port, int bit = 0) const;
  const Param *param(uint32_t cell, std::string_view key) const;
  // A bit-string parameter as an integer (LSB = last character); x/z read 0.
  uint64_t param_bits(uint32_t cell, std::string_view key, uint64_t dflt = 0) const;
  // LUT mask of an ALUTn cell (parameter LUT), bit i = output for input value i.
  uint64_t lut_mask(uint32_t cell) const { return param_bits(cell, "LUT"); }
  const std::string &type_name(const Cell &c) const { return type_names[c.type]; }
  // Instance path at a given depth (1 = top-level instance), "" for the top.
  std::string instance_prefix(int32_t inst, int depth) const;

  // Called by readers after cells/pins/nets are filled: builds sink lists,
  // drivers, lookups, checks invariants, computes the hash.
  void finalize();
  uint64_t compute_hash() const;
  // D1: hash of a module definition read as a netlist: ports (sorted by name)
  // and cells as in compute_hash, without the module's own name.
  uint64_t module_hash() const;
  void hash_cells(Hasher &h) const; // cells sorted by name: type, parameters, pins

  // Interning helpers for readers.
  uint16_t intern_type(std::string_view s);
  uint16_t intern_port(std::string_view s);
  uint16_t intern_param(std::string_view s);
  int32_t intern_instance(const std::string &path);

private:
  std::unordered_map<std::string, uint16_t> type_idx_, port_idx_, param_idx_;
  std::unordered_map<std::string, int32_t> inst_idx_;
};

// Hierarchy heuristics, shared by the reader and tests: the instance path of a
// cell from its `hdlname` attribute (space separated) or, failing that, from
// its Yosys name (dotted path; see yosys_json.cc for the rules).
std::string instance_path_from_hdlname(std::string_view hdlname);
std::string instance_path_from_name(std::string_view name);

struct ReadOptions {
  std::string top;            // module to read; default: the one with attribute top
  // F2c: the fitter's rewrites (soc_system waitrequest/h2f_reset, constant-0
  // M10K write data drivers; hps_netlist.h, m10k.h). `qcvfitter info` turns
  // them off to report Yosys's netlist as written.
  bool fitter_rewrites = true;
};
// Reads Yosys `write_json` output. Throws qcv::Error on malformed input.
Netlist read_yosys_json(const std::string &path, const ReadOptions &opt = {});
Netlist read_yosys_json_buffer(const char *data, size_t size, const std::string &name,
                               const ReadOptions &opt = {});

} // namespace qcv
