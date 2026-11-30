// A netlist under construction (unfit's output), written as Yosys
// `write_json` so that read_yosys_json() loads it: one module, MISTRAL_* cells
// with synth_intel_alm's port names, one single-bit `netnames` entry per net,
// top-level ports as (possibly multi-bit) netnames entries.
#pragma once
#include <cstdint>
#include <map>
#include <string>
#include <unordered_map>
#include <vector>

namespace qcv {

struct LNetlist {
  // Net ids: 0 and 1 are the constants, 2 is "x" (unconnected bit), >= 3 real nets.
  static constexpr int32_t C0 = 0, C1 = 1, CX = 2;
  struct Port {
    std::string name;
    bool out = false, inout = false;
    std::vector<int32_t> bits;
  };
  struct Cell {
    std::string name, type;
    std::vector<std::pair<std::string, std::string>> params; // value: bit string MSB first, or "text"
    std::vector<Port> ports;
    void conn(const std::string &port, int32_t net, bool out = false, int bit = 0);
    void param_bits(const std::string &key, uint64_t value, int width);
  };
  struct TopPort {
    std::string name; // base name (bits are name[i] for width > 1)
    int dir = 0;      // 0 input, 1 output, 2 inout
    std::vector<int32_t> bits;
  };

  std::string top = "top";
  std::vector<std::string> net_names = {"", "", ""};
  std::vector<Cell> cells;
  std::vector<TopPort> ports;
  std::unordered_map<std::string, int32_t> net_by_name;

  int32_t add_net(const std::string &name); // name must be unique (throws otherwise)
  Cell &add_cell(const std::string &name, const std::string &type);
  // Adds bit `bit` of top-level port `base` (creates the port), bound to `net`.
  void port_bit(const std::string &base, int dir, int bit, int32_t net);
  // Renames port nets to the names read_yosys_json gives them (base[i], or
  // base for a 1-bit port).
  void finalize_port_names();
  std::string to_json() const;
};

// Splits "name[3]" into ("name", 3); otherwise (s, -1).
std::pair<std::string, int> split_bit_name(const std::string &s);

} // namespace qcv
