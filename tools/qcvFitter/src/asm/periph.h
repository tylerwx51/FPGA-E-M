// Periphery the assembler and unfit both need: I/O pads, the hard memory
// controller's bypass ports, DQS16 per-pad settings, and clock muxes.
#pragma once
#include "device/device.h"

#include <map>
#include <string>
#include <unordered_map>
#include <vector>

namespace qcv {

class Periph {
public:
  explicit Periph(const CV &cv);
  const CV &cv;

  // Fabric-side port that reaches a GPIO pad port: the GPIO pnode itself, or
  // the HMC IOINT* port whose bypass leads to it (pads in HMC banks).
  pnode_t fabric_port(pnode_t gpio_port) const;
  // GPIO pad port behind a fabric-side port (inverse of fabric_port); 0 if none.
  pnode_t gpio_of(pnode_t fabric) const;

  // DQS16 setting slot of a pad: (DQS16 pos, index 0..15), false if unknown.
  bool dqs16_slot(pos_t gpio, int pad, pos_t &dqs, int &idx) const;
  // Pad of a DQS16 slot (inverse).
  bool dqs16_pad(pos_t dqs, int idx, pos_t &gpio, int &pad) const;

  // Dedicated connections (p2p): source of a destination pnode, 0 if none.
  pnode_t p2p_source(pnode_t dst) const;
  std::vector<pnode_t> p2p_dests(pnode_t src) const;

  // Clock mux tables: for block type bt (CMUXHG, CMUXVG, CMUXCR, CMUXHR,
  // CMUXVR), output k, INPUT_SEL value v -> (cmux_link_t, n). False if bt is
  // not a clock mux or v is out of range.
  static bool cmux_entry(block_type_t bt, int k, int v, int &kind, int &n);
  static int cmux_outputs(block_type_t bt);
  static int cmux_values(block_type_t bt);
  // INPUT_SEL value selecting (kind, n) on output k, -1 if none.
  static int cmux_value(block_type_t bt, int k, int kind, int n);
  static const char *cmux_link_name(int kind);

private:
  std::unordered_map<pnode_t, pnode_t> gpio_to_fabric_, fabric_to_gpio_;
  std::unordered_map<pnode_t, pnode_t> p2p_src_;
  std::unordered_map<pnode_t, std::vector<pnode_t>> p2p_dst_;
  std::vector<pos_t> dqs_, gpio_;
};

// Pad options a used pad gets without explicit keys (3.3-V LVTTL, the
// standard of every DE10-Nano user pin in the calibration designs and
// fdtd2d). Taken from the calibration bitstreams (docs/asm.md, I/O pads):
//   every used pad:  GPIO USE_WEAK_PULLUP = 0
//   output pads:     GPIO DRIVE_STRENGTH = V3P3_LVTTL_16MA_LVCMOS_2MA,
//                    GPIO IOCSR_STD = DIS,
//                    DQS16 RB_T9_SEL_EREG_CFF_DELAY = 0x1f (the pad's slot),
//                    inverter OEIN.0 = 1, OEIN.1 = 0 (output always enabled)
struct PadOption {
  enum Where { GPIO_MUX, DQS_MUX, INV } where;
  std::string name;   // mux name, or port for INV ("OEIN.0")
  std::string value;  // as bmux_value_text / "0" "1"
};
std::vector<PadOption> default_pad_options(bool output, bool input);

} // namespace qcv
