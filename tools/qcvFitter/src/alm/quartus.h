// Validation of the ALM/LAB legality model against Quartus: decode a Quartus
// bitstream with qfit's calibrated decoder, turn every used ALM into the
// model's AlmReq (functions as input-net supports, registers with their
// logical controls) and every LAB into a LabState, and count what the model
// rejects. Every rejection is a model bug or a documented gap (docs/alm.md).
#pragma once

#include "alm/alm.h"

#include <map>
#include <string>
#include <vector>

namespace qfit {
struct Design;
}

namespace qcv::alm {

struct QuartusReport {
  size_t labs = 0, labs_used = 0, labs_ok = 0, mlab_mem_labs = 0;
  size_t alms_used = 0, alms_ok = 0, alms_mlab = 0, alms_arith = 0, alms_share = 0, alms_lut6 = 0;
  size_t regs = 0, regs_pin = 0, weird = 0;
  size_t chain_heads = 0, chain_heads_ok = 0;
  size_t head_kind[4] = {0, 0, 0, 0}; // cut, own generator, constant through empty ALMs, logic adder (gap)
  // Maxima Quartus reaches in one LAB against the model's limits.
  int max_alms = 0, max_clk_nets = 0, max_lines = 0, max_enables = 0, max_aclr = 0, max_ext_inputs = 0,
      max_inputs = 0, max_datain = 0;
  int labs_sclr = 0, labs_sload = 0;
  std::map<std::string, size_t> alm_reject, lab_reject; // reason -> count
  std::vector<std::string> examples;                      // first few rejections with locations
  std::map<int, size_t> ext_hist;                         // external inputs per LAB -> LABs
  std::string text() const;
};

QuartusReport validate_quartus(const qfit::Design &d, const void *cv /* const CV* */, int max_examples = 20);

// Loads an .rbf into a fresh Mistral model, decodes it and validates it.
QuartusReport validate_rbf(const std::string &rbf_path, const std::string &model = "5CSEBA6U23I7");

} // namespace qcv::alm
