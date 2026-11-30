// Quartus project constraints: .qsf (device, pins, per-pin I/O settings and
// other assignments) and .sdc (clocks and timing exceptions). Anything the
// readers do not understand is listed in `unknown`, never dropped silently.
#pragma once

#include "constraints/tcl.h"

#include <map>
#include <string>
#include <vector>

namespace qcv {

// ------------------------------------------------------------------ .qsf

struct QsfAssignment {
  std::string name;     // -name (for locations: "LOCATION")
  std::string value;
  std::string to;       // -to target (may hold wildcards: KEY[*], HDMI_*)
  std::string from;     // -from
  std::string entity, section, tag;
  size_t line = 0;
};

struct Qsf {
  std::string file;
  std::string family, device, top;
  std::vector<QsfAssignment> globals;     // set_global_assignment
  std::vector<QsfAssignment> instances;   // set_instance_assignment
  std::vector<QsfAssignment> locations;   // set_location_assignment (name "LOCATION", value PIN_xx)
  std::vector<std::string> unknown;       // "file:line: text" of commands not understood

  // Values of a global assignment, in file order.
  std::vector<std::string> global(const std::string &name) const;
  // Location (e.g. "PIN_V11") assigned to a top-level port bit such as
  // "LED[3]", or "" if none. Exact targets win over wildcards; later lines
  // win over earlier ones.
  std::string location(const std::string &port_bit) const;
  // Every instance assignment that applies to `target`, name -> value, with
  // the same precedence rule.
  std::map<std::string, std::string> assignments(const std::string &target) const;
};

Qsf read_qsf(const std::string &path);
Qsf parse_qsf(const std::string &text, const std::string &file);

// ------------------------------------------------------------------ .sdc

// An object collection: [get_ports {a b*}] -> {"get_ports", {"a", "b*"}};
// a bare name or list without a get_* command has an empty kind.
struct SdcCollection {
  std::string kind;
  std::vector<std::string> patterns;
  std::vector<std::string> options;   // e.g. -nocase, -compatibility_mode
};

struct SdcClock {
  std::string name;                   // -name, or the first target if absent
  double period_ns = 0;
  std::vector<double> waveform;       // -waveform {rise fall}, empty = {0, period/2}
  SdcCollection targets;
  bool add = false;
  size_t line = 0;
};

struct SdcGeneratedClock {
  std::string name;
  SdcCollection source, targets;
  std::string master;
  int multiply_by = 1, divide_by = 1;
  double phase = 0, duty_cycle = 50;
  bool invert = false;
  size_t line = 0;
};

struct SdcClockGroups {
  enum Kind { ASYNCHRONOUS, EXCLUSIVE, PHYSICALLY_EXCLUSIVE } kind = ASYNCHRONOUS;
  std::vector<SdcCollection> groups;
  size_t line = 0;
};

struct SdcException {
  enum Kind { FALSE_PATH, MULTICYCLE, MAX_DELAY, MIN_DELAY } kind = FALSE_PATH;
  std::vector<SdcCollection> from, to, through;
  bool rise_from = false, fall_from = false;
  bool setup = false, hold = false, start = false, end = false;
  double value = 0;                   // multiplier or delay (ns)
  size_t line = 0;
};

struct SdcIoDelay {
  bool input = true;                  // set_input_delay / set_output_delay
  std::string clock;
  double delay_ns = 0;
  bool min = false, max = false, add = false, clock_fall = false;
  SdcCollection targets;
  size_t line = 0;
};

struct SdcUncertainty {
  std::vector<SdcCollection> from, to;
  bool setup = false, hold = false;
  double value_ns = 0;
  size_t line = 0;
};

struct Sdc {
  std::string file;
  std::vector<SdcClock> clocks;
  std::vector<SdcGeneratedClock> generated;
  bool derive_pll_clocks = false;
  bool derive_clock_uncertainty = false;
  std::vector<SdcClockGroups> groups;
  std::vector<SdcException> exceptions;
  std::vector<SdcIoDelay> io_delays;
  std::vector<SdcUncertainty> uncertainties;
  std::vector<std::string> unknown;   // "file:line: text" of commands not understood
};

Sdc read_sdc(const std::string &path);
Sdc parse_sdc(const std::string &text, const std::string &file);

} // namespace qcv
