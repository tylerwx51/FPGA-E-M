// Timing results (.sta): what the placer and router read (per-net and
// per-connection slack and criticality) plus a path report for people.
//
//   clock NAME PERIOD_PS
//   summary CLOCK WNS_PS TNS_PS ENDPOINTS FAILING
//   net NAME SLACK_PS CRIT
//   conn NET CELL PORT BIT SLACK_PS CRIT        optional, one per sink pin
//   path ID SLACK_PS LAUNCH_CLOCK CAPTURE_CLOCK REQUIRED_PS
//   pt CELL PORT BIT ARRIVAL_PS INCR_PS NET|-    path points, launch to capture
//
// Times are integers in picoseconds; "inf" = unconstrained. CRIT is in [0, 1].
#pragma once

#include "formats/common.h"

#include <cstdint>
#include <string>
#include <vector>

namespace qcv {

constexpr int64_t SLACK_INF = INT64_MAX;

struct StaClock {
  std::string name;
  int64_t period_ps = 0;
};

struct StaSummary {
  std::string clock;
  int64_t wns_ps = SLACK_INF, tns_ps = 0;
  int64_t endpoints = 0, failing = 0;
};

struct StaNet {
  std::string name;
  int64_t slack_ps = SLACK_INF;
  float crit = 0;
};

struct StaConn {
  std::string net, cell, port;
  int bit = 0;
  int64_t slack_ps = SLACK_INF;
  float crit = 0;
};

struct StaPoint {
  std::string cell, port;
  int bit = 0;
  int64_t arrival_ps = 0, incr_ps = 0;
  std::string net;     // net leaving this point, "" at the end
};

struct StaPath {
  int id = 0;
  int64_t slack_ps = SLACK_INF, required_ps = 0;
  std::string launch, capture;
  std::vector<StaPoint> points;
};

struct StaFile {
  Header header;
  std::vector<StaClock> clocks;
  std::vector<StaSummary> summaries;
  std::vector<StaNet> nets;
  std::vector<StaConn> conns;
  std::vector<StaPath> paths;
};

StaFile read_sta(const std::string &path);
StaFile parse_sta(std::string_view text, const std::string &file);
std::string write_sta(const StaFile &s);

} // namespace qcv
