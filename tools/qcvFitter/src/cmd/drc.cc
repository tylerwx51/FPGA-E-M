// qcvfitter drc -- the gate before the board (work package INT, docs/flow.md
// section 4). Prints every rule, whether it ran, what it checked and every
// violation; exits 0 only when every rule ran and passed.
//
//   qcvfitter drc <in.rbf> --qsf f [--netlist j] [--pins quartus.pin] [--route f]
//                 [--sta f] [--allow-timing-fail] [--compressed-ok] [-o report]
#include "cmd/commands.h"
#include "device/device.h"
#include "flow/drc_gate.h"
#include "netlist/netlist.h"
#include "util/text.h"

#include <cstdio>
#include <fstream>
#include <memory>

namespace qcv {

int cmd_drc(int argc, char **argv) {
  std::string rbf, qsf, json, pins, route, sta, out;
  flow::DrcInput in;
  for (int i = 0; i < argc; i++) {
    std::string a = argv[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= argc)
        throw Error("drc: " + a + " needs a value");
      return argv[++i];
    };
    if (a == "--qsf")
      qsf = val();
    else if (a == "--netlist")
      json = val();
    else if (a == "--pins")
      pins = val();
    else if (a == "--route")
      route = val();
    else if (a == "--sta")
      sta = val();
    else if (a == "-o")
      out = val();
    else if (a == "--allow-timing-fail")
      in.allow_timing_fail = true;
    else if (a == "--compressed-ok")
      in.compressed_ok = true;
    else if (a == "--shell") // F2c: the recorded HPS/DDR shell (D15-D17)
      in.shell_path = val();
    else if (a[0] != '-' && rbf.empty())
      rbf = a;
    else {
      fprintf(stderr, "usage: qcvfitter drc <in.rbf> --qsf f [--netlist j] [--pins quartus.pin] [--route f] [--sta f]\n"
                      "                     [--allow-timing-fail] [--compressed-ok] [--shell f.shell] [-o report]\n");
      return 1;
    }
  }
  if (rbf.empty()) {
    fprintf(stderr, "drc: no bitstream given\n");
    return 1;
  }
  Timer t;
  std::string data = read_file(rbf);
  in.rbf.assign(data.begin(), data.end());
  Qsf q;
  if (!qsf.empty()) {
    q = read_qsf(qsf);
    in.qsf = &q;
  }
  std::unique_ptr<Netlist> nl;
  if (!json.empty()) {
    nl = std::make_unique<Netlist>(read_yosys_json(json));
    in.netlist = nl.get();
  }
  if (!pins.empty())
    in.extra_locations = flow::read_quartus_pins(pins);
  RouteFile rt;
  if (!route.empty()) {
    rt = read_route(route);
    in.route = &rt;
  }
  if (!sta.empty())
    in.sta_text = read_file(sta);
  Device dev;
  auto rules = flow::run_drc(dev, in);
  std::string rep = "qcvfitter drc " + rbf + "\n";
  bool ok = true;
  size_t nerr = 0;
  for (const auto &r : rules) {
    std::string st = !r.ran ? "NOT RUN" : r.errors.empty() ? "pass" : "FAIL";
    if (!r.ran || !r.errors.empty())
      ok = false;
    nerr += r.errors.size();
    char b[512];
    snprintf(b, sizeof b, "rule %-3s %-7s checked %-8zu %s%s%s\n", r.id.c_str(), st.c_str(), r.checked, r.title.c_str(),
             r.ran ? "" : " -- ", r.ran ? "" : r.not_run.c_str());
    rep += b;
    for (size_t i = 0; i < r.errors.size(); i++) {
      if (i == 30) {
        rep += "    ... " + std::to_string(r.errors.size() - 30) + " more\n";
        break;
      }
      rep += "    error: " + r.errors[i] + "\n";
    }
    for (const auto &n : r.notes)
      rep += "    note: " + n + "\n";
  }
  char b[200];
  snprintf(b, sizeof b, "drc: %s, %zu rules, %zu violations, %.2f s\n", ok ? "PASS" : "FAIL", rules.size(), nerr, t.secs());
  rep += b;
  fputs(rep.c_str(), stdout);
  if (!out.empty())
    write_file(out, rep);
  return ok ? 0 : 3;
}

} // namespace qcv
