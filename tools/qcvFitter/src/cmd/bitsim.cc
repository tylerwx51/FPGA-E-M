// qcvfitter bitsim -- proof of function (work package INT, docs/flow.md 5):
// decode a bitstream with `unfit`, and simulate the decoded netlist against
// the original RTL with the same stimulus, comparing every output port after
// every rising edge of the first clock.
//
//   qcvfitter bitsim <in.rbf> --rtl <dir|file.v>[,file.v..] --sdc f [--pins f.pin]
//                    [--top T] [--cycles N] [--seed S] [--ref-netlist j] [-o workdir]
//
// F2a (docs/flow.md 8): the decoded netlist goes through bitsim/prep.py
// (pads whose .pack keys change the pin: I/O output registers, open drain),
// with the block models (M10K, DSP, MLAB, altera_pll, an idle hard JTAG
// block). Inout ports are pulled up (as the board's I2C lines) and compared
// like outputs. --ref-netlist compares against a Yosys netlist instead of
// the RTL (the pre-fit netlist: for designs whose RTL needs the synthesis
// flow's SLD hub).
//
// Stimulus: every port the .sdc names in create_clock toggles with its
// period; every other input bit flips with probability 1/16 a quarter period
// after each rising edge of the first clock, away from all clock edges
// (Verilog $random with a fixed seed), the same for
// both models. Cell models: Yosys's intel_alm/common/*_sim.v. Tools: yosys,
// iverilog and vvp on PATH (the dev shell has them). Exit 0 when no output
// differs in any cycle and the outputs change at least once.
#include "cmd/commands.h"
#include "constraints/constraints.h"
#include "netlist/netlist.h"
#include "util/text.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <dirent.h>
#include <map>
#include <memory>
#include <sys/stat.h>
#include <unistd.h>

namespace qcv {

namespace {

std::string run_capture(const std::string &cmd, int &rc) {
  std::string out;
  FILE *f = popen((cmd + " 2>&1").c_str(), "r");
  if (!f) {
    rc = -1;
    return out;
  }
  char buf[4096];
  size_t n;
  while ((n = fread(buf, 1, sizeof buf, f)) > 0)
    out.append(buf, n);
  int st = pclose(f);
  rc = WIFEXITED(st) ? WEXITSTATUS(st) : -1;
  return out;
}

std::string shq(const std::string &s) {
  std::string r = "'";
  for (char c : s)
    r += c == '\'' ? std::string("'\\''") : std::string(1, c);
  return r + "'";
}

// Verilog identifier for a port name (escaped when it is not a plain one).
std::string vid(const std::string &n) {
  bool plain = !n.empty() && (isalpha((unsigned char)n[0]) || n[0] == '_');
  for (char c : n)
    plain &= isalnum((unsigned char)c) || c == '_' || c == '$';
  return plain ? n : "\\" + n + " ";
}

} // namespace

int cmd_bitsim(int argc, char **argv) {
  std::string rbf, rtl, sdc, pins, top, work = "bitsim.work";
  long cycles = 2000;
  int seed = 1;
  std::string ref_netlist;
  std::vector<std::string> extra_models;
  for (int i = 0; i < argc; i++) {
    std::string a = argv[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= argc)
        throw Error("bitsim: " + a + " needs a value");
      return argv[++i];
    };
    if (a == "--rtl")
      rtl = val();
    else if (a == "--sdc")
      sdc = val();
    else if (a == "--pins")
      pins = val();
    else if (a == "--top")
      top = val();
    else if (a == "--cycles")
      cycles = atol(val().c_str());
    else if (a == "--seed")
      seed = atoi(val().c_str());
    else if (a == "-o")
      work = val();
    else if (a == "--ref-netlist")
      ref_netlist = val();
    else if (a == "--models") { // F2c: simulation models of black boxes (soc_system), for both sides
      std::string v = val();      // split() returns views into it
      for (auto &m : split(v, ','))
        extra_models.push_back(std::string(m));
    }
    else if (a[0] != '-' && rbf.empty())
      rbf = a;
    else {
      fprintf(stderr, "usage: qcvfitter bitsim <in.rbf> --rtl <dir|file.v> --sdc f [--pins f.pin] [--top T]\n"
                      "                        [--cycles N] [--seed S] [-o workdir] [--ref-netlist j] [--models a.v,b.v]\n");
      return 1;
    }
  }
  if (rbf.empty() || rtl.empty() || sdc.empty()) {
    fprintf(stderr, "bitsim: needs <in.rbf>, --rtl and --sdc\n");
    return 1;
  }
  mkdir(work.c_str(), 0755);
  Timer t;
  // RTL sources.
  std::vector<std::string> srcs;
  struct stat st;
  if (stat(rtl.c_str(), &st) == 0 && S_ISDIR(st.st_mode)) {
    if (DIR *d = opendir(rtl.c_str())) {
      while (dirent *e = readdir(d)) {
        std::string n = e->d_name;
        if ((n.size() > 2 && n.substr(n.size() - 2) == ".v") || (n.size() > 3 && n.substr(n.size() - 3) == ".sv"))
          srcs.push_back(rtl + "/" + n);
      }
      closedir(d);
    }
    std::sort(srcs.begin(), srcs.end());
  } else
    for (auto &s : split(rtl, ','))
      srcs.push_back(std::string(s));
  if (srcs.empty())
    throw Error("bitsim: no RTL sources in " + rtl);
  if (top.empty()) {
    // TOP_LEVEL_ENTITY of a .qsf next to the RTL, else "top".
    std::string dir = srcs[0].substr(0, srcs[0].rfind('/') == std::string::npos ? 0 : srcs[0].rfind('/'));
    if (DIR *d = opendir(dir.empty() ? "." : dir.c_str())) {
      while (dirent *e = readdir(d)) {
        std::string n = e->d_name;
        if (n.size() > 4 && n.substr(n.size() - 4) == ".qsf" && top.empty()) {
          Qsf q = read_qsf((dir.empty() ? "" : dir + "/") + n);
          top = q.top;
        }
      }
      closedir(d);
    }
    if (top.empty())
      top = "top";
  }

  // 1. decode
  std::string dec = work + "/dec";
  {
    std::vector<std::string> a = {rbf, "-o", dec};
    if (!pins.empty())
      a.insert(a.end(), {"--pin", pins});
    std::vector<char *> av;
    for (auto &x : a)
      av.push_back(x.data());
    printf("bitsim: unfit %s\n", rbf.c_str());
    fflush(stdout);
    int rc = cmd_unfit(int(a.size()), av.data());
    fflush(stdout);
    if (rc != 0) {
      printf("bitsim: FAIL: unfit exited %d (the decoder could not explain every bit)\n", rc);
      return rc;
    }
  }
  Netlist dn = read_yosys_json(dec + ".json");
  Sdc S = read_sdc(sdc);

  // 2. clocks and stimulus
  struct Clk {
    std::string port;
    double half_ns;
  };
  std::vector<Clk> clocks;
  for (const auto &c : S.clocks)
    for (const auto &p : c.targets.patterns)
      clocks.push_back({p, c.period_ns / 2});
  if (clocks.empty())
    throw Error("bitsim: the .sdc defines no clock on a port");
  auto is_clock = [&](const std::string &p) {
    for (auto &c : clocks)
      if (c.port == p)
        return true;
    return false;
  };
  std::vector<std::pair<std::string, int>> ins, outs, ios;
  for (const auto &p : dn.ports) {
    if (p.dir == PinDir::IN)
      ins.push_back({p.name, int(p.nets.size())});
    else if (p.dir == PinDir::OUT)
      outs.push_back({p.name, int(p.nets.size())});
    else
      ios.push_back({p.name, int(p.nets.size())});
  }
  for (size_t k = 0; k < clocks.size();) {
    bool f = false;
    for (auto &i : ins)
      f |= i.first == clocks[k].port;
    bool in_design = false; // a clock on a port of no pad (altera_reserved_tck: the hard JTAG block's)
    for (auto &p : dn.ports)
      in_design |= p.name == clocks[k].port;
    if (!f && in_design)
      throw Error("bitsim: clock " + clocks[k].port + " is not an input of the decoded netlist (pin names: --pins)");
    if (!f) {
      printf("bitsim: clock %s is on no pin of the design (not stimulated)\n", clocks[k].port.c_str());
      clocks.erase(clocks.begin() + long(k));
    } else
      k++;
  }
  if (clocks.empty())
    throw Error("bitsim: no .sdc clock is on a pin of the design");
  std::string tb = "`timescale 1ns/1ps\nmodule tb;\n";
  for (auto &i : ins)
    tb += "  reg [" + std::to_string(i.second - 1) + ":0] i_" + i.first + " = 0;\n";
  for (auto &o : outs)
    tb += "  wire [" + std::to_string(o.second - 1) + ":0] r_" + o.first + ", d_" + o.first + ";\n";
  for (auto &o : ios) // the board's pull-ups (I2C): a released open-drain line reads 1
    tb += "  tri1 [" + std::to_string(o.second - 1) + ":0] r_" + o.first + ", d_" + o.first + ";\n";
  for (auto &c : clocks) {
    char b[160];
    snprintf(b, sizeof b, "  always #%.3f i_%s = ~i_%s;\n", c.half_ns, c.port.c_str(), c.port.c_str());
    tb += b;
  }
  std::string cr, cd;
  for (auto &i : ins) {
    cr += std::string(cr.empty() ? "" : ", ") + "." + vid(i.first) + "(i_" + i.first + ")";
    cd += std::string(cd.empty() ? "" : ", ") + "." + vid(i.first) + "(i_" + i.first + ")";
  }
  outs.insert(outs.end(), ios.begin(), ios.end()); // compared like outputs
  for (auto &o : outs) {
    cr += std::string(cr.empty() ? "" : ", ") + "." + vid(o.first) + "(r_" + o.first + ")";
    cd += std::string(cd.empty() ? "" : ", ") + "." + vid(o.first) + "(d_" + o.first + ")";
  }
  tb += "  " + (ref_netlist.empty() ? vid(top) : std::string("refnl")) + " ref_i (" + cr + ");\n";
  tb += "  dut dut_i (" + cd + ");\n";
  tb += "  integer cyc, k, bad = 0, toggles = 0, seed = " + std::to_string(seed) + ";\n";
  tb += "  reg same, prev_valid = 0;\n  reg [4095:0] cur, prev;\n";
  tb += "  initial begin\n";
  tb += "    for (cyc = 0; cyc < " + std::to_string(cycles) + "; cyc = cyc + 1) begin\n";
  tb += "      @(posedge i_" + clocks[0].port + ");\n      #1;\n      same = 1; cur = 0;\n";
  for (auto &o : outs) {
    tb += "      if (r_" + o.first + " !== d_" + o.first + ") begin same = 0; if (bad < 5) $display(\"  " + o.first +
          ": reference %b decoded %b\", r_" + o.first + ", d_" + o.first + "); end\n";
    tb += "      cur = (cur << " + std::to_string(o.second) + ") | d_" + o.first + ";\n";
  }
  tb += "      if (prev_valid && cur !== prev) toggles = toggles + 1;\n";
  tb += "      prev = cur; prev_valid = 1;\n";
  tb += "      if (!same) begin\n        if (bad < 5) $display(\"cycle %0d differs\", cyc);\n        bad = bad + 1;\n"
        "      end\n";
  {
    // Inputs change a quarter period after the rising edge (plus an odd
    // offset), away from both edges of every clock with this period.
    char b[96];
    snprintf(b, sizeof b, "      #%.3f;\n", clocks[0].half_ns / 2 - 1 + 0.123);
    tb += b;
  }
  for (auto &i : ins) {
    if (is_clock(i.first))
      continue;
    tb += "      for (k = 0; k < " + std::to_string(i.second) + "; k = k + 1) if (($random(seed) & 15) == 0) i_" +
          i.first + "[k] = ~i_" + i.first + "[k];\n";
  }
  tb += "    end\n";
  tb += "    $display(\"cycles %0d differing %0d output-changes %0d\", " + std::to_string(cycles) + ", bad, toggles);\n";
  tb += "    $finish;\n  end\nendmodule\n";
  write_file(work + "/tb.v", tb);

  // 3. simulate
  int rc;
  std::string datdir = run_capture("yosys-config --datdir", rc);
  while (!datdir.empty() && (datdir.back() == '\n' || datdir.back() == ' '))
    datdir.pop_back();
  if (rc != 0)
    throw Error("bitsim: yosys-config not found (run in the dev shell)");
  std::string share = datdir + "/intel_alm/common";
  // qcvFitter's source tree (bitsim/prep.py, models): next to the binary's
  // build directory, or QCV_SRC.
  std::string qsrc;
  if (const char *e = getenv("QCV_SRC"))
    qsrc = e;
  else {
    char b[4096];
    ssize_t n = readlink("/proc/self/exe", b, sizeof b - 1);
    if (n > 0) {
      std::string exe(b, size_t(n));
      qsrc = exe.substr(0, exe.rfind('/')) + "/..";
    }
  }
  if (stat((qsrc + "/bitsim/prep.py").c_str(), &st) != 0)
    throw Error("bitsim: " + qsrc + "/bitsim/prep.py not found (set QCV_SRC to tools/qcvFitter)");
  // The decoded netlist: pads by their .pack keys, opaque stubs, models.
  std::string pw = work + "/prep";
  std::string o = run_capture("python3 " + shq(qsrc + "/bitsim/prep.py") + " unfit " + shq(dec) + " " + shq(pw), rc);
  if (rc != 0)
    throw Error("bitsim: prep.py failed:\n" + o);
  std::vector<std::string> models;
  std::string srcf = read_file(pw + "/sources.f"); // split() returns views into it
  for (auto &l : split(srcf, '\n')) {
    std::string f(l);
    if (!f.empty() && f[0] != '+' && f.find("bs_hub_none") == std::string::npos)
      models.push_back(f);
  }
  models.push_back(qsrc + "/src/blocks/pll/altera_pll_sim.v");
  models.push_back(qsrc + "/bitsim/models/qcv_jtag_idle.v");
  models.insert(models.end(), extra_models.begin(), extra_models.end());
  // The reference: the RTL, or a netlist written as Verilog.
  std::vector<std::string> refsrc = srcs;
  if (!ref_netlist.empty()) {
    Netlist rn = read_yosys_json(ref_netlist);
    std::string ys = "yosys -q -p " + shq("read_json " + ref_netlist + "; rename " + rn.top +
                                          " refnl; write_verilog -noattr " + work + "/refnl.v");
    o = run_capture(ys, rc);
    if (rc != 0)
      throw Error("bitsim: yosys failed on the reference netlist:\n" + o);
    refsrc = {work + "/refnl.v"};
  }
  std::string iv = "iverilog -g2012 -o " + shq(work + "/sim") + " -s tb " + shq(work + "/tb.v");
  for (auto &s : refsrc)
    iv += " " + shq(s);
  for (auto &m : models)
    iv += " " + shq(m);
  o = run_capture(iv, rc);
  if (rc != 0)
    throw Error("bitsim: iverilog failed:\n" + o);
  o = run_capture("vvp -n " + shq(work + "/sim"), rc);
  long bad = -1, changes = -1, ncyc = -1;
  for (auto &line : split(o, '\n')) {
    std::string l(line);
    if (l.find("cycles ") == 0)
      sscanf(l.c_str(), "cycles %ld differing %ld output-changes %ld", &ncyc, &bad, &changes);
    else if (!l.empty() && l.find("$finish") == std::string::npos)
      printf("bitsim: %s\n", l.c_str());
  }
  printf("bitsim: %zu inputs (%zu clocks), %zu outputs; cycles %ld differing %ld output-changes %ld; %.2f s\n",
         ins.size(), clocks.size(), outs.size(), ncyc, bad, changes, t.secs());
  if (ncyc != cycles || bad != 0) {
    printf("bitsim: FAIL\n");
    return 3;
  }
  if (changes <= 0) {
    printf("bitsim: FAIL: outputs never change, the comparison would prove nothing\n");
    return 3;
  }
  printf("bitsim: PASS\n");
  return 0;
}

} // namespace qcv
