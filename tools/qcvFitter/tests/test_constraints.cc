// .qsf and .sdc readers on hw/fdtd2d's files, the calibration designs, and
// synthetic corner cases (unknown commands must be reported).
#include "check.h"
#include "constraints/constraints.h"

using namespace qcv;

static void test_fdtd2d_qsf() {
  Qsf q = read_qsf(QCV_REPO_ROOT "/hw/fdtd2d/fdtd2d.qsf");
  CHECK_EQ(q.device, std::string("5CSEBA6U23I7"));
  CHECK_EQ(q.family, std::string("Cyclone V"));
  CHECK_EQ(q.top, std::string("fdtd2d_top"));
  CHECK_EQ(q.locations.size(), size_t(46));
  CHECK_EQ(q.instances.size(), size_t(281));
  CHECK_EQ(q.globals.size(), size_t(27));
  CHECK(q.unknown.empty());
  for (auto &u : q.unknown)
    fprintf(stderr, "  unknown: %s\n", u.c_str());
  CHECK_EQ(q.location("LED[3]"), std::string("PIN_V15"));
  CHECK_EQ(q.location("FPGA_CLK1_50"), std::string("PIN_V11"));
  CHECK_EQ(q.location("NOPE"), std::string(""));
  auto key = q.assignments("KEY[1]");                 // via KEY[*]
  CHECK_EQ(key["IO_STANDARD"], std::string("3.3-V LVTTL"));
  auto d5 = q.assignments("HDMI_TX_D[5]");            // via HDMI_* and HDMI_TX_D[*]
  CHECK_EQ(d5["IO_STANDARD"], std::string("3.3-V LVTTL"));
  CHECK_EQ(d5["FAST_OUTPUT_REGISTER"], std::string("ON"));
  auto a0 = q.assignments("HPS_DDR3_ADDR[0]");
  CHECK_EQ(a0["CURRENT_STRENGTH_NEW"], std::string("MAXIMUM CURRENT"));
  CHECK_EQ(a0["IO_STANDARD"], std::string("SSTL-15 CLASS I"));
  bool tagged = false;
  for (const auto &a : q.instances)
    tagged |= a.to == "HPS_DDR3_ADDR[0]" && a.tag == "__hps_sdram_p0";
  CHECK(tagged);
  CHECK_EQ(q.global("SYSTEMVERILOG_FILE").size(), size_t(12));
  CHECK_EQ(q.global("SDC_FILE").at(0), std::string("fdtd2d.sdc"));
}

static void test_calib() {
  for (const char *d : {"calib1", "calib_logic", "calib_arith"}) {
    std::string dir = std::string(QCV_TEST_DIR) + "/designs/" + d;
    Qsf q = read_qsf(dir + "/calib.qsf");
    CHECK_EQ(q.top, std::string("calib"));
    CHECK_EQ(q.location("clk"), std::string("PIN_V11"));
    CHECK_EQ(q.assignments("q_out[7]")["IO_STANDARD"], std::string("3.3-V LVTTL"));
    CHECK(q.unknown.empty());
    Sdc s = read_sdc(dir + "/calib.sdc");
    CHECK_EQ(s.clocks.size(), size_t(1));
    CHECK_EQ(s.clocks[0].name, std::string("clk"));   // no -name: the target names it
    CHECK_EQ(s.clocks[0].period_ns, 20.0);
    CHECK(s.unknown.empty());
  }
}

static void test_fdtd2d_sdc() {
  Sdc s = read_sdc(QCV_REPO_ROOT "/hw/fdtd2d/fdtd2d.sdc");
  CHECK(s.unknown.empty());
  for (auto &u : s.unknown)
    fprintf(stderr, "  unknown: %s\n", u.c_str());
  CHECK_EQ(s.clocks.size(), size_t(2));
  CHECK_EQ(s.clocks[0].name, std::string("clk50"));
  CHECK_EQ(s.clocks[0].period_ns, 20.0);
  CHECK_EQ(s.clocks[0].targets.kind, std::string("get_ports"));
  CHECK(s.clocks[0].targets.patterns == std::vector<std::string>{"FPGA_CLK1_50"});
  CHECK_EQ(s.clocks[1].period_ns, 33.333);
  CHECK(s.derive_pll_clocks && s.derive_clock_uncertainty);
  CHECK_EQ(s.groups.size(), size_t(1));
  CHECK(s.groups[0].kind == SdcClockGroups::ASYNCHRONOUS);
  CHECK_EQ(s.groups[0].groups[0].kind, std::string("get_clocks"));
  CHECK_EQ(s.exceptions.size(), size_t(3));
  CHECK(s.exceptions[0].kind == SdcException::FALSE_PATH);
  CHECK_EQ(s.exceptions[0].from.at(0).patterns.size(), size_t(5));
  CHECK_EQ(s.exceptions[0].from.at(0).patterns[0], std::string("KEY[*]"));
  CHECK_EQ(s.exceptions[1].to.at(0).patterns.size(), size_t(3));
  CHECK_EQ(s.exceptions[2].to.at(0).patterns.size(), size_t(5));
}

static void test_synthetic() {
  const char *sdc = "# comment\n"
                    "create_clock -name c -period 10 -waveform {0 5} [get_ports {clk}] ; set_false_path -to [get_ports x]\n"
                    "create_generated_clock -name g -source [get_pins pll|refclk] -multiply_by 3 -divide_by 2 \\\n"
                    "    [get_pins pll|out[0]]\n"
                    "set_multicycle_path -setup -end 2 -from [get_registers a*] -to [get_registers b*]\n"
                    "set_input_delay -clock [get_clocks c] -max 1.5 [get_ports din*]\n"
                    "set_max_delay -from [get_ports a] 4.0\n"
                    "set_clock_uncertainty -setup 0.1 -from [get_clocks c] -to [get_clocks c]\n"
                    "set foo 3\n"
                    "set_false_path -bogus_option [get_ports y]\n"
                    "create_clock -name nope [get_ports z]\n";
  Sdc s = parse_sdc(sdc, "syn.sdc");
  CHECK_EQ(s.clocks.size(), size_t(1));
  CHECK(s.clocks[0].waveform == (std::vector<double>{0, 5}));
  CHECK_EQ(s.generated.size(), size_t(1));
  CHECK_EQ(s.generated[0].multiply_by, 3);
  CHECK_EQ(s.generated[0].divide_by, 2);
  CHECK_EQ(s.generated[0].targets.patterns.at(0), std::string("pll|out[0]"));
  CHECK_EQ(s.exceptions.size(), size_t(3));
  CHECK(s.exceptions[1].kind == SdcException::MULTICYCLE && s.exceptions[1].value == 2 && s.exceptions[1].setup);
  CHECK(s.exceptions[2].kind == SdcException::MAX_DELAY && s.exceptions[2].value == 4.0);
  CHECK_EQ(s.io_delays.size(), size_t(1));
  CHECK_EQ(s.io_delays[0].clock, std::string("c"));
  CHECK_EQ(s.uncertainties.size(), size_t(1));
  // "set foo 3", the bad option and the clock without -period are reported with their line.
  CHECK_EQ(s.unknown.size(), size_t(3));
  CHECK(s.unknown.size() == 3 && s.unknown[0].find("syn.sdc:9:") == 0);

  const char *qsf = "set_global_assignment -name DEVICE 5CSEBA6U23I7\n"
                    "set_location_assignment PIN_A1 -to \"sig[0]\"\n"
                    "set_instance_assignment -name IO_STANDARD \"2.5 V\" -to sig*\n"
                    "set_instance_assignment -name IO_STANDARD \"1.8 V\" -to sig[1]\n"
                    "set_user_option -name X Y\n"
                    "set_instance_assignment -name A\n";
  Qsf q = parse_qsf(qsf, "syn.qsf");
  CHECK_EQ(q.location("sig[0]"), std::string("PIN_A1"));
  CHECK_EQ(q.assignments("sig[0]")["IO_STANDARD"], std::string("2.5 V"));
  CHECK_EQ(q.assignments("sig[1]")["IO_STANDARD"], std::string("1.8 V")); // exact beats wildcard
  CHECK_EQ(q.unknown.size(), size_t(2));

  CHECK(glob_match("KEY[*]", "KEY[0]"));
  CHECK(!glob_match("KEY[*]", "KEYS"));
  CHECK(glob_match("HDMI_*", "HDMI_TX_D[3]"));
  CHECK(glob_match("a?c", "abc"));
  CHECK_THROWS(parse_sdc("create_clock -period 1 {unterminated\n", "x"));
}

int main() {
  test_fdtd2d_qsf();
  test_calib();
  test_fdtd2d_sdc();
  test_synthetic();
  return check_result("constraints");
}
