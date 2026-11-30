#include "blocks/hps/hps_map.h"
#include "formats/common.h"

#include <cstdio>

namespace qcv {
namespace hps {

const std::vector<StubPort> &stub_ports() {
  // tools/qfit/yosys/stubs.sv, module soc_system (same order).
  static const std::vector<StubPort> p = {
      {"clk_clk", 1, 0},
      {"reset_reset_n", 1, 0},
      {"f2h_sdram0_address", 27, 0},
      {"f2h_sdram0_burstcount", 8, 0},
      {"f2h_sdram0_waitrequest", 1, 1},
      {"f2h_sdram0_readdata", 256, 1},
      {"f2h_sdram0_readdatavalid", 1, 1},
      {"f2h_sdram0_read", 1, 0},
      {"f2h_sdram1_address", 27, 0},
      {"f2h_sdram1_burstcount", 8, 0},
      {"f2h_sdram1_waitrequest", 1, 1},
      {"f2h_sdram1_writedata", 256, 0},
      {"f2h_sdram1_byteenable", 32, 0},
      {"f2h_sdram1_write", 1, 0},
      {"h2f_reset_reset_n", 1, 1},
      {"memory_mem_a", 15, 1},
      {"memory_mem_ba", 3, 1},
      {"memory_mem_ck", 1, 1},
      {"memory_mem_ck_n", 1, 1},
      {"memory_mem_cke", 1, 1},
      {"memory_mem_cs_n", 1, 1},
      {"memory_mem_ras_n", 1, 1},
      {"memory_mem_cas_n", 1, 1},
      {"memory_mem_we_n", 1, 1},
      {"memory_mem_reset_n", 1, 1},
      {"memory_mem_dq", 32, 2},
      {"memory_mem_dqs", 4, 2},
      {"memory_mem_dqs_n", 4, 2},
      {"memory_mem_odt", 1, 1},
      {"memory_mem_dm", 4, 1},
      {"memory_oct_rzqin", 1, 0},
  };
  return p;
}

const StubPort *find_stub_port(const std::string &name) {
  for (auto &p : stub_ports())
    if (p.name == name)
      return &p;
  return nullptr;
}

bool is_soc_system_type(const std::string &type) {
  // Yosys may prefix the module name with '\' or uniquify a parametrised copy ($paramod...).
  return type == "soc_system" || type == "\\soc_system" || type.find("soc_system") != std::string::npos;
}

Site fixed_site() { return Site{CV::HPS_FPGA2SDRAM, F2SDRAM_X, F2SDRAM_Y, 0}; }

bool is_hps_block(block_type_t bt) {
  const char *n = CV::block_type_names[bt];
  return n[0] == 'H' && n[1] == 'P' && n[2] == 'S' && n[3] == '_';
}

static pnode_t f2s(port_type_t pt, int bi, int pi) {
  return CV::pnode(CV::HPS_FPGA2SDRAM, CV::xy2pos(F2SDRAM_X, F2SDRAM_Y), pt, bi, pi);
}

static PortMap build() {
  PortMap M;
  auto in = [&](const char *port, int bit, pnode_t pn) { M.in.push_back(Conn{port, bit, pn, false}); };
  auto out = [&](const char *port, int bit, pnode_t pn, bool inv = false) { M.out.push_back(Conn{port, bit, pn, inv}); };
  auto tie = [&](pnode_t pn, bool v, bool shell) { M.ties.push_back(Tie{pn, v, shell}); };

  // clk_clk drives f2h_sdram0_clk and f2h_sdram1_clk (soc_system.v); in
  // fpga_interfaces sdram0_clk -> cmd_port_clk_0, rd_clk_0..3 and
  // sdram1_clk -> cmd_port_clk_1, wr_clk_0..3.
  in("clk_clk", 0, f2s(CV::CMD_PORT_CLK, 0, -1));
  in("clk_clk", 0, f2s(CV::CMD_PORT_CLK, 1, -1));
  for (int k = 0; k < 4; k++) {
    in("clk_clk", 0, f2s(CV::RD_CLK, k, -1));
    in("clk_clk", 0, f2s(CV::WR_CLK, k, -1));
  }
  // Command port 0 (read): cmd_data_0 = {18'b0, burstcount, 5'b0, address, 1'b0 (write), read};
  // cmd_valid_0 = read; waitrequest = !cmd_ready_0.
  // Command port 1 (write): cmd_data_1 = {18'b0, burstcount, 5'b0, address, write, 1'b0 (read)};
  // cmd_valid_1 = write; waitrequest = !cmd_ready_1.
  for (int p = 0; p < 2; p++) {
    std::string pre = "f2h_sdram" + std::to_string(p) + "_";
    for (int i = 0; i < 27; i++)
      M.in.push_back(Conn{pre + "address", i, f2s(CV::CMD_DATA, p, 2 + i)});
    for (int i = 0; i < 8; i++)
      M.in.push_back(Conn{pre + "burstcount", i, f2s(CV::CMD_DATA, p, 34 + i)});
    std::string rw = pre + (p == 0 ? "read" : "write");
    M.in.push_back(Conn{rw, 0, f2s(CV::CMD_DATA, p, p == 0 ? 0 : 1)});
    M.in.push_back(Conn{rw, 0, f2s(CV::CMD_VALID, p, -1)});
    tie(f2s(CV::CMD_DATA, p, p == 0 ? 1 : 0), false, false);
    for (int i = 29; i <= 33; i++)
      tie(f2s(CV::CMD_DATA, p, i), false, false);
    for (int i = 42; i <= 59; i++)
      tie(f2s(CV::CMD_DATA, p, i), false, false);
    M.out.push_back(Conn{pre + "waitrequest", 0, f2s(CV::CMD_READY, p, -1), true});
  }
  // Read data: rd_data_k[63:0] = readdata[64k+63:64k]; readdatavalid = rd_valid_3; rd_ready_k = 1.
  for (int k = 0; k < 4; k++) {
    for (int j = 0; j < 64; j++)
      out("f2h_sdram0_readdata", 64 * k + j, f2s(CV::RD_DATA, k, j));
    tie(f2s(CV::RD_READY, k, -1), true, false);
  }
  out("f2h_sdram0_readdatavalid", 0, f2s(CV::RD_VALID, 3, -1));
  // Write data: wr_data_k = {2'b0, byteenable[8k+7:8k], 16'b0, writedata[64k+63:64k]}; wrack_ready_1 = 1.
  for (int k = 0; k < 4; k++) {
    for (int j = 0; j < 64; j++)
      in("f2h_sdram1_writedata", 64 * k + j, f2s(CV::WR_DATA, k, j));
    for (int j = 0; j < 8; j++)
      in("f2h_sdram1_byteenable", 8 * k + j, f2s(CV::WR_DATA, k, 80 + j));
    for (int j = 64; j < 80; j++)
      tie(f2s(CV::WR_DATA, k, j), false, false);
    for (int j = 88; j < 90; j++)
      tie(f2s(CV::WR_DATA, k, j), false, false);
  }
  tie(f2s(CV::WRACK_READY, 1, -1), true, false);

  // The f2sdram port configuration (cfg_* of the primitive), in the shell.
  struct Cfg {
    port_type_t pt;
    int width;
    uint32_t value;
  };
  static const Cfg cfg[] = {
      {CV::CFG_RFIFO_CPORT_MAP, 16, 0x0000}, {CV::CFG_WFIFO_CPORT_MAP, 16, 0x1111},
      {CV::CFG_PORT_WIDTH, 12, 0x00f},       {CV::CFG_AXI_MM_SELECT, 6, 0x00},
      {CV::CFG_CPORT_RFIFO_MAP, 18, 0x0000}, {CV::CFG_CPORT_TYPE, 12, 0x006},
      {CV::CFG_CPORT_WFIFO_MAP, 18, 0x0000},
  };
  for (auto &c : cfg)
    for (int i = 0; i < c.width; i++)
      tie(f2s(c.pt, -1, i), (c.value >> i) & 1, true);
  // boot_from_fpga: ready 0, on_failure 0, bsel_en 0, csel_en 0, csel 2'b01, bsel 3'b001 (shell).
  pos_t boot = CV::xy2pos(52, 74);
  tie(CV::pnode(CV::HPS_BOOT, boot, CV::BOOT_FROM_FPGA_READY, -1, -1), false, true);
  tie(CV::pnode(CV::HPS_BOOT, boot, CV::BOOT_FROM_FPGA_ON_FAILURE, -1, -1), false, true);
  tie(CV::pnode(CV::HPS_BOOT, boot, CV::BSEL_EN, -1, -1), false, true);
  tie(CV::pnode(CV::HPS_BOOT, boot, CV::CSEL_EN, -1, -1), false, true);
  for (int i = 0; i < 2; i++)
    tie(CV::pnode(CV::HPS_BOOT, boot, CV::CSEL, -1, i), i == 0, true);
  for (int i = 0; i < 3; i++)
    tie(CV::pnode(CV::HPS_BOOT, boot, CV::BSEL, -1, i), i == 0, true);
  // debug_apb: DBG_APB_DISABLE 0, P_CLK_EN 0 (shell).
  pos_t dbg = CV::xy2pos(52, 80);
  tie(CV::pnode(CV::HPS_DBG_APB, dbg, CV::DBG_APB_DISABLE, -1, -1), false, true);
  tie(CV::pnode(CV::HPS_DBG_APB, dbg, CV::P_CLK_EN, -1, -1), false, true);
  // clocks_resets: f2h_pending_rst_ack, f2h_warm/dbg/cold_rst_req_n all 1.
  pos_t cr = CV::xy2pos(52, 78);
  for (port_type_t pt : {CV::F2H_PENDING_RST_ACK, CV::F2H_WARM_RST_REQ_N, CV::F2H_DBG_RST_REQ_N, CV::F2H_COLD_RST_REQ_N})
    tie(CV::pnode(CV::HPS_CLOCKS_RESETS, cr, pt, -1, -1), true, false);
  // tpiu traceclk_ctl 1; fpga2hps / hps2fpga port_size_config 2'b11.
  tie(CV::pnode(CV::HPS_TPIU_TRACE, CV::xy2pos(52, 39), CV::TRACECLK_CTL, -1, -1), true, false);
  for (int i = 0; i < 2; i++) {
    tie(CV::pnode(CV::HPS_FPGA2HPS, CV::xy2pos(52, 45), CV::PORT_SIZE_CONFIG, -1, i), true, false);
    tie(CV::pnode(CV::HPS_HPS2FPGA, CV::xy2pos(52, 47), CV::PORT_SIZE_CONFIG, -1, i), true, false);
  }
  M.h2f_reset_src = CV::pnode(CV::HPS_CLOCKS, CV::xy2pos(CLOCKS_P_X, CLOCKS_P_Y), CV::S2F_CLK_R, -1, 0);
  return M;
}

const PortMap &port_map() {
  static const PortMap m = build();
  return m;
}

std::string pn_text(pnode_t p) { return portnode_name(PortNode::from(p)); }

std::string map_table(const CV &cv) {
  const PortMap &M = port_map();
  std::string o = "# soc_system port bit, direction, HPS block port, routing node\n";
  char b[256];
  for (auto &c : M.in) {
    rnode_t rn = cv.pnode_to_rnode(c.pn);
    snprintf(b, sizeof b, "%s[%d] in %s %s\n", c.port.c_str(), c.bit, pn_text(c.pn).c_str(),
             rn ? rnode_name(rn).c_str() : "-");
    o += b;
  }
  for (auto &c : M.out) {
    rnode_t rn = cv.pnode_to_rnode(c.pn);
    snprintf(b, sizeof b, "%s[%d] out %s %s%s\n", c.port.c_str(), c.bit, pn_text(c.pn).c_str(),
             rn ? rnode_name(rn).c_str() : "-", c.inv ? " inverted" : "");
    o += b;
  }
  snprintf(b, sizeof b, "h2f_reset_reset_n[0] out %s (dedicated to CMUXHG/CMUXHR(89,35) PLLIN.0; RIGHT_CLOCK_SEL[%d]=%d)\n",
           pn_text(M.h2f_reset_src).c_str(), M.h2f_reset_sel_idx, M.h2f_reset_sel);
  o += b;
  o += "reset_reset_n[0] in - (not connected in the generated soc_system.v)\n";
  o += "# constant ties (value; shell = recorded in the shell image, asm = generated)\n";
  for (auto &t : M.ties) {
    rnode_t rn = cv.pnode_to_rnode(t.pn);
    snprintf(b, sizeof b, "tie %s %s %d %s\n", pn_text(t.pn).c_str(), rn ? rnode_name(rn).c_str() : "-", t.value,
             t.shell ? "shell" : "asm");
    o += b;
  }
  return o;
}

} // namespace hps
} // namespace qcv
