// Simulation stand-in for the soc_system black box (H2, docs/hps.md): the
// stub's ports (tools/qfit/yosys/stubs.sv), with hw/fdtd2d/sim/ddr_model.sv
// behind the two f2sdram ports, as hw/fdtd2d/sim/sim_top.sv uses it. A
// netlist decoded by `qcvfitter unfit` has a `soc_system` cell `u_soc` with
// exactly these ports; compile this file, ddr_model.sv and fdtd_pkg.sv with
// it. The HPS reset is modelled as released after POR_CYCLES clocks
// (h2f_reset_reset_n rises then; ddr_model sees its reset until then). The
// DDR3 pins are not modelled (outputs 0, inouts undriven).
module soc_system #(
    parameter int POR_CYCLES = 8,
    parameter int ENABLE_AT  = 0
) (
    input  wire         clk_clk,
    input  wire         reset_reset_n,
    input  wire [26:0]  f2h_sdram0_address,
    input  wire [7:0]   f2h_sdram0_burstcount,
    output wire         f2h_sdram0_waitrequest,
    output wire [255:0] f2h_sdram0_readdata,
    output wire         f2h_sdram0_readdatavalid,
    input  wire         f2h_sdram0_read,
    input  wire [26:0]  f2h_sdram1_address,
    input  wire [7:0]   f2h_sdram1_burstcount,
    output wire         f2h_sdram1_waitrequest,
    input  wire [255:0] f2h_sdram1_writedata,
    input  wire [31:0]  f2h_sdram1_byteenable,
    input  wire         f2h_sdram1_write,
    output wire         h2f_reset_reset_n,
    output wire [14:0]  memory_mem_a,
    output wire [2:0]   memory_mem_ba,
    output wire         memory_mem_ck,
    output wire         memory_mem_ck_n,
    output wire         memory_mem_cke,
    output wire         memory_mem_cs_n,
    output wire         memory_mem_ras_n,
    output wire         memory_mem_cas_n,
    output wire         memory_mem_we_n,
    output wire         memory_mem_reset_n,
    inout  wire [31:0]  memory_mem_dq,
    inout  wire [3:0]   memory_mem_dqs,
    inout  wire [3:0]   memory_mem_dqs_n,
    output wire         memory_mem_odt,
    output wire [3:0]   memory_mem_dm,
    input  wire         memory_oct_rzqin
);
    logic [7:0] por = '0;
    always_ff @(posedge clk_clk)
        if (por != 8'(POR_CYCLES)) por <= por + 1'b1;
    wire rst = (por != 8'(POR_CYCLES)) || !reset_reset_n;
    assign h2f_reset_reset_n = !rst;

    ddr_model #(.ENABLE_AT(ENABLE_AT)) u_ddr (
        .clk(clk_clk), .rst,
        .rd_address(f2h_sdram0_address), .rd_burstcount(f2h_sdram0_burstcount), .rd_read(f2h_sdram0_read),
        .rd_waitrequest(f2h_sdram0_waitrequest), .rd_readdata(f2h_sdram0_readdata),
        .rd_readdatavalid(f2h_sdram0_readdatavalid),
        .wr_address(f2h_sdram1_address), .wr_burstcount(f2h_sdram1_burstcount), .wr_write(f2h_sdram1_write),
        .wr_waitrequest(f2h_sdram1_waitrequest), .wr_writedata(f2h_sdram1_writedata),
        .wr_byteenable(f2h_sdram1_byteenable));

    assign {memory_mem_a, memory_mem_ba, memory_mem_ck, memory_mem_ck_n, memory_mem_cke, memory_mem_cs_n,
            memory_mem_ras_n, memory_mem_cas_n, memory_mem_we_n, memory_mem_reset_n, memory_mem_odt,
            memory_mem_dm} = '0;
    wire unused = &{1'b0, memory_oct_rzqin, memory_mem_dq, memory_mem_dqs, memory_mem_dqs_n};
endmodule
