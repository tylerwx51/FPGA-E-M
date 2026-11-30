// bitsim: pin-level harness top (docs/bitsim.md). The design under test is
// module `dut` with the board top's pins: the RTL top elaborated by Yosys
// (prep.py rtl), or the netlist `qcvfitter unfit` decoded from a bitstream
// (prep.py unfit). Everything outside the fabric is here or in the C++
// testbench (tb.cpp):
//
//   clk50, pll_clk, pll_locked  50 MHz pin and the PLL outputs, from C++
//                               (bs_pll.sv hands the PLL's parameters over)
//   tck, tms, tdi               JTAG pins; the hard TAP is in C++ (bs_jtag.sv)
//   key, sw, hdmi_int           push buttons, switches, ADV7513 interrupt
//   HDMI pins, LEDs             sampled by C++
//   I2C                         open-drain bus with pull-ups and an ADV7513
//                               register model (below)
//   HPS / DDR3                  the `soc_system` cell's model
//                               (src/blocks/hps/soc_system_sim.sv with
//                               hw/<design>/sim/ddr_model.sv) inside the DUT
//
// dump: on a rising edge (`BS_SOC: the soc_system instance, from prep.py) the DDR model's first DUMP_WORDS words go to
// sim_fields.hex ($writememh, as hw/fdtd2d/sim/sim_top.sv does). BS_HPS (prep.py) is defined for designs with
// the HPS; without it there are no DDR pins and bs_dump writes the fields from on-chip RAM.
module bs_top #(
    parameter int DUMP_WORDS = 90112      // 512 x 704 cells / 4 cells per word
) (
    input  logic        clk50,
    input  logic [8:0]  pll_clk,
    input  logic        pll_locked,
    input  logic        tck,
    input  logic        tms,
    input  logic        tdi,
    input  logic [1:0]  key,
    input  logic [3:0]  sw,
    input  logic        hdmi_int,
    input  logic        dump,
    output logic [7:0]  led,
    output logic        hdmi_clk,
    output logic        hdmi_de,
    output logic        hdmi_hs,
    output logic        hdmi_vs,
    output logic [23:0] hdmi_d,
    output logic [7:0]  i2c_writes,      // register writes the ADV7513 model took
    output logic [7:0]  i2c_naks         // bytes it did not acknowledge (not addressed)
);
    wire scl, sda;
    pullup (scl);
    pullup (sda);

`ifdef BS_HPS
    wire [14:0] ddr_a;
    wire [2:0]  ddr_ba;
    wire [3:0]  ddr_dm;
    wire [31:0] ddr_dq;
    wire [3:0]  ddr_dqs_p, ddr_dqs_n;
    wire        ddr_cas_n, ddr_cke, ddr_ck_n, ddr_ck_p, ddr_cs_n, ddr_odt, ddr_ras_n, ddr_reset_n, ddr_we_n;

    dut u_dut (
        .FPGA_CLK1_50(clk50), .KEY(key), .SW(sw), .LED(led),
        .HDMI_TX_CLK(hdmi_clk), .HDMI_TX_D(hdmi_d), .HDMI_TX_DE(hdmi_de), .HDMI_TX_HS(hdmi_hs),
        .HDMI_TX_VS(hdmi_vs), .HDMI_TX_INT(hdmi_int), .HDMI_I2C_SCL(scl), .HDMI_I2C_SDA(sda),
        .HPS_DDR3_ADDR(ddr_a), .HPS_DDR3_BA(ddr_ba), .HPS_DDR3_CAS_N(ddr_cas_n), .HPS_DDR3_CKE(ddr_cke),
        .HPS_DDR3_CK_N(ddr_ck_n), .HPS_DDR3_CK_P(ddr_ck_p), .HPS_DDR3_CS_N(ddr_cs_n), .HPS_DDR3_DM(ddr_dm),
        .HPS_DDR3_DQ(ddr_dq), .HPS_DDR3_DQS_N(ddr_dqs_n), .HPS_DDR3_DQS_P(ddr_dqs_p), .HPS_DDR3_ODT(ddr_odt),
        .HPS_DDR3_RAS_N(ddr_ras_n), .HPS_DDR3_RESET_N(ddr_reset_n), .HPS_DDR3_RZQ(1'b0), .HPS_DDR3_WE_N(ddr_we_n)
    );
`else
    // A commit without the HPS (8703173 .. ba384c5): no DDR pins.
    dut u_dut (
        .FPGA_CLK1_50(clk50), .KEY(key), .SW(sw), .LED(led),
        .HDMI_TX_CLK(hdmi_clk), .HDMI_TX_D(hdmi_d), .HDMI_TX_DE(hdmi_de), .HDMI_TX_HS(hdmi_hs),
        .HDMI_TX_VS(hdmi_vs), .HDMI_TX_INT(hdmi_int), .HDMI_I2C_SCL(scl), .HDMI_I2C_SDA(sda)
    );
`endif

    // The SLD hub when the DUT has none of its own (the RTL control; prep.py).
    bs_hub u_hub ();

`ifdef BS_HPS
    always @(posedge dump)
        $writememh("sim_fields.hex", `BS_SOC.u_ddr.mem, 0, DUMP_WORDS - 1);
`endif
    // Fields in on-chip RAM (commits without the HPS): bs_dump, written by
    // prep.py (the RTL's memories, or the decoded M10K blocks), on the same edge.
    bs_dump u_dump ();

    // ---- DDR command trace (+ddrtrace): every accepted read command and write
    // beat, numbered by clk_clk cycle, to ddr_trace.txt. Two runs of designs that
    // behave the same give the same file (bitsim/run.py --trace; docs/bitsim.md).
    bit tr;
    integer tfd;
    longint tcyc;
    initial begin
        tr = $test$plusargs("ddrtrace");
        tcyc = 0;
        if (tr) tfd = $fopen("ddr_trace.txt", "w");
    end
`ifdef BS_HPS
    always @(posedge `BS_SOC.clk_clk) begin
        tcyc <= tcyc + 1;
        if (tr) begin
            if (`BS_SOC.f2h_sdram0_read && !`BS_SOC.f2h_sdram0_waitrequest)
                $fwrite(tfd, "%0d R %h %0d\n", tcyc, `BS_SOC.f2h_sdram0_address, `BS_SOC.f2h_sdram0_burstcount);
            if (`BS_SOC.f2h_sdram1_write && !`BS_SOC.f2h_sdram1_waitrequest)
                $fwrite(tfd, "%0d W %h %0d %h\n", tcyc, `BS_SOC.f2h_sdram1_address, `BS_SOC.f2h_sdram1_burstcount,
                        `BS_SOC.f2h_sdram1_writedata);
        end
    end
`endif

    // ---- ADV7513 I2C register model ------------------------------------------
    // 7-bit address 0x39. Writes: sub-address, then data with auto-increment.
    // Reads (repeated start or a new transfer): from the current sub-address.
    // Power-up values of the registers adv7513_init reads: 0x42 = 0x60 (hot
    // plug and monitor sense), 0x3E = 0x10 (VIC 4), 0x9E = 0x10 (PLL locked).
    logic [7:0] regs [256];
    logic [7:0] sh, sub, rdata;
    int bitn, byten;
    logic addressed, rd_mode, sending, sda_low;
    initial begin
        for (int i = 0; i < 256; i++) regs[i] = 8'h00;
        regs[8'h42] = 8'h60;
        regs[8'h3E] = 8'h10;
        regs[8'h9E] = 8'h10;
        bitn = 0; byten = 0; addressed = 0; rd_mode = 0; sending = 0; sda_low = 0;
        i2c_writes = 0; i2c_naks = 0;
    end
    assign sda = sda_low ? 1'b0 : 1'bz;

    always @(negedge sda) if (scl) begin       // START (also repeated)
        bitn = 0; byten = 0; addressed = 0; rd_mode = 0; sending = 0;
    end
    always @(posedge sda) if (scl) begin       // STOP
        bitn = 0; byten = 0; sending = 0;
    end
    always @(posedge scl) begin
        if (bitn < 8) sh = {sh[6:0], sda};
        bitn = bitn + 1;
    end
    always @(negedge scl) begin
        sda_low = 1'b0;
        if (bitn == 8 && !sending) begin                 // a byte from the master: ACK it
            if (byten == 0) begin
                addressed = sh[7:1] == 7'h39;
                rd_mode = sh[0];
                if (addressed) sda_low = 1'b1; else i2c_naks = i2c_naks + 1;
            end else if (addressed) begin
                if (byten == 1) sub = sh;
                else begin regs[sub] = sh; sub = sub + 1; i2c_writes = i2c_writes + 1; end
                sda_low = 1'b1;
            end
            byten = byten + 1;
        end else if (bitn == 9) begin                    // after the ACK clock
            bitn = 0;
            if (sending) begin                           // one byte per read (the master NAKs it)
                sending = 0;
            end else if (addressed && rd_mode && byten == 1) begin
                sending = 1;
                rdata = regs[sub];
                sda_low = !rdata[7];
            end
        end else if (sending && bitn < 8) begin
            sda_low = !rdata[7 - bitn];
        end
    end
endmodule
