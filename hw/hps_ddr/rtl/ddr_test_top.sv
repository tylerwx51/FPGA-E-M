// HPS DDR3 bandwidth / integrity test over the f2sdram bridge (DE10-Nano).
//
// soc_system (make_soc.tcl) gives two 256-bit f2sdram ports clocked by clk_ddr:
// f2h_sdram0 read-only, f2h_sdram1 write-only. ddr_tester streams over them.
//
// JTAG source/probe "DDRT" (instance 0), read with scripts/ddr_test.tcl:
//   source[0]      go: a 0->1 edge starts a run
//   source[2:1]    mode: 0 write+verify, 1 read/verify, 2 write, 3 read+write
//   source[5:3]    log2 burst length (0..7 -> 1..128 beats)
//   source[7:6]    log2 size in MiB (0..3 -> 1..8 MiB per region)
//   source[15:8]   seed
//   probe = {status[7:0], runs[7:0], max_rd_pending[7:0],
//            first_err_exp, first_err_got, first_err_idx,
//            rd_cycles, wr_cycles, cycles, wr_beats, rd_beats, errors}   (9x32 + 24 = 312 bits)
//   status = {locked, h2f_rst_n, wr_waitrequest, rd_waitrequest, timed_out, done, busy, auto}
//
// After configuration the design starts a write+verify run by itself (mode 0,
// burst 32, 4 MiB, seed 0xA5) and repeats it after every timeout until one
// completes or a JTAG run is requested, so with the SD card the LEDs show the
// result without a JTAG connection:
//   LED0 heartbeat   LED1 done        LED2 pass (done, 0 errors)  LED3 timed out
//   LED4 h2f_rst_n   LED5 rd wait     LED6 wr wait                LED7 PLL locked
module ddr_test_top (
    input  logic        FPGA_CLK1_50,
    input  logic [1:0]  KEY,
    output logic [7:0]  LED,

    // HPS DDR3 (dedicated HPS pins)
    output logic [14:0] HPS_DDR3_ADDR,
    output logic [2:0]  HPS_DDR3_BA,
    output logic        HPS_DDR3_CAS_N,
    output logic        HPS_DDR3_CKE,
    output logic        HPS_DDR3_CK_N,
    output logic        HPS_DDR3_CK_P,
    output logic        HPS_DDR3_CS_N,
    output logic [3:0]  HPS_DDR3_DM,
    inout  wire  [31:0] HPS_DDR3_DQ,
    inout  wire  [3:0]  HPS_DDR3_DQS_N,
    inout  wire  [3:0]  HPS_DDR3_DQS_P,
    output logic        HPS_DDR3_ODT,
    output logic        HPS_DDR3_RAS_N,
    output logic        HPS_DDR3_RESET_N,
    input  logic        HPS_DDR3_RZQ,
    output logic        HPS_DDR3_WE_N
);
    // ---- clock: 150 MHz for the f2sdram ports and the tester ----
    logic clk, locked;
    altera_pll #(
        .fractional_vco_multiplier("false"),
        .reference_clock_frequency("50.0 MHz"),
        .operation_mode("direct"),
        .number_of_clocks(1),
        .output_clock_frequency0("150.000000 MHz"),
        .phase_shift0("0 ps"),
        .duty_cycle0(50),
        .pll_type("General"),
        .pll_subtype("General")
    ) u_pll (
        .refclk(FPGA_CLK1_50),
        .rst(1'b0),
        .outclk(clk),
        .locked(locked),
        .fboutclk(),
        .fbclk(1'b0)
    );

    logic [2:0] rst_sr = '1;
    always_ff @(posedge clk or negedge locked)
        if (!locked) rst_sr <= '1;
        else         rst_sr <= {rst_sr[1:0], ~KEY[0]};
    wire rst = rst_sr[2];

    // ---- HPS ----
    logic [26:0]  rd_address, wr_address;
    logic [7:0]   rd_burstcount, wr_burstcount;
    logic         rd_read, rd_waitrequest, rd_readdatavalid;
    logic [255:0] rd_readdata, wr_writedata;
    logic         wr_write, wr_waitrequest;
    logic [31:0]  wr_byteenable;
    logic         h2f_rst_n;

    soc_system u_soc (
        .clk_clk                  (clk),
        .reset_reset_n            (1'b1),
        .f2h_sdram0_address       (rd_address),
        .f2h_sdram0_burstcount    (rd_burstcount),
        .f2h_sdram0_waitrequest   (rd_waitrequest),
        .f2h_sdram0_readdata      (rd_readdata),
        .f2h_sdram0_readdatavalid (rd_readdatavalid),
        .f2h_sdram0_read          (rd_read),
        .f2h_sdram1_address       (wr_address),
        .f2h_sdram1_burstcount    (wr_burstcount),
        .f2h_sdram1_waitrequest   (wr_waitrequest),
        .f2h_sdram1_writedata     (wr_writedata),
        .f2h_sdram1_byteenable    (wr_byteenable),
        .f2h_sdram1_write         (wr_write),
        .h2f_reset_reset_n        (h2f_rst_n),
        .memory_mem_a             (HPS_DDR3_ADDR),
        .memory_mem_ba            (HPS_DDR3_BA),
        .memory_mem_ck            (HPS_DDR3_CK_P),
        .memory_mem_ck_n          (HPS_DDR3_CK_N),
        .memory_mem_cke           (HPS_DDR3_CKE),
        .memory_mem_cs_n          (HPS_DDR3_CS_N),
        .memory_mem_ras_n         (HPS_DDR3_RAS_N),
        .memory_mem_cas_n         (HPS_DDR3_CAS_N),
        .memory_mem_we_n          (HPS_DDR3_WE_N),
        .memory_mem_reset_n       (HPS_DDR3_RESET_N),
        .memory_mem_dq            (HPS_DDR3_DQ),
        .memory_mem_dqs           (HPS_DDR3_DQS_P),
        .memory_mem_dqs_n         (HPS_DDR3_DQS_N),
        .memory_mem_odt           (HPS_DDR3_ODT),
        .memory_mem_dm            (HPS_DDR3_DM),
        .memory_oct_rzqin         (HPS_DDR3_RZQ)
    );

    // ---- JTAG control ----
    logic [15:0] src;
    logic [2:0]  go_sr;
    always_ff @(posedge clk) go_sr <= {go_sr[1:0], src[0]};
    wire go_jtag = go_sr[1] & ~go_sr[2];

    // auto run: once ~0.1 s after reset, again after every timeout, until a
    // run completes or JTAG takes over
    logic        auto_on;
    logic [23:0] auto_cnt;
    logic        busy, done, timed_out;
    logic        auto_go;
    always_ff @(posedge clk) begin
        auto_go <= 1'b0;
        if (rst) begin
            auto_on <= 1'b1; auto_cnt <= '0;
        end else begin
            if (go_jtag || done) auto_on <= 1'b0;
            if (auto_on && !busy) begin
                auto_cnt <= auto_cnt + 1;
                if (&auto_cnt) auto_go <= 1'b1;
            end else
                auto_cnt <= '0;
        end
    end

    wire        start = go_jtag | auto_go;
    wire [1:0]  mode  = go_jtag ? src[2:1]  : 2'd0;
    wire [2:0]  burst = go_jtag ? src[5:3]  : 3'd5;
    wire [1:0]  size  = go_jtag ? src[7:6]  : 2'd2;
    wire [7:0]  seed  = go_jtag ? src[15:8] : 8'hA5;

    logic [31:0] errors, rd_beats, wr_beats, cycles, wr_cycles, rd_cycles;
    logic [31:0] first_err_idx, first_err_got, first_err_exp;
    logic [7:0]  max_rd_pending;

    ddr_tester #(.BASE_BYTE(32'h2000_0000)) u_tester (
        .clk, .rst, .start,
        .cfg_mode(mode), .cfg_burst(burst), .cfg_size(size), .cfg_seed(seed),
        .rd_address, .rd_burstcount, .rd_read, .rd_waitrequest, .rd_readdata, .rd_readdatavalid,
        .wr_address, .wr_burstcount, .wr_write, .wr_writedata, .wr_byteenable, .wr_waitrequest,
        .busy, .done, .timed_out,
        .errors, .rd_beats, .wr_beats, .cycles, .wr_cycles, .rd_cycles,
        .first_err_idx, .first_err_got, .first_err_exp, .max_rd_pending
    );

    logic [7:0] runs;
    always_ff @(posedge clk)
        if (rst) runs <= '0;
        else if (start && !busy) runs <= runs + 1;

    // ---- probe (registered; read asynchronously over JTAG) ----
    logic [311:0] probe;
    always_ff @(posedge clk)
        probe <= {locked, h2f_rst_n, wr_waitrequest, rd_waitrequest, timed_out, done, busy, auto_on,
                  runs, max_rd_pending,
                  first_err_exp, first_err_got, first_err_idx,
                  rd_cycles, wr_cycles, cycles, wr_beats, rd_beats, errors};

    altsource_probe #(
        .sld_auto_instance_index("YES"),
        .sld_instance_index(0),
        .instance_id("DDRT"),
        .probe_width(312),
        .source_width(16),
        .source_initial_value("0"),
        .enable_metastability("NO")
    ) u_sp (
        .probe(probe),
        .source(src)
    );

    // ---- LEDs ----
    logic [25:0] hb;
    always_ff @(posedge clk) hb <= hb + 1;
    assign LED = {locked, wr_waitrequest, rd_waitrequest, h2f_rst_n,
                  timed_out, done && errors == 0, done, hb[25]};
endmodule
