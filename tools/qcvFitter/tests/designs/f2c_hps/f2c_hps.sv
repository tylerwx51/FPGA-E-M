// F2c test design: the HPS through the open flow (docs/hps.md, docs/flow.md 9).
// soc_system (hw/fdtd2d's .qsys: two 256-bit FPGA-to-SDRAM ports) on the 50 MHz
// clock. A writer sends bursts of 2 or 4 beats (SW[2]) to port 1, then a reader
// reads the same words back on port 0 and folds the read data into an 8-bit
// sum on LED[6:0]; both honour waitrequest (which the fabric reads through
// its port inverter). h2f_reset_reset_n resets the logic (synchronised) and
// drives LED[7] directly: it reaches the fabric only through a clock buffer.
// Address bits 7..26 and byteenable are constants (asm's tie-offs).
module f2c_hps (
    input        FPGA_CLK1_50,
    input  [3:0] SW,
    input  [1:0] KEY,
    output [7:0] LED,
    output [14:0] HPS_DDR3_ADDR,
    output [2:0]  HPS_DDR3_BA,
    output        HPS_DDR3_CAS_N,
    output        HPS_DDR3_CKE,
    output        HPS_DDR3_CK_N,
    output        HPS_DDR3_CK_P,
    output        HPS_DDR3_CS_N,
    output [3:0]  HPS_DDR3_DM,
    inout  [31:0] HPS_DDR3_DQ,
    inout  [3:0]  HPS_DDR3_DQS_N,
    inout  [3:0]  HPS_DDR3_DQS_P,
    output        HPS_DDR3_ODT,
    output        HPS_DDR3_RAS_N,
    output        HPS_DDR3_RESET_N,
    input         HPS_DDR3_RZQ,
    output        HPS_DDR3_WE_N
);
    wire clk = FPGA_CLK1_50;
    wire h2f_rst_n;
    logic [1:0] rs = 2'b00;
    always_ff @(posedge clk) rs <= {rs[0], h2f_rst_n};
    wire run = rs[1];

    logic [31:0] lfsr = 32'h1;
    always_ff @(posedge clk) lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0] ^ SW[0]};

    wire          wr_wait, rd_wait, rd_valid;
    wire [255:0]  rd_data;
    logic         wr = 1'b0, rd = 1'b0, busy = 1'b0;
    logic [2:0]   len = 3'd2, wbeat = 3'd0, rleft = 3'd0;
    logic [5:0]   blk = 6'd0;
    logic [31:0]  wd = 32'h0;
    logic [7:0]   sum = 8'h0;
    wire  [26:0]  addr = {20'd0, SW[3], blk};

    logic [7:0] fold;
    always_comb begin
        fold = 8'h0;
        for (int i = 0; i < 32; i++) fold = fold ^ rd_data[8*i +: 8];
    end

    always_ff @(posedge clk) begin
        if (!run) begin
            wr <= 1'b0; rd <= 1'b0; busy <= 1'b0; wbeat <= 3'd0; rleft <= 3'd0; blk <= 6'd0; sum <= 8'h0;
        end else begin
            if (!busy) begin                       // start a write burst
                busy <= 1'b1; wr <= 1'b1; wbeat <= 3'd0; len <= SW[2] ? 3'd4 : 3'd2; wd <= lfsr;
            end else if (wr) begin
                if (!wr_wait) begin
                    wbeat <= wbeat + 3'd1;
                    wd <= {wd[30:0], wd[31] ^ wd[3]} ^ {26'd0, blk};
                    if (wbeat == len - 3'd1) begin wr <= 1'b0; rd <= 1'b1; rleft <= len; end
                end
            end else begin
                if (rd && !rd_wait) rd <= 1'b0;
                if (rd_valid) begin
                    sum <= {sum[6:0], sum[7]} ^ fold;
                    rleft <= rleft - 3'd1;
                    if (rleft == 3'd1) begin busy <= 1'b0; blk <= blk + 6'd1; end
                end
            end
        end
    end
    assign LED = {h2f_rst_n, sum[6:0] ^ {6'd0, KEY[1]}};

    soc_system u_soc (
        .clk_clk                  (clk),
        .reset_reset_n            (1'b1),
        .f2h_sdram0_address       (addr),
        .f2h_sdram0_burstcount    ({5'd0, len}),
        .f2h_sdram0_waitrequest   (rd_wait),
        .f2h_sdram0_readdata      (rd_data),
        .f2h_sdram0_readdatavalid (rd_valid),
        .f2h_sdram0_read          (rd),
        .f2h_sdram1_address       (addr),
        .f2h_sdram1_burstcount    ({5'd0, len}),
        .f2h_sdram1_waitrequest   (wr_wait),
        .f2h_sdram1_writedata     ({wd, ~wd, wd ^ 32'h5a5a5a5a, {wd[15:0], wd[31:16]}, wd + 32'd1, wd, ~wd, wd ^ lfsr}),
        .f2h_sdram1_byteenable    (32'hffffffff),
        .f2h_sdram1_write         (wr),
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
endmodule
