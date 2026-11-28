// Behavioural model of the two FPGA-to-SDRAM ports for Verilator: a 256-bit
// read-only and a 256-bit write-only Avalon-MM slave over 16 MB of memory at
// DDR_BASE. Word addresses (one 256-bit beat each), bursts, in-order read
// data. Waitrequest, read latency and gaps in readdatavalid are pseudo-random,
// so the core's flow control gets exercised. ENABLE_AT holds both ports in
// waitrequest for that many clocks first (the bridge before U-Boot enables it).
// With +ddr_stalls on the command line both ports also go quiet (waitrequest,
// no read data) for 150 of every 2048 clocks, long stalls like the real
// bridge's, which the chain must ride out mid-row.
module ddr_model
    import fdtd_pkg::*;
#(
    parameter int ENABLE_AT = 0
) (
    input  logic          clk,
    input  logic          rst,
    input  logic [26:0]   rd_address,
    input  logic [7:0]    rd_burstcount,
    input  logic          rd_read,
    output logic          rd_waitrequest,
    output logic [255:0]  rd_readdata,
    output logic          rd_readdatavalid,
    input  logic [26:0]   wr_address,
    input  logic [7:0]    wr_burstcount,
    input  logic          wr_write,
    output logic          wr_waitrequest,
    input  logic [255:0]  wr_writedata,
    input  logic [31:0]   wr_byteenable
);
    localparam int AW = 19;                     // 2^19 x 32 bytes = 16 MB
    localparam logic [26:0] BASE_W = 27'(DDR_BASE >> 5);

    logic [255:0] mem [0:(1<<AW)-1];

    function automatic logic [AW-1:0] idx(input logic [26:0] a, input string port);
        if (a < BASE_W || a >= BASE_W + 27'(1 << AW)) begin
            $display("ddr_model: %s address %h out of range", port, a);
            $finish;
        end
        return AW'(a - BASE_W);
    endfunction

    logic [31:0] lfsr, cyc;
    always_ff @(posedge clk) begin
        lfsr <= rst ? 32'h1234_5679 : {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
        cyc  <= rst ? '0 : cyc + 1;
    end
    wire on = (cyc >= ENABLE_AT);
    bit  long_stalls;
    initial long_stalls = $test$plusargs("ddr_stalls");
    wire hold = long_stalls && cyc[10:0] < 11'd150;

    // ---------------- read port ----------------
    localparam int QN = 16;
    logic [26:0] q_addr [QN];
    logic [7:0]  q_len  [QN];
    logic [31:0] q_due  [QN];
    logic [4:0]  q_wp, q_rp, q_n;
    logic [7:0]  beat;
    assign rd_waitrequest = !on || hold || q_n >= 5'(QN) || lfsr[3:2] == 2'b00;
    wire take = rd_read && !rd_waitrequest;
    wire head_ready = q_n != 0 && cyc >= q_due[q_rp[3:0]];
    wire give = head_ready && !hold && lfsr[7:5] != 3'b000;
    always_ff @(posedge clk) begin
        rd_readdatavalid <= 1'b0;
        if (rst) begin
            q_wp <= '0;  q_rp <= '0;  q_n <= '0;  beat <= '0;
        end else begin
            if (take) begin
                if (rd_burstcount == 0) begin $display("ddr_model: read burst 0"); $finish; end
                q_addr[q_wp[3:0]] <= rd_address;
                q_len[q_wp[3:0]]  <= rd_burstcount;
                q_due[q_wp[3:0]]  <= cyc + 32'd12 + 32'(lfsr[12:8]);
                q_wp <= q_wp + 1'b1;
            end
            if (give) begin
                rd_readdatavalid <= 1'b1;
                rd_readdata      <= mem[idx(q_addr[q_rp[3:0]] + 27'(beat), "read")];
                if (beat + 8'd1 == q_len[q_rp[3:0]]) begin
                    beat <= '0;
                    q_rp <= q_rp + 1'b1;
                end else begin
                    beat <= beat + 8'd1;
                end
            end
            q_n <= q_n + 5'(take) - 5'(give && beat + 8'd1 == q_len[q_rp[3:0]]);
        end
    end

    // ---------------- write port ----------------
    logic [26:0] w_addr;
    logic [7:0]  w_left;
    assign wr_waitrequest = !on || hold || lfsr[17:16] == 2'b00;
    always_ff @(posedge clk) begin
        if (rst) begin
            w_left <= '0;
        end else if (wr_write && !wr_waitrequest) begin
            if (wr_byteenable != '1) begin $display("ddr_model: partial byteenable"); $finish; end
            if (w_left == 0) begin                // first beat: address and burstcount
                if (wr_burstcount == 0) begin $display("ddr_model: write burst 0"); $finish; end
                mem[idx(wr_address, "write")] <= wr_writedata;
                w_addr <= wr_address + 1'b1;
                w_left <= wr_burstcount - 1'b1;
            end else begin
                mem[idx(w_addr, "write burst")] <= wr_writedata;
                w_addr <= w_addr + 1'b1;
                w_left <= w_left - 1'b1;
            end
        end
    end
endmodule
