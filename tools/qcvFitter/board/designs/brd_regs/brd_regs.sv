// BRD step 3, registers: power-up values, synchronous clear, load, clock
// enable, asynchronous clear and preset from logic (active high and low),
// asynchronous clear from KEY[0]; carry chains of 3, 8, 17, 33 and 64 bits,
// a subtractor and a compare; wide LUT functions (6, 7, 11 inputs, 32-bit
// parity, 16:1 mux, majority, 12-bit equality). Three signatures, one per
// group (brd_lib.sv). Probe (198 bits), from the top:
// {16'hB001, nwin, nbad, res_ff, res_carry, res_lut, pu_a, pu_0, pu_x, pu_f, key_cnt, KEY, SW}
module brd_regs (input FPGA_CLK1_50, input [3:0] SW, input [1:0] KEY, output [7:0] LED);
    wire clk = FPGA_CLK1_50;
    logic start, fold;
    logic [95:0] res;
    logic [15:0] nwin, nbad;
    logic [31:0] m_ff, m_carry, m_lut;
    brd_window #(.WB(10), .NS(3)) u_win (.clk, .sig({m_ff, m_carry, m_lut}), .start, .fold, .res, .nwin, .nbad);
    logic [31:0] x, y;
    brd_lfsr #(.SEED(32'hACE12468), .TAPS(32'h80200003)) u_x (.clk, .start, .q(x));
    brd_lfsr #(.SEED(32'h13579BDF), .TAPS(32'h800000AF)) u_y (.clk, .start, .q(y));

    // ---- registers
    logic [7:0] r_sc = 0, r_ld = 0, r_ac = 0, r_ap = 8'hFF, r_acn = 0;
    logic [15:0] r_en;
    always_ff @(posedge clk)
        if (start | x[0]) r_sc <= 0; else if (x[1]) r_sc <= r_sc + 1'b1;       // sync clear + enable
    always_ff @(posedge clk)
        if (start) r_ld <= 0; else if (x[2]) r_ld <= x[15:8]; else if (x[3]) r_ld <= r_ld ^ y[7:0];
    always_ff @(posedge clk)
        if (x[4]) r_en <= {r_en[14:0], x[31] ^ y[31]};                          // enable only, no reset
    logic ac = 0, acn = 1;
    always_ff @(posedge clk) begin
        ac  <= start | (x[5] & x[6] & x[7]);
        acn <= ~(start | (x[8] & x[9] & x[10]));
    end
    always_ff @(posedge clk or posedge ac)
        if (ac) r_ac <= 0; else r_ac <= r_ac + 8'd1 + y[0];                     // async clear, active high
    always_ff @(posedge clk or posedge ac)
        if (ac) r_ap <= 8'hFF; else r_ap <= r_ap - {7'd0, y[1]} - 8'd2;          // async preset
    always_ff @(posedge clk or negedge acn)
        if (!acn) r_acn <= 0; else r_acn <= r_acn + 8'd3 + y[2];                // async clear, active low
    // KEY[0] (pressed = 0) clears a free-running counter asynchronously.
    logic [15:0] r_key = 0;
    always_ff @(posedge clk or negedge KEY[0])
        if (!KEY[0]) r_key <= 0; else r_key <= r_key + 1'b1;
    logic [15:0] key_prev = 0, key_cnt = 0;
    always_ff @(posedge clk) if (start) begin key_cnt <= r_key - key_prev; key_prev <= r_key; end
    // Power-up values: registers loaded only after 2^64 cycles.
    logic [63:0] never = 0;
    always_ff @(posedge clk) never <= never + 1'b1;
    logic [7:0] pu_a = 8'hA5, pu_0 = 8'h00, pu_f = 8'hFF, pu_x;
    always_ff @(posedge clk)
        if (&never) begin pu_a <= x[7:0]; pu_0 <= x[15:8]; pu_x <= x[23:16]; pu_f <= x[31:24]; end

    // ---- carry chains
    logic [2:0] s3; logic [7:0] s8; logic [16:0] s17; logic [32:0] s33; logic [63:0] acc64;
    logic [12:0] d13; logic lt20;
    always_ff @(posedge clk) begin
        s3  <= x[2:0] + y[2:0];
        s8  <= x[10:3] + y[10:3];
        s17 <= x[16:0] + y[31:15];
        s33 <= {1'b0, x} + {1'b0, y};
        acc64 <= start ? 64'd0 : acc64 + {x, y};
        d13 <= x[12:0] - y[20:8];
        lt20 <= x[19:0] < y[19:0];
    end

    // ---- wide LUTs
    logic l6, l7, l11, par32, mux16, maj7, eq12;
    always_ff @(posedge clk) begin
        l6  <= (x[0] & x[1]) ^ (x[2] | x[3]) ^ (x[4] & ~x[5]);
        l7  <= (((x[6] ^ x[7]) & x[8]) | (x[9] & x[10] & ~x[11])) ^ x[12];
        l11 <= y[{x[13], x[14], x[15]}] ^ (x[16] & x[17] & x[18] & x[19] & x[20] & x[21]);
        par32 <= ^(x ^ {y[15:0], y[31:16]});
        mux16 <= y[{1'b1, x[25:22]}];
        maj7 <= (y[0] + y[1] + y[2] + y[3] + y[4] + y[5] + y[6]) >= 3'd4;
        eq12 <= x[11:0] == y[23:12];
    end

    brd_misr u_mff (.clk, .clr(start), .en(fold),
        .d({r_sc, r_ld, r_en} ^ {r_ac, r_ap, r_acn, 8'd0}), .q(m_ff));
    brd_misr u_mcarry (.clk, .clr(start), .en(fold),
        .d(acc64[31:0] ^ acc64[63:32] ^ s33[31:0] ^ {s33[32], s17, s8, s3, lt20, 2'b0} ^ {d13, 19'd0}), .q(m_carry));
    brd_misr u_mlut (.clk, .clr(start), .en(fold), .d({25'd0, l6, l7, l11, par32, mux16, maj7, eq12}), .q(m_lut));

    wire [31:0] all = m_ff ^ m_carry ^ m_lut;
    assign LED = all[7:0] ^ all[15:8] ^ all[23:16] ^ all[31:24];

    altsource_probe #(.sld_auto_instance_index("YES"), .sld_instance_index(0), .instance_id("BRD"),
        .probe_width(198), .source_width(1), .source_initial_value("0"), .enable_metastability("NO")) u_status (
        .probe({16'hB001, nwin, nbad, res, pu_a, pu_0, pu_x, pu_f, key_cnt, KEY, SW}), .source());
endmodule
