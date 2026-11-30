// B1: QCV_M10K (src/blocks/m10k/qcv_m10k_sim.v) against a behavioural RAM in
// every supported configuration, and Yosys's MISTRAL_M10K (G1's corrected
// model, synth/mem_sim_vl.v) against the same reference in the two Yosys
// modes. Random writes, reads, enables and same-address read-during-write,
// from non-zero initial contents. Prints one line per configuration and
// "m10k sim: PASS" or "FAIL".
`timescale 1ns / 1ps

module m10k_check #(
    parameter MODE = "SDP",
    parameter DBITS = 20,
    parameter OUTREG = 0,
    parameter RDCLK = 0,
    parameter RDW = "OLD",
    parameter WE_INV = 0,
    parameter USE_CE = 0,
    parameter USE_RE = 1,
    parameter MISTRAL = 0,  // the device under test is MISTRAL_M10K (needs RDCLK 0, OUTREG 0, no CE)
    parameter SEED = 1
) (
    input clk0,
    input clk1,
    input run,
    output reg [31:0] errors,
    output reg [31:0] checks,
    output reg [31:0] changes,
    output reg [31:0] writes,
    output reg [31:0] collisions
);
    localparam ABITS = DBITS == 40 ? 8 : DBITS == 20 ? 9 : DBITS == 10 ? 10 : DBITS == 5 ? 11 : 12;
    localparam DEPTH = 1 << ABITS;

    // Initial contents: a fixed pseudo-random pattern.
    function [DEPTH*DBITS-1:0] mkinit(input integer seed);
        integer i;
        reg [31:0] x;
        begin
            x = 32'h2545F491 ^ seed;
            for (i = 0; i < DEPTH * DBITS; i = i + 1) begin
                x = x ^ (x << 13);
                x = x ^ (x >> 17);
                x = x ^ (x << 5);
                mkinit[i] = x[7];
            end
        end
    endfunction
    localparam [DEPTH*DBITS-1:0] INITV = mkinit(SEED);

    // Stimulus, changed on the falling edge of the clock that samples it.
    reg [31:0] x0 = 32'h1234567 ^ SEED, x1 = 32'h7654321 ^ SEED;
    reg [ABITS-1:0] wa = 0, ra = 0;
    reg [DBITS-1:0] wd = 0;
    reg we_pin = 0, ce = 1, re = 1;
    function [31:0] step(input [31:0] x);
        begin
            step = x ^ (x << 13);
            step = step ^ (step >> 17);
            step = step ^ (step << 5);
        end
    endfunction
    integer i;
    always @(negedge clk0) begin
        x0 = step(x0);
        wa <= x0[ABITS-1:0];
        we_pin <= x0[20] ^ (WE_INV != 0);  // writes about half the cycles
        ce <= USE_CE ? (x0[22:21] != 0) : 1'b1;
        for (i = 0; i < DBITS; i = i + 1) begin
            x0 = step(x0);
            wd[i] <= x0[3];
        end
        if (RDCLK == 0) begin
            x0 = step(x0);
            ra <= x0[1:0] == 0 ? x0[ABITS+1:2] : x0[25:24] == 0 ? wa : x0[ABITS+3:4];
            re <= USE_RE ? (x0[31:30] != 0) : 1'b1;
        end
    end
    always @(negedge clk1)
        if (RDCLK == 1) begin
            x1 = step(x1);
            ra <= x1[ABITS-1:0];
            re <= USE_RE ? (x1[31:30] != 0) : 1'b1;
        end

    // Behavioural reference.
    reg [DBITS-1:0] rmem[0:DEPTH-1];
    reg [DBITS-1:0] rlat = 0, rq = 0;
    reg rlat_dc = 0, rq_dc = 0;
    initial
        for (i = 0; i < DEPTH; i = i + 1)
            rmem[i] = INITV[i*DBITS+:DBITS];
    wire wr = MODE == "SDP" && (we_pin ^ (WE_INV != 0));
    always @(posedge clk0)
        if (run && ce) begin
            if (RDCLK == 0) begin
                if (OUTREG) begin
                    rq = rlat;
                    rq_dc = rlat_dc;
                end
                if (re) begin
                    rlat = rmem[ra];  // before the write: old data
                    rlat_dc = RDW == "DONTCARE" && wr && wa == ra;
                    if (wr && wa == ra)
                        collisions = collisions + 1;
                end
            end
            if (wr) begin
                rmem[wa] = wd;
                writes = writes + 1;
            end
        end
    always @(posedge clk1)
        if (run && RDCLK == 1) begin
            if (OUTREG) begin
                rq = rlat;
                rq_dc = rlat_dc;
            end
            if (re)
                rlat = rmem[ra];
        end

    // Device under test.
    wire [DBITS-1:0] q;
    generate
        if (MISTRAL) begin : y
            MISTRAL_M10K #(.CFG_ABITS(ABITS), .CFG_DBITS(DBITS), .INIT(INITV)) dut (
                .CLK1(clk0), .A1ADDR(wa), .A1DATA(wd), .A1EN(we_pin), .B1ADDR(ra), .B1DATA(q), .B1EN(re));
        end else begin : c
            QCV_M10K #(.MODE(MODE), .DBITS(DBITS), .OUTREG(OUTREG), .RDCLK(RDCLK), .RDW(RDW), .WE_INV(WE_INV),
                       .INIT(INITV)) dut (
                .CLK0(clk0), .CLK1(clk1), .CE(ce), .A_ADDR(wa), .A_DATA(wd), .A_WE(we_pin), .B_ADDR(ra), .B_DATA(q),
                .B_RE(re));
        end
    endgenerate

    // Compare after every read-side clock edge.
    wire [DBITS-1:0] exp = OUTREG ? rq : rlat;
    wire exp_dc = OUTREG ? rq_dc : rlat_dc;
    reg [DBITS-1:0] last = 0;
    initial begin
        errors = 0;
        checks = 0;
        changes = 0;
        writes = 0;
        collisions = 0;
    end
    wire rclk = RDCLK ? clk1 : clk0;
    always @(posedge rclk)
        if (run) begin
            #1;
            checks = checks + 1;
            if (!exp_dc && q !== exp) begin
                if (errors < 5)
                    $display("  %m: t=%0t read data %h, expected %h (ra %h wa %h re %b ce %b wr %b)", $time, q, exp, ra, wa, re, ce, wr);
                errors = errors + 1;
            end
            if (q !== last)
                changes = changes + 1;
            last = q;
        end
endmodule

module m10k_tb;
    reg clk0 = 0, clk1 = 0, run = 0;
    always #5 clk0 = ~clk0;  // rising edges at 5 + 10k (odd)
    initial begin            // rising edges at 2 + 14k (even): never with clk0
        #2 clk1 = 1;
        forever #7 clk1 = ~clk1;
    end
    localparam N = 21;
    wire [31:0] e[0:N-1], c[0:N-1], ch[0:N-1], w[0:N-1], co[0:N-1];
    // Yosys MISTRAL_M10K modes (write enable active low except at 40 bits), and QCV_M10K in the same modes.
    m10k_check #(.DBITS(20), .WE_INV(1), .MISTRAL(1), .SEED(1)) u0 (clk0, clk1, run, e[0], c[0], ch[0], w[0], co[0]);
    m10k_check #(.DBITS(40), .WE_INV(0), .MISTRAL(1), .SEED(2)) u1 (clk0, clk1, run, e[1], c[1], ch[1], w[1], co[1]);
    m10k_check #(.DBITS(5), .WE_INV(1), .MISTRAL(1), .SEED(3)) u2 (clk0, clk1, run, e[2], c[2], ch[2], w[2], co[2]);
    m10k_check #(.DBITS(20), .WE_INV(1), .SEED(4)) u3 (clk0, clk1, run, e[3], c[3], ch[3], w[3], co[3]);
    m10k_check #(.DBITS(40), .WE_INV(0), .SEED(5)) u4 (clk0, clk1, run, e[4], c[4], ch[4], w[4], co[4]);
    m10k_check #(.DBITS(10), .WE_INV(1), .SEED(6)) u5 (clk0, clk1, run, e[5], c[5], ch[5], w[5], co[5]);
    m10k_check #(.DBITS(2), .WE_INV(1), .SEED(7)) u6 (clk0, clk1, run, e[6], c[6], ch[6], w[6], co[6]);
    // Quartus's configurations.
    m10k_check #(.DBITS(20), .OUTREG(1), .USE_CE(1), .SEED(8)) u7 (clk0, clk1, run, e[7], c[7], ch[7], w[7], co[7]);
    m10k_check #(.DBITS(40), .OUTREG(1), .USE_RE(0), .SEED(9)) u8 (clk0, clk1, run, e[8], c[8], ch[8], w[8], co[8]);
    m10k_check #(.DBITS(5), .OUTREG(1), .RDCLK(1), .USE_CE(1), .USE_RE(0), .RDW("DONTCARE"), .SEED(10)) u9 (clk0, clk1, run, e[9], c[9], ch[9], w[9], co[9]);
    m10k_check #(.DBITS(20), .OUTREG(1), .RDCLK(1), .USE_CE(1), .USE_RE(0), .RDW("DONTCARE"), .SEED(11)) u10 (clk0, clk1, run, e[10], c[10], ch[10], w[10], co[10]);
    m10k_check #(.DBITS(40), .OUTREG(0), .RDCLK(1), .USE_CE(1), .USE_RE(0), .RDW("DONTCARE"), .SEED(12)) u11 (clk0, clk1, run, e[11], c[11], ch[11], w[11], co[11]);
    m10k_check #(.MODE("ROM"), .DBITS(20), .OUTREG(0), .USE_RE(0), .SEED(13)) u12 (clk0, clk1, run, e[12], c[12], ch[12], w[12], co[12]);
    m10k_check #(.MODE("ROM"), .DBITS(10), .OUTREG(1), .USE_RE(0), .SEED(14)) u13 (clk0, clk1, run, e[13], c[13], ch[13], w[13], co[13]);
    m10k_check #(.MODE("ROM"), .DBITS(2), .OUTREG(1), .USE_RE(0), .SEED(15)) u14 (clk0, clk1, run, e[14], c[14], ch[14], w[14], co[14]);
    m10k_check #(.MODE("ROM"), .DBITS(40), .OUTREG(1), .USE_RE(0), .SEED(16)) u15 (clk0, clk1, run, e[15], c[15], ch[15], w[15], co[15]);
    m10k_check #(.MODE("ROM"), .DBITS(5), .OUTREG(0), .USE_RE(1), .SEED(17)) u16 (clk0, clk1, run, e[16], c[16], ch[16], w[16], co[16]);
    // Don't-care read-during-write on one clock, and active-high write enables in narrow modes.
    m10k_check #(.DBITS(10), .RDW("DONTCARE"), .SEED(18)) u17 (clk0, clk1, run, e[17], c[17], ch[17], w[17], co[17]);
    m10k_check #(.DBITS(5), .WE_INV(0), .USE_CE(1), .OUTREG(1), .SEED(19)) u18 (clk0, clk1, run, e[18], c[18], ch[18], w[18], co[18]);
    m10k_check #(.DBITS(2), .OUTREG(1), .USE_CE(1), .SEED(20)) u19 (clk0, clk1, run, e[19], c[19], ch[19], w[19], co[19]);
    m10k_check #(.DBITS(10), .MISTRAL(1), .WE_INV(1), .SEED(21)) u20 (clk0, clk1, run, e[20], c[20], ch[20], w[20], co[20]);
    integer k, fails;
    initial begin
        #1 run = 1;
        #40000;
        run = 0;
        #20;
        fails = 0;
        for (k = 0; k < N; k = k + 1) begin
            $display("config %0d: %0d checks, %0d errors, %0d output changes, %0d writes, %0d same-address read-during-write",
                     k, c[k], e[k], ch[k], w[k], co[k]);
            if (e[k] != 0 || c[k] < 1000 || ch[k] < 100)
                fails = fails + 1;
        end
        $display("m10k sim: %s", fails == 0 ? "PASS" : "FAIL");
        $finish;
    end
endmodule
