// B1, F2b: QCV_M10K (src/blocks/m10k/qcv_m10k_sim.v) against a behavioural RAM in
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
    parameter CE_INV = 0,   // the DUT's CE pin is active low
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
    localparam ABITS = DBITS == 40 ? 8 : DBITS == 20 ? 9 : DBITS == 10 ? 10 : DBITS == 5 ? 11 : DBITS == 2 ? 12 : 13;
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
                       .CE_INV(CE_INV), .INIT(INITV)) dut (
                .CLK0(clk0), .CLK1(clk1), .CE(ce ^ (CE_INV != 0)), .A_ADDR(wa), .A_DATA(wd), .A_WE(we_pin), .B_ADDR(ra), .B_DATA(q),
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

// True dual port, one clock (QCV_M10K MODE "TDP"): port A reads and writes,
// port B reads, as the display buffer. Same-port read of the address written
// returns the new data; port B reading the address A writes returns the old
// data (RDW "OLD"). Both read ports are compared after every clock.
module m10k_tdp_check #(
    parameter DBITS = 10,
    parameter OUTREG = 0,
    parameter WE_INV = 0,
    parameter SEED = 1
) (
    input clk0,
    input run,
    output reg [31:0] errors,
    output reg [31:0] checks,
    output reg [31:0] changes,
    output reg [31:0] writes,
    output reg [31:0] collisions
);
    localparam ABITS = DBITS == 20 ? 9 : DBITS == 10 ? 10 : DBITS == 5 ? 11 : 12;
    localparam DEPTH = 1 << ABITS;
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
    function [31:0] step(input [31:0] x);
        begin
            step = x ^ (x << 13);
            step = step ^ (step >> 17);
            step = step ^ (step << 5);
        end
    endfunction
    reg [31:0] x0 = 32'h1234567 ^ SEED;
    reg [ABITS-1:0] aa = 0, ba = 0;
    reg [DBITS-1:0] wd = 0;
    reg we_pin = 0;
    integer i;
    always @(negedge clk0) begin
        x0 = step(x0);
        aa <= x0[ABITS-1:0];
        we_pin <= x0[20] ^ (WE_INV != 0);
        for (i = 0; i < DBITS; i = i + 1) begin
            x0 = step(x0);
            wd[i] <= x0[3];
        end
        x0 = step(x0);
        ba <= x0[1:0] == 0 ? x0[ABITS+1:2] : x0[25:24] == 0 ? aa : x0[ABITS+3:4];
    end
    reg [DBITS-1:0] rmem[0:DEPTH-1];
    reg [DBITS-1:0] alat = 0, blat = 0, aq = 0, bq = 0;
    initial
        for (i = 0; i < DEPTH; i = i + 1)
            rmem[i] = INITV[i*DBITS+:DBITS];
    wire wr = we_pin ^ (WE_INV != 0);
    always @(posedge clk0)
        if (run) begin
            aq = alat;
            bq = blat;
            alat = wr ? wd : rmem[aa];  // same port: new data
            blat = rmem[ba];            // other port: old data
            if (wr && aa == ba)
                collisions = collisions + 1;
            if (wr) begin
                rmem[aa] = wd;
                writes = writes + 1;
            end
        end
    wire [DBITS-1:0] qa, qb;
    QCV_M10K #(.MODE("TDP"), .DBITS(DBITS), .OUTREG(OUTREG), .RDW("OLD"), .WE_INV(WE_INV), .INIT(INITV)) dut (
        .CLK0(clk0), .CLK1(1'b0), .CE(1'b1), .A_ADDR(aa), .A_DATA(wd), .A_WE(we_pin), .A_RE(1'b1), .A_RDATA(qa),
        .B_ADDR(ba), .B_DATA(qb), .B_RE(1'b1), .B_WE(WE_INV ? 1'b1 : 1'b0), .B_WDATA({DBITS{1'b0}}));
    wire [DBITS-1:0] ea = OUTREG ? aq : alat, eb = OUTREG ? bq : blat;
    reg [DBITS-1:0] last = 0;
    initial begin
        errors = 0;
        checks = 0;
        changes = 0;
        writes = 0;
        collisions = 0;
    end
    always @(posedge clk0)
        if (run) begin
            #1;
            checks = checks + 1;
            if (qa !== ea || qb !== eb) begin
                if (errors < 5)
                    $display("  %m: t=%0t A %h (exp %h) B %h (exp %h) aa %h ba %h wr %b", $time, qa, ea, qb, eb, aa, ba, wr);
                errors = errors + 1;
            end
            if (qb !== last)
                changes = changes + 1;
            last = qb;
        end
endmodule

module m10k_tb;
    reg clk0 = 0, clk1 = 0, run = 0;
    always #5 clk0 = ~clk0;  // rising edges at 5 + 10k (odd)
    initial begin            // rising edges at 2 + 14k (even): never with clk0
        #2 clk1 = 1;
        forever #7 clk1 = ~clk1;
    end
    localparam N = 31;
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
    // F2b: the live-view fit's field RAM, the flow's dual-clock RAM (10 and 40 bits), the 8-lane fit's 8192 x 1 ROM
    m10k_check #(.DBITS(10), .OUTREG(1), .SEED(22)) u21 (clk0, clk1, run, e[21], c[21], ch[21], w[21], co[21]);
    m10k_check #(.DBITS(10), .RDCLK(1), .USE_RE(1), .RDW("DONTCARE"), .SEED(23)) u22 (clk0, clk1, run, e[22], c[22], ch[22], w[22], co[22]);
    m10k_check #(.DBITS(40), .RDCLK(1), .USE_RE(1), .RDW("DONTCARE"), .SEED(24)) u23 (clk0, clk1, run, e[23], c[23], ch[23], w[23], co[23]);
    m10k_check #(.MODE("ROM"), .DBITS(1), .USE_CE(1), .USE_RE(0), .SEED(25)) u24 (clk0, clk1, run, e[24], c[24], ch[24], w[24], co[24]);
    m10k_check #(.MODE("ROM"), .DBITS(1), .USE_CE(1), .CE_INV(1), .USE_RE(0), .SEED(26)) u25 (clk0, clk1, run, e[25], c[25], ch[25], w[25], co[25]);
    // True dual port: Quartus's display buffer (output registers) and the flow's (none), two polarities
    m10k_tdp_check #(.DBITS(10), .OUTREG(1), .SEED(27)) u26 (clk0, run, e[26], c[26], ch[26], w[26], co[26]);
    m10k_tdp_check #(.DBITS(10), .OUTREG(0), .SEED(28)) u27 (clk0, run, e[27], c[27], ch[27], w[27], co[27]);
    m10k_tdp_check #(.DBITS(20), .OUTREG(0), .WE_INV(1), .SEED(29)) u28 (clk0, run, e[28], c[28], ch[28], w[28], co[28]);
    m10k_tdp_check #(.DBITS(5), .OUTREG(0), .SEED(30)) u29 (clk0, run, e[29], c[29], ch[29], w[29], co[29]);
    m10k_tdp_check #(.DBITS(2), .OUTREG(1), .SEED(31)) u30 (clk0, run, e[30], c[30], ch[30], w[30], co[30]);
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
