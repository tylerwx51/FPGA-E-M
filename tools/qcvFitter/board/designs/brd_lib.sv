// Shared pieces of the BRD self-test designs (docs/board.md). Each design
// runs its tests in windows of 2^WB cycles of its clock: state is reset at
// the window's start, results are folded into 32-bit signatures (MISR) from
// cycle 64 on, latched at the window's end, and compared with the first
// window's (nbad counts windows that differ). The host reads the latched
// signatures through a source/probe and compares them with the same RTL in
// simulation (board/rtlsim.sh).
module brd_misr (input logic clk, input logic clr, input logic en, input logic [31:0] d, output logic [31:0] q);
    always_ff @(posedge clk)
        if (clr) q <= 32'd0;
        else if (en) q <= {q[30:0], q[31] ^ q[21] ^ q[1] ^ q[0]} ^ d;
endmodule

module brd_lfsr #(parameter logic [31:0] SEED = 32'hACE12468, parameter logic [31:0] TAPS = 32'h80200003)
    (input logic clk, input logic start, output logic [31:0] q);
    initial q = SEED;
    always_ff @(posedge clk)
        if (start) q <= SEED;
        else q <= {q[30:0], ^(q & TAPS)};
endmodule

// Window control and result latching for NS signatures.
module brd_window #(parameter int WB = 10, parameter int NS = 3) (
    input  logic clk,
    input  logic [32*NS-1:0] sig,      // the running signatures
    output logic start, output logic fold,
    output logic [32*NS-1:0] res, output logic [15:0] nwin, output logic [15:0] nbad);
    logic [WB-1:0] t = 0;
    always_ff @(posedge clk) t <= t + 1'b1;
    assign start = (t == 0);
    assign fold = (t >= 64);
    initial begin res = 0; nwin = 0; nbad = 0; end
    always_ff @(posedge clk)
        if (&t) begin
            res <= sig;
            nwin <= nwin + 1'b1;
            if (nwin != 0 && sig != res) nbad <= nbad + 1'b1;
        end
endmodule

// Fold up to 64 bits into 32.
function automatic logic [31:0] brd_fold(input logic [63:0] v);
    return v[31:0] ^ v[63:32];
endfunction

// A data pattern of W bits from an address (no arithmetic, so no carry chains).
function automatic logic [63:0] brd_pat(input logic [15:0] a);
    return {a ^ 16'h5A3C, ~a, {a[7:0], a[15:8]} ^ 16'hC3E1, a};
endfunction

// Self-test of one single-clock RAM, W x 2^AW, inferred as one M10K. From the
// window's start: phase 0 writes pat(a) to every address; phase 1 walks the
// addresses again writing LFSR data where x[0] (so the write-enable polarity
// shows), reading either the address being written (x[1]: read-during-write
// on the other port, old data in the RTL) or an LFSR address; phase 2 reads
// every address. With RE = 1 the read enable is x[2] in phases 1 and 2 (the
// read data hold otherwise). Reads issued in phases 1 and 2 are folded into
// the signature.
module brd_ram_bist #(parameter int W = 10, parameter int AW = 10, parameter int RE = 0,
                      parameter logic [31:0] SEED = 32'h1234ABCD) (
    input logic clk, input logic start, input logic fold, output logic [31:0] sig);
    localparam int D = 1 << AW;
    (* ramstyle = "M10K" *) logic [W-1:0] mem [0:D-1];
`ifdef BRD_ZERO_INIT
    // simulation only (rtlsim.sh -D): the contents after configuration, as the hardware has them
    initial for (int i = 0; i < D; i++) mem[i] = '0;
`endif
    logic [31:0] x;
    brd_lfsr #(.SEED(SEED), .TAPS(32'h80200003)) u_x (.clk, .start, .q(x));
    logic [AW+1:0] pc = 0;
    always_ff @(posedge clk)
        if (start) pc <= 0; else if (pc[AW+1:AW] != 2'd3) pc <= pc + 1'b1;
    wire [1:0] ph = pc[AW+1:AW];
    wire [AW-1:0] a = pc[AW-1:0];
    wire [63:0] xd = {x, x[15:0] ^ x[31:16], x[31:16]};
    wire [15:0] a16 = 16'(a);
    wire [63:0] pa = brd_pat(a16);
    logic we, re;
    logic [AW-1:0] wa, ra;
    logic [W-1:0] wd;
    always_comb begin
        wa = a; ra = a; we = 1'b0; re = 1'b1;
        wd = pa[W-1:0];
        case (ph)
            2'd0: we = 1'b1;
            2'd1: begin
                we = x[0]; wd = xd[W-1:0];
                ra = x[1] ? a : x[AW+3:4];
                if (RE) re = x[2];
            end
            2'd2: if (RE) re = x[2];
            default: ;
        endcase
    end
    logic [W-1:0] q;
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= wd;
        if (re) q <= mem[ra];
    end
    logic rv = 0;
    always_ff @(posedge clk) rv <= (ph == 2'd1) || (ph == 2'd2);
    wire [63:0] q64 = 64'(q);
    brd_misr u_m (.clk, .clr(start), .en(fold & rv), .d(brd_fold(q64)), .q(sig));
endmodule

// Self-test of one ROM, W x 2^AW with contents rom_word(a, K), inferred as one
// M10K with initial contents. Phase 0 reads every address in order, phase 1
// reads LFSR addresses; with RE = 1 the read enable is x[2] (1 in the first
// cycle). Every read is folded into the signature.
function automatic logic [63:0] brd_rom_word(input logic [15:0] a, input logic [15:0] k);
    logic [15:0] b, c;
    b = a ^ k;
    c = b ^ {b[10:0], b[15:11]} ^ {b[2:0], b[15:3]} ^ {b[6:0], b[15:7]};   // every bit mixes the address
    return {c ^ 16'h9E37, ~c ^ {c[7:0], c[15:8]}, {c[12:0], c[15:13]} ^ b, c};
endfunction

module brd_rom_bist #(parameter int W = 10, parameter int AW = 10, parameter int RE = 0,
                      parameter logic [15:0] K = 16'h1234, parameter logic [31:0] SEED = 32'h1234ABCD) (
    input logic clk, input logic start, input logic fold, output logic [31:0] sig);
    localparam int D = 1 << AW;
    logic [W-1:0] rom [0:D-1];
    logic [63:0] wv;
    initial for (int i = 0; i < D; i++) begin wv = brd_rom_word(16'(i), K); rom[i] = wv[W-1:0]; end
    logic [31:0] x;
    brd_lfsr #(.SEED(SEED), .TAPS(32'h80200003)) u_x (.clk, .start, .q(x));
    logic [AW+1:0] pc = 0;
    always_ff @(posedge clk)
        if (start) pc <= 0; else if (pc[AW+1:AW] != 2'd2) pc <= pc + 1'b1;
    wire [1:0] ph = pc[AW+1:AW];
    wire [AW-1:0] ra = ph == 2'd0 ? pc[AW-1:0] : x[AW+3:4];
    wire re = (RE == 0) || start || x[2];
    logic [W-1:0] q;
    always_ff @(posedge clk) if (re) q <= rom[ra];
    logic rv = 0;
    always_ff @(posedge clk) rv <= (ph != 2'd2);
    wire [63:0] q64 = 64'(q);
    brd_misr u_m (.clk, .clr(start), .en(fold & rv), .d(brd_fold(q64)), .q(sig));
endmodule

// Self-test of one RAM written on wclk and read on rclk (the flow maps it to
// QCV_M10K SDP with RDCLK 1). Round r on wclk: write every address, with
// write enable 1 in rounds r%4 = 0, 1 and a[0] ^ r[0] in rounds 2, 3 (the
// words not written keep the last round's data), data pat(a) ^ mask(r%4);
// then hand over (toggle, synchronised). On rclk: read every address, fold
// into the signature, latch it as res[pass % 4], hand back. A pass's
// signature is compared with the one four passes earlier (nbad). The read
// side is held in reset while `rrst` (the PLL not locked).
module brd_dc_bist #(parameter int W = 10, parameter int AW = 10) (
    input logic wclk, input logic rclk, input logic rrst,
    output logic [127:0] res, output logic [15:0] npass, output logic [7:0] nbad);
    localparam int D = 1 << AW;
    (* ramstyle = "M10K" *) logic [W-1:0] mem [0:D-1];
    logic rtog = 0;   // read side's hand-back toggle
    // write side
    logic [AW-1:0] wa = 0;
    logic [1:0] wr = 0;
    logic wbusy = 1, wtog = 0;
    logic [1:0] ack_s = 0;
    wire [15:0] wa16 = 16'(wa);
    // brd_rom_word mixes every address bit into every data bit: no write data
    // bit is constant (constant-0 bits of a 40-bit block hit the asm limit in
    // board/findings/README.md).
    wire [63:0] pa = brd_rom_word(wa16, 16'h7A5B) ^ {16{wr[1] ^ wr[0], wr[1], 2'b01}};
    wire we = wbusy && (!wr[1] || (wa[0] ^ wr[0]));
    always_ff @(posedge wclk) begin
        ack_s <= {ack_s[0], rtog};
        if (we) mem[wa] <= pa[W-1:0];
        if (wbusy) begin
            wa <= wa + 1'b1;
            if (&wa) begin wbusy <= 1'b0; wtog <= ~wtog; end
        end else if (ack_s[1] == wtog) begin
            wbusy <= 1'b1; wr <= wr + 1'b1;
        end
    end
    // read side: IDLE -> READ (D addresses) -> DRAIN (last data) -> DONE -> IDLE
    logic [1:0] req_s = 0, st = 0;
    logic rv = 0;
    logic [AW-1:0] ra = 0;
    logic [W-1:0] q;
    logic [31:0] sig = 0;
    initial begin res = 0; npass = 0; nbad = 0; end
    always_ff @(posedge rclk) q <= mem[ra];
    wire [63:0] q64 = 64'(q);
    always_ff @(posedge rclk or posedge rrst)
        if (rrst) begin
            req_s <= 0; st <= 0; rtog <= 0; rv <= 0; ra <= 0; sig <= 0;
            res <= 0; npass <= 0; nbad <= 0;
        end else begin
            req_s <= {req_s[0], wtog};
            rv <= (st == 2'd1);
            if (rv) sig <= {sig[30:0], sig[31] ^ sig[21] ^ sig[1] ^ sig[0]} ^ brd_fold(q64);
            case (st)
                2'd0: if (req_s[1] != rtog) begin st <= 2'd1; ra <= 0; sig <= 0; end
                2'd1: begin ra <= ra + 1'b1; if (&ra) st <= 2'd2; end
                2'd2: if (!rv) st <= 2'd3;
                2'd3: begin
                    res[32 * npass[1:0] +: 32] <= sig;
                    if (npass >= 4 && res[32 * npass[1:0] +: 32] != sig && nbad != 8'hFF) nbad <= nbad + 1'b1;
                    npass <= npass + 1'b1;
                    rtog <= req_s[1];
                    st <= 2'd0;
                end
            endcase
        end
endmodule
