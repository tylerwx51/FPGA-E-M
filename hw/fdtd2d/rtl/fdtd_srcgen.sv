// Source values for every engine, from one shared pipeline.
//
// Every grid row y has its own phase step inc[y] (frequency), phase offset
// off[y] and gain[y] in the source table, and its own phase accumulator acc[y]
// (0 after a clear, + inc[y] per time step). Engine t runs time step n0 + t of
// the pass, so grid row y of that step gets
//   f = sat(round(round(round(sine[acc[y] + t * inc[y] + off[y] * 2^16]
//                              * ramp[min(n0 + t, 255)]) * amp) * gain[y] / 2^12))
// with acc[y] the accumulator at the start of the pass: scripts/model.py's
// f(n, y).
//
// A row takes at least 64 words (NX >= 128), but the pipeline visits each of
// the 32 engines every 32 cycles with 15 cycles of latency, so it simply
// cycles through them: for engine t it reads the row at the engine's source
// stage (S11) and writes the value for the row after it into the engine's
// "next" register. By the time that row's first word reaches S11, the value
// has been written at least once (a row stays at S11 for >= 64 cycles, and
// a ce stall only makes it longer).
//
// Accumulators: two banks. The pass reads acc[y] from bank abank (or 0 when
// fresh: the first pass after a clear) and writes acc[y] + k * inc[y], the
// value at the end of its k steps, into the other bank whenever it serves the
// pass's last engine (t = k - 1). That engine is the furthest behind, so no
// engine reads the row again in this pass, and every visit computes the same
// value, so the repeats are harmless. The core flips abank after the pass.
// Rows outside the grid get stray writes (at the edges of the stream); a new
// grid size always clears, so they are never read.
//
// Source table: two banks of SRC_WORDS words, 4 rows per word ({gain[15:0],
// off[15:0], inc[31:0]} at [64i +: 64] for row 4w + i). The host writes the back bank (host_regs) and
// tbank moves only between passes.
//
// Multipliers: t * inc[y] is 5 shifted adds in logic; sine * ramp, the slot
// amplitude and the row gain use DSP blocks.
module fdtd_srcgen
    import fdtd_pkg::*;
(
    input  logic                    clk,
    // pass constants
    input  logic [31:0]             n0,           // step count at the start of the pass
    input  logic [5:0]              k,            // steps in the pass (1..32)
    input  logic [19:0]             amp,
    input  logic                    wb_en,        // a stepping pass runs: write accumulators back
    input  logic                    abank,        // accumulator bank this pass reads
    input  logic                    fresh,        // accumulators read as 0 (first pass after a clear)
    input  logic                    tbank,        // source table bank in use
    // source table write port (host_regs, back bank)
    input  logic                    st_we,
    input  logic [8:0]              st_waddr,     // {bank, word}
    input  logic [255:0]            st_wd,
    // engines
    input  logic signed [10:0]      eng_y [NENG], // row at each engine's S11
    output logic [NENG-1:0]         we,
    output logic [19:0]             wd
);
    localparam int TW = $clog2(NENG);
    localparam int YW = $clog2(SRC_ROWS);
    localparam int WW = $clog2(SRC_WORDS);

    // G0: engine index
    logic [TW-1:0] t0;
    always_ff @(posedge clk) t0 <= t0 + 1'b1;

    // G1: the row this engine needs next, ramp index, write-back flag
    logic [TW-1:0] t1, t2, t3, t4, t5, t6;
    logic [YW-1:0] y1, y2, y3, y4, y5, y6;
    logic [7:0]    ri1, ri2, ri3, ri4, ri5, ri6, ri7;
    logic          wb1, wb2, wb3, wb4, wb5, wb6;
    always_ff @(posedge clk) begin
        t1  <= t0;
        y1  <= YW'(eng_y[t0] + 11'sd1);
        ri1 <= (n0 + 32'(t0) >= 32'(RAMP_LEN - 1)) ? 8'(RAMP_LEN - 1) : 8'(n0 + 32'(t0));
        wb1 <= wb_en && 6'(t0) == k - 6'd1;
    end

    // G1 -> G3: source table word and accumulator of row y1 (2-cycle RAMs)
    logic [255:0] tq;
    logic [31:0]  aq;
    ram_sdp_init #(.W(256), .AW(WW + 1), .INIT("gen/srctab")) u_tab (
        .clk, .we(st_we), .waddr(st_waddr), .wd(st_wd),
        .raddr({tbank, y1[YW-1:2]}), .q(tq));

    logic          aw_we;
    logic [YW-1:0] aw_y;
    logic [31:0]   aw_d;
    ram_sdp #(.W(32), .AW(YW + 1)) u_acc (
        .clk, .we(aw_we), .waddr({~abank, aw_y}), .wd(aw_d),
        .raddr({abank, y1}), .q(aq));

    logic [31:0] inc4, off4, a4, inc5, off5, inc6, off6;
    logic [15:0] g4, g5, g6, g7, g8, g9, g10, g11, g12, g13;
    logic [31:0] sa5, sb5, base6, ph7;
    always_ff @(posedge clk) begin
        t2 <= t1;  y2 <= y1;  ri2 <= ri1;  wb2 <= wb1;
        t3 <= t2;  y3 <= y2;  ri3 <= ri2;  wb3 <= wb2;
        // G4: this row's entry out of the word; the pass start accumulator
        t4  <= t3;  y4 <= y3;  ri4 <= ri3;  wb4 <= wb3;
        inc4 <= tq[64 * 32'(y3[1:0]) +: 32];
        off4 <= {tq[64 * 32'(y3[1:0]) + 32 +: 16], 16'd0};
        g4   <= tq[64 * 32'(y3[1:0]) + 48 +: 16];
        a4   <= fresh ? 32'd0 : aq;
        // G5, G6: acc + t * inc (t < 32: five shifted copies of inc, two 3-input adds)
        t5  <= t4;  y5 <= y4;  ri5 <= ri4;  wb5 <= wb4;  inc5 <= inc4;  off5 <= off4;  g5 <= g4;
        sa5 <= a4 + (t4[0] ? inc4 : 32'd0) + (t4[1] ? inc4 << 1 : 32'd0);
        sb5 <= (t4[2] ? inc4 << 2 : 32'd0) + (t4[3] ? inc4 << 3 : 32'd0) + (t4[4] ? inc4 << 4 : 32'd0);
        t6  <= t5;  y6 <= y5;  ri6 <= ri5;  wb6 <= wb5;  inc6 <= inc5;  off6 <= off5;  g6 <= g5;
        base6 <= sa5 + sb5;
        // G7: the row's phase; the last engine's visit stores the end-of-pass accumulator
        ph7   <= base6 + off6;
        ri7   <= ri6;
        aw_we <= wb6;
        aw_y  <= y6;
        aw_d  <= base6 + inc6;            // acc + (k - 1) * inc + inc
    end

    // G7 -> G9: sine and ramp ROMs (2-cycle latency)
    logic [TW-1:0] t7, t8, t9, t10, t11, t12, t13, t14;
    logic [17:0] sine_q;
    logic [16:0] ramp_q;
    rom #(.W(18), .AW(SINE_BITS), .INIT("gen/sine")) u_sine (
        .clk(clk), .addr(ph7[31 -: SINE_BITS]), .q(sine_q));
    rom #(.W(17), .AW(8), .INIT("gen/ramp")) u_ramp (
        .clk(clk), .addr(ri7), .q(ramp_q));

    logic signed [35:0] p10;
    logic signed [19:0] s11;
    logic signed [40:0] p12;
    logic signed [19:0] v13;
    logic signed [36:0] p14;
    logic signed [24:0] r14;
    logic [19:0]        amp_q;
    assign r14 = 25'((p14 + 37'sd2048) >>> 12);
    always_ff @(posedge clk) begin
        t7 <= t6;  t8 <= t7;  t9 <= t8;  t10 <= t9;  t11 <= t10;  t12 <= t11;  t13 <= t12;  t14 <= t13;
        g7 <= g6;  g8 <= g7;  g9 <= g8;  g10 <= g9;  g11 <= g10;  g12 <= g11;  g13 <= g12;
        amp_q <= amp;
        p10 <= $signed(sine_q) * $signed({1'b0, ramp_q});           // G10
        s11 <= 20'((p10 + 36'sd32768) >>> 16);                      // G11
        p12 <= s11 * $signed({1'b0, amp_q});                        // G12
        v13 <= 20'((p12 + 41'sd32768) >>> 16);                      // G13
        p14 <= v13 * $signed({1'b0, g13});                          // G14: row gain
        wd  <= (r14 > 25'sd524287) ? 20'sd524287 :                  // G15: round, saturate
               (r14 < -25'sd524288) ? -20'sd524288 : 20'(r14);
        we  <= '0;
        we[t14] <= 1'b1;
    end
endmodule
