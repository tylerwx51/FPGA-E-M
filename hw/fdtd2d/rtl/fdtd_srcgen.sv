// Source values for every engine, from one shared pipeline.
//
// Engine t runs time step n0 + t of the pass. Grid row y of that step gets
//   f = round(round(sine[phase_t + y * phase_row] * ramp[min(n0 + t, 255)]) * amp)
// with phase_t = phase0 + t * phase_inc (the phase accumulator after t more
// steps), exactly scripts/model.py's f(n, y).
//
// A row takes at least 64 words (NX >= 128), but the pipeline visits each of
// the 32 engines every 32 cycles with 10 cycles of latency, so it simply
// cycles through them: for engine t it reads the row at the engine's source
// stage (S11) and writes the value for the row after it into the engine's
// "next" register. By the time that row's first word reaches S11, the value
// has been written at least once (a row stays at S11 for >= 64 cycles, and
// a ce stall only makes it longer).
//
// Multipliers: y * phase_row (low 32 bits), sine * ramp and the amplitude.
module fdtd_srcgen
    import fdtd_pkg::*;
(
    input  logic                    clk,
    // pass constants
    input  logic [31:0]             phase0,
    input  logic [31:0]             phase_inc,
    input  logic [31:0]             phase_row,
    input  logic [31:0]             n0,           // step count at the start of the pass
    input  logic [19:0]             amp,
    // engines
    input  logic signed [10:0]      eng_y [NENG], // row at each engine's S11
    output logic [NENG-1:0]         we,
    output logic [19:0]             wd
);
    localparam int TW = $clog2(NENG);

    // G0: engine index, phase accumulator, row and ramp index
    logic [TW-1:0] t0;
    logic [31:0]   acc;               // phase0 + t0 * phase_inc
    always_ff @(posedge clk) begin
        t0  <= t0 + 1'b1;
        acc <= (t0 == TW'(NENG - 1)) ? phase0 : acc + phase_inc;
    end

    logic [TW-1:0] t1, t2, t3, t4, t5, t6, t7, t8, t9;
    logic [31:0]   ph1, ph2, ph3;
    logic [9:0]    y1;
    logic [7:0]    ri1, ri2, ri3;
    logic [31:0]   rowp2, rowp3;
    logic [31:0]   rp4;
    always_ff @(posedge clk) begin
        // G1
        t1  <= t0;
        ph1 <= acc;
        y1  <= 10'(eng_y[t0] + 11'sd1);
        ri1 <= (n0 + 32'(t0) >= 32'(RAMP_LEN - 1)) ? 8'(RAMP_LEN - 1) : 8'(n0 + 32'(t0));
        // G2, G3: y * phase_row (DSP, registered twice)
        t2 <= t1;  ph2 <= ph1;  ri2 <= ri1;
        rowp2 <= 32'(y1 * phase_row);
        t3 <= t2;  ph3 <= ph2;  ri3 <= ri2;
        rowp3 <= rowp2;
        // G4: row phase -> ROM addresses
        t4  <= t3;
        rp4 <= ph3 + rowp3;
    end

    // G4 -> G6: sine and ramp ROMs (2-cycle latency)
    logic [7:0] ri4;
    always_ff @(posedge clk) ri4 <= ri3;
    logic [17:0] sine_q;
    logic [16:0] ramp_q;
    rom #(.W(18), .AW(SINE_BITS), .INIT("gen/sine")) u_sine (
        .clk(clk), .addr(rp4[31 -: SINE_BITS]), .q(sine_q));
    rom #(.W(17), .AW(8), .INIT("gen/ramp")) u_ramp (
        .clk(clk), .addr(ri4), .q(ramp_q));

    logic signed [35:0] p7;
    logic signed [19:0] s8;
    logic signed [40:0] p9;
    logic [19:0]        amp_q;
    always_ff @(posedge clk) begin
        t5 <= t4;  t6 <= t5;  t7 <= t6;  t8 <= t7;  t9 <= t8;
        amp_q <= amp;
        p7 <= $signed(sine_q) * $signed({1'b0, ramp_q});            // G7
        s8 <= 20'((p7 + 36'sd32768) >>> 16);                        // G8
        p9 <= s8 * $signed({1'b0, amp_q});                          // G9
        wd <= 20'((p9 + 41'sd32768) >>> 16);                        // G10
        we <= '0;
        we[t9] <= 1'b1;
    end
endmodule
