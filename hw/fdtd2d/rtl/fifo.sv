// Small memories for the streaming core: a show-ahead FIFO and a delay line.

// Single-clock FIFO with show-ahead output: q holds the oldest word whenever
// valid is high, pop takes it. count is the number of words stored (including
// the one on q). The RAM has registered read and output, so a word written
// into an empty FIFO shows on q three cycles later; the two-entry output
// queue keeps back-to-back pops at full rate.
/* verilator lint_off DECLFILENAME */
module fifo_sa #(
    parameter int W  = 256,
    parameter int AW = 6,
    parameter int QD = 4,             // output queue depth: 4 sustains a pop every cycle, 2 every other
    parameter     STYLE = "M10K"
) (
    input  logic          clk,
    input  logic          rst,
    input  logic          push,
    input  logic [W-1:0]  d,
    input  logic          pop,
    output logic          valid,
    output logic [W-1:0]  q,
    output logic [AW:0]   count
);
    (* ramstyle = STYLE *) logic [W-1:0] mem [0:(1<<AW)-1];

    logic [AW-1:0] wp, rp;            // RAM pointers
    logic [AW:0]   in_ram;            // words in the RAM not yet read out
    logic          rd1, rd2;          // RAM reads on their way (latency 2)
    logic [W-1:0]  r1, r2;
    // output queue: up to QD words already out of the RAM, oq[0] oldest
    logic [W-1:0]  oq [QD];
    logic [2:0]    on;

    wire take = pop && on != 0;
    // Issue a RAM read when the queue, counting reads in flight, has room.
    wire rd = (in_ram != 0) && (3'(on) + 3'(rd1) + 3'(rd2) - 3'(take) < 3'(QD));

    always_ff @(posedge clk) begin
        if (push) mem[wp] <= d;
        r1 <= mem[rp];
        r2 <= r1;
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            wp <= '0; rp <= '0; in_ram <= '0; rd1 <= 1'b0; rd2 <= 1'b0; on <= '0; count <= '0;
        end else begin
            if (push) wp <= wp + 1'b1;
            if (rd)   rp <= rp + 1'b1;
            in_ram <= in_ram + (AW+1)'(push) - (AW+1)'(rd);
            rd1 <= rd;
            rd2 <= rd1;
            count <= count + (AW+1)'(push) - (AW+1)'(take);
            on <= on + 3'(rd2) - 3'(take);
            // shift out the head, append the word arriving from the RAM
            for (int i = 0; i < QD; i++) begin
                if (take) begin
                    if (i < QD - 1) oq[i] <= oq[i+1];
                    if (rd2 && 3'(i) == on - 3'd1) oq[i] <= r2;
                end else if (rd2 && 3'(i) == on) begin
                    oq[i] <= r2;
                end
            end
        end
    end
    assign valid = (on != 0);
    assign q     = oq[0];
endmodule

// Fixed-length delay line through a RAM, advancing on ce: q at a ce cycle is d
// from dly ce cycles earlier, where the caller supplies raddr = waddr - (dly - 2)
// (dly >= 3). One shared write pointer serves every delay line in the chain.
// Read-during-write of one address returns the old word (M10K "old data").
module dline #(
    parameter int W  = 48,
    parameter int AW = 9
) (
    input  logic          clk,
    input  logic          ce,
    input  logic [AW-1:0] waddr,
    input  logic [AW-1:0] raddr,
    input  logic [W-1:0]  d,
    output logic [W-1:0]  q
);
    (* ramstyle = "M10K" *) logic [W-1:0] mem [0:(1<<AW)-1];
    logic [W-1:0] r;
    always_ff @(posedge clk)
        if (ce) begin
            mem[waddr] <= d;
            r <= mem[raddr];
            q <= r;
        end
endmodule

// Dual-clock simple dual-port RAM: written on wclk, read on rclk with a
// registered address (1 rclk of latency).
module ram_dc #(
    parameter int W  = 256,
    parameter int AW = 6
) (
    input  logic          wclk,
    input  logic          we,
    input  logic [AW-1:0] waddr,
    input  logic [W-1:0]  wd,
    input  logic          rclk,
    input  logic [AW-1:0] raddr,
    output logic [W-1:0]  q
);
    (* ramstyle = "M10K" *) logic [W-1:0] mem [0:(1<<AW)-1];
    always_ff @(posedge wclk) if (we) mem[waddr] <= wd;
    always_ff @(posedge rclk) q <= mem[raddr];
endmodule
