// Streams a pseudo-random pattern to/from the HPS SDRAM through two f2sdram
// Avalon-MM ports (port 0 read-only, port 1 write-only, both 256-bit, word
// addressed: address = byte_address >> 5) and counts errors, beats and cycles.
//
// Modes (cfg_mode):
//   0 FULL   write region A, then read region A back and check it
//   1 READ   read region A and check it (needs a prior FULL/WRITE, same seed/size)
//   2 WRITE  write region A
//   3 BOTH   read+check region A while writing region B (= A + size) concurrently
// Region A starts at byte address BASE_BYTE. Size = 2^(15+cfg_size) beats of
// 32 bytes (1, 2, 4 or 8 MiB). Burst length = 2^cfg_burst beats (1..128).
//
// A run that makes no progress (no command accepted, no write beat accepted,
// no read beat returned) for 2^TIMEOUT_LOG2 cycles is abandoned: busy drops,
// timed_out is set and read/write are released. This is what happens while
// the HPS holds the FPGA ports in reset (SDRAM not initialised / fpgaportrst
// not released). Results of such a run are meaningless.
module ddr_tester #(
    parameter logic [31:0] BASE_BYTE    = 32'h2000_0000,
    parameter int          TIMEOUT_LOG2 = 26
) (
    input  logic         clk,
    input  logic         rst,

    input  logic         start,        // one-cycle pulse
    input  logic [1:0]   cfg_mode,
    input  logic [2:0]   cfg_burst,    // log2 burst length
    input  logic [1:0]   cfg_size,     // log2(size / 1 MiB)
    input  logic [7:0]   cfg_seed,

    // f2h_sdram0: Avalon-MM read-only, 256-bit
    output logic [26:0]  rd_address,
    output logic [7:0]   rd_burstcount,
    output logic         rd_read,
    input  logic         rd_waitrequest,
    input  logic [255:0] rd_readdata,
    input  logic         rd_readdatavalid,

    // f2h_sdram1: Avalon-MM write-only, 256-bit
    output logic [26:0]  wr_address,
    output logic [7:0]   wr_burstcount,
    output logic         wr_write,
    output logic [255:0] wr_writedata,
    output logic [31:0]  wr_byteenable,
    input  logic         wr_waitrequest,

    // results (stable once busy drops)
    output logic         busy,
    output logic         done,         // last run completed (not timed out)
    output logic         timed_out,    // last run abandoned
    output logic [31:0]  errors,       // read beats that did not match
    output logic [31:0]  rd_beats,
    output logic [31:0]  wr_beats,
    output logic [31:0]  cycles,       // whole run
    output logic [31:0]  wr_cycles,    // first write command .. last write beat accepted
    output logic [31:0]  rd_cycles,    // first read command .. last read beat returned
    output logic [31:0]  first_err_idx,
    output logic [31:0]  first_err_got,  // lane 0 of the first bad beat
    output logic [31:0]  first_err_exp,
    output logic [7:0]   max_rd_pending  // most read bursts in flight at once
);
    localparam logic [26:0] BASE_WORD = 27'(BASE_BYTE >> 5);

    // ------------------------------------------------------------------
    // Pattern: 8 lanes of 32 bits, an invertible function of the beat index
    // (so every beat in a region is different) with a per-lane constant (so
    // lane swaps show up) and the seed in the top byte.
    // ------------------------------------------------------------------
    function automatic logic [31:0] rol(input logic [31:0] x, input int n);
        return (x << n) | (x >> (32 - n));
    endfunction

    function automatic logic [255:0] pattern(input logic [23:0] idx, input logic [7:0] seed);
        logic [31:0] x, w;
        logic [255:0] d;
        x = {seed, idx};
        w = x ^ rol(x, 7) ^ rol(x, 19);
        for (int l = 0; l < 8; l++)
            d[32*l +: 32] = w ^ (32'h9E37_79B9 * (l + 1)) ^ rol(w, 3 + 4 * l);
        return d;
    endfunction

    // ------------------------------------------------------------------
    // Run control
    // ------------------------------------------------------------------
    logic [1:0]  mode;
    logic [7:0]  blen;          // burst length in beats
    logic [23:0] nbeats;        // beats per region
    logic [7:0]  seed;

    logic rd_phase, wr_phase;   // read / write side active
    logic rd_done_s, wr_done_s;
    logic [TIMEOUT_LOG2-1:0] idle;

    // write side
    logic [23:0] wr_idx;        // next beat to send
    logic [7:0]  wr_left;       // beats left in current burst (0 = between bursts)
    logic [26:0] wr_base;
    logic [7:0]  wr_seed;
    // read side
    logic [23:0] rd_cmd_idx;    // beat index of next read command
    logic [23:0] rd_idx;        // next beat expected back
    logic [7:0]  rd_pending;    // bursts issued but not fully returned
    logic [7:0]  rd_ret_in_burst;

    wire wr_accept   = wr_write & ~wr_waitrequest;
    wire rd_accept   = rd_read  & ~rd_waitrequest;
    wire wr_last_cmd = (wr_idx + 24'(blen) >= nbeats);   // burst starting at wr_idx is the last
    wire progress    = wr_accept | rd_accept | rd_readdatavalid;

    assign wr_byteenable = '1;
    assign wr_burstcount = blen;
    assign rd_burstcount = blen;
    assign wr_address    = wr_base + 27'(wr_idx);
    assign rd_address    = BASE_WORD + 27'(rd_cmd_idx);
    assign wr_writedata  = pattern(wr_idx, wr_seed);

    // read checker pipeline
    logic          chk_v;
    logic [255:0]  chk_got, chk_exp;
    logic [23:0]   chk_idx;
    logic [7:0]    lane_bad;
    logic          lane_v;
    logic [23:0]   lane_idx;
    logic [31:0]   lane_got, lane_exp;

    always_ff @(posedge clk) begin
        // stage 1: capture returned data and the expected pattern
        chk_v   <= rd_readdatavalid;
        chk_got <= rd_readdata;
        chk_exp <= pattern(rd_idx, seed);
        chk_idx <= rd_idx;
        // stage 2: per-lane compare
        lane_v   <= chk_v;
        lane_idx <= chk_idx;
        lane_got <= chk_got[31:0];
        lane_exp <= chk_exp[31:0];
        for (int l = 0; l < 8; l++)
            lane_bad[l] <= chk_got[32*l +: 32] != chk_exp[32*l +: 32];
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            busy <= 1'b0; done <= 1'b0; timed_out <= 1'b0;
            rd_read <= 1'b0; wr_write <= 1'b0;
            rd_phase <= 1'b0; wr_phase <= 1'b0;
            errors <= '0; rd_beats <= '0; wr_beats <= '0;
            cycles <= '0; wr_cycles <= '0; rd_cycles <= '0;
            first_err_idx <= '1; first_err_got <= '0; first_err_exp <= '0;
            max_rd_pending <= '0;
        end else if (start && !busy) begin
            mode   <= cfg_mode;
            blen   <= 8'd1 << cfg_burst;
            nbeats <= 24'd1 << (15 + cfg_size);
            seed   <= cfg_seed;
            busy <= 1'b1; done <= 1'b0; timed_out <= 1'b0;
            errors <= '0; rd_beats <= '0; wr_beats <= '0;
            cycles <= '0; wr_cycles <= '0; rd_cycles <= '0;
            first_err_idx <= '1; first_err_got <= '0; first_err_exp <= '0;
            max_rd_pending <= '0;
            idle <= '0;
            wr_idx <= '0; wr_left <= '0;
            wr_base <= (cfg_mode == 2'd3) ? BASE_WORD + 27'(24'd1 << (15 + cfg_size)) : BASE_WORD;
            wr_seed <= (cfg_mode == 2'd3) ? ~cfg_seed : cfg_seed;
            rd_cmd_idx <= '0; rd_idx <= '0; rd_pending <= '0; rd_ret_in_burst <= '0;
            wr_phase  <= (cfg_mode != 2'd1);
            rd_phase  <= (cfg_mode == 2'd1) || (cfg_mode == 2'd3);
            wr_done_s <= (cfg_mode == 2'd1);
            rd_done_s <= (cfg_mode == 2'd2);
            wr_write  <= (cfg_mode != 2'd1);
            rd_read   <= (cfg_mode == 2'd1) || (cfg_mode == 2'd3);
        end else if (busy) begin
            cycles <= cycles + 1;
            if (wr_phase) wr_cycles <= wr_cycles + 1;
            if (rd_phase) rd_cycles <= rd_cycles + 1;

            // ---- write side: bursts back to back, one beat per accept ----
            if (wr_accept) begin
                wr_beats <= wr_beats + 1;
                wr_idx   <= wr_idx + 1;
                if (wr_left == 0) begin          // first beat of a burst
                    wr_left <= blen - 1;
                    if (blen == 1 && wr_last_cmd) begin
                        wr_write <= 1'b0; wr_phase <= 1'b0; wr_done_s <= 1'b1;
                    end
                end else begin
                    wr_left <= wr_left - 1;
                    if (wr_left == 1 && wr_idx + 1 == nbeats) begin
                        wr_write <= 1'b0; wr_phase <= 1'b0; wr_done_s <= 1'b1;
                    end
                end
                // FULL: start the read-back once the last write beat is accepted
                if (mode == 2'd0 && wr_idx + 1 == nbeats) begin
                    rd_phase <= 1'b1; rd_read <= 1'b1;
                end
            end

            // ---- read side: commands ----
            if (rd_accept) begin
                rd_cmd_idx <= rd_cmd_idx + 24'(blen);
                if (rd_cmd_idx + 24'(blen) >= nbeats) rd_read <= 1'b0;
            end
            // ---- read side: returned data ----
            if (rd_readdatavalid) begin
                rd_idx   <= rd_idx + 1;
                rd_beats <= rd_beats + 1;
                rd_ret_in_burst <= (rd_ret_in_burst == blen - 1) ? 8'd0 : rd_ret_in_burst + 1;
                if (rd_idx + 1 == nbeats) begin
                    rd_phase <= 1'b0; rd_done_s <= 1'b1;
                end
            end
            rd_pending <= rd_pending + (rd_accept ? 8'd1 : 8'd0)
                          - ((rd_readdatavalid && rd_ret_in_burst == blen - 1) ? 8'd1 : 8'd0);
            if (rd_pending > max_rd_pending) max_rd_pending <= rd_pending;

            // ---- checker results ----
            if (lane_v && |lane_bad) begin
                errors <= errors + 1;
                if (errors == 0) begin
                    first_err_idx <= 32'(lane_idx);
                    first_err_got <= lane_got;
                    first_err_exp <= lane_exp;
                end
            end

            // ---- completion (wait for the checker pipeline to drain) ----
            if (wr_done_s && rd_done_s && !chk_v && !lane_v && !rd_readdatavalid) begin
                busy <= 1'b0; done <= 1'b1;
            end

            // ---- watchdog ----
            idle <= progress ? '0 : idle + 1;
            if (&idle) begin
                busy <= 1'b0; timed_out <= 1'b1;
                rd_read <= 1'b0; wr_write <= 1'b0;
                rd_phase <= 1'b0; wr_phase <= 1'b0;
            end
        end
    end

endmodule
