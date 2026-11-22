// Live field snapshots for the host (the web UI's live view).
//
// A second Virtual JTAG node, IR width 2:
//   IR 2  SNAP_FIELD  Capture-DR requests a snapshot of the display values
//   IR 3  SNAP_CLASS  Capture-DR requests a snapshot of the cell classes
//   IR 1  READ        Capture-DR loads the header word; Shift-DR then streams
//                     the snapshot, one 384-bit word per 64 cells, word 0 first
// (Every scan shifts the header out first, so a SNAP scan of any length also
// returns it.)
//
// A request holds the core between two time steps (the board top gates
// step_req and clear_req with `hold`), then copies the display buffer's 1024
// words into the snapshot RAM through the buffer's core-side port, which is
// free while the core idles. That takes ~1050 clocks (14 us at 74.25 MHz) plus
// up to one step of waiting, so every snapshot is one whole time step. The
// host shifts a few thousand bits of SNAP scan to cover that before it reads.
//
// Field words hold 64 x 6-bit codes (lane l at [6l+5:6l]): the 8-bit display
// value companded in the colormap's sqrt space, fdtd_pkg::snap_code
// (scripts/params.py snap_code). Class words hold 64 x 2-bit classes in
// [127:0]. The snapshot RAM is 1024 x 384 (39 M10K), written on clk and read
// on TCK.
//
// Header word, LSB (first out) first:
//   [15:0] 0xF1D5 magic, [23:16] snapshots taken (seq), [24] copy pending or
//   running, [25] mode of the snapshot in the RAM (0 field, 1 class),
//   [63:32] step counter when it was taken, [71:64] running slot,
//   [79:72] map words written plus material table swaps so far (low 8 bits), [87:80] version
module snap
    import fdtd_pkg::*;
#(
    parameter logic [7:0] VERSION = 8'd1
) (
    input  logic                clk,
    input  logic                rst,
    // core interlock
    input  logic                core_idle,
    output logic                hold,         // keep the core from starting a step or clear
    output logic                copying,      // rd_addr owns the display buffer's core port
    output logic [9:0]          rd_addr,
    input  logic [LANES*10-1:0] rd_q,         // 2-cycle latency
    // header fields (clk domain)
    input  logic [31:0]         step_count,
    input  logic [7:0]          scene,
    input  logic [7:0]          map_writes,
    // JTAG side (sld_virtual_jtag)
    input  logic                tck,
    input  logic                tdi,
    output logic                tdo,
    input  logic [1:0]          ir,
    input  logic                cdr,
    input  logic                sdr
);
    localparam int WW = 384;
    localparam logic [15:0] MAGIC = 16'hF1D5;

    // ---------------- clk side: request, hold, copy ----------------
    /* verilator lint_off PROCASSINIT */
    logic       req_tog = 1'b0, req_mode = 1'b0;   // TCK domain
    logic [2:0] tog_s = '0;
    /* verilator lint_on PROCASSINIT */
    logic [1:0] mode_s;
    always_ff @(posedge clk) begin
        tog_s  <= {tog_s[1:0], req_tog};
        mode_s <= {mode_s[0], req_mode};
    end
    wire req = tog_s[2] ^ tog_s[1];

    typedef enum logic [1:0] {C_IDLE, C_WAIT, C_COPY} cstate_t;
    cstate_t     cs;
    logic        pend, mode;
    logic [3:0]  settle;
    logic [10:0] a;                   // issue address, 0 .. WORDS
    logic [1:0]  v;                   // read pipeline valid
    logic [9:0]  a1, a2;
    logic [7:0]  seq;
    logic [31:0] h_step;
    logic [7:0]  h_scene, h_mapw;
    // snapshot RAM write port
    logic          s_we;
    logic [9:0]    s_wa;
    logic [WW-1:0] s_wd;

    assign copying = (cs == C_COPY);
    assign rd_addr = a[9:0];

    always_ff @(posedge clk) begin
        v  <= {v[0], copying && a != 11'(WORDS)};
        a1 <= a[9:0];
        a2 <= a1;
        s_we <= v[1];
        s_wa <= a2;
        s_wd <= '0;
        for (int l = 0; l < LANES; l++)
            if (mode) s_wd[l*2 +: 2] <= rd_q[l*10 + 8 +: 2];
            else      s_wd[l*6 +: 6] <= snap_code(rd_q[l*10 +: 8]);

        if (rst) begin
            cs   <= C_IDLE;
            hold <= 1'b0;
            pend <= 1'b0;
            seq  <= '0;
            mode <= 1'b0;
            h_step <= '0; h_scene <= '0; h_mapw <= '0;
        end else begin
            unique case (cs)
                C_IDLE: if (pend) begin
                    hold   <= 1'b1;
                    settle <= '0;
                    cs     <= C_WAIT;
                end
                // The core's last display write lands a couple of clocks after
                // it reports idle; 16 idle clocks in a row is plenty.
                C_WAIT: begin
                    settle <= core_idle ? settle + 4'd1 : 4'd0;
                    if (core_idle && settle == 4'hF) begin
                        cs      <= C_COPY;
                        a       <= '0;
                        pend    <= 1'b0;
                        mode    <= mode_s[1];
                        h_step  <= step_count;
                        h_scene <= scene;
                        h_mapw  <= map_writes;
                    end
                end
                default: begin  // C_COPY
                    if (a != 11'(WORDS)) a <= a + 11'd1;
                    if (s_we && s_wa == 10'(WORDS - 1)) begin
                        cs   <= C_IDLE;
                        hold <= 1'b0;
                        seq  <= seq + 8'd1;
                    end
                end
            endcase
            if (req) pend <= 1'b1;          // a request during a copy runs another one after it
        end
    end

    // Snapshot RAM: written on clk, read on TCK
    (* ramstyle = "M10K", max_depth = 1024 *) logic [WW-1:0] mem [0:WORDS-1];
    always_ff @(posedge clk) if (s_we) mem[s_wa] <= s_wd;

    // ---------------- TCK side: header, requests, streaming ----------------
    wire [87:0] hdr = {VERSION, h_mapw, h_scene, h_step, 6'b0, mode, pend || cs != C_IDLE, seq, MAGIC};
    logic [87:0]   hdr0, hdr1;        // quasi-static: the host checks seq and busy
    logic [WW-1:0] sr, rq;
    logic [8:0]    bitcnt;
    logic [9:0]    rptr;

    always_ff @(posedge tck) begin
        hdr0 <= hdr;
        hdr1 <= hdr0;
        rq   <= mem[rptr];
        if (cdr && ir != 2'd0) begin
            sr     <= WW'(hdr1);
            bitcnt <= '0;
            rptr   <= '0;
            if (ir[1]) begin
                req_tog  <= ~req_tog;
                req_mode <= ir[0];
            end
        end else if (sdr && ir != 2'd0) begin
            if (ir == 2'd1 && bitcnt == 9'(WW - 1)) begin
                sr     <= rq;               // rptr has been stable for WW clocks
                rptr   <= rptr + 10'd1;
                bitcnt <= '0;
            end else begin
                sr     <= {tdi, sr[WW-1:1]};
                bitcnt <= bitcnt + 9'd1;
            end
        end
    end
    assign tdo = sr[0];
endmodule
