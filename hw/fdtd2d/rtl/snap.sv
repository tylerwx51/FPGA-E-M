// Live field snapshots for the host (the web UI's live view).
//
// The core writes a display frame to DDR on every pass: one byte per cell,
// {class[1:0], code[5:0]} (code = params.snap_code of the 8-bit display value,
// companded in the colormap's sqrt space). This node streams one of those
// frames out over a second Virtual JTAG node, IR width 2:
//   IR 2         REQ   Capture-DR pins the newest finished frame (the core
//                      writes elsewhere until the next REQ) and starts
//                      prefetching it into a 64-beat ring
//   IR 3         REQ/2 the same at half resolution: every second cell of
//                      every second row, a quarter of the bits. JTAG moves
//                      ~23 Mbit/s, so a full 512 x 512 frame (2.1 Mbit) caps
//                      the live view near 11 frames/s; at half size it is ~40.
//   IR 1         READ  Capture-DR loads the 256-bit header; Shift-DR then
//                      streams the frame, 32 cells per 256-bit word, row 0 first
// Nothing holds the core, so a snapshot costs no simulation time. Each frame
// is one whole pass (up to 32 time steps), the header says which step.
// The ring refills from DDR far faster than TCK drains it; the REQ scan and
// the header give the first beats time to arrive.
//
// Header word, LSB (first out) first:
//   [15:0] 0xF1D6 magic, [23:16] snapshots taken (seq), [24] request pending,
//   [25] half resolution, [63:32] step counter of the frame, [71:64] its slot, [79:72] map words
//   written plus material table swaps (low 8 bits), [87:80] version,
//   [111:96] NX, [127:112] NY (of the frame as sent: halved at half resolution)
module snap
    import fdtd_pkg::*;
#(
    parameter logic [7:0] VERSION = 8'd3
) (
    input  logic          clk,
    input  logic          rst,
    // display frames (fdtd_core)
    input  logic [1:0]    latest,
    input  logic [63:0]   latest_meta,  // {ny, nx, 1'b0, slot, map_writes, step}
    output logic [1:0]    sbuf,
    // DDR reads (fdtd_core read arbiter, client 1)
    output logic          rd_req,
    output logic [26:0]   rd_addr,
    output logic [4:0]    rd_len,
    input  logic          rd_ack,
    input  logic          rd_dv,
    input  logic [255:0]  rd_data,
    // JTAG side (sld_virtual_jtag)
    input  logic          tck,
    input  logic          tdi,
    output logic          tdo,
    input  logic [1:0]    ir,
    input  logic          cdr,
    input  logic          sdr
);
    localparam logic [15:0] MAGIC = 16'hF1D6;
    localparam logic [26:0] DISP_W0 = 27'((DDR_BASE + DISP_OFF) >> 5);
    localparam logic [26:0] DISP_SW = 27'(DISP_STRIDE >> 5);
    localparam int RING = 64;

    // ---------------- TCK -> clk: request toggle, read pointer ----------------
    /* verilator lint_off PROCASSINIT */
    logic        req_tog = 1'b0;      // TCK domain
    logic        req_half = 1'b0;     // TCK domain, set with req_tog
    logic [2:0]  tog_s = '0;
    logic [1:0]  half_s = '0;
    logic [15:0] rp = '0;             // TCK domain: ring words consumed, ever
    /* verilator lint_on PROCASSINIT */
    logic [15:0] rp_gray, rpg0, rpg1, rp_c;
    always_ff @(posedge clk) begin
        tog_s  <= {tog_s[1:0], req_tog};
        half_s <= {half_s[0], req_half};
        rpg0  <= rp_gray;
        rpg1  <= rpg0;
    end
    always_comb                       // Gray -> binary
        for (int i = 0; i < 16; i++) rp_c[i] = ^(rpg1 >> i);
    wire req = tog_s[2] ^ tog_s[1];

    // ---------------- clk side: pin a frame, prefetch it ----------------
    // Full resolution: the frame's beats in order, 4 per request. Half: of
    // every second row, beat pairs (2 per request); the even bytes of a pair
    // make one ring word. Counts below are in ring words.
    logic [7:0]   seq;
    logic [63:0]  h_meta;
    logic         half;
    logic [15:0]  base;               // rp when the request came in: ring slot of word 0
    logic [15:0]  issued, recv;       // ring words requested / written for this frame
    logic [15:0]  total;              // ring words in the frame
    logic [15:0]  f_addr;             // next beat to read, from the frame's start
    logic [4:0]   f_col;              // half: beat within the row
    logic [4:0]   bpr;                // beats per grid row (NX / 32)
    logic         lo_full;            // half: first beat of a pair is waiting
    logic [127:0] lo;
    logic [7:0]   drop;               // beats of an older request still to arrive
    logic [7:0]   outs;               // beats in flight
    logic         pend;
    logic         s_we;
    logic [5:0]   s_wa;
    logic [255:0] s_wd;

    wire [15:0] used  = issued - (rp_c - base);
    wire [15:0] words = half ? 16'd1 : 16'd4;      // ring words per request

    // NX * NY / 32 = (NX / 64) * NY * 2, without a multiplier
    function automatic logic [15:0] beats_of(input logic [9:0] x, input logic [9:0] y);
        logic [15:0] b;
        b = '0;
        for (int i = 0; i < 4; i++)
            if (x[6 + i]) b = b + (16'(y) << (i + 1));
        return b;
    endfunction

    function automatic logic [127:0] even_bytes(input logic [255:0] d);
        logic [127:0] o;
        for (int i = 0; i < 16; i++) o[i*8 +: 8] = d[i*16 +: 8];
        return o;
    endfunction

    always_ff @(posedge clk) begin
        s_we <= 1'b0;
        if (rst) begin
            sbuf <= '0;  seq <= '0;  h_meta <= '0;  pend <= 1'b0;  half <= 1'b0;
            issued <= '0;  recv <= '0;  total <= '0;  drop <= '0;  outs <= '0;
            rd_req <= 1'b0;
        end else begin
            outs <= outs + (rd_ack ? 8'(rd_len) : 8'd0) - 8'(rd_dv);
            if (req) pend <= 1'b1;
            if (pend && !rd_req) begin
                pend    <= 1'b0;
                sbuf    <= latest;
                h_meta  <= latest_meta;
                half    <= half_s[1];
                seq     <= seq + 1'b1;
                base    <= rp_c;
                issued  <= '0;
                recv    <= '0;
                f_addr  <= '0;
                f_col   <= '0;
                lo_full <= 1'b0;
                bpr     <= 5'(latest_meta[53:44] >> 5);
                total   <= half_s[1] ? beats_of(latest_meta[53:44], latest_meta[63:54]) >> 2
                                     : beats_of(latest_meta[53:44], latest_meta[63:54]);
                drop    <= outs - 8'(rd_dv);
            end else begin
                if (!rd_req && issued < total && 32'(used) + 32'(words) <= RING) begin
                    rd_req  <= 1'b1;
                    rd_addr <= DISP_W0 + 27'(sbuf) * DISP_SW + 27'(f_addr);
                    rd_len  <= half ? 5'd2 : 5'd4;
                end
                if (rd_ack) begin
                    rd_req <= 1'b0;
                    issued <= issued + words;
                    if (!half) begin
                        f_addr <= f_addr + 16'd4;
                    end else if (f_col + 5'd2 == bpr) begin   // end of a row: skip the next one
                        f_addr <= f_addr + 16'd2 + 16'(bpr);
                        f_col  <= '0;
                    end else begin
                        f_addr <= f_addr + 16'd2;
                        f_col  <= f_col + 5'd2;
                    end
                end
                if (rd_dv) begin
                    if (drop != 0) drop <= drop - 1'b1;
                    else if (half && !lo_full) begin
                        lo      <= even_bytes(rd_data);
                        lo_full <= 1'b1;
                    end else begin
                        lo_full <= 1'b0;
                        s_we <= 1'b1;
                        s_wa <= 6'(base + recv);
                        s_wd <= half ? {even_bytes(rd_data), lo} : rd_data;
                        recv <= recv + 1'b1;
                    end
                end
            end
        end
    end

    // ring: written on clk, read on TCK
    logic [255:0] rq;
    ram_dc #(.W(256), .AW(6)) u_ring (
        .wclk(clk), .we(s_we), .waddr(s_wa), .wd(s_wd),
        .rclk(tck), .raddr(rp[5:0]), .q(rq));

    // ---------------- TCK side: header, requests, streaming ----------------
    // latest_meta = {ny[9:0], nx[9:0], 1'b0, slot[2:0], map_writes[7:0], step[31:0]}
    wire [9:0]   o_nx  = half ? {1'b0, h_meta[53:45]} : h_meta[53:44];
    wire [9:0]   o_ny  = half ? {1'b0, h_meta[63:55]} : h_meta[63:54];
    wire [127:0] hdr_w = {6'b0, o_ny, 6'b0, o_nx, 8'h0, VERSION,
                          h_meta[39:32], 5'b0, h_meta[42:40], h_meta[31:0], 6'b0, half, pend, seq, MAGIC};
    logic [127:0] hdr0, hdr1;         // quasi-static: the host checks seq and pending
    logic [255:0] sr;
    logic [7:0]   bitcnt;

    always_ff @(posedge tck) begin
        hdr0 <= hdr_w;
        hdr1 <= hdr0;
        rp_gray <= rp ^ (rp >> 1);
        if (cdr && ir != 2'd0) begin
            sr     <= 256'(hdr1);
            bitcnt <= '0;
            if (ir[1]) begin
                req_tog  <= ~req_tog;
                req_half <= ir[0];
            end
        end else if (sdr && ir != 2'd0) begin
            if (ir == 2'd1 && bitcnt == 8'd255) begin
                sr     <= rq;               // rp has been stable for 256 TCKs
                rp     <= rp + 1'b1;
                bitcnt <= '0;
            end else begin
                sr     <= {tdi, sr[255:1]};
                bitcnt <= bitcnt + 1'b1;
            end
        end
    end
    assign tdo = sr[0];
endmodule
