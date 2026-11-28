// Host link: scene uploads and run-time parameters over JTAG (USB-Blaster).
//
// The host shifts a stream of fixed-size frames into a Virtual JTAG data
// register (scripts/hostproto.py builds them, tools/fdtd2d-server/host_jtag.tcl shifts
// them). Each scan is: the 16-bit SYNC word, the frames back to back, then at
// least 16 zero bits of padding. TDI reaches this logic several TCK edges
// late through the SLD hub (7 on this build), so the receiver ignores
// everything before SYNC and counts frames from there; the padding pushes the
// last frame's tail through. A partial frame at the end is dropped. Frame
// layout, LSB (first bit shifted) first:
//
//   [3:0]    op     0 nop, 1 map write, 2 register write
//   [31:4]   addr   map write: {slot[2:0], word[12:0]}; register write: register index
//   [287:32] data   map write: 64 cells x 4-bit material ID, raster order
//                   (cell 0 in the LSBs); register write: value in the low bits
//
// Registers (host_regs):
//   0  SCENE      [7:0] slot, [8] clear the fields as well
//   1  CLEAR      any write: zero the fields and restart the source
//   2  (retired: PHASE_INC, now per row in the source table)
//   3  CTRL       [0] host overrides SW3:0, [2:1] steps/frame 1,4,32,unlimited,
//                 [3] pause, [4] display gain x4
//   4  MAT_COMMIT any write: swap material table banks
//   5  (retired: PHASE_ROW, now per row in the source table)
//   6  SRC_COMMIT any write: swap source table banks
//   16+s AMP[s]   [19:0] source amplitude used while slot s runs
//   48+s DIMS[s]  [9:0] NX, [25:16] NY of slot s (NX a multiple of 64 in
//                 128..512, NY even, <= 704); when the running grid's size
//                 changes the fields are cleared
//   32+i MAT[i]   [40:0] material i: {cls[1:0], src, pec, lossy, kh[17:0], ke[17:0]}
//                 (params.pack_mat), written into the back bank
//   256+w SRC[w]  source table rows 4w..4w+3, row 4w+i at [64i +: 64] =
//                 {gain[15:0], off[15:0], inc[31:0]}: gain (1.0 = 2^12, on top
//                 of AMP), phase offset (top 16 bits of the phase) and phase
//                 step per time step of grid row y's source cells
//                 (params.pack_src, rtl/fdtd_srcgen.sv), into the back bank
//
// SCENE, AMP and DIMS are double buffered: the core picks them up only between
// passes, so a swap to a freshly written idle slot is tear free.
// Map words go straight to the slot's region in DDR.
//
// The material table (what each 4-bit cell ID means) has two banks of 16
// entries. MAT writes go to the back bank and MAT_COMMIT makes it the front one
// at the next step boundary, so a whole new table lands between two steps. The
// host sends all 16 entries then a commit (hostproto.mat_frames), and waits at
// least one step before starting another table. At reset a loader copies
// gen/mat_lut (params.material_table) into both banks, before the core's first
// step: the 1024-cycle reset clear covers the 34 cycles it takes.
//
// The source table works the same way (SRC writes to the back bank, SRC_COMMIT
// swaps between passes; hostproto.src_frames sends every row then a commit).
// Both banks start out as gen/srctab: every row at the default wavelength,
// all in phase.
//
// Capturing the data register (start of every DR shift) loads a 168-bit status
// word that shifts out first:
//   [15:0] 0xFD2D magic, [31:16] frames received, [63:32] step counter (Gray),
//   [71:64] running slot, [79:72] CTRL, [87:80] number of slots, [95:88] version,
//   [103:96] frames applied on the clk side (low 8 bits),
//   [135:104] build ID (gen/build_id.mif, see scripts/build_id.py),
//   [151:136] DDR status: [3:0] core state, [4] DDR probe passed, [5] built-in
//   maps loaded, [15:8] probe retries; [167:152] 0

/* verilator lint_off DECLFILENAME */
package host_pkg;
    localparam int FRAME_W  = 288;
    localparam int STATUS_W = 168;
    localparam logic [15:0] SYNC = 16'hB5E7;
    localparam logic [3:0] OP_MAP = 4'd1, OP_REG = 4'd2;
    localparam int REG_SCENE = 0, REG_CLEAR = 1, REG_CTRL = 3, REG_MAT_COMMIT = 4,
                   REG_SRC_COMMIT = 6, REG_AMP = 16, REG_MAT = 32, REG_DIMS = 48, REG_SRC = 256;
    localparam logic [15:0] MAGIC   = 16'hFD2D;
    localparam logic [7:0]  VERSION = 8'd8;     // 4: rtl/snap.sv present, 5: writable material table, 6: PHASE_ROW,
                                                // 7: grids in DDR (DIMS, wider frames, frame snapshots),
                                                // 8: per-row source table (SRC, SRC_COMMIT) replaces PHASE_INC/PHASE_ROW
endpackage

// TCK-domain shift register and the handoff of whole frames to clk.
module jtag_frame_rx
    import host_pkg::*;
(
    // JTAG side (sld_virtual_jtag)
    input  logic                tck,
    input  logic                tdi,
    output logic                tdo,
    input  logic                active,       // our IR value is selected
    input  logic                cdr,          // virtual Capture-DR
    input  logic                sdr,          // virtual Shift-DR
    input  logic [79:0]         status,       // clk domain, quasi-static; [63:56] unused, [79:64] DDR status
    // clk side
    input  logic                clk,
    output logic                frame_valid,  // 1-cycle pulse
    output logic [FRAME_W-1:0]  frame
);
    localparam int CW = $clog2(FRAME_W);

    /* verilator lint_off PROCASSINIT */
    logic               tog = 1'b0;           // flips once per completed frame
    logic [15:0]        nframes = '0;
    logic [7:0]         applied = '0;         // clk side
    /* verilator lint_on PROCASSINIT */
    logic [FRAME_W-1:0] sr, hold;
    logic [CW-1:0]      bitcnt;
    logic               synced;               // SYNC seen in this scan
    logic [15:0]        win;                  // last 16 bits while hunting for SYNC
    logic [79:0]        st0, st1;             // status synchronised to TCK
    logic [31:0]        bid, bid0, bid1;      // build ID (clk ROM), and in TCK

    always_ff @(posedge tck) begin
        st0 <= {status[79:64], applied, status[55:0]};
        st1 <= st0;
        bid0 <= bid;
        bid1 <= bid0;
        if (active && cdr) begin
            sr     <= FRAME_W'({st1[79:64], bid1, st1[63:56], VERSION, st1[55:0], nframes, MAGIC});
            bitcnt <= '0;
            synced <= 1'b0;
            win    <= '0;
        end else if (active && sdr) begin
            sr <= {tdi, sr[FRAME_W-1:1]};
            if (!synced) begin
                win <= {tdi, win[15:1]};
                if ({tdi, win[15:1]} == SYNC) synced <= 1'b1;
            end else if (bitcnt == CW'(FRAME_W - 1)) begin
                bitcnt  <= '0;
                hold    <= {tdi, sr[FRAME_W-1:1]};
                tog     <= ~tog;
                nframes <= nframes + 16'd1;
            end else begin
                bitcnt <= bitcnt + 1'b1;
            end
        end
    end
    assign tdo = sr[0];

    // Build ID: a ROM rather than a parameter so a scene-only rebuild (which
    // only patches ROM init files, no fitter) still updates it. The address
    // just has to be non-constant to keep the ROM from being folded away;
    // both words hold the ID.
    rom #(.W(32), .AW(1), .INIT("gen/build_id")) u_build_id (
        .clk, .addr(applied[0]), .q(bid));

    // hold is stable for FRAME_W TCK cycles after tog flips, far longer than
    // the 3-flop synchroniser takes, so it is sampled directly.
    /* verilator lint_off PROCASSINIT */
    logic [2:0] tog_s = '0;
    /* verilator lint_on PROCASSINIT */
    always_ff @(posedge clk) begin
        tog_s       <= {tog_s[1:0], tog};
        frame_valid <= tog_s[2] ^ tog_s[1];
        if (tog_s[2] ^ tog_s[1]) begin
            frame   <= hold;
            applied <= applied + 8'd1;
        end
    end
endmodule

// clk-domain frame decoder: map writes, registers, material table, scene changes and clears.
module host_regs
    import fdtd_pkg::*, host_pkg::*;
(
    input  logic                clk,
    input  logic                rst,
    input  logic                frame_valid,
    input  logic [FRAME_W-1:0]  frame,
    input  logic                next_scene,   // KEY1 press: next slot + clear
    input  logic                core_idle,
    // to the core
    output logic [SCENE_W-1:0]  scene,
    output logic [19:0]         amp,
    output logic [9:0]          nx,           // running grid size
    output logic [9:0]          ny,
    output logic                clr_owed,     // clear request (held until the core is idle)
    output logic                map_we,
    output logic [2:0]          map_slot,
    output logic [12:0]         map_word,
    output logic [255:0]        map_wd,
    output logic                mat_we,       // material table write: {bank, id}
    output logic [4:0]          mat_waddr,
    output logic [MAT_W-1:0]    mat_wd,
    output logic                mat_bank,     // bank the core reads (moves only while idle)
    output logic                mat_flip,     // 1-cycle pulse when mat_bank moves
    output logic                srct_we,      // source table write: {bank, word}
    output logic [8:0]          srct_waddr,
    output logic [255:0]        srct_wd,
    output logic                srct_bank,    // bank the source generator reads (moves only while idle)
    // to the board top
    output logic [4:0]          ctrl
);
    wire [3:0]   op   = frame[3:0];
    wire [27:0]  addr = frame[31:4];
    wire [255:0] data = frame[287:32];
    wire         wr   = frame_valid && op == OP_REG;

    logic [SCENE_W-1:0] s_scene;
    logic [19:0]        s_amp [N_SCENES];
    logic [19:0]        s_dims [N_SCENES];    // {ny, nx}
    logic               s_bank;               // front bank after the pending commits
    logic               s_tbank;              // same for the source table

    // Reset loader: ROM entry ld[3:0] into bank ld[4], for ld = 0..31. The ROM
    // has 2 cycles of latency, so the write trails the address by two.
    logic [5:0]       ld;
    logic [4:0]       ld_a1, ld_a2;
    logic             ld_v1, ld_v2;
    logic [MAT_W-1:0] rom_q;
    rom #(.W(MAT_W), .AW(4), .INIT("gen/mat_lut")) u_mat_rom (
        .clk, .addr(ld[3:0]), .q(rom_q));

    wire mat_reg = wr && addr[27:4] == 24'(REG_MAT >> 4);
    wire src_reg = wr && addr[27:8] == 20'(REG_SRC >> 8);

    function automatic logic [19:0] dims20(input logic [31:0] d);   // {ny, nx} 16-bit fields -> 10-bit
        return {d[25:16], d[9:0]};
    endfunction

    always_ff @(posedge clk) begin
        map_we    <= frame_valid && op == OP_MAP && int'(addr[15:13]) < N_SCENES && addr[27:16] == 0;
        map_slot  <= addr[15:13];
        map_word  <= addr[12:0];
        map_wd    <= data;

        ld_a1 <= ld[4:0];
        ld_a2 <= ld_a1;
        ld_v1 <= !rst && !ld[5];
        ld_v2 <= ld_v1;
        if (rst)         ld <= '0;
        else if (!ld[5]) ld <= ld + 6'd1;
        // The loader only runs right after reset; a host write in those few
        // cycles would be lost, but the host cannot get one in that fast.
        mat_we    <= ld_v2 || mat_reg;
        mat_waddr <= ld_v2 ? ld_a2 : {~s_bank, addr[3:0]};
        mat_wd    <= ld_v2 ? rom_q : data[MAT_W-1:0];
        mat_flip  <= 1'b0;
        srct_we    <= src_reg;
        srct_waddr <= {~s_tbank, addr[7:0]};
        srct_wd    <= data;

        if (rst) begin
            s_scene  <= '0;
            for (int s = 0; s < N_SCENES; s++) begin
                s_amp[s]  <= src_amp(SCENE_W'(s));
                s_dims[s] <= dims20(scene_dims(SCENE_W'(s)));
            end
            {ny, nx} <= dims20(scene_dims('0));
            ctrl     <= '0;
            clr_owed <= 1'b0;
            s_bank   <= 1'b0;
            mat_bank <= 1'b0;
            s_tbank   <= 1'b0;
            srct_bank <= 1'b0;
            scene     <= '0;
            amp       <= src_amp('0);
        end else begin
            // The core takes clear_req on the first idle cycle, so the debt is
            // paid there (a request arriving in that same cycle wins).
            if (core_idle) clr_owed <= 1'b0;
            if (next_scene) begin
                s_scene  <= (int'(s_scene) == N_SCENES - 1) ? '0 : s_scene + 1'b1;
                clr_owed <= 1'b1;
            end else if (wr) begin
                if (addr == 28'(REG_SCENE) && int'(data[7:0]) < N_SCENES) begin
                    s_scene <= data[SCENE_W-1:0];
                    if (data[8]) clr_owed <= 1'b1;
                end
                if (addr == 28'(REG_CLEAR))     clr_owed <= 1'b1;
                if (addr == 28'(REG_CTRL))      ctrl  <= data[4:0];
                if (addr == 28'(REG_MAT_COMMIT)) s_bank <= ~s_bank;
                if (addr == 28'(REG_SRC_COMMIT)) s_tbank <= ~s_tbank;
                for (int s = 0; s < N_SCENES; s++) begin
                    if (addr == 28'(REG_AMP + s))  s_amp[s]  <= data[19:0];
                    if (addr == 28'(REG_DIMS + s)) s_dims[s] <= {data[25:16], data[9:0]};
                end
            end
            // Live values only move between passes. A new grid size restarts.
            if (core_idle) begin
                scene     <= s_scene;
                amp       <= s_amp[s_scene];
                nx        <= s_dims[s_scene][9:0];
                ny        <= s_dims[s_scene][19:10];
                if (s_dims[s_scene] != {ny, nx}) clr_owed <= 1'b1;
                srct_bank <= s_tbank;
                mat_bank  <= s_bank;
                mat_flip  <= mat_bank != s_bank;
            end
        end
    end
endmodule
