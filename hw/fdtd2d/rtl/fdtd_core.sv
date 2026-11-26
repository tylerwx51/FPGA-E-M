// 2D TMz FDTD core with the grid in the HPS DDR3.
//
// The fields (8 bytes per cv: {4'b0, Hy, Hx, Ez}), the material maps (4 bits
// per cv, one region per slot) and the display frames (1 byte per cv) all
// live in DDR, reached through two 256-bit FPGA-to-SDRAM ports (one read-only,
// one write-only). One pass streams the whole NX x NY grid, raster order, from
// DDR through NENG (32) chained step engines (rtl/engine.sv, LANES = 2 cells
// per clock each) and back, so a pass runs up to 32 time steps; engines past
// the requested count pass the data through. M10K holds only each engine's
// row delay lines, the stream FIFOs and the ROMs.
//
//   reader: per 64 cells, one map beat (+ 16 field beats) -> FIFOs
//   entry:  2 cells per clock, {Hy, Hx} 5 clocks ahead of {mat, Ez}, with a
//           tag {pass, y, xw}; rows past the grid feed zeros to flush the chain
//   chain:  32 engines; all of it advances on one clock enable (ce) that drops
//           when the read FIFOs run dry or the write FIFOs fill up
//   exit:   in-grid words of the last engine -> field beats, and display bytes
//           {cls, snap_code(Ez >> shift)} -> the frame buffer being written
//
// The step count and every run-time parameter change only between passes.
// A clear is a pass with the field reads off (zeros in) and every engine
// bypassed. Four display frames rotate: the newest finished one (`latest`),
// one the video is showing, one the snapshot node holds, and the one being
// written, so neither reader ever waits for the core.
//
// After reset: probe DDR (write a word, read it back) until the bridge works,
// unpack the built-in maps from the run-length ROM into their slots, clear,
// then idle.
module fdtd_core
    import fdtd_pkg::*;
(
    input  logic                  clk,
    input  logic                  rst,
    // control (scene, sizes and source parameters change only while idle)
    input  logic                  clear_req,
    input  logic [5:0]            steps_max,    // steps the next pass may run (0: wait)
    input  logic                  disp_bright,
    input  logic [SCENE_W-1:0]    scene,
    input  logic [9:0]            nx,
    input  logic [9:0]            ny,
    input  logic [19:0]           amp,
    input  logic [31:0]           phase_inc,
    input  logic [31:0]           phase_row,
    input  logic [7:0]            map_writes,   // recorded with each display frame
    // material table write port and front bank
    input  logic                  mat_we,
    input  logic [4:0]            mat_waddr,
    input  logic [MAT_W-1:0]      mat_wd,
    input  logic                  mat_bank,
    // host map writes (one 64-cv word into a slot's DDR region)
    input  logic                  map_we,
    input  logic [2:0]            map_slot,
    input  logic [12:0]           map_word,
    input  logic [255:0]          map_wd,
    // status
    output logic                  idle,
    output logic                  pass_start,   // 1-cycle pulse when a stepping pass starts
    output logic [5:0]            pass_steps,   // ... and how many steps it runs
    output logic [31:0]           step_count,
    output logic [15:0]           ddr_status,
    output logic [31:0]           passes,
    output logic [31:0]           stall_cycles, // ce low while a pass runs
    // display frames
    input  logic [1:0]            vbuf,         // frame the video shows
    input  logic [1:0]            sbuf,         // frame the snapshot node holds
    output logic [1:0]            latest,
    output logic [63:0]           latest_meta,  // {ny, nx, 1'b0, slot, map_writes, step_count} of latest
    // DDR read clients (video, snapshot): request len beats at addr; data
    // comes back in order on rd_data with the client's strobe
    input  logic                  vid_req,
    input  logic [26:0]           vid_addr,
    input  logic [4:0]            vid_len,
    output logic                  vid_ack,
    output logic                  vid_dv,
    input  logic                  snp_req,
    input  logic [26:0]           snp_addr,
    input  logic [4:0]            snp_len,
    output logic                  snp_ack,
    output logic                  snp_dv,
    output logic [255:0]          rd_data,
    // DDR: read-only port
    output logic [26:0]           ddr_rd_address,
    output logic [7:0]            ddr_rd_burstcount,
    output logic                  ddr_rd_read,
    input  logic                  ddr_rd_waitrequest,
    input  logic [255:0]          ddr_rd_readdata,
    input  logic                  ddr_rd_readdatavalid,
    // DDR: write-only port
    output logic [26:0]           ddr_wr_address,
    output logic [7:0]            ddr_wr_burstcount,
    output logic                  ddr_wr_write,
    input  logic                  ddr_wr_waitrequest,
    output logic [255:0]          ddr_wr_writedata,
    output logic [31:0]           ddr_wr_byteenable
);
    localparam int L = LANES;
    localparam logic [26:0] FIELD_W0 = 27'((DDR_BASE + FIELD_OFF) >> 5);
    localparam logic [26:0] MAP_W0   = 27'((DDR_BASE + MAP_OFF) >> 5);
    localparam logic [26:0] MAP_SW   = 27'(MAP_STRIDE >> 5);
    localparam logic [26:0] DISP_W0  = 27'((DDR_BASE + DISP_OFF) >> 5);
    localparam logic [26:0] DISP_SW  = 27'(DISP_STRIDE >> 5);
    localparam logic [26:0] PROBE_W  = 27'((DDR_BASE + 32'h00FF_FFE0) >> 5);
    localparam int GUARD = 255;       // idle clocks after the last write before anything reads it

    typedef logic signed [FIELD_W-1:0] field_t;

    // DDR-side soft reset: the probe pulls it when a request never completes
    logic drst_p;
    wire  drst = rst || drst_p;

    // ==================================================================
    // Control
    // ==================================================================
    typedef enum logic [3:0] {
        C_PROBE_W, C_PROBE_G, C_PROBE_R, C_PROBE_WAIT,
        C_LOAD, C_IDLE, C_RUN, C_GUARD
    } cstate_t;
    cstate_t cs;

    // pass registers
    logic        p_clear, p_bright, p_bit;
    logic [5:0]  p_k;
    logic [7:0]  p_wpr_m1;
    logic [9:0]  p_ny, p_nx;
    logic [2:0]  p_slot;
    logic [13:0] p_blocks;            // 64-cv blocks in the grid (<= 5632)
    logic [1:0]  wbuf;
    logic [31:0] p_n0, p_phase0, p_inc, p_row;
    logic [19:0] p_amp;
    logic [31:0] phase, phase_end;
    logic [5:0]  ph_cnt;
    logic        p_after_clear;       // a clear pass has run since the maps were loaded
    logic [8:0]  guard;
    logic [7:0]  retries;
    logic        ddr_ok, maps_loaded;
    logic [21:0] tmo;
    logic [255:0] probe_pat;
    logic        probe_wr_go, probe_rd_go, probe_wr_done, probe_rd_dv;
    logic        loader_start, loader_done, writer_idle;
    logic        pass_go, pass_done;
    logic [63:0] meta [4];

    assign idle = (cs == C_IDLE);
    wire start_clear = clear_req || !p_after_clear;
    wire start_any   = start_clear || steps_max != 0;

    // blocks = (nx / 64) * ny without a multiplier
    function automatic logic [13:0] blocks_of(input logic [9:0] x, input logic [9:0] y);
        logic [13:0] b;
        b = '0;
        for (int i = 0; i < 4; i++)
            if (x[6 + i]) b = b + (14'(y) << i);
        return b;
    endfunction

    function automatic logic [1:0] free_buf(input logic [1:0] a, input logic [1:0] b, input logic [1:0] c);
        for (int i = 0; i < 4; i++)
            if (2'(i) != a && 2'(i) != b && 2'(i) != c) return 2'(i);
        return 2'(0);
    endfunction

    always_ff @(posedge clk) begin
        pass_start   <= 1'b0;
        pass_go      <= 1'b0;
        probe_wr_go  <= 1'b0;
        probe_rd_go  <= 1'b0;
        loader_start <= 1'b0;
        drst_p       <= 1'b0;
        if (rst) begin
            cs <= C_PROBE_W;
            step_count <= '0;  phase <= '0;  passes <= '0;
            retries <= '0;  ddr_ok <= 1'b0;  maps_loaded <= 1'b0;
            p_bit <= 1'b0;  latest <= 2'd0;  p_after_clear <= 1'b0;
            p_clear <= 1'b1;  p_k <= '0;  ph_cnt <= '0;
            tmo <= '0;  guard <= '0;
            probe_pat <= {8{32'hFD2D_0000}};
            for (int i = 0; i < 4; i++) meta[i] <= '0;
        end else begin
            // phase at the end of the pass: phase0 + k * phase_inc, one add per clock
            if (ph_cnt != 0) begin
                phase_end <= phase_end + p_inc;
                ph_cnt    <= ph_cnt - 6'd1;
            end
            unique case (cs)
                // ---- DDR probe: write a word, read it back, compare ----
                C_PROBE_W: begin
                    probe_wr_go <= 1'b1;
                    tmo <= '0;
                    cs  <= C_PROBE_G;
                end
                C_PROBE_G: begin            // wait for the write to be taken
                    tmo <= tmo + 1'b1;
                    if (probe_wr_done) begin tmo <= '0; guard <= '0; cs <= C_PROBE_R; end
                    else if (&tmo) begin drst_p <= 1'b1; retries <= retries + 1'b1; cs <= C_PROBE_W; end
                end
                C_PROBE_R: begin            // let it land, then read it back
                    guard <= guard + 1'b1;
                    if (&guard) begin probe_rd_go <= 1'b1; tmo <= '0; cs <= C_PROBE_WAIT; end
                end
                C_PROBE_WAIT: begin
                    tmo <= tmo + 1'b1;
                    if (probe_rd_dv) begin
                        if (rd_data == probe_pat) begin
                            ddr_ok <= 1'b1;
                            loader_start <= 1'b1;
                            cs <= C_LOAD;
                        end else begin
                            retries   <= retries + 1'b1;
                            probe_pat <= {probe_pat[223:0], probe_pat[255:224] + 32'd1};
                            cs <= C_PROBE_W;
                        end
                    end else if (&tmo) begin
                        drst_p  <= 1'b1;
                        retries <= retries + 1'b1;
                        cs <= C_PROBE_W;
                    end
                end
                // ---- built-in maps into DDR; the first idle runs a clear ----
                C_LOAD: if (loader_done && writer_idle) begin
                    maps_loaded <= 1'b1;
                    guard <= '0;
                    cs <= C_GUARD;
                end
                C_IDLE: if (start_any) begin
                    pass_go  <= 1'b1;
                    cs       <= C_RUN;
                    p_clear  <= start_clear;
                    p_k      <= start_clear ? 6'd0 : steps_max;
                    ph_cnt   <= start_clear ? 6'd0 : steps_max;
                    pass_start <= !start_clear;
                    pass_steps <= steps_max;
                    p_bright <= disp_bright;
                    p_bit    <= ~p_bit;
                    p_nx     <= nx;
                    p_ny     <= ny;
                    p_wpr_m1 <= 8'((nx >> 1) - 10'd1);
                    p_slot   <= 3'(scene);
                    p_blocks <= blocks_of(nx, ny);
                    p_n0     <= step_count;
                    p_phase0 <= phase;
                    p_inc    <= phase_inc;
                    p_row    <= phase_row;
                    p_amp    <= amp;
                    wbuf     <= free_buf(latest, vbuf, sbuf);
                    phase_end <= phase;
                end
                C_RUN: if (pass_done) begin
                    guard  <= '0;
                    cs     <= C_GUARD;
                    passes <= passes + 1'b1;
                    latest <= wbuf;
                    if (p_clear) begin
                        step_count    <= '0;
                        phase         <= '0;
                        p_after_clear <= 1'b1;
                        meta[wbuf]    <= {p_ny, p_nx, 1'b0, p_slot, map_writes, 32'd0};
                    end else begin
                        step_count <= step_count + 32'(p_k);
                        phase      <= phase_end;
                        meta[wbuf] <= {p_ny, p_nx, 1'b0, p_slot, map_writes, step_count + 32'(p_k)};
                    end
                end
                default: begin              // C_GUARD: the last writes land before anything reads them
                    guard <= guard + 1'b1;
                    if (guard >= 9'(GUARD) && writer_idle) cs <= C_IDLE;
                end
            endcase
        end
    end
    assign latest_meta = meta[latest];
    assign ddr_status  = {retries, 2'b0, maps_loaded, ddr_ok, cs};

    // ==================================================================
    // Read side: arbiter for 5 clients, in-order responses routed by a FIFO
    //   0 video, 1 snapshot, 2 probe, 3 map stream, 4 field stream
    // ==================================================================
    localparam int NRC = 5;
    logic [NRC-1:0] rc_req, rc_ack;
    logic [26:0]    rc_addr [NRC];
    logic [4:0]     rc_len  [NRC];
    logic [NRC-1:0] rc_dv;

    logic          ra_busy;           // a command is on the bus
    logic [2:0]    ra_cl;
    logic [7:0]    route [32];        // {len[4:0], client[2:0]} per command, in order
    logic [4:0]    rt_wp, rt_rp;
    logic [5:0]    rt_n;
    logic [4:0]    rt_beat;
    wire           rt_full  = (rt_n >= 6'd30);
    wire           ra_take  = ra_busy && !ddr_rd_waitrequest;
    wire           rt_last  = ddr_rd_readdatavalid && (rt_beat + 5'd1 == route[rt_rp][7:3]);

    always_ff @(posedge clk) begin
        rc_ack <= '0;
        if (drst) begin
            ra_busy <= 1'b0;  ddr_rd_read <= 1'b0;
            rt_wp <= '0;  rt_rp <= '0;  rt_n <= '0;  rt_beat <= '0;
        end else begin
            if (ra_busy) begin
                if (!ddr_rd_waitrequest) begin
                    ddr_rd_read   <= 1'b0;
                    ra_busy       <= 1'b0;
                    rc_ack[ra_cl] <= 1'b1;
                    route[rt_wp]  <= {rc_len[ra_cl], ra_cl};
                    rt_wp         <= rt_wp + 1'b1;
                end
            end else if (!rt_full && rc_ack == '0) begin
                for (int c = NRC - 1; c >= 0; c--)          // lowest index wins
                    if (rc_req[c]) begin
                        ra_cl             <= 3'(c);
                        ddr_rd_address    <= rc_addr[c];
                        ddr_rd_burstcount <= 8'(rc_len[c]);
                        ddr_rd_read       <= 1'b1;
                        ra_busy           <= 1'b1;
                    end
            end
            if (ddr_rd_readdatavalid) begin
                rt_beat <= rt_last ? 5'd0 : rt_beat + 5'd1;
                if (rt_last) rt_rp <= rt_rp + 1'b1;
            end
            rt_n <= rt_n + 6'(ra_take) - 6'(rt_last);
        end
    end
    // responses: registered data, one strobe per client
    always_ff @(posedge clk) begin
        rd_data <= ddr_rd_readdata;
        rc_dv   <= '0;
        if (!drst && ddr_rd_readdatavalid) rc_dv[route[rt_rp][2:0]] <= 1'b1;
    end

    assign rc_req[0] = vid_req;  assign rc_addr[0] = vid_addr;  assign rc_len[0] = vid_len;
    assign rc_req[1] = snp_req;  assign rc_addr[1] = snp_addr;  assign rc_len[1] = snp_len;
    assign vid_ack = rc_ack[0];  assign vid_dv = rc_dv[0];
    assign snp_ack = rc_ack[1];  assign snp_dv = rc_dv[1];

    // probe read
    logic probe_rd_pend;
    always_ff @(posedge clk)
        if (drst) probe_rd_pend <= 1'b0;
        else if (probe_rd_go) probe_rd_pend <= 1'b1;
        else if (rc_ack[2]) probe_rd_pend <= 1'b0;
    assign rc_req[2]   = probe_rd_pend && !rc_ack[2];
    assign rc_addr[2]  = PROBE_W;
    assign rc_len[2]   = 5'd1;
    assign probe_rd_dv = rc_dv[2];

    // ==================================================================
    // Stream reader: map beats and field bursts into two FIFOs
    // ==================================================================
    logic         mf_valid, ff_valid, mf_pop, ff_pop;
    logic [255:0] mf_q, ff_q;
    logic [5:0]   mf_count;
    logic [8:0]   ff_count;
    logic [5:0]   mf_out;             // beats requested, not yet arrived
    logic [8:0]   ff_out;
    logic [13:0]  rd_mblk, rd_fblk;   // next block to request
    logic         rd_on;              // reader enabled for this pass

    fifo_sa #(.W(256), .AW(5), .QD(2)) u_mapf (
        .clk, .rst(drst || pass_go), .push(rc_dv[3]), .d(rd_data), .pop(mf_pop),
        .valid(mf_valid), .q(mf_q), .count(mf_count));
    fifo_sa #(.W(256), .AW(8), .QD(2)) u_fldf (
        .clk, .rst(drst || pass_go), .push(rc_dv[4]), .d(rd_data), .pop(ff_pop),
        .valid(ff_valid), .q(ff_q), .count(ff_count));

    wire map_room = 32'(mf_count) + 32'(mf_out) <= 32'd31;
    wire fld_room = 32'(ff_count) + 32'(ff_out) <= 32'd240;
    assign rc_req[3]  = rd_on && rd_mblk != p_blocks && map_room && !rc_ack[3];
    assign rc_addr[3] = MAP_W0 + 27'(p_slot) * MAP_SW + 27'(rd_mblk);
    assign rc_len[3]  = 5'd1;
    assign rc_req[4]  = rd_on && !p_clear && rd_fblk != p_blocks && fld_room && !rc_ack[4];
    assign rc_addr[4] = FIELD_W0 + 27'({rd_fblk, 4'b0});
    assign rc_len[4]  = 5'd16;

    always_ff @(posedge clk)
        if (drst || pass_go) begin
            rd_mblk <= '0;  rd_fblk <= '0;  mf_out <= '0;  ff_out <= '0;
            rd_on   <= pass_go;
        end else begin
            if (rc_ack[3]) rd_mblk <= rd_mblk + 1'b1;
            if (rc_ack[4]) rd_fblk <= rd_fblk + 1'b1;
            mf_out <= mf_out + 6'(rc_ack[3]) - 6'(rc_dv[3]);
            ff_out <= ff_out + (rc_ack[4] ? 9'd16 : 9'd0) - 9'(rc_dv[4]);
            if (cs != C_RUN) rd_on <= 1'b0;
        end

    // ==================================================================
    // Entry and chain
    // ==================================================================
    logic         ce;
    logic [7:0]   ex_xw;
    logic [10:0]  ex_y;               // entry row (counts on past the grid to flush)
    wire          feeding = (ex_y < 11'(p_ny));
    logic         wf_ok, wd_ok;

    assign ce = (cs == C_RUN) && !pass_go && (!feeding || (mf_valid && (p_clear || ff_valid))) && wf_ok && wd_ok;
    assign mf_pop = ce && feeding && ex_xw[4:0] == 5'd31;
    assign ff_pop = ce && feeding && !p_clear && ex_xw[0];

    always_ff @(posedge clk)
        if (pass_go) begin
            ex_xw <= '0;
            ex_y  <= '0;
        end else if (ce) begin
            if (ex_xw == p_wpr_m1) begin ex_xw <= '0; ex_y <= ex_y + 1'b1; end
            else ex_xw <= ex_xw + 1'b1;
        end

    // the two cells of this word: fields from the field beat, ID from the map beat
    logic [L*40-1:0] en_h;            // {Hy, Hx} per lane
    logic [L*24-1:0] en_e;            // {mat, Ez} per lane
    always_comb
        for (int l = 0; l < L; l++) begin
            logic [63:0] cv;
            logic [3:0]  id;
            cv = (feeding && !p_clear) ? ff_q[(32'(ex_xw[0]) * 2 + l) * 64 +: 64] : 64'd0;
            id   = feeding ? mf_q[(32'(ex_xw[4:0]) * 2 + l) * 4 +: 4] : 4'd0;
            en_h[l*40 +: 40] = cv[59:20];
            en_e[l*24 +: 24] = {id, cv[19:0]};
        end

    // H part goes in now (one register: it plays the previous engine's S7),
    // E part five words behind it (six registers: S12)
    logic [L*40-1:0] e0_h;
    logic [L*24-1:0] e_dly [1:6];
    logic [19:0]     t_dly [1:6];
    always_ff @(posedge clk)
        if (ce) begin
            e0_h     <= en_h;
            e_dly[1] <= en_e;
            t_dly[1] <= {p_bit, ex_y, ex_xw};
            for (int i = 2; i <= 6; i++) begin
                e_dly[i] <= e_dly[i-1];
                t_dly[i] <= t_dly[i-1];
            end
        end

    // shared delay-line pointers: write, and the read addresses for each tap
    logic [8:0] dl_wa, dl_ra_e, dl_ra_h, dl_ra_hb;
    wire  [8:0] wpr = 9'(p_wpr_m1) + 9'd1;
    always_ff @(posedge clk)
        if (ce) dl_wa <= dl_wa + 1'b1;
    always_comb begin
        dl_ra_e  = dl_wa - wpr;               // RB_E: WPR + 2
        dl_ra_h  = dl_wa - wpr - 9'd6;        // RB_H: WPR + 8
        dl_ra_hb = dl_wa - wpr + 9'd2;        // HB:   WPR
    end

    // material table write port, registered before it fans out
    logic             mt_we;
    logic [4:0]       mt_wa;
    logic [MAT_W-1:0] mt_wd;
    always_ff @(posedge clk) begin
        mt_we <= mat_we;
        mt_wa <= mat_waddr;
        mt_wd <= mat_wd;
    end

    logic [L*24-1:0]    c_e   [NENG+1];
    logic [19:0]        c_tag [NENG+1];
    logic [L*40-1:0]    c_h   [NENG+1];
    logic signed [10:0] eng_y [NENG];
    logic [NENG-1:0]    src_we;
    logic [19:0]        src_wd;
    assign c_e[0]   = e_dly[6];
    assign c_tag[0] = t_dly[6];
    assign c_h[0]   = e0_h;

    genvar g;
    generate
        for (g = 0; g < NENG; g++) begin : g_eng
            fdtd_engine u_eng (
                .clk, .ce,
                .active(!p_clear && 6'(g) < p_k), .wpr_m1(p_wpr_m1), .ny_m1(p_ny - 10'd1),
                .mat_bank,
                .dl_wa, .dl_ra_e, .dl_ra_h, .dl_ra_hb,
                .mt_we, .mt_wa, .mt_wd,
                .in_e(c_e[g]), .in_tag(c_tag[g]), .in_h(c_h[g]),
                .out_e(c_e[g+1]), .out_tag(c_tag[g+1]), .out_h(c_h[g+1]),
                .src_y(eng_y[g]), .src_we(src_we[g]), .src_wd);
        end
    endgenerate

    fdtd_srcgen u_src (
        .clk, .phase0(p_phase0), .phase_inc(p_inc), .phase_row(p_row), .n0(p_n0), .amp(p_amp),
        .eng_y, .we(src_we), .wd(src_wd));

    // ==================================================================
    // Exit: field beats and display bytes from the last engine
    // ==================================================================
    logic [L*40-1:0] xh [1:5];        // last engine's H part, delayed to line up with its E part
    always_ff @(posedge clk)
        if (ce) begin
            xh[1] <= c_h[NENG];
            for (int i = 2; i <= 5; i++) xh[i] <= xh[i-1];
        end
    wire [19:0]        x_tag = c_tag[NENG];
    wire [L*24-1:0]    x_e   = c_e[NENG];
    wire signed [10:0] x_y   = x_tag[18:8];
    wire [7:0]         x_xw  = x_tag[7:0];
    wire               x_ok  = ce && x_tag[19] == p_bit && x_y >= 0 && x_y < 11'(p_ny);

    function automatic logic [7:0] to_disp(input field_t v, input logic bright);
        logic signed [20:0] r;
        r = bright ? (21'(v) + (21'sd1 <<< (DISP_SHIFT_HI - 1))) >>> DISP_SHIFT_HI
                   : (21'(v) + (21'sd1 <<< (DISP_SHIFT_LO - 1))) >>> DISP_SHIFT_LO;
        if (r > 21'sd127)       return 8'h7F;
        else if (r < -21'sd128) return 8'h80;
        else                    return r[7:0];
    endfunction

    logic [1:0] x_cls [L];
    generate
        for (g = 0; g < L; g++) begin : g_cls
            lut_ram #(.W(2)) u_cls (
                .clk, .we(mt_we), .waddr(mt_wa), .wd(mt_wd[40:39]),
                .raddr({mat_bank, x_e[g*24 + 20 +: 4]}), .q(x_cls[g]));
        end
    endgenerate

    // field beat: 4 cells = 2 words; display beat: 32 bytes = 16 words
    logic [127:0] fb_lo;
    logic [255:0] db;
    logic         wf_push, wd_push;
    logic [255:0] wf_d;
    always_ff @(posedge clk) begin
        wf_push <= 1'b0;
        wd_push <= 1'b0;
        if (x_ok) begin
            for (int l = 0; l < L; l++) begin
                logic [63:0] cv;
                cv = {4'b0, xh[5][l*40 +: 40], x_e[l*24 +: 20]};
                if (!x_xw[0]) fb_lo[l*64 +: 64] <= cv;
                else          wf_d[(2 + l)*64 +: 64] <= cv;
                db[(32'(x_xw[3:0]) * 2 + l) * 8 +: 8] <=
                    {x_cls[l], snap_code(to_disp(field_t'(x_e[l*24 +: 20]), p_bright))};
            end
            if (x_xw[0]) begin
                wf_d[127:0] <= fb_lo;
                wf_push     <= 1'b1;
            end
            if (x_xw[3:0] == 4'd15) wd_push <= 1'b1;
        end
    end

    logic         wf_valid, wd_valid, wf_pop, wd_pop;
    logic [255:0] wf_q, wd_q;
    logic [6:0]   wf_count;
    logic [4:0]   wd_count;
    fifo_sa #(.W(256), .AW(6), .QD(4)) u_wff (
        .clk, .rst(drst), .push(wf_push), .d(wf_d), .pop(wf_pop),
        .valid(wf_valid), .q(wf_q), .count(wf_count));
    fifo_sa #(.W(256), .AW(4), .QD(2)) u_wdf (
        .clk, .rst(drst), .push(wd_push), .d(db), .pop(wd_pop),
        .valid(wd_valid), .q(wd_q), .count(wd_count));
    // room for what the chain may still push before ce sees the count
    assign wf_ok = wf_count <= 7'd60;
    assign wd_ok = wd_count <= 5'd13;

    // ==================================================================
    // Map loader: built-in maps from the run-length ROM into their slots
    // ==================================================================
    logic         ld_valid, ld_pop, ld_push;
    logic [282:0] ld_q, ld_d;         // {word address, beat}
    logic [4:0]   ld_count;
    map_loader u_loader (
        .clk, .rst(drst), .start(loader_start), .done(loader_done),
        .room(ld_count <= 5'd12), .push(ld_push), .d(ld_d));
    fifo_sa #(.W(283), .AW(4), .QD(2), .STYLE("MLAB")) u_ldf (
        .clk, .rst(drst), .push(ld_push), .d(ld_d), .pop(ld_pop),
        .valid(ld_valid), .q(ld_q), .count(ld_count));

    // host map writes
    logic         hm_valid, hm_pop;
    logic [282:0] hm_q;
    logic [4:0]   hm_count;
    fifo_sa #(.W(283), .AW(4), .QD(2), .STYLE("MLAB")) u_hmf (
        .clk, .rst(drst), .push(map_we),
        .d({MAP_W0 + 27'(map_slot) * MAP_SW + 27'(map_word), map_wd}),
        .pop(hm_pop), .valid(hm_valid), .q(hm_q), .count(hm_count));

    // ==================================================================
    // Write side: one burst at a time from 5 clients
    //   0 host map, 1 probe, 2 loader, 3 display stream, 4 field stream
    // ==================================================================
    logic [13:0] wr_fblk;             // field blocks written (16 beats each)
    logic [14:0] wr_dbeat;            // display beats written (2 per 64 cells)
    logic [2:0]  wa_cl;
    logic        wa_busy;
    logic [4:0]  wa_left;
    logic        probe_wr_pend;

    wire [14:0] d_beats = {p_blocks, 1'b0};
    wire        str_on  = (cs == C_RUN) && !pass_go;
    wire wreq0 = hm_valid;
    wire wreq1 = probe_wr_pend;
    wire wreq2 = ld_valid;
    wire wreq3 = str_on && wd_count >= 5'd2 && wr_dbeat != d_beats;
    wire wreq4 = str_on && wf_count >= 7'd16 && wr_fblk != p_blocks;

    // data of the client in the burst
    logic         w_dv;
    logic [255:0] w_d;
    always_comb begin
        unique case (wa_cl)
            3'd0:    begin w_dv = hm_valid; w_d = hm_q[255:0]; end
            3'd1:    begin w_dv = 1'b1;     w_d = probe_pat; end
            3'd2:    begin w_dv = ld_valid; w_d = ld_q[255:0]; end
            3'd3:    begin w_dv = wd_valid; w_d = wd_q; end
            default: begin w_dv = wf_valid; w_d = wf_q; end
        endcase
    end
    assign ddr_wr_write      = wa_busy && w_dv;
    assign ddr_wr_writedata  = w_d;
    assign ddr_wr_byteenable = '1;
    wire w_beat = ddr_wr_write && !ddr_wr_waitrequest;
    assign hm_pop = w_beat && wa_cl == 3'd0;
    assign ld_pop = w_beat && wa_cl == 3'd2;
    assign wd_pop = w_beat && wa_cl == 3'd3;
    assign wf_pop = w_beat && wa_cl == 3'd4;

    always_ff @(posedge clk) begin
        probe_wr_done <= 1'b0;
        if (drst) begin
            wa_busy <= 1'b0;  probe_wr_pend <= 1'b0;
        end else begin
            if (probe_wr_go) probe_wr_pend <= 1'b1;
            if (!wa_busy) begin
                if (wreq0) begin
                    wa_busy <= 1'b1;  wa_cl <= 3'd0;  wa_left <= 5'd1;
                    ddr_wr_address <= hm_q[282:256];  ddr_wr_burstcount <= 8'd1;
                end else if (wreq1) begin
                    wa_busy <= 1'b1;  wa_cl <= 3'd1;  wa_left <= 5'd1;
                    ddr_wr_address <= PROBE_W;  ddr_wr_burstcount <= 8'd1;
                    probe_wr_pend <= 1'b0;
                end else if (wreq2) begin
                    wa_busy <= 1'b1;  wa_cl <= 3'd2;  wa_left <= 5'd1;
                    ddr_wr_address <= ld_q[282:256];  ddr_wr_burstcount <= 8'd1;
                end else if (wreq3) begin
                    wa_busy <= 1'b1;  wa_cl <= 3'd3;  wa_left <= 5'd2;
                    ddr_wr_address <= DISP_W0 + 27'(wbuf) * DISP_SW + 27'(wr_dbeat);
                    ddr_wr_burstcount <= 8'd2;
                end else if (wreq4) begin
                    wa_busy <= 1'b1;  wa_cl <= 3'd4;  wa_left <= 5'd16;
                    ddr_wr_address <= FIELD_W0 + 27'({wr_fblk, 4'b0});
                    ddr_wr_burstcount <= 8'd16;
                end
            end else if (w_beat) begin
                wa_left <= wa_left - 5'd1;
                if (wa_left == 5'd1) begin
                    wa_busy <= 1'b0;
                    if (wa_cl == 3'd1) probe_wr_done <= 1'b1;
                end
            end
        end
    end

    always_ff @(posedge clk)
        if (drst || pass_go) begin
            wr_fblk  <= '0;
            wr_dbeat <= '0;
        end else if (w_beat) begin
            if (wa_cl == 3'd4 && wa_left == 5'd1) wr_fblk <= wr_fblk + 1'b1;
            if (wa_cl == 3'd3) wr_dbeat <= wr_dbeat + 1'b1;
        end

    assign pass_done   = (cs == C_RUN) && !pass_go && wr_fblk == p_blocks && wr_dbeat == d_beats && !wa_busy;
    assign writer_idle = !wa_busy && !hm_valid && !ld_valid && !probe_wr_pend;

    always_ff @(posedge clk)
        if (rst) stall_cycles <= '0;
        else if (cs == C_RUN && !ce) stall_cycles <= stall_cycles + 1'b1;
endmodule

// Unpacks the built-in maps from the run-length ROM (scripts/gen_tables.py
// rle_encode) into their DDR slots, one cv per clock, one 64-cv beat per
// write. Background runs get the absorber frame computed from (x, y).
/* verilator lint_off DECLFILENAME */
module map_loader
    import fdtd_pkg::*;
(
    input  logic         clk,
    input  logic         rst,
    input  logic         start,
    output logic         done,
    input  logic         room,        // the write FIFO can take another beat
    output logic         push,
    output logic [282:0] d            // {DDR word address, 64 cells}
);
    localparam logic [26:0] MAP_W0 = 27'((DDR_BASE + MAP_OFF) >> 5);
    localparam logic [26:0] MAP_SW = 27'(MAP_STRIDE >> 5);
    localparam int AW = $clog2(RLE_DEPTH);

    typedef enum logic [2:0] {L_IDLE, L_SLOT, L_FETCH, L_HDR, L_RUN, L_EMIT, L_DONE} lstate_t;
    lstate_t       st, nxt_st;
    logic [AW-1:0] pc, row_pc;
    logic [15:0]   q;
    logic [1:0]    wait_n;
    logic [SCENE_W-1:0] slot;
    logic [9:0]    s_nx, s_ny, x, y;
    logic [13:0]   rep, len;
    logic          bg;
    logic [3:0]    id;
    logic [255:0]  pk;
    logic [5:0]    pn;
    logic [12:0]   word;

    rom #(.W(16), .AW(AW), .INIT("gen/map_rle")) u_rom (.clk, .addr(pc), .q(q));

    // background cv: absorber level by distance to the nearest edge
    logic [9:0] dmin;
    always_comb begin
        dmin = x;
        if (s_nx - 10'd1 - x < dmin) dmin = s_nx - 10'd1 - x;
        if (y < dmin)                dmin = y;
        if (s_ny - 10'd1 - y < dmin) dmin = s_ny - 10'd1 - y;
    end
    wire [3:0] bg_id = (dmin < 10'(ABS_CELLS)) ? abs_id(dmin[4:0]) : 4'd0;
    wire [3:0] cv  = bg ? bg_id : id;
    wire       emit  = (st == L_EMIT) && (pn != 6'd63 || room);

    always_ff @(posedge clk) begin
        push <= 1'b0;
        if (rst) begin
            st <= L_IDLE;  done <= 1'b0;  pc <= '0;  slot <= '0;
        end else begin
            unique case (st)
                L_IDLE: if (start) begin st <= L_SLOT; pc <= '0; slot <= '0; end
                L_SLOT: begin
                    s_nx <= 10'(scene_dims(slot));
                    s_ny <= 10'(scene_dims(slot) >> 16);
                    y <= '0;  x <= '0;  pn <= '0;  word <= '0;
                    wait_n <= '0;  nxt_st <= L_HDR;  st <= L_FETCH;
                end
                L_FETCH: begin              // ROM address pc -> q valid three clocks on
                    wait_n <= wait_n + 1'b1;
                    if (wait_n == 2'd2) begin wait_n <= '0; st <= nxt_st; end
                end
                L_HDR: begin
                    rep    <= q[13:0];
                    pc     <= pc + 1'b1;
                    row_pc <= pc + 1'b1;
                    x      <= '0;
                    nxt_st <= L_RUN;  st <= L_FETCH;
                end
                L_RUN: begin
                    bg  <= q[15];
                    id  <= q[14:11];
                    len <= q[15] ? q[13:0] : {3'b0, q[10:0]};
                    pc  <= pc + 1'b1;
                    st  <= L_EMIT;
                end
                L_EMIT: if (emit) begin
                    pk <= {cv, pk[255:4]};
                    pn <= pn + 1'b1;
                    if (pn == 6'd63) begin
                        push <= 1'b1;
                        d    <= {MAP_W0 + 27'(slot) * MAP_SW + 27'(word), cv, pk[255:4]};
                        word <= word + 1'b1;
                    end
                    x   <= x + 1'b1;
                    len <= len - 1'b1;
                    if (len == 14'd1) begin
                        if (x == s_nx - 10'd1) begin            // row complete
                            x <= '0;
                            y <= y + 1'b1;
                            if (rep != 14'd1) begin             // another copy of this row
                                rep <= rep - 1'b1;
                                pc  <= row_pc;
                                nxt_st <= L_RUN;  st <= L_FETCH;
                            end else if (y == s_ny - 10'd1) begin
                                if (int'(slot) == N_SCENES - 1) begin st <= L_DONE; done <= 1'b1; end
                                else begin slot <= slot + 1'b1; st <= L_SLOT; end
                            end else begin
                                nxt_st <= L_HDR;  st <= L_FETCH;
                            end
                        end else begin
                            nxt_st <= L_RUN;  st <= L_FETCH;
                        end
                    end
                end
                default: ;                  // L_DONE
            endcase
        end
    end
endmodule
