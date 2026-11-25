// 2D TMz FDTD core: 256 x 256 grid, fields in M10K, LANES (64) cells per clock,
// H and E updates fused into ONE streaming pass per time step.
//
// Each field is WORDS (1024) words of LANES x 20 bits; lane l of word w is
// cell p = w*LANES + l, and a grid row is WPR (4) words.
//
// Per time step the issue counter k walks 0 .. WORDS+WPR-1. Each cycle reads:
//   Ez[k]       port A, the "lead" stream, one row ahead of the H stage
//   Hx[w], Hy[w], mat[w]   with w = k - WPR, the word the H stage updates
// H stage (word w, stages 2..8): old Ez[w+WPR] is the lead word, Ez[w+1] and
//   Ez[w] are the lead stream delayed 3 and 4 words. New Hx/Hy are written
//   back at stage 8 (port B).
// E stage (same word w, stages 8..14) runs directly behind H on the same
//   stream: new Hx[w], Hy[w] are the H write-back registers, new Hx[w-WPR] and
//   Hy[w-1] come from a short history of them, old Ez[w] is carried down the
//   pipeline. New Ez is written at stage 14 (port B), long after the lead
//   stream read that word, so every field RAM needs only its two ports.
//
// With S = 0.5 every update needs at most one multiply per component
// (see scripts/params.py): 2 per lane in H, 1 in E, all signed 18 x 18.
// The arithmetic matches scripts/model.py bit for bit.
//
// The material table (cell ID -> coefficients and flags) is data: every lane
// has its own copy for the H lookup (kh) and the E lookup (ke and the flags),
// 32 entries each (two banks of 16, see rtl/host_if.sv), all written together
// through one port.
module fdtd_core
    import fdtd_pkg::*;
(
    input  logic                  clk,
    input  logic                  rst,          // synchronous; also clears the grid
    input  logic                  clear_req,    // zero all fields (taken when idle)
    input  logic                  step_req,     // run one time step (taken when idle)
    input  logic                  disp_bright,  // display shift: 0 -> DISP_SHIFT_LO, 1 -> DISP_SHIFT_HI
    input  logic [SCENE_W-1:0]    scene,        // material map slot (change only while idle)
    input  logic [19:0]           amp,          // source amplitude (change only while idle)
    input  logic [31:0]           phase_inc,    // source phase step per time step (wavelength)
    input  logic [31:0]           phase_row,    // source phase offset per grid row (beam steering; change only while idle)
    // material map write port (host uploads; address {slot, word})
    input  logic                  map_we,
    input  logic [SCENE_W+$clog2(WORDS)-1:0] map_waddr,
    input  logic [LANES*4-1:0]    map_wd,
    // material table write port and front bank (bank changes only while idle)
    input  logic                  mat_we,
    input  logic [4:0]            mat_waddr,
    input  logic [MAT_W-1:0]      mat_wd,
    input  logic                  mat_bank,
    output logic                  step_ack,     // 1-cycle pulse when a step is accepted
    output logic                  idle,
    output logic [31:0]           step_count,
    // display buffer write port: one word of LANES x {cls[1:0], value[7:0]}
    output logic                  disp_we,
    output logic [9:0]            disp_addr,
    output logic [LANES*10-1:0]   disp_data
);
    localparam int LH  = 8;                     // issue -> Hx/Hy write-back
    localparam int LAT = 14;                    // issue -> Ez write-back
    localparam int AW  = $clog2(WORDS);         // 10
    localparam int SW  = $clog2(WPR);           // word-in-row bits (2)
    localparam int WW  = LANES * FIELD_W;       // 1280
    localparam int KMAX = WORDS + WPR;          // issue cycles per step (1028)

    typedef logic signed [FIELD_W-1:0] field_t;
    typedef logic signed [21:0]        diff_t;
    typedef logic signed [23:0]        wide_t;
    typedef logic signed [OP_W-1:0]    op_t;
    typedef logic signed [K_W-1:0]     coef_t;
    typedef logic signed [K_W+OP_W-1:0] prod_t;
    typedef logic signed [41:0]        acc_t;

    // ------------------------------------------------------------------
    // Control
    // ------------------------------------------------------------------
    typedef enum logic [1:0] {S_CLEAR, S_IDLE, S_RUN} state_t;
    state_t      state;
    logic [AW:0] k;           // issue counter
    logic [4:0]  drain;
    logic [31:0] phase;       // source phase accumulator = sum of phase_inc

    wire running = (state == S_RUN);
    wire issuing = running && (k < (AW+1)'(KMAX));
    wire h_issue = issuing && (k >= (AW+1)'(WPR));          // a real H word this cycle
    wire [AW-1:0] w = AW'(k - (AW+1)'(WPR));                 // H word

    assign idle     = (state == S_IDLE);
    assign step_ack = idle && !clear_req && step_req;

    always_ff @(posedge clk) begin
        if (rst) begin
            state      <= S_CLEAR;
            k          <= '0;
            drain      <= '0;
            step_count <= '0;
            phase      <= '0;
        end else begin
            unique case (state)
                S_CLEAR: begin
                    k <= k + 1'b1;
                    if (k == (AW+1)'(WORDS - 1)) begin
                        state      <= S_IDLE;
                        k          <= '0;
                        step_count <= '0;
                        phase      <= '0;
                    end
                end
                S_IDLE: begin
                    if (clear_req) begin
                        state <= S_CLEAR;
                        k     <= '0;
                    end else if (step_req) begin
                        state <= S_RUN;
                        k     <= '0;
                        drain <= '0;
                    end
                end
                default: begin  // S_RUN
                    if (k != (AW+1)'(KMAX)) begin
                        k <= k + 1'b1;
                    end else if (drain != 5'(LAT + 1)) begin
                        drain <= drain + 5'd1;
                    end else begin
                        k          <= '0;
                        drain      <= '0;
                        state      <= S_IDLE;
                        step_count <= step_count + 32'd1;
                        phase      <= phase + phase_inc;
                    end
                end
            endcase
        end
    end

    // ------------------------------------------------------------------
    // Pipeline metadata (index = cycles since issue)
    // ------------------------------------------------------------------
    logic [LAT:1]  m_valid;
    logic [AW-1:0] m_w [1:LAT];
    always_ff @(posedge clk) begin
        m_valid <= {m_valid[LAT-1:1], h_issue};
        m_w[1]  <= w;
        for (int i = 2; i <= LAT; i++) m_w[i] <= m_w[i-1];
        if (rst) m_valid <= '0;
    end

    // ------------------------------------------------------------------
    // Source waveform for grid row y:
    //   f(n, y) = round(round(sine[phase + y * phase_row] * ramp[n]) * amp)
    // All LANES cells of a word sit in one row, so one value per word is
    // enough. The pipeline below runs continuously, one row phase per cycle,
    // keyed on the word at stage SRC_TAP: its 9 cycles of latency (3 for the
    // row phase, 2 for the sine ROM, 4 for the two multiplies) land src_f on
    // the word at stage LAT-1, where the soft source is added. phase_row = 0
    // gives every row the same value, i.e. the plain in-phase source.
    //
    // y * phase_row is a shift-and-add in logic (the DSP blocks are all
    // taken by the lanes); only its low 32 bits matter (the phase wraps).
    // ------------------------------------------------------------------
    localparam int SRC_TAP = LAT - 1 - 9;      // 4

    logic [31:0] rp_pair [4];
    logic [31:0] rp_half [2];
    logic [31:0] row_phase;
    wire  [7:0]  src_y = m_w[SRC_TAP][AW-1:SW];
    always_ff @(posedge clk) begin
        for (int i = 0; i < 4; i++)
            rp_pair[i] <= (src_y[2*i]     ? (phase_row << (2*i))     : 32'd0)
                        + (src_y[2*i + 1] ? (phase_row << (2*i + 1)) : 32'd0);
        rp_half[0] <= rp_pair[0] + rp_pair[1];
        rp_half[1] <= rp_pair[2] + rp_pair[3];
        row_phase  <= phase + rp_half[0] + rp_half[1];
    end

    logic [17:0] sine_q;
    logic [16:0] ramp_q;
    wire  [7:0]  ramp_idx = (step_count >= 32'(RAMP_LEN - 1)) ? 8'(RAMP_LEN - 1) : step_count[7:0];

    rom #(.W(18), .AW(SINE_BITS), .INIT("gen/sine")) u_sine (
        .clk(clk), .addr(row_phase[31 -: SINE_BITS]), .q(sine_q));
    rom #(.W(17), .AW(8), .INIT("gen/ramp")) u_ramp (
        .clk(clk), .addr(ramp_idx), .q(ramp_q));

    logic signed [35:0] src_p1;
    logic signed [19:0] src_t1;
    logic signed [40:0] src_p2;
    field_t             src_f;
    logic [19:0]        amp_q;
    always_ff @(posedge clk) begin
        amp_q  <= amp;
        src_p1 <= $signed(sine_q) * $signed({1'b0, ramp_q});
        src_t1 <= 20'((src_p1 + 36'sd32768) >>> 16);
        src_p2 <= src_t1 * $signed({1'b0, amp_q});
        src_f  <= field_t'((src_p2 + 41'sd32768) >>> 16);
    end

    // ------------------------------------------------------------------
    // Memories
    // ------------------------------------------------------------------
    logic [WW-1:0]      ez_qa, ez_qb_unused, hx_qa, hx_qb_unused, hy_qa, hy_qb_unused;
    logic [LANES*4-1:0] mat_q;
    logic [WW-1:0]      hx_wd, hy_wd, ez_wd;
    logic               h_we, e_we;
    logic [AW-1:0]      h_wa, e_wa;

    wire clearing = (state == S_CLEAR);

    ram_tdp #(.W(WW), .AW(AW)) u_ez (
        .clk(clk),
        .addr_a(k[AW-1:0]), .we_a(1'b0), .wd_a('0), .q_a(ez_qa),
        .addr_b(clearing ? k[AW-1:0] : e_wa), .we_b(clearing || e_we),
        .wd_b(clearing ? '0 : ez_wd), .q_b(ez_qb_unused));
    ram_tdp #(.W(WW), .AW(AW)) u_hx (
        .clk(clk),
        .addr_a(w), .we_a(1'b0), .wd_a('0), .q_a(hx_qa),
        .addr_b(clearing ? k[AW-1:0] : h_wa), .we_b(clearing || h_we),
        .wd_b(clearing ? '0 : hx_wd), .q_b(hx_qb_unused));
    ram_tdp #(.W(WW), .AW(AW)) u_hy (
        .clk(clk),
        .addr_a(w), .we_a(1'b0), .wd_a('0), .q_a(hy_qa),
        .addr_b(clearing ? k[AW-1:0] : h_wa), .we_b(clearing || h_we),
        .wd_b(clearing ? '0 : hy_wd), .q_b(hy_qb_unused));
    // Every scene slot's map back to back in one RAM: address {scene, word}.
    // Initialised with the built-in scenes; the host can rewrite any slot at
    // any time (writing the running slot mid-step mixes old and new words for
    // that one step, so the host normally fills the idle slot and swaps).
    ram_sdp_init #(.W(LANES*4), .AW(SCENE_W + AW), .INIT("gen/mat_map")) u_mat (
        .clk(clk), .we(map_we), .waddr(map_waddr), .wd(map_wd),
        .raddr({scene, w}), .q(mat_q));

    // Material table write port, registered once before it fans out to the
    // 2 x LANES copies. Entry packing: {cls[1:0], src, pec, lossy, kh, ke}.
    logic             mt_we;
    logic [4:0]       mt_wa;
    logic [MAT_W-1:0] mt_wd;
    always_ff @(posedge clk) begin
        mt_we <= mat_we;
        mt_wa <= mat_waddr;
        mt_wd <= mat_wd;
    end

    function automatic field_t lane(input logic [WW-1:0] v, input int l);
        return field_t'(v[l*FIELD_W +: FIELD_W]);
    endfunction

    // Shared arithmetic helpers
    localparam wide_t OP_MAX_W = wide_t'((1 << (OP_W - 1)) - 1);
    localparam wide_t OP_MIN_W = wide_t'(0) - wide_t'(1 << (OP_W - 1));
    function automatic op_t sat_op(input wide_t v);
        if (v > OP_MAX_W)      return op_t'(OP_MAX_W);
        else if (v < OP_MIN_W) return op_t'(OP_MIN_W);
        else                   return op_t'(v);
    endfunction

    function automatic field_t round_sat(input acc_t v);   // /2^17, half to even, sat 20
        logic signed [24:0] q;
        logic [16:0]        rem;
        logic signed [25:0] r;
        q   = v[41:17];
        rem = v[16:0];
        r   = 26'(q) + 26'((rem[16] && ((rem[15:0] != 0) || q[0])) ? 1 : 0);
        if (r > 26'sd524287)       return field_t'(20'sh7FFFF);
        else if (r < -26'sd524288) return field_t'(20'sh80000);
        else                       return field_t'(r);
    endfunction

    function automatic field_t sat_add(input field_t a, input field_t b);
        logic signed [20:0] s;
        s = 21'(a) + 21'(b);
        if (s > 21'sd524287)       return field_t'(20'sh7FFFF);
        else if (s < -21'sd524288) return field_t'(20'sh80000);
        else                       return field_t'(s);
    endfunction

    // ==================================================================
    // H stage
    // ==================================================================
    // Lead-stream delay: ez_d[i] = lead word from i cycles ago = Ez[k - i]
    logic [WW-1:0] ez_d [1:WPR];
    always_ff @(posedge clk) begin
        ez_d[1] <= ez_qa;
        for (int i = 2; i <= WPR; i++) ez_d[i] <= ez_d[i-1];
    end

    wire [SW-1:0]    hsub = m_w[2][SW-1:0];        // word within the row
    wire [AW-SW-1:0] hrow = m_w[2][AW-1:SW];       // row

    // Stage 2 -> 3: neighbours and differences.
    //   Ez[w] = ez_d[WPR], Ez[w+1] = ez_d[WPR-1], Ez[w+WPR] = ez_qa (lead)
    diff_t  n_d1 [LANES], n_d2 [LANES];
    field_t n_ezc [LANES];
    always_comb begin
        field_t ez_c, ez_rt, ez_up;
        for (int l = 0; l < LANES; l++) begin
            ez_c  = lane(ez_d[WPR], l);
            ez_rt = (l != LANES - 1) ? lane(ez_d[WPR], (l + 1) % LANES) : lane(ez_d[WPR-1], 0);
            if (l == LANES - 1 && hsub == SW'(WPR - 1)) ez_rt = '0;     // x = 255
            ez_up = (hrow != (AW-SW)'(N - 1)) ? lane(ez_qa, l) : field_t'(0);
            n_d1[l]  = diff_t'(ez_up) - diff_t'(ez_c);                  // Hx: dEz/dy
            n_d2[l]  = diff_t'(ez_rt) - diff_t'(ez_c);                  // Hy: dEz/dx
            n_ezc[l] = ez_c;
        end
    end

    diff_t       h3_d1 [LANES], h3_d2 [LANES];
    field_t      h3_hx [LANES], h3_hy [LANES];
    always_ff @(posedge clk)
        for (int l = 0; l < LANES; l++) begin
            h3_d1[l] <= n_d1[l];
            h3_d2[l] <= n_d2[l];
            h3_hx[l] <= lane(hx_qa, l);
            h3_hy[l] <= lane(hy_qa, l);
        end

    // Old Ez[w] and material IDs ride along to the E stage (stage 3 .. 8)
    field_t       cz [3:LH][LANES];
    logic [3:0]   cm [3:LH][LANES];
    always_ff @(posedge clk)
        for (int l = 0; l < LANES; l++) begin
            cz[3][l] <= n_ezc[l];
            cm[3][l] <= mat_q[l*4 +: 4];
            for (int i = 4; i <= LH; i++) begin
                cz[i][l] <= cz[i-1][l];
                cm[i][l] <= cm[i-1][l];
            end
        end

    //   Hx' = (Hx*2^17 - d*2^16 - kh*op(4Hx - d)) / 2^17
    //   Hy' = (Hy*2^17 + d*2^16 - kh*op(4Hy + d)) / 2^17
    // The coefficient is looked up from the stage-3 material ID (cm[3]) right
    // into the DSP input register: the table read on that path also gives the
    // hold margin against the extra clock skew into the DSP columns.
    coef_t h4_k  [LANES];
    op_t   h4_a  [LANES], h4_b [LANES];
    acc_t  h4_ba [LANES], h4_bb [LANES];
    logic [K_W-1:0] h3_kh [LANES];
    genvar gk;
    generate
        for (gk = 0; gk < LANES; gk = gk + 1) begin : g_kh
            lut_ram #(.W(K_W)) u_kh (
                .clk, .we(mt_we), .waddr(mt_wa), .wd(mt_wd[35:18]),
                .raddr({mat_bank, cm[3][gk]}), .q(h3_kh[gk]));
        end
    endgenerate
    always_ff @(posedge clk)
        for (int l = 0; l < LANES; l++) begin
            h4_k[l]  <= coef_t'(h3_kh[l]);
            h4_a[l]  <= sat_op(((wide_t'(h3_hx[l]) <<< 2) - wide_t'(h3_d1[l])) >>> 3);
            h4_b[l]  <= sat_op(((wide_t'(h3_hy[l]) <<< 2) + wide_t'(h3_d2[l])) >>> 3);
            h4_ba[l] <= (acc_t'(h3_hx[l]) <<< 17) - (acc_t'(h3_d1[l]) <<< 16);
            h4_bb[l] <= (acc_t'(h3_hy[l]) <<< 17) + (acc_t'(h3_d2[l]) <<< 16);
        end

    prod_t h5_pa [LANES], h5_pb [LANES];
    acc_t  h5_ba [LANES], h5_bb [LANES];
    always_ff @(posedge clk)
        for (int l = 0; l < LANES; l++) begin
            h5_pa[l] <= h4_k[l] * h4_a[l];
            h5_pb[l] <= h4_k[l] * h4_b[l];
            h5_ba[l] <= h4_ba[l];
            h5_bb[l] <= h4_bb[l];
        end

    acc_t h6_a [LANES], h6_b [LANES];
    always_ff @(posedge clk)
        for (int l = 0; l < LANES; l++) begin
            h6_a[l] <= h5_ba[l] - acc_t'(h5_pa[l]);
            h6_b[l] <= h5_bb[l] - acc_t'(h5_pb[l]);
        end

    field_t h7_a [LANES], h7_b [LANES];
    always_ff @(posedge clk)
        for (int l = 0; l < LANES; l++) begin
            h7_a[l] <= round_sat(h6_a[l]);
            h7_b[l] <= round_sat(h6_b[l]);
        end

    // Stage 8: new Hx/Hy word (written to RAM this cycle, and fed to the E stage)
    logic [WW-1:0] hx8, hy8;
    always_ff @(posedge clk)
        for (int l = 0; l < LANES; l++) begin
            hx8[l*FIELD_W +: FIELD_W] <= h7_a[l];
            hy8[l*FIELD_W +: FIELD_W] <= h7_b[l];
        end
    assign h_we  = running && m_valid[LH];
    assign h_wa  = m_w[LH];
    assign hx_wd = hx8;
    assign hy_wd = hy8;

    // ==================================================================
    // E stage (same word, starting at stage 8)
    // ==================================================================
    // History of new H words: hxh[i] = Hx word from i cycles ago
    logic [WW-1:0] hxh [1:WPR];
    logic [WW-1:0] hyh1;
    always_ff @(posedge clk) begin
        hxh[1] <= hx8;
        for (int i = 2; i <= WPR; i++) hxh[i] <= hxh[i-1];
        hyh1 <= hy8;
    end

    wire [SW-1:0]    esub = m_w[LH][SW-1:0];
    wire [AW-SW-1:0] erow = m_w[LH][AW-1:SW];

    // Stage 8 -> 9: curl = (Hy[w] - Hy[w-1]) - (Hx[w] - Hx[w-WPR])
    diff_t n_curl [LANES];
    always_comb begin
        field_t hy_l, hx_d;
        for (int l = 0; l < LANES; l++) begin
            hy_l = (l != 0) ? lane(hy8, (l + LANES - 1) % LANES) : lane(hyh1, LANES - 1);
            if (l == 0 && esub == '0) hy_l = '0;                       // x = 0
            hx_d = (erow != '0) ? lane(hxh[WPR], l) : field_t'(0);     // y = 0
            n_curl[l] = (diff_t'(lane(hy8, l)) - diff_t'(hy_l))
                      - (diff_t'(lane(hx8, l)) - diff_t'(hx_d));
        end
    end

    diff_t       e9_c  [LANES];
    field_t      e9_ez [LANES];
    logic [3:0]  e9_id [LANES];
    logic [22:0] e9_m  [LANES];     // {cls, src, pec, lossy, ke}, looked up from e9_id
    always_ff @(posedge clk)
        for (int l = 0; l < LANES; l++) begin
            e9_c[l]  <= n_curl[l];
            e9_ez[l] <= cz[LH][l];
            e9_id[l] <= cm[LH][l];
        end
    genvar ge;
    generate
        for (ge = 0; ge < LANES; ge = ge + 1) begin : g_ke
            lut_ram #(.W(23)) u_ke (
                .clk, .we(mt_we), .waddr(mt_wa), .wd({mt_wd[40:36], mt_wd[17:0]}),
                .raddr({mat_bank, e9_id[ge]}), .q(e9_m[ge]));
        end
    endgenerate

    //   Ez' = (Ez*2^17 + c*2^16 - ke*(lossy ? op(4Ez + c) : sat18(c >> 1))) / 2^17
    coef_t      e10_k [LANES];
    op_t        e10_a [LANES];
    acc_t       e10_b [LANES];
    logic [3:0] e10_f [LANES];      // {cls, src, pec}
    always_ff @(posedge clk)
        for (int l = 0; l < LANES; l++) begin
            e10_k[l] <= coef_t'(e9_m[l][17:0]);
            e10_a[l] <= e9_m[l][18] ? sat_op(((wide_t'(e9_ez[l]) <<< 2) + wide_t'(e9_c[l])) >>> 3)
                                    : sat_op(wide_t'(e9_c[l]) >>> 1);
            e10_b[l] <= (acc_t'(e9_ez[l]) <<< 17) + (acc_t'(e9_c[l]) <<< 16);
            e10_f[l] <= e9_m[l][22:19];
        end

    prod_t      e11_p [LANES];
    acc_t       e11_b [LANES];
    logic [3:0] e11_f [LANES];
    always_ff @(posedge clk)
        for (int l = 0; l < LANES; l++) begin
            e11_p[l] <= e10_k[l] * e10_a[l];
            e11_b[l] <= e10_b[l];
            e11_f[l] <= e10_f[l];
        end

    acc_t       e12_a [LANES];
    logic [3:0] e12_f [LANES];
    always_ff @(posedge clk)
        for (int l = 0; l < LANES; l++) begin
            e12_a[l] <= e11_b[l] - acc_t'(e11_p[l]);
            e12_f[l] <= e11_f[l];
        end

    field_t     e13_a [LANES];
    logic [3:0] e13_f [LANES];
    always_ff @(posedge clk)
        for (int l = 0; l < LANES; l++) begin
            e13_a[l] <= round_sat(e12_a[l]);
            e13_f[l] <= e12_f[l];
        end

    // Stage 14: PEC forces zero, soft source add -> Ez write-back
    field_t     ez14  [LANES];
    logic [1:0] cls14 [LANES];
    always_ff @(posedge clk)
        for (int l = 0; l < LANES; l++) begin
            if (e13_f[l][0])      ez14[l] <= '0;                          // pec
            else if (e13_f[l][1]) ez14[l] <= sat_add(e13_a[l], src_f);    // src
            else                  ez14[l] <= e13_a[l];
            cls14[l] <= e13_f[l][3:2];
        end

    always_comb
        for (int l = 0; l < LANES; l++) ez_wd[l*FIELD_W +: FIELD_W] = ez14[l];
    assign e_we = running && m_valid[LAT];
    assign e_wa = m_w[LAT];

    // ------------------------------------------------------------------
    // Display buffer: per lane {cls[1:0], round(Ez / 2^shift) saturated to 8 bits}
    // ------------------------------------------------------------------
    function automatic logic [7:0] to_disp(input field_t v, input logic bright);
        logic signed [20:0] r;
        r = bright ? (21'(v) + (21'sd1 <<< (DISP_SHIFT_HI - 1))) >>> DISP_SHIFT_HI
                   : (21'(v) + (21'sd1 <<< (DISP_SHIFT_LO - 1))) >>> DISP_SHIFT_LO;
        if (r > 21'sd127)       return 8'h7F;
        else if (r < -21'sd128) return 8'h80;
        else                    return r[7:0];
    endfunction

    always_ff @(posedge clk) begin
        disp_we   <= clearing || e_we;
        disp_addr <= clearing ? k[AW-1:0] : e_wa;
        for (int l = 0; l < LANES; l++)
            disp_data[l*10 +: 10] <= clearing ? 10'd0 : {cls14[l], to_disp(ez14[l], disp_bright)};
    end
endmodule
