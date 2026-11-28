// One FDTD time step on a raster stream of cells, LANES (2) cells per word.
//
// fdtd_core chains NENG (32) of these: engine t's output stream is engine
// t+1's input, so one trip of the grid through DDR runs up to 32 steps.
// Every engine runs the same fused H + E update as the old all-M10K core,
// bit for bit (scripts/model.py), with the neighbours it needs held in
// delay lines (rtl/fifo.sv dline) instead of field RAMs:
//
//   S0   input word (y_in, xw): {mat, Ez} of LANES cells, from the previous
//        engine's S12. Its {Hy, Hx} came 5 words earlier (previous S7).
//   S2   RB_E delay line (WPR+2): the same column one row up the stream, i.e.
//        row y = y_in - 1, the row this engine updates. S0's Ez (row y+1) is
//        its upper neighbour.
//   S3   H centre word (y, xw): Ez, mat (RB_E one word later; the following
//        word's lane 0 is the right neighbour) and old Hx, Hy (RB_H delay line,
//        WPR+8 from the previous engine's S7). Differences -> S4.
//   S4-7 H update (kh lookup, 2 multiplies, round) -> new Hx, Hy at S7. They
//        go out to the next engine and into HB (WPR), whose output at S7 is
//        new Hx one row up for the curl.
//   S7-12 E update (curl, ke lookup, 1 multiply, round, PEC / soft source)
//        -> new Ez at S12.
// All registers and RAMs advance on ce together (the whole chain stalls as
// one when DDR falls behind). The tag {pass, y, xw} travels with the word;
// the core only uses words whose y is inside the grid.
//
// When active is low the engine passes the stream through unchanged with the
// same latency: neighbour differences, curl and coefficients are forced to
// zero and the PEC/source flags off, so both updates reduce to exact
// identities (round(v * 2^17) / 2^17 = v).
module fdtd_engine
    import fdtd_pkg::*;
#(
    parameter int L = LANES
) (
    input  logic                 clk,
    input  logic                 ce,
    // per pass (constant while the chain runs)
    input  logic                 active,
    input  logic [7:0]           wpr_m1,      // words per row - 1
    input  logic [9:0]           ny_m1,       // grid rows - 1
    input  logic                 mat_bank,
    // shared delay-line pointers (fdtd_core): write, and read for RB_E / RB_H / HB
    input  logic [8:0]           dl_wa,
    input  logic [8:0]           dl_ra_e,
    input  logic [8:0]           dl_ra_h,
    input  logic [8:0]           dl_ra_hb,
    // material table write port (broadcast)
    input  logic                 mt_we,
    input  logic [4:0]           mt_wa,
    input  logic [MAT_W-1:0]     mt_wd,
    // stream in: E part at S0, H part 5 words earlier
    input  logic [L*24-1:0]      in_e,        // lane l: {mat[3:0], Ez[19:0]}
    input  logic [19:0]          in_tag,      // {pass, y[10:0] signed, xw[7:0]}
    input  logic [L*40-1:0]      in_h,        // lane l: {Hy, Hx}
    // stream out
    output logic [L*24-1:0]      out_e,
    output logic [19:0]          out_tag,
    output logic [L*40-1:0]      out_h,
    // source value for the row at S11 (fdtd_srcgen writes the next row's)
    output logic signed [10:0]   src_y,
    input  logic                 src_we,
    input  logic [19:0]          src_wd
);
    typedef logic signed [FIELD_W-1:0] field_t;
    typedef logic signed [21:0]        diff_t;
    typedef logic signed [23:0]        wide_t;
    typedef logic signed [OP_W-1:0]    op_t;
    typedef logic signed [K_W-1:0]     coef_t;
    typedef logic signed [K_W+OP_W-1:0] prod_t;
    typedef logic signed [41:0]        acc_t;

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

    function automatic logic [7:0] t_xw(input logic [19:0] t);   return t[7:0];    endfunction
    function automatic logic signed [10:0] t_y(input logic [19:0] t); return t[18:8]; endfunction

    // ------------------------------------------------------------------
    // S0 -> S3: row delay, upper and right neighbours
    // ------------------------------------------------------------------
    logic [L*24-1:0] cen2, cen3;      // RB_E out: centre {mat, Ez} at S2, S3
    logic [L*40-1:0] hc3;             // RB_H out: centre {Hy, Hx} at S3
    dline #(.W(L*24)) u_rbe (.clk, .ce, .waddr(dl_wa), .raddr(dl_ra_e), .d(in_e), .q(cen2));
    dline #(.W(L*40)) u_rbh (.clk, .ce, .waddr(dl_wa), .raddr(dl_ra_h), .d(in_h), .q(hc3));

    logic [L*20-1:0] up1, up2, up3;   // S0's Ez, delayed to S3: row y+1
    logic [19:0]     tag1, tag2, tag3;
    always_ff @(posedge clk)
        if (ce) begin
            for (int l = 0; l < L; l++) up1[l*20 +: 20] <= in_e[l*24 +: 20];
            up2  <= up1;
            up3  <= up2;
            cen3 <= cen2;
            tag1 <= {in_tag[19], in_tag[18:8] - 11'sd1, in_tag[7:0]};   // the row this engine updates
            tag2 <= tag1;
            tag3 <= tag2;
        end

    // S3 -> S4: differences (Hx: dEz/dy, Hy: dEz/dx)
    wire lastx3 = (t_xw(tag3) == wpr_m1);
    wire lasty3 = (t_y(tag3) == 11'(ny_m1));
    diff_t n_d1 [L], n_d2 [L];
    always_comb
        for (int l = 0; l < L; l++) begin
            field_t ez_c, ez_up, ez_rt;
            ez_c  = field_t'(cen3[l*24 +: 20]);
            ez_up = lasty3 ? field_t'(0) : field_t'(up3[l*20 +: 20]);
            if (l != L - 1)  ez_rt = field_t'(cen3[(l+1)*24 +: 20]);
            else             ez_rt = lastx3 ? field_t'(0) : field_t'(cen2[19:0]);
            n_d1[l] = active ? diff_t'(ez_up) - diff_t'(ez_c) : diff_t'(0);
            n_d2[l] = active ? diff_t'(ez_rt) - diff_t'(ez_c) : diff_t'(0);
        end

    // ------------------------------------------------------------------
    // H update, S4 .. S7
    //   Hx' = (Hx*2^17 - d*2^16 - kh*op(4Hx - d)) / 2^17
    //   Hy' = (Hy*2^17 + d*2^16 - kh*op(4Hy + d)) / 2^17
    // ------------------------------------------------------------------
    diff_t  h4_d1 [L], h4_d2 [L];
    field_t h4_hx [L], h4_hy [L];
    // old Ez and material ID ride along to the E update (S4 .. S8)
    field_t cz [4:8][L];
    logic [3:0] cm [4:12][L];
    logic [19:0] tag4, tag5, tag6, tag7;
    always_ff @(posedge clk)
        if (ce) begin
            for (int l = 0; l < L; l++) begin
                h4_d1[l] <= n_d1[l];
                h4_d2[l] <= n_d2[l];
                h4_hx[l] <= field_t'(hc3[l*40 +: 20]);
                h4_hy[l] <= field_t'(hc3[l*40 + 20 +: 20]);
                cz[4][l] <= field_t'(cen3[l*24 +: 20]);
                cm[4][l] <= cen3[l*24 + 20 +: 4];
                for (int i = 5; i <= 8; i++)  cz[i][l] <= cz[i-1][l];
                for (int i = 5; i <= 12; i++) cm[i][l] <= cm[i-1][l];
            end
            tag4 <= tag3;
            tag5 <= tag4;
            tag6 <= tag5;
            tag7 <= tag6;
        end

    logic [K_W-1:0] kh4 [L];
    genvar g;
    generate
        for (g = 0; g < L; g++) begin : g_kh
            lut_ram #(.W(K_W)) u_kh (
                .clk, .we(mt_we), .waddr(mt_wa), .wd(mt_wd[35:18]),
                .raddr({mat_bank, cm[4][g]}), .q(kh4[g]));
        end
    endgenerate

    coef_t h5_k [L];
    op_t   h5_a [L], h5_b [L];
    acc_t  h5_ba [L], h5_bb [L];
    always_ff @(posedge clk)
        if (ce)
            for (int l = 0; l < L; l++) begin
                h5_k[l]  <= active ? coef_t'(kh4[l]) : coef_t'(0);
                h5_a[l]  <= sat_op(((wide_t'(h4_hx[l]) <<< 2) - wide_t'(h4_d1[l])) >>> 3);
                h5_b[l]  <= sat_op(((wide_t'(h4_hy[l]) <<< 2) + wide_t'(h4_d2[l])) >>> 3);
                h5_ba[l] <= (acc_t'(h4_hx[l]) <<< 17) - (acc_t'(h4_d1[l]) <<< 16);
                h5_bb[l] <= (acc_t'(h4_hy[l]) <<< 17) + (acc_t'(h4_d2[l]) <<< 16);
            end

    prod_t h6_pa [L], h6_pb [L];
    acc_t  h6_ba [L], h6_bb [L];
    always_ff @(posedge clk)
        if (ce)
            for (int l = 0; l < L; l++) begin
                h6_pa[l] <= h5_k[l] * h5_a[l];
                h6_pb[l] <= h5_k[l] * h5_b[l];
                h6_ba[l] <= h5_ba[l];
                h6_bb[l] <= h5_bb[l];
            end

    field_t hx7 [L], hy7 [L];
    always_ff @(posedge clk)
        if (ce)
            for (int l = 0; l < L; l++) begin
                hx7[l] <= round_sat(h6_ba[l] - acc_t'(h6_pa[l]));
                hy7[l] <= round_sat(h6_bb[l] - acc_t'(h6_pb[l]));
            end

    always_comb
        for (int l = 0; l < L; l++) out_h[l*40 +: 40] = {hy7[l], hx7[l]};

    // ------------------------------------------------------------------
    // E update, S7 .. S12
    // ------------------------------------------------------------------
    // HB: new Hx one row up (written at S7, out at S7 WPR words later)
    logic [L*20-1:0] hx7_w, hxu7;
    always_comb for (int l = 0; l < L; l++) hx7_w[l*20 +: 20] = hx7[l];
    dline #(.W(L*20)) u_hb (.clk, .ce, .waddr(dl_wa), .raddr(dl_ra_hb), .d(hx7_w), .q(hxu7));

    field_t hyh1;                     // new Hy, last lane of the previous word
    always_ff @(posedge clk) if (ce) hyh1 <= hy7[L-1];

    // S7 -> S8: curl = (Hy[x] - Hy[x-1]) - (Hx[y] - Hx[y-1])
    wire firstx7 = (t_xw(tag7) == 8'd0);
    wire firsty7 = (t_y(tag7) == 11'sd0);
    diff_t n_curl [L];
    always_comb
        for (int l = 0; l < L; l++) begin
            field_t hy_l, hx_d;
            if (l != 0) hy_l = hy7[l-1];
            else        hy_l = firstx7 ? field_t'(0) : hyh1;
            hx_d = firsty7 ? field_t'(0) : field_t'(hxu7[l*20 +: 20]);
            n_curl[l] = active ? (diff_t'(hy7[l]) - diff_t'(hy_l)) - (diff_t'(hx7[l]) - diff_t'(hx_d))
                               : diff_t'(0);
        end

    diff_t  e8_c [L];
    field_t e8_ez [L];
    logic [19:0] tag8, tag9, tag10, tag11, tag12;
    always_ff @(posedge clk)
        if (ce) begin
            for (int l = 0; l < L; l++) begin
                e8_c[l]  <= n_curl[l];
                e8_ez[l] <= cz[7][l];
            end
            tag8  <= tag7;
            tag9  <= tag8;
            tag10 <= tag9;
            tag11 <= tag10;
            tag12 <= tag11;
        end

    logic [22:0] me8 [L];             // {cls, src, pec, lossy, ke}, looked up from S8's ID
    generate
        for (g = 0; g < L; g++) begin : g_ke
            lut_ram #(.W(23)) u_ke (
                .clk, .we(mt_we), .waddr(mt_wa), .wd({mt_wd[40:36], mt_wd[17:0]}),
                .raddr({mat_bank, cm[8][g]}), .q(me8[g]));
        end
    endgenerate

    //   Ez' = (Ez*2^17 + c*2^16 - ke*(lossy ? op(4Ez + c) : sat18(c >> 1))) / 2^17
    coef_t      e9_k [L];
    op_t        e9_a [L];
    acc_t       e9_b [L];
    logic [1:0] e9_f [L];             // {src, pec}
    always_ff @(posedge clk)
        if (ce)
            for (int l = 0; l < L; l++) begin
                e9_k[l] <= active ? coef_t'(me8[l][17:0]) : coef_t'(0);
                e9_a[l] <= me8[l][18] ? sat_op(((wide_t'(e8_ez[l]) <<< 2) + wide_t'(e8_c[l])) >>> 3)
                                      : sat_op(wide_t'(e8_c[l]) >>> 1);
                e9_b[l] <= (acc_t'(e8_ez[l]) <<< 17) + (acc_t'(e8_c[l]) <<< 16);
                e9_f[l] <= active ? me8[l][20:19] : 2'b00;
            end

    prod_t      e10_p [L];
    acc_t       e10_b [L];
    logic [1:0] e10_f [L];
    always_ff @(posedge clk)
        if (ce)
            for (int l = 0; l < L; l++) begin
                e10_p[l] <= e9_k[l] * e9_a[l];
                e10_b[l] <= e9_b[l];
                e10_f[l] <= e9_f[l];
            end

    field_t     e11_a [L];
    logic [1:0] e11_f [L];
    always_ff @(posedge clk)
        if (ce)
            for (int l = 0; l < L; l++) begin
                e11_a[l] <= round_sat(e10_b[l] - acc_t'(e10_p[l]));
                e11_f[l] <= e10_f[l];
            end

    // Source value: one per row. fdtd_srcgen keeps src_nxt loaded with the
    // value for the row after the one at S11; it becomes current when that
    // row's first word reaches S11. It is taken in the cycle right after the
    // word arrives (new11), stalled or not: once S11 shows the new row,
    // fdtd_srcgen starts writing the value for the row after it, so a stall
    // longer than its latency would otherwise hand this row its neighbour's
    // value (invisible when all rows share one value, wrong once they don't).
    field_t src_nxt, src_cur;
    logic   new11;                    // tag11 was loaded on the last clock
    wire    row_start11 = (t_xw(tag11) == 8'd0);
    wire    take11 = row_start11 && new11;
    field_t src_v;
    assign src_v = take11 ? src_nxt : src_cur;
    always_ff @(posedge clk) begin
        new11 <= ce;
        if (src_we) src_nxt <= field_t'(src_wd);
        if (take11) src_cur <= src_nxt;
    end
    assign src_y = t_y(tag11);

    // S12: PEC forces zero, soft source add
    field_t ez12 [L];
    always_ff @(posedge clk)
        if (ce)
            for (int l = 0; l < L; l++) begin
                if (e11_f[l][0])      ez12[l] <= '0;
                else if (e11_f[l][1]) ez12[l] <= sat_add(e11_a[l], src_v);
                else                  ez12[l] <= e11_a[l];
            end

    always_comb
        for (int l = 0; l < L; l++) out_e[l*24 +: 24] = {cm[12][l], ez12[l]};
    assign out_tag = tag12;
endmodule
