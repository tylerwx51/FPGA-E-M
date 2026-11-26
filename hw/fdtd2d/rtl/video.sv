// 1280x720 @ 60 Hz (CEA-861 VIC 4, 74.25 MHz pixel clock) video output.
//
// Draws the newest display frame from DDR in the centre of the screen: grids
// up to 640 x 352 at 2x, larger ones at 1x (params.disp_scale). The frame
// to show is picked at the start of each vertical blank (vbuf, which the
// core then leaves alone), so a picture never mixes two passes. One line
// ahead of each grid row, the row's bytes (one per cell, {class, code}) are
// fetched into a two-row line buffer; each byte indexes the palette ROM
// (params.snap_palette), which already applies the class colours: PEC grey,
// absorber dimmed, glass with a teal floor.
module video
    import fdtd_pkg::*;
(
    input  logic        clk,
    input  logic        rst,
    // frame to show
    input  logic [1:0]  latest,
    input  logic [63:0] latest_meta,   // {ny, nx, 1'b0, slot, map_writes, step}
    output logic [1:0]  vbuf,
    // DDR reads (fdtd_core read arbiter, client 0)
    output logic        rd_req,
    output logic [26:0] rd_addr,
    output logic [4:0]  rd_len,
    input  logic        rd_ack,
    input  logic        rd_dv,
    input  logic [255:0] rd_data,
    // outputs
    output logic        frame_start,   // 1-cycle pulse at the start of vertical blanking
    output logic        de,
    output logic        hs,
    output logic        vs,
    output logic [23:0] rgb
);
    localparam int H_ACT = 1280, H_FP = 110, H_SYNC = 40, H_BP = 220;
    localparam int V_ACT = 720,  V_FP = 5,   V_SYNC = 5,  V_BP = 20;
    localparam int H_TOT = H_ACT + H_FP + H_SYNC + H_BP;   // 1650
    localparam int V_TOT = V_ACT + V_FP + V_SYNC + V_BP;   // 750
    localparam int BORDER = 3;
    localparam logic [26:0] DISP_W0 = 27'((DDR_BASE + DISP_OFF) >> 5);
    localparam logic [26:0] DISP_SW = 27'(DISP_STRIDE >> 5);

    localparam logic [23:0] BG    = 24'h10_10_18;
    localparam logic [23:0] FRAME = 24'h50_50_60;

    // ---------------- timing counters ----------------
    logic [10:0] hc;
    logic [9:0]  vc;
    always_ff @(posedge clk) begin
        if (rst) begin
            hc <= '0;
            vc <= '0;
        end else if (hc == 11'(H_TOT - 1)) begin
            hc <= '0;
            vc <= (vc == 10'(V_TOT - 1)) ? '0 : vc + 10'd1;
        end else begin
            hc <= hc + 11'd1;
        end
    end
    assign frame_start = !rst && (hc == 0) && (vc == 10'(V_ACT));

    // ---------------- per-frame geometry ----------------
    logic [9:0]  fnx, fny;
    logic        s2;                   // 2x scale
    logic [10:0] gw;                   // grid width / height on screen
    logic [9:0]  gh;
    logic [10:0] x0;
    logic [9:0]  y0;
    always_ff @(posedge clk) begin
        if (rst) begin
            vbuf <= '0;  fnx <= 10'd256;  fny <= 10'd256;
        end else if (frame_start) begin
            vbuf <= latest;
            fnx  <= latest_meta[53:44];
            fny  <= latest_meta[63:54];
        end
        s2 <= (fnx <= 10'd640) && (fny <= 10'd352);
        gw <= s2 ? {fnx, 1'b0} : 11'(fnx);
        gh <= s2 ? {fny[8:0], 1'b0} : fny;
        x0 <= 11'((12'(H_ACT) - 12'(gw)) >> 1);
        y0 <= 10'((11'(V_ACT) - 11'(gh)) >> 1);
    end

    // ---------------- row fetch, one line ahead ----------------
    // At the start of line v, fetch grid row r if line v+1 is that row's first.
    wire signed [11:0] ny1  = 12'(vc) + 12'sd1 - 12'(y0);    // grid line of the next screen line
    wire               nrow = ny1 >= 0 && ny1 < 12'(gh) && (!s2 || !ny1[0]);
    wire [9:0]         nr   = s2 ? 10'(ny1 >> 1) : 10'(ny1);
    logic [26:0] row_base;            // word address of row nr
    logic [4:0]  fill;                // line buffer write pointer {half, beat}
    logic [26:0] next_base;
    logic        armed;               // a frame start has set the geometry up
    always_ff @(posedge clk) begin
        if (rst) begin
            rd_req <= 1'b0;
            armed  <= 1'b0;
        end else begin
            if (vc == 10'(V_ACT) && hc == 11'd2) begin
                next_base <= DISP_W0 + 27'(vbuf) * DISP_SW;      // row 0 of the frame
                armed     <= 1'b1;
            end
            if (hc == 11'd8 && nrow && armed) begin
                rd_req  <= 1'b1;
                rd_addr <= next_base;
                rd_len  <= 5'(fnx >> 5);
                fill    <= {nr[0], 4'b0};
                next_base <= next_base + 27'(fnx >> 5);
            end
            if (rd_ack) rd_req <= 1'b0;
        end
        if (rd_dv) fill <= fill + 1'b1;
    end

    // line buffer: 2 rows x 16 beats of 32 bytes
    logic [4:0]   lb_ra;
    logic [255:0] lb_q;
    (* ramstyle = "M10K" *) logic [255:0] lb [0:31];
    logic [255:0] lb_r;
    always_ff @(posedge clk) begin
        if (rd_dv) lb[fill[4:0]] <= rd_data;
        lb_r <= lb[lb_ra];
        lb_q <= lb_r;
    end

    // ---------------- stage 1: geometry ----------------
    wire signed [12:0] gx = 13'(hc) - 13'(x0);
    wire signed [12:0] gy = 13'(vc) - 13'(y0);
    wire in_grid   = (gx >= 0) && (gx < 13'(gw)) && (gy >= 0) && (gy < 13'(gh));
    wire in_border = (gx >= -13'sd3) && (gx < 13'(gw) + 13'sd3) && (gy >= -13'sd3) && (gy < 13'(gh) + 13'sd3);
    wire [9:0] cx  = s2 ? 10'(gx >> 1) : 10'(gx);
    wire [9:0] cy  = s2 ? 10'(gy >> 1) : 10'(gy);

    localparam int D = 6;
    logic [D:1] d_de, d_hs, d_vs, d_grid, d_border;
    always_ff @(posedge clk) begin
        d_de     <= {d_de[D-1:1],     (hc < 11'(H_ACT)) && (vc < 10'(V_ACT))};
        d_hs     <= {d_hs[D-1:1],     (hc >= 11'(H_ACT + H_FP)) && (hc < 11'(H_ACT + H_FP + H_SYNC))};
        d_vs     <= {d_vs[D-1:1],     (vc >= 10'(V_ACT + V_FP)) && (vc < 10'(V_ACT + V_FP + V_SYNC))};
        d_grid   <= {d_grid[D-1:1],   in_grid};
        d_border <= {d_border[D-1:1], in_border};
    end

    // stage 1 register: line buffer word + byte; stages 2-3 read; stage 4 byte select
    logic [4:0] byte1, byte2, byte3;
    always_ff @(posedge clk) begin
        lb_ra <= {cy[0], cx[8:5]};
        byte1 <= cx[4:0];
        byte2 <= byte1;
        byte3 <= byte2;
    end
    logic [7:0] pix4;
    always_ff @(posedge clk) pix4 <= lb_q[byte3*8 +: 8];

    // stages 5-6: palette ROM
    logic [23:0] pal_q;
    rom #(.W(24), .AW(8), .INIT("gen/pal")) u_pal (.clk(clk), .addr(pix4), .q(pal_q));

    // stage 7: final colour
    always_ff @(posedge clk) begin
        de <= d_de[D];
        hs <= d_hs[D];
        vs <= d_vs[D];
        if (!d_de[D])           rgb <= '0;
        else if (d_grid[D])     rgb <= pal_q;
        else if (d_border[D])   rgb <= FRAME;
        else                    rgb <= BG;
    end
endmodule
