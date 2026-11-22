// 1280x720 @ 60 Hz (CEA-861 VIC 4, 74.25 MHz pixel clock) video output.
//
// Reads the 256x256 display buffer and draws it 2x (512x512) in the centre of
// the screen. The buffer holds LANES cells per word; each cell is
// {class[1:0], value[7:0]} and the value indexes a 256-entry colormap ROM. PEC cells draw grey, absorber
// cells are dimmed and glass cells get a teal floor.
module video
    import fdtd_pkg::*;
(
    input  logic        clk,
    input  logic        rst,
    // display buffer read port (2-cycle latency RAM in the parent)
    output logic [9:0]          buf_addr,
    input  logic [LANES*10-1:0] buf_q,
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
    localparam int X0 = (H_ACT - 2 * N) / 2;               // 384
    localparam int Y0 = (V_ACT - 2 * N) / 2;               // 104
    localparam int BORDER = 3;

    localparam logic [23:0] BG     = 24'h10_10_18;
    localparam logic [23:0] FRAME  = 24'h50_50_60;
    localparam logic [23:0] PEC_C  = 24'hB0_B0_B0;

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

    // ---------------- stage 1: geometry ----------------
    wire signed [12:0] gx = 13'(hc) - 13'(X0);
    wire signed [12:0] gy = 13'(vc) - 13'(Y0);
    localparam logic signed [12:0] G0 = 13'sd0;
    localparam logic signed [12:0] G1 = 13'(2 * N);
    localparam logic signed [12:0] B0 = 13'sd0 - 13'(BORDER);
    localparam logic signed [12:0] B1 = 13'(2 * N + BORDER);
    wire in_grid   = (gx >= G0) && (gx < G1) && (gy >= G0) && (gy < G1);
    wire in_border = (gx >= B0) && (gx < B1) && (gy >= B0) && (gy < B1);

    // Sync/flag delay line: d_x[D] lines up with cmap_q / cls6 (stage 6)
    localparam int D = 6;
    logic [D:1] d_de, d_hs, d_vs, d_grid, d_border;
    always_ff @(posedge clk) begin
        d_de     <= {d_de[D-1:1],     (hc < 11'(H_ACT)) && (vc < 10'(V_ACT))};
        d_hs     <= {d_hs[D-1:1],     (hc >= 11'(H_ACT + H_FP)) && (hc < 11'(H_ACT + H_FP + H_SYNC))};
        d_vs     <= {d_vs[D-1:1],     (vc >= 10'(V_ACT + V_FP)) && (vc < 10'(V_ACT + V_FP + V_SYNC))};
        d_grid   <= {d_grid[D-1:1],   in_grid};
        d_border <= {d_border[D-1:1], in_border};
    end

    // stage 1 register: buffer word + lane (cell = pixel / 2; word = cell / LANES)
    localparam int LB = $clog2(LANES);
    logic [LB-1:0] lane1, lane2, lane3;
    always_ff @(posedge clk) begin
        buf_addr <= {gy[8:1], gx[8:LB+1]};
        lane1    <= gx[LB:1];
        lane2    <= lane1;
        lane3    <= lane2;
    end

    // stages 2-3: display buffer read (buf_q valid at stage 3), lane select -> stage 4
    logic [9:0] pix4;
    always_ff @(posedge clk) pix4 <= buf_q[lane3*10 +: 10];

    // stages 5-6: colormap ROM
    logic [23:0] cmap_q;
    rom #(.W(24), .AW(8), .INIT("gen/cmap")) u_cmap (
        .clk(clk), .addr(pix4[7:0]), .q(cmap_q));

    logic [1:0] cls5, cls6;
    always_ff @(posedge clk) begin
        cls5 <= pix4[9:8];
        cls6 <= cls5;
    end

    // Glass (fiber core) cells: each channel at least GLASS_FLOOR, so the
    // core shows as a dim teal band without hiding the field on it
    wire [23:0] glass_rgb = {
        (cmap_q[23:16] > GLASS_FLOOR[23:16]) ? cmap_q[23:16] : GLASS_FLOOR[23:16],
        (cmap_q[15:8]  > GLASS_FLOOR[15:8])  ? cmap_q[15:8]  : GLASS_FLOOR[15:8],
        (cmap_q[7:0]   > GLASS_FLOOR[7:0])   ? cmap_q[7:0]   : GLASS_FLOOR[7:0]};

    // stage 7: final colour
    always_ff @(posedge clk) begin
        de <= d_de[D];
        hs <= d_hs[D];
        vs <= d_vs[D];
        if (!d_de[D])
            rgb <= '0;
        else if (d_grid[D])
            rgb <= (cls6 == CLASS_PEC)      ? PEC_C :
                   (cls6 == CLASS_ABSORBER) ? {1'b0, cmap_q[23:17], 1'b0, cmap_q[15:9], 1'b0, cmap_q[7:1]} :
                   (cls6 == CLASS_GLASS)    ? glass_rgb :
                                              cmap_q;
        else if (d_border[D])
            rgb <= FRAME;
        else
            rgb <= BG;
    end
endmodule
