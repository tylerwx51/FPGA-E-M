// Simulation top: FDTD core + display buffer + video, on one clock.
// Same wiring as the board top minus the PLL, I2C and pins.
module sim_top (
    input  logic        clk,
    input  logic        rst,
    input  logic        run,          // request steps back to back while high
    input  logic        disp_bright,
    input  logic        dump,         // write field memories to build/*.hex
    output logic        idle,
    output logic [31:0] step_count,
    output logic        frame_start,
    output logic        de,
    output logic        hs,
    output logic        vs,
    output logic [23:0] rgb
);
    logic        step_ack;
    logic        disp_we;
    logic [9:0]  disp_waddr, disp_raddr;
    logic [fdtd_pkg::LANES*10-1:0] disp_wd, disp_q;

    fdtd_core u_core (
        .clk, .rst,
        .clear_req(1'b0), .step_req(run), .disp_bright,
        .step_ack, .idle, .step_count,
        .disp_we, .disp_addr(disp_waddr), .disp_data(disp_wd));

    ram_sdp #(.W(fdtd_pkg::LANES*10), .AW(10)) u_disp (
        .clk, .we(disp_we), .waddr(disp_waddr), .wd(disp_wd),
        .raddr(disp_raddr), .q(disp_q));

    video u_video (
        .clk, .rst,
        .buf_addr(disp_raddr), .buf_q(disp_q),
        .frame_start, .de, .hs, .vs, .rgb);

    always @(posedge clk) begin
        if (dump) begin
            $writememh("build/sim_ez.hex", u_core.u_ez.mem);
            $writememh("build/sim_hx.hex", u_core.u_hx.mem);
            $writememh("build/sim_hy.hex", u_core.u_hy.mem);
        end
    end
endmodule
