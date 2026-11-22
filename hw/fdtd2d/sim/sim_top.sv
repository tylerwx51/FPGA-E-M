// Simulation top: FDTD core + display buffer + video + host link, on one clock.
// Same wiring as the board top minus the PLL, I2C and pins. The testbench
// plays the Virtual JTAG hub: it drives tck/tdi/cdr/sdr directly, so frames
// go through the real shift register and clock-domain handoff.
module sim_top (
    input  logic        clk,
    input  logic        rst,
    input  logic        run,          // request steps back to back while high
    input  logic        disp_bright,
    input  logic        dump,         // write field memories to build/*.hex
    // host link (JTAG side)
    input  logic        tck,
    input  logic        tdi,
    input  logic        cdr,
    input  logic        sdr,
    output logic        tdo,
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

    logic                         hf_valid;
    logic [host_pkg::FRAME_W-1:0] hf_frame;
    logic [fdtd_pkg::SCENE_W-1:0] scene;
    logic [19:0]                  amp;
    logic [31:0]                  phase_inc, step_gray;
    logic                         clr_owed, map_we;
    logic [fdtd_pkg::SCENE_W+9:0] map_waddr;
    logic [fdtd_pkg::LANES*4-1:0] map_wd;
    logic [4:0]                   ctrl;

    always_ff @(posedge clk) step_gray <= step_count ^ (step_count >> 1);

    jtag_frame_rx u_host_rx (
        .tck, .tdi, .tdo, .active(1'b1), .cdr, .sdr,
        .status({8'h0, 8'(fdtd_pkg::N_SCENES), 3'b0, ctrl, 8'(scene), step_gray}),
        .clk, .frame_valid(hf_valid), .frame(hf_frame));

    host_regs u_host (
        .clk, .rst,
        .frame_valid(hf_valid), .frame(hf_frame),
        .next_scene(1'b0), .core_idle(idle),
        .scene, .amp, .phase_inc, .clr_owed,
        .map_we, .map_waddr, .map_wd, .ctrl);

    fdtd_core u_core (
        .clk, .rst,
        .clear_req(clr_owed), .step_req(run), .disp_bright,
        .scene, .amp, .phase_inc, .map_we, .map_waddr, .map_wd,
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
