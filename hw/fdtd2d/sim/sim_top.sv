// Simulation top: FDTD core + display buffer + video + host link + snapshot
// node, on one clock.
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
    // snapshot node (rtl/snap.sv), same tck/tdi
    input  logic [1:0]  snap_ir,
    input  logic        snap_cdr,
    input  logic        snap_sdr,
    output logic        snap_tdo,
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
    logic [31:0]                  phase_inc, phase_row, step_gray;
    logic                         clr_owed, map_we;
    logic [fdtd_pkg::SCENE_W+9:0] map_waddr;
    logic [fdtd_pkg::LANES*4-1:0] map_wd;
    logic                         mat_we, mat_bank, mat_flip;
    logic [4:0]                   mat_waddr;
    logic [fdtd_pkg::MAT_W-1:0]   mat_wd;
    logic [4:0]                   ctrl;
    logic                         snap_hold, snap_copying;
    logic [9:0]                   snap_raddr;
    logic [fdtd_pkg::LANES*10-1:0] snap_q;
    logic [7:0]                   map_writes;

    always_ff @(posedge clk) step_gray <= step_count ^ (step_count >> 1);

    jtag_frame_rx u_host_rx (
        .tck, .tdi, .tdo, .active(1'b1), .cdr, .sdr,
        .status({8'h0, 8'(fdtd_pkg::N_SCENES), 3'b0, ctrl, 8'(scene), step_gray}),
        .clk, .frame_valid(hf_valid), .frame(hf_frame));

    host_regs u_host (
        .clk, .rst,
        .frame_valid(hf_valid), .frame(hf_frame),
        .next_scene(1'b0), .core_idle(idle && !snap_hold),
        .scene, .amp, .phase_inc, .phase_row, .clr_owed,
        .map_we, .map_waddr, .map_wd,
        .mat_we, .mat_waddr, .mat_wd, .mat_bank, .mat_flip, .ctrl);

    fdtd_core u_core (
        .clk, .rst,
        .clear_req(clr_owed && !snap_hold), .step_req(run && !snap_hold), .disp_bright,
        .scene, .amp, .phase_inc, .phase_row, .map_we, .map_waddr, .map_wd,
        .mat_we, .mat_waddr, .mat_wd, .mat_bank,
        .step_ack, .idle, .step_count,
        .disp_we, .disp_addr(disp_waddr), .disp_data(disp_wd));

    ram_tdp #(.W(fdtd_pkg::LANES*10), .AW(10)) u_disp (
        .clk,
        .addr_a(snap_copying ? snap_raddr : disp_waddr), .we_a(disp_we), .wd_a(disp_wd), .q_a(snap_q),
        .addr_b(disp_raddr), .we_b(1'b0), .wd_b('0), .q_b(disp_q));

    always_ff @(posedge clk)
        if (rst)         map_writes <= '0;
        else if (map_we || mat_flip) map_writes <= map_writes + 8'd1;   // a table swap changes classes too

    snap u_snap (
        .clk, .rst,
        .core_idle(idle), .hold(snap_hold), .copying(snap_copying),
        .rd_addr(snap_raddr), .rd_q(snap_q),
        .step_count, .scene(8'(scene)), .map_writes,
        .tck, .tdi, .tdo(snap_tdo), .ir(snap_ir), .cdr(snap_cdr), .sdr(snap_sdr));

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
