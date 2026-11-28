// Simulation top: FDTD core + video + host link + snapshot node, with a
// behavioural model of the HPS DDR ports (sim/ddr_model.sv), on one clock.
// Same wiring as the board top minus the PLL, HPS, I2C and pins. The
// testbench plays the Virtual JTAG hub: it drives tck/tdi/cdr/sdr directly,
// so frames go through the real shift register and clock-domain handoff.
// Steps are granted as a budget: the core runs passes of up to NENG steps
// until the budget is used up.
module sim_top (
    input  logic        clk,
    input  logic        rst,
    input  logic        budget_we,    // load budget_in (steps to run from now)
    input  logic [31:0] budget_in,
    output logic [31:0] budget,
    input  logic        disp_bright,
    input  logic        dump,         // write the field region to build/sim_fields.hex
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
    output logic [31:0] passes,
    output logic [31:0] stall_cycles,
    output logic [15:0] ddr_status,
    output logic        frame_start,
    output logic        de,
    output logic        hs,
    output logic        vs,
    output logic [23:0] rgb
);
    import fdtd_pkg::*;

    logic                         hf_valid;
    logic [host_pkg::FRAME_W-1:0] hf_frame;
    logic [SCENE_W-1:0]           scene;
    logic [19:0]                  amp;
    logic [31:0]                  step_gray;
    logic [9:0]                   nx, ny;
    logic                         clr_owed, map_we;
    logic [2:0]                   map_slot;
    logic [12:0]                  map_word;
    logic [255:0]                 map_wd;
    logic                         mat_we, mat_bank, mat_flip;
    logic [4:0]                   mat_waddr;
    logic [MAT_W-1:0]             mat_wd;
    logic                         srct_we, srct_bank;
    logic [8:0]                   srct_waddr;
    logic [255:0]                 srct_wd;
    logic [4:0]                   ctrl;
    logic [7:0]                   map_writes;
    logic                         pass_start;
    logic [5:0]                   pass_steps;

    always_ff @(posedge clk) step_gray <= step_count ^ (step_count >> 1);

    jtag_frame_rx u_host_rx (
        .tck, .tdi, .tdo, .active(1'b1), .cdr, .sdr,
        .status({ddr_status, 8'h0, 8'(N_SCENES), 3'b0, ctrl, 8'(scene), step_gray}),
        .clk, .frame_valid(hf_valid), .frame(hf_frame));

    host_regs u_host (
        .clk, .rst,
        .frame_valid(hf_valid), .frame(hf_frame),
        .next_scene(1'b0), .core_idle(idle),
        .scene, .amp, .nx, .ny, .clr_owed,
        .map_we, .map_slot, .map_word, .map_wd,
        .mat_we, .mat_waddr, .mat_wd, .mat_bank, .mat_flip,
        .srct_we, .srct_waddr, .srct_wd, .srct_bank, .ctrl);

    always_ff @(posedge clk)
        if (rst)             budget <= '0;
        else if (budget_we)  budget <= budget_in;
        else if (pass_start) budget <= budget - 32'(pass_steps);
    wire [5:0] steps_max = (budget >= 32'(NENG)) ? 6'(NENG) : 6'(budget);

    always_ff @(posedge clk)
        if (rst)                     map_writes <= '0;
        else if (map_we || mat_flip) map_writes <= map_writes + 8'd1;   // a table swap changes classes too

    // DDR
    logic [26:0]  rd_address, wr_address;
    logic [7:0]   rd_burstcount, wr_burstcount;
    logic         rd_read, rd_waitrequest, rd_readdatavalid, wr_write, wr_waitrequest;
    logic [255:0] rd_readdata, wr_writedata;
    logic [31:0]  wr_byteenable;
    ddr_model #(.ENABLE_AT(3000)) u_ddr (
        .clk, .rst,
        .rd_address, .rd_burstcount, .rd_read, .rd_waitrequest, .rd_readdata, .rd_readdatavalid,
        .wr_address, .wr_burstcount, .wr_write, .wr_waitrequest, .wr_writedata, .wr_byteenable);

    logic [1:0]   vbuf, sbuf, latest;
    logic [63:0]  latest_meta;
    logic         vid_req, vid_ack, vid_dv, snp_req, snp_ack, snp_dv;
    logic [26:0]  vid_addr, snp_addr;
    logic [4:0]   vid_len, snp_len;
    logic [255:0] rd_data;

    fdtd_core u_core (
        .clk, .rst,
        .clear_req(clr_owed), .steps_max, .disp_bright,
        .scene, .nx, .ny, .amp, .map_writes,
        .mat_we, .mat_waddr, .mat_wd, .mat_bank,
        .srct_we, .srct_waddr, .srct_wd, .srct_bank,
        .map_we, .map_slot, .map_word, .map_wd,
        .idle, .pass_start, .pass_steps, .step_count, .ddr_status, .passes, .stall_cycles,
        .vbuf, .sbuf, .latest, .latest_meta,
        .vid_req, .vid_addr, .vid_len, .vid_ack, .vid_dv,
        .snp_req, .snp_addr, .snp_len, .snp_ack, .snp_dv, .rd_data,
        .ddr_rd_address(rd_address), .ddr_rd_burstcount(rd_burstcount), .ddr_rd_read(rd_read),
        .ddr_rd_waitrequest(rd_waitrequest), .ddr_rd_readdata(rd_readdata),
        .ddr_rd_readdatavalid(rd_readdatavalid),
        .ddr_wr_address(wr_address), .ddr_wr_burstcount(wr_burstcount), .ddr_wr_write(wr_write),
        .ddr_wr_waitrequest(wr_waitrequest), .ddr_wr_writedata(wr_writedata),
        .ddr_wr_byteenable(wr_byteenable));

    snap u_snap (
        .clk, .rst, .latest, .latest_meta, .sbuf,
        .rd_req(snp_req), .rd_addr(snp_addr), .rd_len(snp_len), .rd_ack(snp_ack), .rd_dv(snp_dv), .rd_data,
        .tck, .tdi, .tdo(snap_tdo), .ir(snap_ir), .cdr(snap_cdr), .sdr(snap_sdr));

    video u_video (
        .clk, .rst, .latest, .latest_meta, .vbuf,
        .rd_req(vid_req), .rd_addr(vid_addr), .rd_len(vid_len), .rd_ack(vid_ack), .rd_dv(vid_dv), .rd_data,
        .frame_start, .de, .hs, .vs, .rgb);

    always @(posedge clk) begin
        if (dump)
            $writememh("build/sim_fields.hex", u_ddr.mem, 0, 32'(nx) * 32'(ny) / 4 - 1);
    end
endmodule
