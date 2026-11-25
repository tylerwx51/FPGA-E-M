// DE10-Nano top: 256x256 2D FDTD shown live over HDMI at 720p.
//
//   KEY0     restart the simulation (clear all fields)
//   KEY1     next scene (double slit / 8-slit grating), restarts
//   SW1:0    steps per video frame: 1, 4, 32, unlimited (~71k steps/s)
//            (JTAG source bit 0 = 1 also forces unlimited: make turbo)
//   SW2      pause
//   SW3      display gain x4 (shows the weak diffracted waves more clearly)
//   LED0     heartbeat (toggles every 16 steps)
//   LED1     ADV7513 configured (every I2C byte ACKed)
//   LED2     monitor connected (ADV7513 hot-plug detect)
//   LED3     pixel PLL locked
//
// The host can upload scenes and set parameters over JTAG while the
// simulation runs (rtl/host_if.sv, tools/fdtd2d-server), and read the field
// back for a live view (rtl/snap.sv).
module fdtd2d_top (
    input  logic        FPGA_CLK1_50,
    input  logic [1:0]  KEY,
    input  logic [3:0]  SW,
    output logic [7:0]  LED,

    output logic        HDMI_TX_CLK,
    output logic [23:0] HDMI_TX_D,
    output logic        HDMI_TX_DE,
    output logic        HDMI_TX_HS,
    output logic        HDMI_TX_VS,
    input  logic        HDMI_TX_INT,
    inout  wire         HDMI_I2C_SCL,
    inout  wire         HDMI_I2C_SDA
);
    // ------------------------------------------------------------------
    // Clocks and resets
    // ------------------------------------------------------------------
    logic pclk, pclk_out, locked;

`ifndef VERILATOR
    altera_pll #(
        .fractional_vco_multiplier("true"),
        .reference_clock_frequency("50.0 MHz"),
        .operation_mode("direct"),
        .number_of_clocks(2),
        .output_clock_frequency0("74.250000 MHz"),
        .phase_shift0("0 ps"),
        .duty_cycle0(50),
        .output_clock_frequency1("74.250000 MHz"),
        .phase_shift1("6734 ps"),          // 180 degrees: ADV7513 samples mid-bit
        .duty_cycle1(50),
        .pll_type("General"),
        .pll_subtype("General")
    ) u_pll (
        .refclk(FPGA_CLK1_50),
        .rst(1'b0),
        .outclk({pclk_out, pclk}),
        .locked(locked),
        .fboutclk(),
        .fbclk(1'b0)
    );
`else
    assign pclk = FPGA_CLK1_50;
    assign pclk_out = ~FPGA_CLK1_50;
    assign locked = 1'b1;
`endif

    assign HDMI_TX_CLK = pclk_out;

    // pixel-domain reset, released 2 clocks after PLL lock
    logic [1:0] prst_sr;
    always_ff @(posedge pclk or negedge locked)
        if (!locked) prst_sr <= '1;
        else         prst_sr <= {prst_sr[0], 1'b0};
    wire prst = prst_sr[1];

    // 50 MHz-domain reset for the I2C block (power-on only)
    /* verilator lint_off PROCASSINIT */
    logic [3:0] crst_cnt = '0;          // power-on value, no reset needed
    /* verilator lint_on PROCASSINIT */
    always_ff @(posedge FPGA_CLK1_50)
        if (crst_cnt != 4'hF) crst_cnt <= crst_cnt + 4'd1;
    wire crst = (crst_cnt != 4'hF);

    // ------------------------------------------------------------------
    // Inputs (synchronised to the pixel clock)
    // ------------------------------------------------------------------
    logic [1:0] key_s0, key_s1;
    logic [3:0] sw_s0, sw_s1;
    always_ff @(posedge pclk) begin
        key_s0 <= KEY;  key_s1 <= key_s0;
        sw_s0  <= SW;   sw_s1  <= sw_s0;
    end
    logic       turbo_src, turbo_s0, turbo_s1;   // JTAG source bit, async
    always_ff @(posedge pclk) begin
        turbo_s0 <= turbo_src;
        turbo_s1 <= turbo_s0;
    end
    // KEY1: next scene. Act on the press, then ignore the key for ~28 ms (bounce).
    logic        key1_prev, next_scene;
    logic [20:0] key1_lock;
    logic        core_idle;
    always_ff @(posedge pclk) begin
        key1_prev  <= key_s1[1];
        next_scene <= 1'b0;
        if (prst) begin
            key1_lock <= '0;
        end else begin
            if (key1_lock != 0) key1_lock <= key1_lock - 21'd1;
            if (key1_prev && !key_s1[1] && key1_lock == 0) begin
                next_scene <= 1'b1;
                key1_lock  <= '1;
            end
        end
    end

    // ------------------------------------------------------------------
    // Host link over JTAG: scene uploads and parameters (rtl/host_if.sv)
    // ------------------------------------------------------------------
    logic                         hf_valid;
    logic [host_pkg::FRAME_W-1:0] hf_frame;
    logic [fdtd_pkg::SCENE_W-1:0] scene;
    logic [19:0]                  amp;
    logic [31:0]                  phase_inc, phase_row, step_count, step_gray;
    logic                         clr_owed, map_we;
    logic [fdtd_pkg::SCENE_W+9:0] map_waddr;
    logic [fdtd_pkg::LANES*4-1:0] map_wd;
    logic                         mat_we, mat_bank, mat_flip;
    logic [4:0]                   mat_waddr;
    logic [fdtd_pkg::MAT_W-1:0]   mat_wd;
    logic [4:0]                   ctrl;
    logic                         snap_hold;    // rtl/snap.sv: no new step or clear

    always_ff @(posedge pclk) step_gray <= step_count ^ (step_count >> 1);
    wire [63:0] host_status = {8'h0, 8'(fdtd_pkg::N_SCENES), 3'b0, ctrl, 8'(scene), step_gray};

`ifndef VERILATOR
    logic       vj_tck, vj_tdi, vj_tdo, vj_cdr, vj_sdr;
    logic [0:0] vj_ir;
    sld_virtual_jtag #(
        .sld_auto_instance_index("YES"),
        .sld_instance_index(0),
        .sld_ir_width(1)
    ) u_vjtag (
        .tck(vj_tck), .tdi(vj_tdi), .tdo(vj_tdo),
        .ir_in(vj_ir), .ir_out(1'b0),
        .virtual_state_cdr(vj_cdr), .virtual_state_sdr(vj_sdr)
    );
    jtag_frame_rx u_host_rx (
        .tck(vj_tck), .tdi(vj_tdi), .tdo(vj_tdo),
        .active(vj_ir[0]), .cdr(vj_cdr), .sdr(vj_sdr),
        .status(host_status),
        .clk(pclk), .frame_valid(hf_valid), .frame(hf_frame));
`else
    assign hf_valid = 1'b0;
    assign hf_frame = '0;
`endif

    host_regs u_host (
        .clk(pclk), .rst(prst),
        .frame_valid(hf_valid), .frame(hf_frame),
        .next_scene, .core_idle(core_idle && !snap_hold),
        .scene, .amp, .phase_inc, .phase_row, .clr_owed,
        .map_we, .map_waddr, .map_wd,
        .mat_we, .mat_waddr, .mat_wd, .mat_bank, .mat_flip, .ctrl);

    // CTRL[0] hands SW3:0 over to the host
    wire [3:0] sw_eff = ctrl[0] ? {ctrl[4], ctrl[3], ctrl[2:1]} : sw_s1;
    wire clear_req = (!key_s1[0] || clr_owed) && !snap_hold;
    wire unlimited = turbo_s1 || (sw_eff[1:0] == 2'b11);
    wire paused    = sw_eff[2];
    wire bright    = sw_eff[3];

    // ------------------------------------------------------------------
    // FDTD core, display buffer, video
    // ------------------------------------------------------------------
    logic        step_ack, frame_start;
    logic        disp_we;
    logic [9:0]  disp_waddr, disp_raddr;
    logic [fdtd_pkg::LANES*10-1:0] disp_wd, disp_q;

    // Steps allowed in the current video frame (refilled at each vertical blank)
    logic [5:0] budget;
    always_ff @(posedge pclk) begin
        if (prst)              budget <= '0;
        else if (frame_start)  budget <= paused ? 6'd0 : (sw_eff[1:0] == 2'b00) ? 6'd1 :
                                                     (sw_eff[1:0] == 2'b01) ? 6'd4 : 6'd32;
        else if (step_ack && !unlimited) budget <= budget - 6'd1;
    end
    wire step_req = !paused && (unlimited || budget != 0) && !snap_hold;

    fdtd_core u_core (
        .clk(pclk), .rst(prst),
        .clear_req, .step_req, .disp_bright(bright), .scene, .amp, .phase_inc, .phase_row,
        .map_we, .map_waddr, .map_wd,
        .mat_we, .mat_waddr, .mat_wd, .mat_bank,
        .step_ack, .idle(core_idle), .step_count,
        .disp_we, .disp_addr(disp_waddr), .disp_data(disp_wd));

    // Port A: core writes; while the core is held idle, snapshot copies
    // read through it. Port B: video.
    logic                          snap_copying;
    logic [9:0]                    snap_raddr;
    logic [fdtd_pkg::LANES*10-1:0] snap_q;
    ram_tdp #(.W(fdtd_pkg::LANES*10), .AW(10)) u_disp (
        .clk(pclk),
        .addr_a(snap_copying ? snap_raddr : disp_waddr), .we_a(disp_we), .wd_a(disp_wd), .q_a(snap_q),
        .addr_b(disp_raddr), .we_b(1'b0), .wd_b('0), .q_b(disp_q));

    // ------------------------------------------------------------------
    // Live view: field snapshots read back over JTAG (rtl/snap.sv)
    // ------------------------------------------------------------------
    logic [7:0] map_writes;
    always_ff @(posedge pclk)
        if (prst)        map_writes <= '0;
        else if (map_we || mat_flip) map_writes <= map_writes + 8'd1;   // a table swap changes classes too

    logic       sj_tck, sj_tdi, sj_tdo, sj_cdr, sj_sdr;
    logic [1:0] sj_ir;
`ifndef VERILATOR
    sld_virtual_jtag #(
        .sld_auto_instance_index("YES"),
        .sld_instance_index(0),
        .sld_ir_width(2)
    ) u_snap_vjtag (
        .tck(sj_tck), .tdi(sj_tdi), .tdo(sj_tdo),
        .ir_in(sj_ir), .ir_out(2'b0),
        .virtual_state_cdr(sj_cdr), .virtual_state_sdr(sj_sdr)
    );
`else
    assign {sj_tck, sj_tdi, sj_cdr, sj_sdr, sj_ir} = '0;
`endif

    snap u_snap (
        .clk(pclk), .rst(prst),
        .core_idle, .hold(snap_hold), .copying(snap_copying),
        .rd_addr(snap_raddr), .rd_q(snap_q),
        .step_count, .scene(8'(scene)), .map_writes,
        .tck(sj_tck), .tdi(sj_tdi), .tdo(sj_tdo), .ir(sj_ir), .cdr(sj_cdr), .sdr(sj_sdr));

    logic        v_de, v_hs, v_vs;
    logic [23:0] v_rgb;
    video u_video (
        .clk(pclk), .rst(prst),
        .buf_addr(disp_raddr), .buf_q(disp_q),
        .frame_start, .de(v_de), .hs(v_hs), .vs(v_vs), .rgb(v_rgb));

    // Output registers (packed into the I/O cells: FAST_OUTPUT_REGISTER in the .qsf)
    always_ff @(posedge pclk) begin
        HDMI_TX_DE <= v_de;
        HDMI_TX_HS <= v_hs;
        HDMI_TX_VS <= v_vs;
        HDMI_TX_D  <= v_rgb;
    end

    // ------------------------------------------------------------------
    // ADV7513 configuration (50 MHz domain)
    // ------------------------------------------------------------------
    logic scl_lo, sda_lo, init_ok;
    logic [7:0] nack_count, init_count, status_reg, vic_reg, pll_reg;
    logic [1:0] scl_s, sda_s, int_s;
    always_ff @(posedge FPGA_CLK1_50) begin
        scl_s <= {scl_s[0], HDMI_I2C_SCL};
        sda_s <= {sda_s[0], HDMI_I2C_SDA};
        int_s <= {int_s[0], HDMI_TX_INT};
    end
    assign HDMI_I2C_SCL = scl_lo ? 1'b0 : 1'bz;
    assign HDMI_I2C_SDA = sda_lo ? 1'b0 : 1'bz;

    adv7513_init u_hdmi_cfg (
        .clk(FPGA_CLK1_50), .rst(crst),
        .tx_int_n(int_s[1]), .scl_in(scl_s[1]), .sda_in(sda_s[1]),
        .scl_lo, .sda_lo,
        .init_ok, .nack_count, .init_count, .status_reg, .vic_reg, .pll_reg);

    // ------------------------------------------------------------------
    // Status: LEDs and a JTAG-readable probe (make status)
    // ------------------------------------------------------------------
    assign LED = {step_count[11:8], locked, status_reg[6], init_ok, step_count[4]};

`ifndef VERILATOR
    altsource_probe #(
        .sld_auto_instance_index("YES"),
        .sld_instance_index(0),
        .instance_id("STAT"),
        .probe_width(80),
        .source_width(1),
        .source_initial_value("0"),
        .enable_metastability("NO")
    ) u_status (
        .probe({status_reg, nack_count, init_count, vic_reg, pll_reg,
                7'(scene), init_ok,
                step_count}),
        .source(turbo_src)
    );
`else
    assign turbo_src = 1'b0;
`endif
endmodule
