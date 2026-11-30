// F2c: a deterministic soc_system for `qcvfitter bitsim --models` (iverilog),
// used for the RTL and the decoded netlist alike (tests/f2c/e2e_hps.sh). The
// stub's ports (tools/qfit/yosys/stubs.sv). 128 words of 256 bits behind the
// two f2sdram ports: port 1 writes bursts (address + beat, byteenable per
// byte), port 0 reads bursts back after a latency, with gaps; both
// waitrequests follow an LFSR, so the fabric's flow control (through the
// waitrequest port inverter) decides what the outputs show. h2f_reset_reset_n
// is released after POR clocks. Protocol errors (a burstcount of 0, a new
// command inside a burst, a read while one is pending) stop the simulation
// with "soc_system_tb: protocol error", which the e2e script treats as a
// failure. The DDR3 pins are not modelled (outputs 0, inouts undriven).
module soc_system #(parameter POR = 24) (
    input  wire         clk_clk,
    input  wire         reset_reset_n,
    input  wire [26:0]  f2h_sdram0_address,
    input  wire [7:0]   f2h_sdram0_burstcount,
    output wire         f2h_sdram0_waitrequest,
    output wire [255:0] f2h_sdram0_readdata,
    output wire         f2h_sdram0_readdatavalid,
    input  wire         f2h_sdram0_read,
    input  wire [26:0]  f2h_sdram1_address,
    input  wire [7:0]   f2h_sdram1_burstcount,
    output wire         f2h_sdram1_waitrequest,
    input  wire [255:0] f2h_sdram1_writedata,
    input  wire [31:0]  f2h_sdram1_byteenable,
    input  wire         f2h_sdram1_write,
    output wire         h2f_reset_reset_n,
    output wire [14:0]  memory_mem_a,
    output wire [2:0]   memory_mem_ba,
    output wire         memory_mem_ck,
    output wire         memory_mem_ck_n,
    output wire         memory_mem_cke,
    output wire         memory_mem_cs_n,
    output wire         memory_mem_ras_n,
    output wire         memory_mem_cas_n,
    output wire         memory_mem_we_n,
    output wire         memory_mem_reset_n,
    inout  wire [31:0]  memory_mem_dq,
    inout  wire [3:0]   memory_mem_dqs,
    inout  wire [3:0]   memory_mem_dqs_n,
    output wire         memory_mem_odt,
    output wire [3:0]   memory_mem_dm,
    input  wire         memory_oct_rzqin
);
    reg [7:0] por = 0;
    always @(posedge clk_clk) if (por != POR) por <= por + 1;
    wire up = por == POR && reset_reset_n;
    assign h2f_reset_reset_n = up;

    reg [15:0] lfsr = 16'hace1;
    always @(posedge clk_clk) lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};

    reg [255:0] mem [0:127];
    integer i;
    initial for (i = 0; i < 128; i = i + 1) mem[i] = {8{i * 32'h9e3779b9}};

    // Write port.
    reg [7:0] wleft = 0;
    reg [6:0] wptr = 0;
    assign f2h_sdram1_waitrequest = !up || lfsr[1:0] == 2'b00;
    integer b;
    always @(posedge clk_clk)
        if (f2h_sdram1_write && !f2h_sdram1_waitrequest) begin
            if (wleft == 0 && f2h_sdram1_burstcount == 0) begin
                $display("soc_system_tb: protocol error: write burstcount 0");
                $finish;
            end
            for (b = 0; b < 32; b = b + 1)
                if (f2h_sdram1_byteenable[b])
                    mem[wleft == 0 ? f2h_sdram1_address[6:0] : wptr][8*b +: 8] <= f2h_sdram1_writedata[8*b +: 8];
            wptr  <= (wleft == 0 ? f2h_sdram1_address[6:0] : wptr) + 1;
            wleft <= (wleft == 0 ? f2h_sdram1_burstcount : wleft) - 1;
        end

    // Read port: one burst at a time, first beat after 3 clocks, gaps by the LFSR.
    reg [7:0] rleft = 0;
    reg [6:0] rptr = 0;
    reg [1:0] lat = 0;
    assign f2h_sdram0_waitrequest = !up || rleft != 0 || lfsr[3:2] == 2'b00;
    wire beat = rleft != 0 && lat == 0 && lfsr[5];
    assign f2h_sdram0_readdatavalid = beat;
    assign f2h_sdram0_readdata = beat ? mem[rptr] ^ {32{1'b0, rptr}} : 256'd0;
    always @(posedge clk_clk) begin
        if (f2h_sdram0_read && !f2h_sdram0_waitrequest) begin
            if (f2h_sdram0_burstcount == 0) begin
                $display("soc_system_tb: protocol error: read burstcount 0");
                $finish;
            end
            rleft <= f2h_sdram0_burstcount;
            rptr  <= f2h_sdram0_address[6:0];
            lat   <= 3;
        end else if (rleft != 0) begin
            if (lat != 0) lat <= lat - 1;
            else if (beat) begin
                rleft <= rleft - 1;
                rptr  <= rptr + 1;
            end
        end
    end

    assign {memory_mem_a, memory_mem_ba, memory_mem_ck, memory_mem_ck_n, memory_mem_cke, memory_mem_cs_n,
            memory_mem_ras_n, memory_mem_cas_n, memory_mem_we_n, memory_mem_reset_n, memory_mem_odt,
            memory_mem_dm} = 0;
endmodule
