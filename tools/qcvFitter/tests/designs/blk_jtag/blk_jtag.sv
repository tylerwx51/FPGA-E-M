// F2a block test: the JTAG hub and a source/probe node, as hw/fdtd2d's
// status probe ("STAT"): the probe reads a 50 MHz counter, a constant and
// the source value, which also selects the counter's step; the LEDs show
// the counter. qcvFitter's synthesis adds the SLD hub and the hard JTAG
// block (TCK is a clock of the hub and the node).
module blk_jtag (input FPGA_CLK1_50, input [3:0] SW, input [1:0] KEY, output [7:0] LED);
    wire clk = FPGA_CLK1_50;
    logic [31:0] cnt = 0;
    logic [3:0] src;
    always_ff @(posedge clk) cnt <= cnt + {28'd0, src} + 32'd1;
    assign LED = cnt[31:24] ^ {4'd0, SW};
    altsource_probe #(.sld_auto_instance_index("YES"), .sld_instance_index(0), .instance_id("STAT"),
        .probe_width(80), .source_width(4), .source_initial_value("0"), .enable_metastability("NO")) u_status (
        .probe({16'hF2A0, src, 28'h1234567, cnt}), .source(src));
endmodule
