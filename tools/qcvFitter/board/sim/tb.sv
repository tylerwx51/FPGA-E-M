// Testbench for board/rtlsim.sh: the board's clocks, KEY released, SW = 0,
// I2C lines pulled up; prints every source/probe's value after +cycles=N
// cycles of FPGA_CLK1_50 (as "probe <instance path> <hex>").
`timescale 1ps/1ps
module tb;
    reg FPGA_CLK1_50 = 0, FPGA_CLK2_50 = 0;
    reg [3:0] SW = 4'd0;
    reg [1:0] KEY = 2'b11;
    wire [7:0] LED;
    tri1 HDMI_I2C_SCL, HDMI_I2C_SDA;
    wire HDMI_TX_CLK, HDMI_TX_DE, HDMI_TX_HS, HDMI_TX_VS;
    wire [23:0] HDMI_TX_D;
    reg HDMI_TX_INT = 1;
    always #10000 FPGA_CLK1_50 = ~FPGA_CLK1_50;
    always #10003 FPGA_CLK2_50 = ~FPGA_CLK2_50;   // a second, slightly slower 50 MHz
    `TOP dut(.*);
    integer cycles;
    initial begin
        if (!$value$plusargs("cycles=%d", cycles)) cycles = 4096;
        repeat (cycles) @(posedge FPGA_CLK1_50);
        #1000;
        `PRINT
        $finish;
    end
endmodule
