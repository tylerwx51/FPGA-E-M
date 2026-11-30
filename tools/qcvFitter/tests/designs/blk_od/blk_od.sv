// F2a block test: open-drain pads, written as hw/fdtd2d writes its I2C pins
// (`assign pin = lo ? 1'b0 : 1'bz`, the pin read back through a synchroniser).
// SDA follows a pattern; SCL pulls low while KEY[0] is pressed. The pins read
// back (with the board's pull-ups) are shown on the LEDs.
module blk_od (input FPGA_CLK1_50, input [3:0] SW, input [1:0] KEY, output [7:0] LED,
               inout wire HDMI_I2C_SCL, inout wire HDMI_I2C_SDA);
    wire clk = FPGA_CLK1_50;
    logic [7:0] cnt = 0;
    logic scl_lo = 0, sda_lo = 0;
    always_ff @(posedge clk) begin
        cnt <= cnt + 8'd1;
        sda_lo <= cnt[2] ^ SW[1];
        scl_lo <= KEY[0];
    end
    assign HDMI_I2C_SCL = scl_lo ? 1'b0 : 1'bz;
    assign HDMI_I2C_SDA = sda_lo ? 1'b0 : 1'bz;
    logic [1:0] scl_s = 0, sda_s = 0;
    logic [5:0] seen = 0;
    always_ff @(posedge clk) begin
        scl_s <= {scl_s[0], HDMI_I2C_SCL};
        sda_s <= {sda_s[0], HDMI_I2C_SDA};
        seen <= {seen[4:0], sda_s[1]};
    end
    assign LED = {scl_s[1], sda_s[1], seen};
endmodule
