// LED counter: the first board candidate. LED[7:4] blink visibly (bits 25..22
// of a 50 MHz counter), LED[3:0] show bits 3..0 so a short simulation sees them change.
module counter_leds(input FPGA_CLK1_50, output [7:0] LED);
  reg [25:0] cnt = 26'd0;
  always @(posedge FPGA_CLK1_50) cnt <= cnt + 26'd1;
  assign LED = {cnt[25:22], cnt[3:0]};
endmodule
