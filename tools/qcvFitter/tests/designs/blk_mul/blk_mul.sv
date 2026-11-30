// F2a block test: DSP. Two signed 18 x 18 multiplies with input and output
// registers (one DSP block, two slots), an unsigned 9 x 9 one, and a product
// that feeds an accumulator in logic; folded onto the LEDs.
module blk_mul (input FPGA_CLK1_50, input [3:0] SW, input [1:0] KEY, output [7:0] LED);
    wire clk = FPGA_CLK1_50;
    logic [35:0] lfsr = 36'h1;
    always_ff @(posedge clk) lfsr <= {lfsr[34:0], lfsr[35] ^ lfsr[24] ^ SW[0]};
    logic signed [17:0] a = 0, b = 0, c = 0, d = 0;
    logic [8:0] e = 0, f = 0;
    always_ff @(posedge clk) begin
        a <= lfsr[17:0];
        b <= lfsr[35:18] ^ {14'd0, SW};
        if (KEY[0]) c <= lfsr[26:9];
        d <= {lfsr[8:0], lfsr[35:27]};
        e <= lfsr[8:0];
        f <= lfsr[20:12];
    end
    logic signed [35:0] p0 = 0, p1 = 0;
    logic [17:0] p2 = 0;
    always_ff @(posedge clk) begin
        p0 <= a * b;
        p1 <= c * d;
        p2 <= e * f;
    end
    logic [23:0] acc = 0;
    always_ff @(posedge clk) acc <= acc + p0[35:12];
    logic [7:0] led = 0;
    always_ff @(posedge clk)
        led <= p0[7:0] ^ p0[35:28] ^ p1[15:8] ^ p1[31:24] ^ p2[7:0] ^ p2[17:10] ^ acc[23:16];
    assign LED = led;
endmodule
