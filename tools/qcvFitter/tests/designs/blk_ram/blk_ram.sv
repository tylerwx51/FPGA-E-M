// F2a block test: M10K. A 512 x 20 simple-dual-port RAM (write enable from
// KEY[0]), a 256 x 40 RAM written every cycle, and a 1024 x 10 ROM with
// contents, all on the 50 MHz clock; the read data are folded onto the LEDs.
// Only the Yosys M10K configurations (no output register), as in 8703173.
module blk_ram (input FPGA_CLK1_50, input [3:0] SW, input [1:0] KEY, output [7:0] LED);
    wire clk = FPGA_CLK1_50;
    logic [19:0] lfsr = 20'h1;
    always_ff @(posedge clk) lfsr <= {lfsr[18:0], lfsr[19] ^ lfsr[16] ^ SW[0]};

    // 512 x 20, write enable from a key, read address walks with a stride.
    logic [19:0] m0 [0:511];
    initial for (int i = 0; i < 512; i++) m0[i] = 20'(i * 7);
    logic [8:0] wa = 0, ra = 0;
    logic [19:0] q0 = 0;
    always_ff @(posedge clk) begin
        wa <= wa + 9'd1;
        ra <= ra + {6'd0, SW[3:1]} + 9'd5;
        if (KEY[0]) m0[wa] <= lfsr;
        q0 <= m0[ra];
    end

    // 256 x 40, written every cycle, read one behind.
    logic [39:0] m1 [0:255];
    initial for (int i = 0; i < 256; i++) m1[i] = 40'(i) << 3;
    logic [7:0] wb = 0;
    logic [39:0] q1 = 0;
    always_ff @(posedge clk) begin
        wb <= wb + 8'd1;
        m1[wb] <= {lfsr, ~lfsr};
        q1 <= m1[wb - 8'd3];
    end

    // 1024 x 10 ROM.
    logic [9:0] rom [0:1023];
    initial for (int i = 0; i < 1024; i++) rom[i] = 10'((i * 37) ^ (i >> 3));
    logic [9:0] q2 = 0;
    always_ff @(posedge clk) q2 <= rom[{lfsr[9:1], KEY[1]}];

    // The M10K read latches' power-up value is not known (docs/m10k.md 7):
    // the LEDs take read data only from the third cycle on.
    logic [1:0] warm = 0;
    always_ff @(posedge clk) if (warm != 2'd3) warm <= warm + 2'd1;
    logic [7:0] led = 0;
    always_ff @(posedge clk)
        if (warm == 2'd3) led <= q0[7:0] ^ q0[15:8] ^ {q0[19:16], 4'd0} ^ q1[7:0] ^ q1[23:16] ^ q1[39:32] ^ q2[7:0] ^ {q2[9:8], 6'd0};
    assign LED = led;
endmodule
