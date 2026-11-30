// F2c test design: MLAB memory (docs/mlab.md, docs/flow.md 9). Four memories
// that Yosys maps to MISTRAL_MLAB, all on the 50 MHz clock:
//   ma  32 x 8,  asynchronous read, write enable from KEY[0]
//   mb  32 x 12, read through a register (a read register in the memory ALMs),
//                its own write enable (SW[1]) and a permuted write address
//   mc  16 x 4,  address bit 4 constant (folded to an unrouted pin)
//   md  32 x 24, two memory LABs, write data that depends on ma's read data
// Every word is written during the first 32 cycles (MLAB contents have no
// known power-up value in the RTL), and the LEDs show an accumulator of the
// read data from cycle 64 on.
module f2c_mlab (input FPGA_CLK1_50, input [3:0] SW, input [1:0] KEY, output [7:0] LED);
    wire clk = FPGA_CLK1_50;
    logic [15:0] lfsr = 16'h1;
    always_ff @(posedge clk) lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10] ^ SW[0]};
    logic [5:0] wa = 0;
    logic done = 0;
    always_ff @(posedge clk) begin
        wa <= wa + 6'd1;
        if (wa == 6'd63) done <= 1'b1;
    end
    wire we = !done | KEY[0];

    (* ramstyle = "MLAB" *) reg [7:0] ma [0:31];
    always @(posedge clk) if (we) ma[wa[4:0]] <= lfsr[7:0];
    wire [7:0] qa = ma[lfsr[12:8]];

    (* ramstyle = "MLAB" *) reg [11:0] mb [0:31];
    always @(posedge clk) if (!done | SW[1]) mb[wa[4:0] ^ 5'h0a] <= {lfsr[3:0], lfsr[15:8]};
    reg [11:0] qb = 0;
    always @(posedge clk) qb <= mb[{SW[3:2], lfsr[2:0]}];

    (* ramstyle = "MLAB" *) reg [3:0] mc [0:15];
    always @(posedge clk) if (we) mc[wa[3:0]] <= lfsr[11:8];
    wire [3:0] qc = mc[lfsr[6:3]];

    (* ramstyle = "MLAB" *) reg [23:0] md [0:31];
    always @(posedge clk) if (we) md[wa[4:0]] <= {lfsr, lfsr[7:0]} ^ (done ? {qa, qa, qa} : 24'd0);
    wire [23:0] qd = md[~lfsr[4:0]];

    logic [7:0] acc = 0;
    always_ff @(posedge clk)
        if (done) acc <= {acc[6:0], acc[7]} ^ qa ^ qb[7:0] ^ {qb[11:8], qc} ^ qd[7:0] ^ qd[15:8] ^ qd[23:16];
    assign LED = acc;
endmodule
