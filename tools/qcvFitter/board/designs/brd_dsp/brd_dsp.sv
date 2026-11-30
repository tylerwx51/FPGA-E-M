// BRD step 3, DSP blocks: signed 18x18 with operand and product registers
// in the block (two of them, which prepack may pair into one block), signed
// 18x18 with no register in the block (operands also feed logic, the product
// goes into logic), signed 27x27 with and without registers, an 18x18 whose
// operand goes through an inverter (DATA_INV), a signed 9x9. Operands from
// two LFSRs. One signature over all products. Window 2^10.
// Probe (80 bits): {16'hB008, nwin, nbad, sig}
module brd_dsp (input FPGA_CLK1_50, input [3:0] SW, input [1:0] KEY, output [7:0] LED);
    wire clk = FPGA_CLK1_50;
    logic start, fold;
    logic [31:0] res, sig;
    logic [15:0] nwin, nbad;
    brd_window #(.WB(10), .NS(1)) u_win (.clk, .sig, .start, .fold, .res, .nwin, .nbad);
    logic [31:0] x, y;
    brd_lfsr #(.SEED(32'hACE12468), .TAPS(32'h80200003)) u_x (.clk, .start, .q(x));
    brd_lfsr #(.SEED(32'h13579BDF), .TAPS(32'h800000AF)) u_y (.clk, .start, .q(y));

    // registered in the block: operand registers fed only by the LFSRs, product register
    logic signed [17:0] a1, b1, a2, b2;
    logic signed [35:0] p1, p2;
    always_ff @(posedge clk) begin
        a1 <= x[17:0]; b1 <= y[17:0]; a2 <= x[31:14]; b2 <= y[31:14];
        p1 <= a1 * b1; p2 <= a2 * b2;
    end
    // no registers in the block: operands also used in logic, product into logic
    logic signed [17:0] a3, b3;
    always_ff @(posedge clk) begin a3 <= {x[8:0], y[8:0]}; b3 <= {y[26:18], x[26:18]}; end
    wire signed [35:0] m3 = a3 * b3;
    logic [35:0] p3;
    always_ff @(posedge clk) p3 <= m3 ^ {a3, b3};
    // 27x27, registered and not
    logic signed [26:0] a4, b4, a5, b5;
    logic signed [53:0] p4, p5;
    always_ff @(posedge clk) begin
        a4 <= {x[26:0]}; b4 <= {y[26:0]};
        p4 <= a4 * b4;
        a5 <= {y[13:0], x[31:19]}; b5 <= {x[13:0], y[31:19]};
    end
    wire signed [53:0] m5 = a5 * b5;
    logic [53:0] p5r;
    always_ff @(posedge clk) p5r <= m5 ^ {a5, b5};
    // operand through an inverter (also used in logic, so the NOT stays at the block input)
    logic signed [17:0] a6, b6;
    always_ff @(posedge clk) begin a6 <= {x[3:0], y[31:18]}; b6 <= {y[3:0], x[31:18]}; end
    wire signed [17:0] na6 = ~a6;
    wire signed [35:0] m6 = na6 * b6;
    logic [35:0] p6;
    always_ff @(posedge clk) p6 <= m6 ^ {a6, 18'd0};
    // signed 9x9
    logic signed [8:0] a7, b7;
    logic signed [17:0] p7;
    always_ff @(posedge clk) begin a7 <= x[30:22]; b7 <= y[30:22]; p7 <= a7 * b7; end

    wire [63:0] f1 = {p1, 28'd0} ^ {28'd0, p2};
    wire [63:0] f2 = {p3, 28'd0} ^ {10'd0, p4};
    wire [63:0] f3 = {10'd0, p5r} ^ {p6, 10'd0, p7};
    wire [31:0] g1 = f1[31:0] ^ f1[63:32], g2 = f2[31:0] ^ f2[63:32], g3 = f3[31:0] ^ f3[63:32];
    brd_misr u_m (.clk, .clr(start), .en(fold), .d(g1 ^ {g2[15:0], g2[31:16]} ^ g3), .q(sig));
    assign LED = sig[7:0] ^ sig[15:8] ^ sig[23:16] ^ sig[31:24];
    altsource_probe #(.sld_auto_instance_index("YES"), .sld_instance_index(0), .instance_id("BRD"),
        .probe_width(80), .source_width(1), .source_initial_value("0"), .enable_metastability("NO")) u_status (
        .probe({16'hB008, nwin, nbad, res}), .source());
endmodule
