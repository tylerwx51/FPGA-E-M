// A1 test design (docs/area.md): one instance of every absorption the A1
// synthesis passes make (synth/qcv_area.cc), folded onto the LEDs.
//   - dl: 64 x 20 delay line advancing on ce (write, read and the second read
//     register all on ce, as fdtd2d's dline) -> QCV_M10K OUTREG with CE
//   - fm: 256 x 40 RAM read every cycle, then one more register (fifo_sa's r2)
//     -> QCV_M10K OUTREG without CE
//   - sv: a saturating register (sync set) written into dl -> true polarity
//   - k, a: multiplier operands with a sync clear (active ? x : 0) and a
//     saturation (sync set) -> plain registers, absorbed into the DSP block
//   - c8: (x - (f ? 0 : y)) - (z - (g ? 0 : w)) -> binary adders with the
//     operand muxes folded into the adders' LUTs
// Registers without an initial value power up as X in the RTL; the outputs are
// held at 0 until every RAM word and pipeline register has been written, and
// the signature starts from 0 then, so bitsim compares defined values only.
module a1_area (input FPGA_CLK1_50, input [3:0] SW, input [1:0] KEY, output [7:0] LED);
    wire clk = FPGA_CLK1_50;
    logic [35:0] lfsr = 36'h1;
    always_ff @(posedge clk) lfsr <= {lfsr[34:0], lfsr[35] ^ lfsr[24] ^ SW[0]};
    logic [11:0] cyc = 0;
    always_ff @(posedge clk) if (cyc != 12'hfff) cyc <= cyc + 1'b1;
    localparam int WARM = 700;
    wire fill = cyc < 12'd300;
    wire ce = lfsr[3] | SW[1] | fill;
    wire active = SW[2] | lfsr[30];

    // saturating register (sync set to 0x7ffff / 0x80000) feeding RAM write data
    logic signed [19:0] sv;
    wire signed [20:0] sx = 21'(signed'(lfsr[20:0])) + 21'(signed'({KEY, SW}));
    always_ff @(posedge clk)
        if (ce) sv <= sx > 21'sd400000 ? 20'sh7ffff : sx < -21'sd400000 ? 20'sh80000 : 20'(sx);

    // delay line: 64 x 20 on ce
    (* ramstyle = "M10K" *) logic [19:0] dl [0:63];
    logic [5:0] wa = 0;
    logic [19:0] dr, dq;
    always_ff @(posedge clk)
        if (ce) begin
            dl[wa] <= sv;
            wa <= wa + 1'b1;
            dr <= dl[wa - 6'd5];
            dq <= dr;
        end

    // 256 x 40, read every cycle, registered once more
    (* ramstyle = "M10K" *) logic [39:0] fm [0:255];
    logic [7:0] fw = 0, fr = 0;
    logic [39:0] f1, f2;
    always_ff @(posedge clk) begin
        if (fill | lfsr[5]) begin
            fm[fw] <= {lfsr[35:0], SW};
            fw <= fw + 1'b1;
        end
        fr <= fr + 1'b1;
        f1 <= fm[fr];
        f2 <= f1;
    end

    // multiplier with cleared and saturated operand registers, product register
    logic signed [17:0] k, a;
    logic signed [35:0] p;
    wire signed [21:0] ax = 22'(signed'(dq)) + 22'(signed'(f2[19:0])) + 22'(signed'(f2[19:0]));
    always_ff @(posedge clk)
        if (ce) begin
            k <= active ? 18'(lfsr[17:0]) ^ 18'({SW, KEY}) : 18'sd0;
            a <= ax > 22'sd131071 ? 18'sh1ffff : ax < -22'sd131072 ? 18'sh20000 : 18'(ax);
            p <= k * a;
        end

    // four-operand difference with operand muxes, cleared by active
    logic signed [21:0] c8;
    wire signed [19:0] y0 = lfsr[31] ? 20'sd0 : 20'(p[35:16]);
    wire signed [19:0] w0 = lfsr[32] ? 20'sd0 : 20'(dq);
    always_ff @(posedge clk)
        if (ce) c8 <= active ? (22'(signed'(sv)) - 22'(y0)) - (22'(signed'(f2[39:20])) - 22'(w0)) : 22'sd0;

    // signature
    logic [31:0] sig;
    always_ff @(posedge clk)
        if (cyc == 12'(WARM)) sig <= 32'd0;
        else sig <= {sig[30:0], sig[31] ^ sig[21] ^ sig[1] ^ sig[0]} ^ {c8[21:0], 10'd0} ^ p[31:0] ^ f2[31:0] ^ {12'd0, dq};
    logic [7:0] led = 0;
    always_ff @(posedge clk) led <= cyc > 12'(WARM) ? sig[7:0] ^ sig[15:8] ^ sig[23:16] ^ sig[31:24] : 8'd0;
    assign LED = led;
endmodule
