// BRD step 3, pads: the open-drain I2C pins (written as fdtd2d writes them,
// `pin = lo ? 0 : 'z`, read back through synchronisers) reading registers of
// the ADV7513 HDMI transmitter (7-bit address 0x39) without writing any:
// 0xF5 and 0xF6 (chip ID), 0x00 (revision), 0x42 (hot-plug status), one after
// the other, about 100 kHz, forever. Also: KEY, SW and HDMI_TX_INT read as
// inputs, and LED[7:0] driven through the pads' output registers
// (FAST_OUTPUT_REGISTER, as fdtd2d's HDMI pins; not readable back).
// Probe (88 bits): {16'hB009, ntrans[15:0], nack[7:0], rF5, rF6, r00, r42, 4'b0, HDMI_TX_INT, KEY[1:0], SW[3:0], 5'd0}
module brd_pads (input FPGA_CLK1_50, input [3:0] SW, input [1:0] KEY, input HDMI_TX_INT, output [7:0] LED,
                 inout wire HDMI_I2C_SCL, inout wire HDMI_I2C_SDA);
    wire clk = FPGA_CLK1_50;
    logic scl_lo = 0, sda_lo = 0;
    assign HDMI_I2C_SCL = scl_lo ? 1'b0 : 1'bz;
    assign HDMI_I2C_SDA = sda_lo ? 1'b0 : 1'bz;
    logic [1:0] scl_s = 2'b11, sda_s = 2'b11;
    always_ff @(posedge clk) begin scl_s <= {scl_s[0], HDMI_I2C_SCL}; sda_s <= {sda_s[0], HDMI_I2C_SDA}; end
    wire scl_in = scl_s[1], sda_in = sda_s[1];

    // quarter-bit tick: 50 MHz / 125 = 400 kHz -> 100 kHz SCL
    logic [6:0] div = 0;
    wire tick = (div == 7'd124);
    always_ff @(posedge clk) div <= tick ? 7'd0 : div + 1'b1;

    // one register read: S 0x72 A reg A Sr 0x73 A data N P, as a list of steps
    localparam int OP_S = 0, OP_W = 1, OP_R = 2, OP_P = 3, OP_GAP = 4;
    logic [2:0] step = 0;     // 0 S, 1 W addr, 2 W reg, 3 Sr, 4 W addr|1, 5 R, 6 P, 7 gap
    logic [1:0] q = 0;        // quarter
    logic [3:0] bitn = 0;     // 0..7 data, 8 ack
    logic [7:0] sh = 0, regno = 8'hF5;
    logic [1:0] ri = 0;
    logic [7:0] rF5 = 0, rF6 = 0, r00 = 0, r42 = 0, nack = 0;
    logic [15:0] ntrans = 0, gap = 0;
    wire [7:0] wbyte = step == 3'd1 ? 8'h72 : step == 3'd2 ? regno : 8'h73;
    always_ff @(posedge clk) begin
        // SCL is released in quarter 1; quarter 2 waits until it reads high
        // (a slave stretching the clock, and the synchroniser's delay)
        if (tick && !(q == 2'd2 && !scl_lo && !scl_in)) begin
            q <= q + 1'b1;
            case (step)
                3'd0, 3'd3: case (q)                            // (repeated) start
                    2'd0: begin sda_lo <= 1'b0; end
                    2'd1: begin scl_lo <= 1'b0; end
                    2'd2: begin sda_lo <= 1'b1; end
                    2'd3: begin scl_lo <= 1'b1; step <= step + 1'b1; bitn <= 0; sh <= 0; end
                endcase
                3'd1, 3'd2, 3'd4: case (q)                      // write a byte, read the ack
                    2'd0: sda_lo <= bitn == 4'd8 ? 1'b0 : !wbyte[3'd7 - bitn[2:0]];
                    2'd1: scl_lo <= 1'b0;
                    2'd2: if (bitn == 4'd8 && sda_in && nack != 8'hFF) nack <= nack + 1'b1;
                    2'd3: begin
                        scl_lo <= 1'b1;
                        if (bitn == 4'd8) begin bitn <= 0; step <= step + 1'b1; end else bitn <= bitn + 1'b1;
                    end
                endcase
                3'd5: case (q)                                  // read a byte, then NACK
                    2'd0: sda_lo <= 1'b0;
                    2'd1: scl_lo <= 1'b0;
                    2'd2: if (bitn != 4'd8) sh <= {sh[6:0], sda_in};
                    2'd3: begin
                        scl_lo <= 1'b1;
                        if (bitn == 4'd8) begin bitn <= 0; step <= step + 1'b1; end else bitn <= bitn + 1'b1;
                    end
                endcase
                3'd6: case (q)                                  // stop
                    2'd0: sda_lo <= 1'b1;
                    2'd1: scl_lo <= 1'b0;
                    2'd2: sda_lo <= 1'b0;
                    2'd3: begin
                        case (ri) 2'd0: rF5 <= sh; 2'd1: rF6 <= sh; 2'd2: r00 <= sh; 2'd3: r42 <= sh; endcase
                        ri <= ri + 1'b1;
                        regno <= ri == 2'd0 ? 8'hF6 : ri == 2'd1 ? 8'h00 : ri == 2'd2 ? 8'h42 : 8'hF5;
                        ntrans <= ntrans + 1'b1;
                        step <= 3'd7; gap <= 0;
                    end
                endcase
                default: begin                                  // gap of ~1000 quarters
                    gap <= gap + 1'b1;
                    if (gap == 16'd1000) begin step <= 3'd0; q <= 2'd0; end
                end
            endcase
        end
    end
    // (*_lo = 1 pulls the line low, as fdtd2d names them.)

    // LEDs through the pads' output registers: a slow count and the last ID byte
    logic [25:0] cnt = 0;
    always_ff @(posedge clk) cnt <= cnt + 1'b1;
    logic [7:0] led_q = 0;
    always_ff @(posedge clk) led_q <= {cnt[25:22], rF5[3:0] ^ cnt[3:0]};
    assign LED = led_q;

    altsource_probe #(.sld_auto_instance_index("YES"), .sld_instance_index(0), .instance_id("BRD"),
        .probe_width(88), .source_width(1), .source_initial_value("0"), .enable_metastability("NO")) u_status (
        .probe({16'hB009, ntrans, nack, rF5, rF6, r00, r42, 4'b0,
                HDMI_TX_INT, KEY, SW, 5'd0}), .source());
endmodule
