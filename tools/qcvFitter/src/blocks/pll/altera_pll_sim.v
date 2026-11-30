// B4: simulation stand-in for the altera_pll cell that `qcvfitter unfit`
// writes for a decoded FPLL (and for the RTL's own instance). Clock
// generators at the parameters' frequencies, phases and duty cycles, and a
// `locked` output. Not a model of the loop: lock time, jitter and the
// behaviour of a missing reference are idealised (docs/pll.md).
//
//  - Outputs are 0 until `locked`. `locked` rises LOCK_CYCLES reference
//    rising edges after rst falls (rst is active high), and falls at once
//    on rst. Output phases are measured from the rising edge of `locked`.
//  - Parameters are altera_pll's strings ("74.250000 MHz", "6734 ps"),
//    parsed with $sscanf; up to 9 outputs.
`timescale 1ps/1fs
module altera_pll #(
  parameter fractional_vco_multiplier = "false",
  parameter reference_clock_frequency = "50.0 MHz",
  parameter operation_mode = "direct",
  parameter integer number_of_clocks = 1,
  parameter output_clock_frequency0 = "100.0 MHz", parameter phase_shift0 = "0 ps", parameter integer duty_cycle0 = 50,
  parameter output_clock_frequency1 = "100.0 MHz", parameter phase_shift1 = "0 ps", parameter integer duty_cycle1 = 50,
  parameter output_clock_frequency2 = "100.0 MHz", parameter phase_shift2 = "0 ps", parameter integer duty_cycle2 = 50,
  parameter output_clock_frequency3 = "100.0 MHz", parameter phase_shift3 = "0 ps", parameter integer duty_cycle3 = 50,
  parameter output_clock_frequency4 = "100.0 MHz", parameter phase_shift4 = "0 ps", parameter integer duty_cycle4 = 50,
  parameter output_clock_frequency5 = "100.0 MHz", parameter phase_shift5 = "0 ps", parameter integer duty_cycle5 = 50,
  parameter output_clock_frequency6 = "100.0 MHz", parameter phase_shift6 = "0 ps", parameter integer duty_cycle6 = 50,
  parameter output_clock_frequency7 = "100.0 MHz", parameter phase_shift7 = "0 ps", parameter integer duty_cycle7 = 50,
  parameter output_clock_frequency8 = "100.0 MHz", parameter phase_shift8 = "0 ps", parameter integer duty_cycle8 = 50,
  parameter pll_type = "General",
  parameter pll_subtype = "General",
  parameter integer LOCK_CYCLES = 16
) (
  input refclk,
  input rst,
  output [number_of_clocks-1:0] outclk,
  output reg locked,
  input fbclk,
  output fboutclk
);
  assign fboutclk = 1'b0;

  function [8*32-1:0] freq_str(input integer i);
    case (i)
      0: freq_str = output_clock_frequency0; 1: freq_str = output_clock_frequency1;
      2: freq_str = output_clock_frequency2; 3: freq_str = output_clock_frequency3;
      4: freq_str = output_clock_frequency4; 5: freq_str = output_clock_frequency5;
      6: freq_str = output_clock_frequency6; 7: freq_str = output_clock_frequency7;
      default: freq_str = output_clock_frequency8;
    endcase
  endfunction
  function [8*32-1:0] phase_str(input integer i);
    case (i)
      0: phase_str = phase_shift0; 1: phase_str = phase_shift1; 2: phase_str = phase_shift2;
      3: phase_str = phase_shift3; 4: phase_str = phase_shift4; 5: phase_str = phase_shift5;
      6: phase_str = phase_shift6; 7: phase_str = phase_shift7; default: phase_str = phase_shift8;
    endcase
  endfunction
  function integer duty_of(input integer i);
    case (i)
      0: duty_of = duty_cycle0; 1: duty_of = duty_cycle1; 2: duty_of = duty_cycle2;
      3: duty_of = duty_cycle3; 4: duty_of = duty_cycle4; 5: duty_of = duty_cycle5;
      6: duty_of = duty_cycle6; 7: duty_of = duty_cycle7; default: duty_of = duty_cycle8;
    endcase
  endfunction

  // Lock.
  integer edges;
  initial begin
    locked = 1'b0;
    edges = 0;
  end
  always @(posedge refclk or posedge rst)
    if (rst) begin
      edges <= 0;
      locked <= 1'b0;
    end else if (!locked) begin
      edges <= edges + 1;
      if (edges + 1 >= LOCK_CYCLES)
        locked <= 1'b1;
    end

  genvar g;
  generate
    for (g = 0; g < number_of_clocks; g = g + 1) begin : gen
      reg clk = 1'b0;
      real mhz, ps, period, high;
      integer n;
      reg [8*32-1:0] fs, phs;
      assign outclk[g] = clk;
      initial begin
        fs = freq_str(g);
        phs = phase_str(g);
        n = $sscanf(fs, "%f", mhz);
        if (n != 1 || mhz <= 0.0) begin
          $display("altera_pll stand-in %m: bad output_clock_frequency%0d", g);
          $finish;
        end
        n = $sscanf(phs, "%f", ps);
        if (n != 1)
          ps = 0.0;
        period = 1.0e6 / mhz;
        high = period * duty_of(g) / 100.0;
        while (ps < 0.0)
          ps = ps + period;
        forever begin
          clk = 1'b0;
          wait (locked === 1'b1);
          #(ps);
          while (locked === 1'b1) begin
            clk = 1'b1;
            #(high);
            clk = 1'b0;
            #(period - high);
          end
        end
      end
    end
  endgenerate
endmodule
