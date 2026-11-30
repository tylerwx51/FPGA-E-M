create_clock -name clk50 -period 20.000 [get_ports FPGA_CLK1_50]
derive_pll_clocks
create_clock -name altera_reserved_tck -period 33.333 [get_ports altera_reserved_tck]
set_clock_groups -asynchronous -group [get_clocks altera_reserved_tck]
# the measurement samples the PLL outputs' counters from the 50 MHz clock on purpose
set_clock_groups -asynchronous -group [get_clocks clk50] -group [get_clocks {u_pll|outclk[0]}] -group [get_clocks {u_pll|outclk[1]}]
