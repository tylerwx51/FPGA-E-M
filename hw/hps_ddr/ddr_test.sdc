create_clock -name clk50 -period 20.000 [get_ports FPGA_CLK1_50]
create_clock -name altera_reserved_tck -period 33.333 [get_ports altera_reserved_tck]
derive_pll_clocks
derive_clock_uncertainty

# JTAG (source/probe) is its own world.
set_clock_groups -asynchronous -group [get_clocks altera_reserved_tck]

set_false_path -from [get_ports {KEY[*]}]
set_false_path -to   [get_ports {LED[*]}]
