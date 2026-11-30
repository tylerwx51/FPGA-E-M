create_clock -name clk50 -period 20.000 [get_ports FPGA_CLK1_50]
create_clock -name altera_reserved_tck -period 33.333 [get_ports altera_reserved_tck]
set_clock_groups -asynchronous -group [get_clocks altera_reserved_tck]
