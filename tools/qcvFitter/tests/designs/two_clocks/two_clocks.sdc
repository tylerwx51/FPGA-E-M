create_clock -name clk -period 20 [get_ports FPGA_CLK1_50]
create_clock -name clk2 -period 20 [get_ports FPGA_CLK2_50]
set_clock_groups -asynchronous -group [get_clocks clk] -group [get_clocks clk2]
set_false_path -from [get_ports {SW[*]}]
