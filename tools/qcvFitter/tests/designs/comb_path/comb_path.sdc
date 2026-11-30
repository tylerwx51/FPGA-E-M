create_clock -name clk -period 20 [get_ports FPGA_CLK1_50]
set_false_path -from [get_ports {KEY[*] SW[*]}]
set_false_path -to [get_ports {LED[*]}]
