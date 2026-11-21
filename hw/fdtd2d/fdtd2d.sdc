create_clock -name clk50 -period 20.000 [get_ports FPGA_CLK1_50]
create_clock -name altera_reserved_tck -period 33.333 [get_ports altera_reserved_tck]
derive_pll_clocks
derive_clock_uncertainty

# JTAG (status probe) is its own world.
set_clock_groups -asynchronous -group [get_clocks altera_reserved_tck]

# Slow / asynchronous I/O: synchronised in logic or human-speed.
set_false_path -from [get_ports {KEY[*] SW[*] HDMI_TX_INT HDMI_I2C_SCL HDMI_I2C_SDA}]
set_false_path -to   [get_ports {LED[*] HDMI_I2C_SCL HDMI_I2C_SDA}]

# HDMI video: registers sit in the I/O cells (FAST_OUTPUT_REGISTER) and
# HDMI_TX_CLK is a 180-degree PLL copy, so the ADV7513 samples mid-bit
# (~6.7 ns either side). Not modelled further here.
set_false_path -to [get_ports {HDMI_TX_D[*] HDMI_TX_DE HDMI_TX_HS HDMI_TX_VS HDMI_TX_CLK}]
