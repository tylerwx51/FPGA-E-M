
module soc_system (
		input  wire         clk_clk,                  //        clk.clk
		input  wire [26:0]  f2h_sdram0_address,       // f2h_sdram0.address
		input  wire [7:0]   f2h_sdram0_burstcount,    //           .burstcount
		output wire         f2h_sdram0_waitrequest,   //           .waitrequest
		output wire [255:0] f2h_sdram0_readdata,      //           .readdata
		output wire         f2h_sdram0_readdatavalid, //           .readdatavalid
		input  wire         f2h_sdram0_read,          //           .read
		input  wire [26:0]  f2h_sdram1_address,       // f2h_sdram1.address
		input  wire [7:0]   f2h_sdram1_burstcount,    //           .burstcount
		output wire         f2h_sdram1_waitrequest,   //           .waitrequest
		input  wire [255:0] f2h_sdram1_writedata,     //           .writedata
		input  wire [31:0]  f2h_sdram1_byteenable,    //           .byteenable
		input  wire         f2h_sdram1_write,         //           .write
		output wire         h2f_reset_reset_n,        //  h2f_reset.reset_n
		output wire [14:0]  memory_mem_a,             //     memory.mem_a
		output wire [2:0]   memory_mem_ba,            //           .mem_ba
		output wire         memory_mem_ck,            //           .mem_ck
		output wire         memory_mem_ck_n,          //           .mem_ck_n
		output wire         memory_mem_cke,           //           .mem_cke
		output wire         memory_mem_cs_n,          //           .mem_cs_n
		output wire         memory_mem_ras_n,         //           .mem_ras_n
		output wire         memory_mem_cas_n,         //           .mem_cas_n
		output wire         memory_mem_we_n,          //           .mem_we_n
		output wire         memory_mem_reset_n,       //           .mem_reset_n
		inout  wire [31:0]  memory_mem_dq,            //           .mem_dq
		inout  wire [3:0]   memory_mem_dqs,           //           .mem_dqs
		inout  wire [3:0]   memory_mem_dqs_n,         //           .mem_dqs_n
		output wire         memory_mem_odt,           //           .mem_odt
		output wire [3:0]   memory_mem_dm,            //           .mem_dm
		input  wire         memory_oct_rzqin,         //           .oct_rzqin
		input  wire         reset_reset_n             //      reset.reset_n
	);
endmodule
module altera_pll #(parameter fractional_vco_multiplier="", reference_clock_frequency="", operation_mode="", parameter integer number_of_clocks=1,
 output_clock_frequency0="", phase_shift0="", parameter integer duty_cycle0=50, output_clock_frequency1="", phase_shift1="", parameter integer duty_cycle1=50, pll_type="", pll_subtype="")
 (input refclk, input rst, output [number_of_clocks-1:0] outclk, output locked, input fbclk, output fboutclk);
endmodule
module sld_virtual_jtag #(parameter sld_auto_instance_index="", parameter integer sld_instance_index=0, parameter integer sld_ir_width=1)
 (output tck, output tdi, input tdo, output [sld_ir_width-1:0] ir_in, input [sld_ir_width-1:0] ir_out, output virtual_state_cdr, output virtual_state_sdr);
endmodule
module altsource_probe #(parameter sld_auto_instance_index="", parameter integer sld_instance_index=0, instance_id="", parameter integer probe_width=1, parameter integer source_width=1, source_initial_value="", enable_metastability="")
 (input [probe_width-1:0] probe, output [source_width-1:0] source);
endmodule
