#!/usr/bin/env bash
# Coarse (pre-techmap) Yosys netlist of fdtd2d for qfit's diff:
#   front.sh <project dir> <out.json>
# Vendor IP (HPS, PLL, virtual JTAG, source/probe) stays as black boxes.
# Arrays without a ramstyle (pipeline stages, small tables) become plain
# registers, as Quartus builds them; RAMs and ROMs with a ramstyle stay memories.
set -euo pipefail
here=$(cd "$(dirname "$0")/.." && pwd)
proj=$1 out=$(realpath -m "$2")
: "${SLANG:=/home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so}"
: "${YOSYS:=yosys}"
cd "$proj"
rtl="gen/fdtd_pkg.sv rtl/host_if.sv rtl/snap.sv rtl/ram_tdp.sv rtl/rom.sv rtl/fifo.sv rtl/fdtd_engine.sv rtl/fdtd_srcgen.sv rtl/fdtd_core.sv rtl/video.sv rtl/adv7513_init.sv rtl/fdtd2d_top.sv"
bb="--blackboxed-module soc_system --blackboxed-module altera_pll --blackboxed-module sld_virtual_jtag --blackboxed-module altsource_probe"
unset_p="sld_auto_instance_index sld_instance_index sld_ir_width instance_id probe_width source_width source_initial_value enable_metastability fractional_vco_multiplier reference_clock_frequency operation_mode number_of_clocks output_clock_frequency0 phase_shift0 duty_cycle0 output_clock_frequency1 phase_shift1 duty_cycle1 pll_type pll_subtype"
sp="setparam"; for p in $unset_p; do sp="$sp -unset $p"; done
"$YOSYS" -q -m "$SLANG" -p "read_slang --top fdtd2d_top $bb $here/yosys/stubs.sv $rtl; $sp */t:altsource_probe */t:sld_virtual_jtag */t:altera_pll; opt_clean; memory_collect; memory_map fdtd2d_top/a:ramstyle %n; opt_expr -mux_undef; opt_clean; write_json $out"
