#!/usr/bin/env bash
# Baseline Yosys synthesis of an fdtd2d checkout for qcvFitter.
# Vendor IP (soc_system, altera_pll, sld_virtual_jtag, altsource_probe) stays a black box.
#
#   nix develop -c tools/qcvFitter/synth/run.sh [project-dir] [out-dir]
#
# project-dir defaults to hw/fdtd2d of this tree; it may be another checkout.
# Writes yosys.log, stat.txt and fdtd2d.json to out-dir, then prints a per-module table.
# SYNTH_ARGS adds flags to synth_intel_alm (for example -nodsp).
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../.." && pwd)
PROJ=$(realpath "${1:-$ROOT/hw/fdtd2d}")
O=$(realpath -m "${2:-$PROJ/build/qcv-synth}")
# yosys-slang plugin; built in the fpga-cpu-oss worktree, not packaged in the flake yet.
SLANG=${SLANG:-/home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so}
STUBS=$ROOT/tools/qfit/yosys/stubs.sv

mkdir -p "$O"
cd "$PROJ"
[ -f gen/fdtd_pkg.sv ] || make gen

# The ROMs load .hex only under `ifdef VERILATOR. The design source is not edited;
# a copy with the guard renamed goes to the output directory.
sed 's/`ifdef VERILATOR/`ifdef QCV_HEXROM/' rtl/rom.sv > "$O/rom.sv"

rtl="gen/fdtd_pkg.sv rtl/host_if.sv rtl/snap.sv rtl/ram_tdp.sv $O/rom.sv rtl/fifo.sv rtl/fdtd_engine.sv rtl/fdtd_srcgen.sv rtl/fdtd_core.sv rtl/video.sv rtl/adv7513_init.sv rtl/fdtd2d_top.sv"
bb="--blackboxed-module soc_system --blackboxed-module altera_pll --blackboxed-module sld_virtual_jtag --blackboxed-module altsource_probe"
unset_p="sld_auto_instance_index sld_instance_index sld_ir_width instance_id probe_width source_width source_initial_value enable_metastability fractional_vco_multiplier reference_clock_frequency operation_mode number_of_clocks output_clock_frequency0 phase_shift0 duty_cycle0 output_clock_frequency1 phase_shift1 duty_cycle1 pll_type pll_subtype"
sp="setparam"; for p in $unset_p; do sp="$sp -unset $p"; done

/usr/bin/env time -f 'yosys wall=%es maxrss=%MkB' yosys -m "$SLANG" -l "$O/yosys.log" -q -p "
  read_verilog -lib +/intel_alm/common/alm_sim.v +/intel_alm/common/misc_sim.v
  read_slang -DQCV_HEXROM --top fdtd2d_top $bb $STUBS $rtl
  $sp */t:altsource_probe */t:sld_virtual_jtag */t:altera_pll
  synth_intel_alm -family cyclonev -top fdtd2d_top ${SYNTH_ARGS:-}
  tee -q -o $O/stat.txt stat
  write_json $O/fdtd2d.json"

python3 "$ROOT/tools/qcvFitter/synth/by_module.py" "$O/fdtd2d.json"
