#!/usr/bin/env bash
# Baseline Yosys synthesis of an fdtd2d checkout for qcvFitter.
# Vendor IP (soc_system, altera_pll, sld_virtual_jtag, altsource_probe) stays a black box.
#
#   nix develop -c tools/qcvFitter/synth/run.sh [project-dir] [out-dir]
#
# project-dir defaults to hw/fdtd2d of this tree; it may be another checkout.
# Writes yosys.log, stat.txt and fdtd2d.json to out-dir, then prints a per-module table.
# SYNTH_ARGS adds flags to synth_intel_alm (for example -nodsp). QCV_BASELINE=1 runs
# plain synth_intel_alm without qcvFitter's extra passes (see flow.sh).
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
# gen/build_id.hex needs the Qsys output (soc_system/), absent in a fresh checkout.
# Its value only fills a 32-bit ROM, so a placeholder stands in when it is missing.
if [ -f gen/build_id.hex ]; then cp gen/build_id.hex "$O/build_id.hex"; else printf '00000001\n00000001\n' > "$O/build_id.hex"; fi

# The ROMs load .hex only under `ifdef VERILATOR. The design source is not edited;
# a copy with the guard renamed goes to the output directory.
sed -e 's/`ifdef VERILATOR/`ifdef QCV_HEXROM/' \
    -e "s|\$readmemh({INIT, \".hex\"}, mem)|\$readmemh(INIT == \"gen/build_id\" ? \"$O/build_id.hex\" : {INIT, \".hex\"}, mem)|" \
    rtl/rom.sv > "$O/rom.sv"

rtl="gen/fdtd_pkg.sv rtl/host_if.sv rtl/snap.sv rtl/ram_tdp.sv $O/rom.sv rtl/fifo.sv rtl/fdtd_engine.sv rtl/fdtd_srcgen.sv rtl/fdtd_core.sv rtl/video.sv rtl/adv7513_init.sv rtl/fdtd2d_top.sv"
bb="--blackboxed-module soc_system --blackboxed-module altera_pll --blackboxed-module sld_virtual_jtag --blackboxed-module altsource_probe"

. "$ROOT/tools/qcvFitter/synth/flow.sh"
. "$ROOT/tools/qcvFitter/synth/jtag.sh"   # B5: JTAG IP library, vendor black boxes, SLD hub
cat > "$O/synth.ys" <<YS
read_verilog -lib +/intel_alm/common/alm_sim.v +/intel_alm/common/misc_sim.v
read_slang -DQCV_HEXROM --top fdtd2d_top $bb $STUBS $rtl
# Vendor cells keep their parameters; the stubs, read again as parametric -lib
# modules, give their ports the right widths (unsetting the parameters, as this
# script once did, cut u_pll.outclk and u_snap_vjtag.ir_in to 1 bit and let
# opt_clean delete the snapshot node). Fix from gates/G4 (FLOW=fixed).
read_verilog -sv -lib $STUBS
hierarchy -top fdtd2d_top
$(qcv_jtag_hub fdtd2d_top "$O")
setattr -set keep 1 t:altsource_probe t:sld_virtual_jtag t:altera_pll t:soc_system
$(qcv_flow fdtd2d_top)
tee -q -o $O/stat.txt stat
write_json $O/fdtd2d.json
YS
/usr/bin/env time -f 'yosys wall=%es maxrss=%MkB' yosys -m "$SLANG" -l "$O/yosys.log" -q -s "$O/synth.ys"

python3 "$ROOT/tools/qcvFitter/synth/by_module.py" "$O/fdtd2d.json"
