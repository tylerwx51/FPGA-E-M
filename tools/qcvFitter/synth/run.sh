#!/usr/bin/env bash
# Yosys synthesis of an fdtd2d tree (any commit) for qcvFitter.
# Vendor IP (soc_system, altera_pll, sld_virtual_jtag, altsource_probe) stays a black box.
#
#   nix develop -c tools/qcvFitter/synth/run.sh [project-dir] [out-dir]
#
# project-dir defaults to hw/fdtd2d of this tree; it may be any commit's
# hw/fdtd2d (git archive <sha> hw/fdtd2d | tar -x). Top module and RTL list
# come from the project's fdtd2d.qsf (TOP_LEVEL_ENTITY, SYSTEMVERILOG_FILE /
# VERILOG_FILE), as in gates/G4/synth.sh. Writes yosys.log, stat.txt,
# fdtd2d.json and summary.txt to out-dir, then prints a per-module table.
# SYNTH_ARGS adds flags to synth_intel_alm (for example -nodsp). QCV_BASELINE=1 runs
# plain synth_intel_alm without qcvFitter's extra passes (see flow.sh).
# QCV_HIER=1: hierarchical mode (D1, docs/modules.md): repeated modules stay
# units with keep_hierarchy (rule and overrides QCV_HIER_KEEP/FLAT/MIN in
# hier.py); fdtd2d.json then holds the top and one definition per kept module.
set -euo pipefail
# shared desktop: cap each process at 8 GB virtual (QCV_VMEM, kB)
ulimit -v "${QCV_VMEM:-8000000}"
ROOT=$(cd "$(dirname "$0")/../../.." && pwd)
PROJ=$(realpath "${1:-$ROOT/hw/fdtd2d}")
O=$(realpath -m "${2:-$PROJ/build/qcv-synth}")
# yosys-slang plugin; built in the fpga-cpu-oss worktree, not packaged in the flake yet.
SLANG=${SLANG:-/home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so}
STUBS=$ROOT/tools/qfit/yosys/stubs.sv
D=$ROOT/tools/qcvFitter/synth

mkdir -p "$O"
cd "$PROJ"
[ -f gen/fdtd_pkg.sv ] || make gen > "$O/gen.log" 2>&1
. "$D/prep.sh"
qcv_prep "$PROJ" "$O"        # sets QCV_TOP, QCV_RTL (patched copies under $O/src)

bb="--blackboxed-module soc_system --blackboxed-module altera_pll --blackboxed-module sld_virtual_jtag --blackboxed-module altsource_probe"

. "$D/flow.sh"
rtl=$QCV_RTL
. "$D/jtag.sh"   # B5: JTAG IP library, vendor black boxes, SLD hub (changes rtl, bb, STUBS)
QCV_RTL=$rtl
cat > "$O/synth.ys" <<YS
$(qcv_cells_lib)
read_slang -DQCV_HEXROM $(qcv_hier_slang) --top $QCV_TOP $bb $STUBS $QCV_RTL
# Vendor cells keep their parameters; the stubs, read again as parametric -lib
# modules, give their ports the right widths (unsetting the parameters, as this
# script once did, cut u_pll.outclk and u_snap_vjtag.ir_in to 1 bit and let
# opt_clean delete the snapshot node). Fix from gates/G4 (FLOW=fixed).
read_verilog -sv -lib $STUBS
hierarchy -top $QCV_TOP
$(qcv_hier_plan $QCV_TOP "$O")
$(qcv_jtag_hub $QCV_TOP "$O")
setattr -set keep 1 t:altsource_probe t:sld_virtual_jtag t:altera_pll t:soc_system
$(qcv_flow $QCV_TOP)
tee -q -o $O/stat.txt stat
write_json $O/$(qcv_hier_out fdtd2d.json)
YS
/usr/bin/env time -f 'yosys wall=%es maxrss=%MkB' yosys -m "$SLANG" -l "$O/yosys.log" -q -s "$O/synth.ys"

qcv_hier_ties "$O" fdtd2d.json
python3 "$D/summary.py" "$O/fdtd2d.json" | tee "$O/summary.txt"
[ -n "${QCV_NO_BYMODULE:-}${QCV_HIER:-}" ] || python3 "$D/by_module.py" "$O/fdtd2d.json"
