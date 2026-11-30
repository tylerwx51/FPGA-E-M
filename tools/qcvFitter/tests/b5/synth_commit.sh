#!/usr/bin/env bash
# synth/run.sh for an fdtd2d tree of any commit: the same Yosys script (vendor
# modules and SLD hub from synth/jtag.sh, qcv_flow), with the RTL list and top
# from the tree's fdtd2d.qsf (run.sh's list is the current tree's; one entry
# point for all commits is G1b's). Used by tests/b5 for 8703173, 3742404 and
# d204602 (docs/jtag.md section 6).
#   synth_commit.sh <project-dir> <out-dir>      (QCV_HUB_ARGS, QCV_HUB_BB as in jtag.sh)
# A missing gen/build_id.hex gets the ID 00000000 (as the decoded reference reads it).
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../../.." && pwd)
PROJ=$(realpath "$1")
O=$(realpath -m "$2")
SLANG=${SLANG:-/home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so}
STUBS=$ROOT/tools/qfit/yosys/stubs.sv
mkdir -p "$O"
cd "$PROJ"
[ -f gen/fdtd_pkg.sv ] || make gen >/dev/null
if [ -f gen/build_id.hex ]; then cp gen/build_id.hex "$O/build_id.hex"; else printf '00000000\n00000000\n' > "$O/build_id.hex"; fi
top=$(sed -nE 's/^\s*set_global_assignment\s+-name\s+TOP_LEVEL_ENTITY\s+"?([^" ]+)"?.*/\1/p' fdtd2d.qsf | head -1)
rtl=""
for f in $(sed -nE 's/^\s*set_global_assignment\s+-name\s+(SYSTEMVERILOG|VERILOG)_FILE\s+"?([^" ]+)"?.*/\2/p' fdtd2d.qsf); do
  case "$f" in *soc_system*) continue ;; esac
  if [ "$(basename "$f")" = rom.sv ] && grep -q '`ifdef VERILATOR' "$f"; then
    sed -e 's/`ifdef VERILATOR/`ifdef QCV_HEXROM/' \
        -e "s|\$readmemh({INIT, \".hex\"}, mem)|\$readmemh(INIT == \"gen/build_id\" ? \"$O/build_id.hex\" : {INIT, \".hex\"}, mem)|" \
        "$f" > "$O/rom.sv"
    f=$O/rom.sv
  fi
  rtl="$rtl $f"
done
bb="--blackboxed-module soc_system --blackboxed-module altera_pll --blackboxed-module sld_virtual_jtag --blackboxed-module altsource_probe"
. "$ROOT/tools/qcvFitter/synth/flow.sh"
. "$ROOT/tools/qcvFitter/synth/jtag.sh"
cat > "$O/synth.ys" <<YS
read_verilog -lib +/intel_alm/common/alm_sim.v +/intel_alm/common/misc_sim.v
read_slang -DQCV_HEXROM --top $top $bb $STUBS $rtl
read_verilog -sv -lib $STUBS
hierarchy -top $top
$(qcv_jtag_hub "$top" "$O")
setattr -set keep 1 t:altera_pll t:soc_system
$(qcv_flow "$top")
tee -q -o $O/stat.txt stat
write_json $O/fdtd2d.json
YS
/usr/bin/env time -f 'yosys wall=%es maxrss=%MkB' yosys -m "$SLANG" -l "$O/yosys.log" -q -s "$O/synth.ys" 2>&1 | grep -v -E 'Wunconnected|^\.\./.*Warning|Warning:' || true
test -s "$O/fdtd2d.json"
