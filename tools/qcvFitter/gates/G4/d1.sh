#!/usr/bin/env bash
# D1: elaborate one commit without flattening and compare the fdtd_engine instances.
#   nix develop -c tools/qcvFitter/gates/G4/d1.sh <project-dir> <out-dir>
# <out-dir> must already hold synth.sh's output (files.txt, rtl/ copies, fdtd2d.json).
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../../.." && pwd)
PROJ=$(realpath "$1"); O=$(realpath "$2")
SLANG=${SLANG:-/home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so}
STUBS=$ROOT/tools/qfit/yosys/stubs.sv
cd "$PROJ"
top=$(head -1 "$O/files.txt")
rtl=""
for f in $(tail -n +2 "$O/files.txt"); do
  if [ -f "$O/$f" ]; then rtl="$rtl $O/$f"; else rtl="$rtl $f"; fi
done
bb="--blackboxed-module soc_system --blackboxed-module altera_pll --blackboxed-module sld_virtual_jtag --blackboxed-module altsource_probe"
yosys -m "$SLANG" -q -l "$O/kh.log" -p "
  read_slang -DQCV_HEXROM --keep-hierarchy --top $top $bb $STUBS $rtl
  hierarchy -top $top
  write_json $O/kh.json"
# One engine on its own (what per-module synthesis, D1, would produce), run twice
# to see whether the result is deterministic.
for i in 1 2; do
  yosys -m "$SLANG" -q -l "$O/eng$i.log" -p "
    read_verilog -lib +/intel_alm/common/alm_sim.v +/intel_alm/common/misc_sim.v
    read_slang -DQCV_HEXROM --top fdtd_engine $bb $STUBS $rtl
    synth_intel_alm -family cyclonev -top fdtd_engine
    tee -q -o $O/eng$i.stat stat
    write_json $O/eng$i.json"
done
python3 "$ROOT/tools/qcvFitter/gates/G4/d1.py" "$O/kh.json" "$O/fdtd2d.json" > "$O/d1.json"
python3 -c "import json; d=json.load(open('$O/d1.json')); print('engines', d['engine_modules'], 'distinct bodies', d['distinct_bodies'], 'const inputs', d['instance_constant_inputs'] or 'none', 'flat per-engine count classes', len(d.get('synth_per_engine_count_classes', [])))"
