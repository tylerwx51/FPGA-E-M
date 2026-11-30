#!/usr/bin/env bash
# D1 test: synthesize tests/d1/synthetic.sv flat and in hierarchical mode,
# check the plan (dly x4 and two mac variants kept, sync2 flattened), check
# qcvFitter's expansion against Yosys's flattening, run per-module prepack.
#   synth.sh <qcvfitter> <work-dir>       (prints "d1 synth: PASS")
set -euo pipefail
ulimit -v "${QCV_VMEM:-8000000}"
Q=$1 W=$2
H=$(cd "$(dirname "$0")" && pwd)
S=$H/../../synth
SLANG=${SLANG:-/home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so}
[ -f "$SLANG" ] && command -v yosys > /dev/null || { echo "no yosys or yosys-slang: skipped"; exit 77; }
rm -rf "$W"; mkdir -p "$W"
QCV_HIER=0 "$S/generic.sh" d1_top "$W/flat" "$H/synthetic.sv" > "$W/flat.log" 2>&1
QCV_HIER=1 QCV_HIER_MIN=64 "$S/generic.sh" d1_top "$W/hier" "$H/synthetic.sv" > "$W/hier.log" 2>&1
cat "$W/hier/hier_plan.txt"
fail=0
for want in "dly  *4 " 'mac\$h[0-9a-f]*  *3 ' 'mac\$h[0-9a-f]*  *2 ' '(flattened)  *5 .*QCV_HIER_MIN'; do
    grep -q "$want" "$W/hier/hier_plan.txt" || { echo "plan: no line matching '$want'"; fail=1; }
done
grep "^ties" "$W/hier.log"
grep -q "instance u_d3 input en" "$W/hier.log" && grep -q "instance u_d3 input ofs" "$W/hier.log" \
    || { echo "ties: u_d3's constant en and open ofs not tied"; fail=1; }
# same netlist and module hashes as the committed one (attributes such as src may differ)
h1=$("$Q" modules "$W/hier/design.json" | grep -E "^(module|netlist)" | sed 's/^netlist .*hash/hash/; s/, read in.*//')
h2=$("$Q" modules "$H/synthetic.json" | grep -E "^(module|netlist)" | sed 's/^netlist .*hash/hash/; s/, read in.*//')
echo "$h1"
[ "$h1" = "$h2" ] && echo "hashes equal to tests/d1/synthetic.json's" \
    || echo "note: hashes differ from tests/d1/synthetic.json's (another Yosys version?)"
python3 "$S/hier.py" report "$W/hier/design.json" "$W/flat/design.json" > "$W/report.json"
yosys -q -p "read_json $W/hier/design.json; flatten; write_json $W/yflat.json"
"$Q" modules "$W/hier/design.json" --check-flat "$W/yflat.json" | tee "$W/modules.txt" | tail -1
grep -q "check-flat.*PASS" "$W/modules.txt" || fail=1
"$Q" info "$W/hier/design.json" > "$W/info.txt"
grep -q "kept modules (3" "$W/info.txt" || { echo "info: kept modules not listed"; fail=1; }
"$Q" prepack "$W/hier/design.json" -o "$W/a.pack" > "$W/prepack.txt"
"$Q" prepack "$W/hier/design.json" -o "$W/b.pack" --module-dir "$W/b.modules" > /dev/null
cmp "$W/a.pack" "$W/b.pack" && diff -r "$W/a.pack.modules" "$W/b.modules" || { echo "prepack reruns differ"; fail=1; }
ls "$W/a.pack.modules"
[ "$(ls "$W/a.pack.modules" | wc -l)" = 6 ] || { echo "expected 3 module packs and 3 port maps"; fail=1; }
"$Q" prepack "$W/flat/design.json" -o "$W/flat.pack" > /dev/null || { echo "flat prepack failed"; fail=1; }
[ $fail = 0 ] && echo "d1 synth: PASS" || echo "d1 synth: FAIL"
exit $fail
