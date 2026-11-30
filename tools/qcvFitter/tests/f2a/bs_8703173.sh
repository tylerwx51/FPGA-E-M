#!/usr/bin/env bash
# F2a: commit 8703173 in the pin-level harness (docs/flow.md 8, docs/bitsim.md 8).
#
#   bs_8703173.sh rtl <work>                           the RTL control
#   bs_8703173.sh fit <work> <qcvfitter> <fit dir>     the bitstream <fit dir>/fdtd2d.rbf, decoded by
#                                                      unfit; fields from M10K through the fit's .pack/.place
#
# Extracts the commit's hw/fdtd2d with git archive (sources unchanged) and
# runs bitsim/run.py test (64 steps): fields, frame, status probe.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../../../.." && pwd)
mode=$1 W=$(realpath -m "$2")
ulimit -v 8000000
mkdir -p "$W/tree"
[ -d "$W/tree/hw/fdtd2d" ] || git -C "$ROOT" archive 8703173 hw/fdtd2d | tar -x -C "$W/tree"
P=$W/tree/hw/fdtd2d
case $mode in
rtl)
  python3 "$ROOT/tools/qcvFitter/bitsim/run.py" test --commit 8703173 --dut rtl --proj "$P" --work "$W/bs" ;;
fit)
  Q=$3 F=$(realpath "$4")
  "$Q" unfit "$F/fdtd2d.rbf" -o "$W/dec" --pin "$F/fdtd2d.pin" > "$W/unfit.log"
  tail -3 "$W/unfit.log"
  python3 "$ROOT/tools/qcvFitter/bitsim/run.py" test --commit 8703173 --dut "unfit:$W/dec" --proj "$P" --work "$W/bs" \
    --fit "$F/fdtd2d" --fit-netlist "$F/syn/fdtd2d.json" ;;
*) echo "usage: $0 rtl|fit ..."; exit 2 ;;
esac
