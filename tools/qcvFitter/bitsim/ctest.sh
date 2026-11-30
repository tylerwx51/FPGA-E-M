#!/usr/bin/env bash
# bitsim ctest modes (tests/bs.cmake). Exit 77 = skipped (reference data or
# the yosys-slang plugin missing).
#
#   ctest.sh <qcvfitter> <work> pads              unfit base.rbf; every input pad decoded (check_pads.py)
#   ctest.sh <qcvfitter> <work> rtl <test> [run.py options]       the RTL control
#   ctest.sh <qcvfitter> <work> unfit <test> [run.py options]     the decoded Quartus bitstream
#   ctest.sh <qcvfitter> <work> mutate <name> <test> [options]    a model mutation must fail (mutate.py)
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
q=$1 work=$2 mode=$3
shift 3
MAIN=${QCV_MAIN:-/home/tyler/.t3/projects/fpga-cpu}
rbf=${QCV_BASE_RBF:-$MAIN/hw/fdtd2d/build/qfit-base/base.rbf}
pin=$MAIN/hw/fdtd2d/output_files/fdtd2d.pin
slang=${SLANG:-/home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so}
mkdir -p "$work"
unfit() {
  [ -f "$rbf" ] && [ -f "$pin" ] || { echo "skip: no $rbf"; exit 77; }
  if [ ! -f "$work/base.json" ] || [ "$q" -nt "$work/base.json" ] || [ "$rbf" -nt "$work/base.json" ]; then
    "$q" unfit "$rbf" -o "$work/base" --pin "$pin" > "$work/unfit.log" 2>&1 || { tail "$work/unfit.log"; exit 1; }
  fi
}
case $mode in
  pads)
    unfit
    exec python3 "$HERE/check_pads.py" "$work/base" "$pin" ;;
  rtl)
    [ -f "$slang" ] || { echo "skip: no yosys-slang plugin ($slang)"; exit 77; }
    exec python3 "$HERE/run.py" "$@" --dut rtl --work "$work" ;;
  unfit)
    unfit
    exec python3 "$HERE/run.py" "$@" --dut "unfit:$work/base" --work "$work" ;;
  mutate)
    unfit
    exec python3 "$HERE/mutate.py" "$@" --prefix "$work/base" --work "$work" ;;
  *) echo "unknown mode $mode"; exit 2 ;;
esac
