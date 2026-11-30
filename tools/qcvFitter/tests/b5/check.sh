#!/usr/bin/env bash
# B5 checks (docs/jtag.md section 4), one mode per ctest entry (tests/b5.cmake):
#
#   check.sh vendor  <work>               mini/top.sv synthesized by qcvFitter's flow against
#                                         Quartus's own node sources (+ qcv hub) in simulation
#   check.sh ddr     <work> <qcvfitter>   ddrlike/top.sv against the hub decoded from
#                                         hw/hps_ddr's ddr_test.rbf; enumeration against its .jdi
#   check.sh fdtd2d  <work> <qcvfitter>   d204602 synthesized by qcvFitter's flow against the
#                                         hub decoded from base.rbf; enumeration against the .jdi
#   check.sh commits <work>               8703173 and 3742404 synthesized; hub, nodes, cell,
#                                         enumeration and the designs' own JTAG data
#
# Exit 77 (skipped) when the reference data is not on this machine. Each mode
# ends with "B5 <mode>: PASS". Heavy steps run under a memory cap.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../../../.." && pwd)
MAIN=${QCV_MAIN_CHECKOUT:-/home/tyler/.t3/projects/fpga-cpu}
MEGA=${QCV_QUARTUS_MEGA:-/nix/store/a1slnc712x96as4hp71w8iymxiz66zsm-quartus-prime-lite-unwrapped-25.1std.0.1129/quartus/libraries/megafunctions}
BASE_RBF=${QCV_BASE_RBF:-$MAIN/hw/fdtd2d/build/qfit-base/base.rbf}
BASE_JDI=${QCV_BASE_JDI:-$MAIN/hw/fdtd2d/output_files/fdtd2d.jdi}
DDR_RBF=${QCV_DDR_RBF:-$MAIN/hw/hps_ddr/output_files/ddr_test.rbf}
DDR_JDI=${QCV_DDR_JDI:-$MAIN/hw/hps_ddr/output_files/ddr_test.jdi}
mode=$1
W=$(realpath -m "$2")
mkdir -p "$W"
ulimit -v 8000000
BFM="python3 $HERE/jtag_bfm.py"
export TMPDIR=$W

need() { for f in "$@"; do [ -e "$f" ] || { echo "missing $f: skipped"; exit 77; }; done; }
cfg() { echo "$2" > "$W/$1.cfg.json"; echo "$W/$1.cfg.json"; }

case $mode in
vendor)
  need "$MEGA/altsource_probe_body.vhd"
  "$HERE/synth_small.sh" "$HERE/mini/top.sv" "$W/mini" >/dev/null
  python3 "$HERE/cut_tck.py" "$W/mini/top.json" "$W/mine.json" --module mine
  V=$("$HERE/vendor/build.sh" "$W/vendor" "$MEGA" | tail -1)
  C=$(cfg mini '{"n_nodes": 3, "addr_bits": 2, "vir_ir_bits": 5, "nodes": [[1, "vj", 1, {"dr_bits": 40}], [2, "vj", 2, {"dr_bits": 24}], [3, "sp", 4, {"probe_width": 128, "source_width": 1}]]}')
  $BFM compare "$V" "$W/mine.json" --cfg "$C" --work "$W/c0"
  $BFM compare "$V" "$W/mine.json" --cfg "$C" --work "$W/c1" --random 11,600
  ;;
ddr)
  need "$DDR_RBF" "$DDR_JDI"
  Q=$3
  QCV_HUB_ARGS="--hash-jdi $DDR_JDI" "$HERE/synth_small.sh" "$HERE/ddrlike/top.sv" "$W/ddrlike" >/dev/null
  python3 "$HERE/cut_tck.py" "$W/ddrlike/top.json" "$W/mine.json" --module mine
  # unfit exits 3 on ddr_test: its self-check finds ~22 LABs where the encoder
  # picks DATAIN for a clear Quartus took from the global ACLR line (K6's
  # encoder; the same before B5). The decoded logic is written all the same.
  rc=0; "$Q" unfit "$DDR_RBF" -o "$W/ref" >/dev/null || rc=$?
  [ $rc = 0 ] || [ $rc = 3 ] || { echo "unfit failed ($rc)"; exit 1; }
  python3 "$HERE/cut_tck.py" "$W/ref.json" "$W/ref_cut.json"
  $BFM enum "$W/ref_cut.json" --expect "$DDR_JDI"
  $BFM enum "$W/mine.json" --expect "$DDR_JDI"
  C=$(cfg ddr '{"n_nodes": 1, "addr_bits": 1, "vir_ir_bits": 4, "nodes": [[1, "sp", 4, {"probe_width": 312, "source_width": 16}]]}')
  $BFM compare "$W/ref_cut.json" "$W/mine.json" --cfg "$C" --work "$W/c0"
  $BFM compare "$W/ref_cut.json" "$W/mine.json" --cfg "$C" --work "$W/c1" --random 2,800
  ;;
fdtd2d)
  need "$BASE_RBF" "$BASE_JDI"
  Q=$3
  rm -rf "$W/tree"; mkdir -p "$W/tree"
  git -C "$ROOT" archive d204602 hw/fdtd2d | tar -x -C "$W/tree"
  # The reference reads its build ID from an M10K, which the cut makes 0.
  (cd "$W/tree/hw/fdtd2d" && make gen >/dev/null && printf '00000000\n00000000\n' > gen/build_id.hex)
  QCV_HUB_ARGS="--hash-jdi $BASE_JDI" "$HERE/synth_commit.sh" "$W/tree/hw/fdtd2d" "$W/syn" >/dev/null
  python3 "$HERE/cut_tck.py" "$W/syn/fdtd2d.json" "$W/mine.json" --module mine
  "$Q" unfit "$BASE_RBF" -o "$W/ref" >/dev/null
  python3 "$HERE/cut_tck.py" "$W/ref.json" "$W/ref_cut.json"
  $BFM enum "$W/ref_cut.json" --expect "$BASE_JDI"
  $BFM enum "$W/mine.json" --expect "$BASE_JDI"
  C=$(cfg d204602 '{"n_nodes": 3, "addr_bits": 2, "vir_ir_bits": 5, "nodes": [[1, "vj", 1, {"dr_bits": 168}], [2, "vj", 2, {"dr_bits": 64}], [3, "sp", 4, {"probe_width": 128, "source_width": 1}]]}')
  # vdr.a1.ir0 reads host_if's shift register before it ever captured: no
  # initial value in the RTL; Yosys powers it up inverted (ones), Quartus at 0.
  $BFM compare "$W/ref_cut.json" "$W/mine.json" --cfg "$C" --work "$W/c0" --ignore 'vdr\.a1\.ir0'
  $BFM compare "$W/ref_cut.json" "$W/mine.json" --cfg "$C" --work "$W/c1" --ignore 'vdr\.a1\.ir0' --random 3,600
  ;;
commits)
  for c in 8703173 3742404; do
    rm -rf "$W/$c"; mkdir -p "$W/$c"
    git -C "$ROOT" archive $c hw/fdtd2d | tar -x -C "$W/$c"
    (cd "$W/$c/hw/fdtd2d" && make gen >/dev/null)
    "$HERE/synth_commit.sh" "$W/$c/hw/fdtd2d" "$W/syn$c" >/dev/null
    grep -q ' cyclonev_jtag$' "$W/syn$c/stat.txt" || { echo "$c: no cyclonev_jtag cell"; exit 1; }
    python3 "$HERE/cut_tck.py" "$W/syn$c/fdtd2d.json" "$W/cut$c.json" --module mine
    $BFM enum "$W/cut$c.json" | tee "$W/enum$c.txt"
  done
  grep -q 'hub info 0x08086E04' "$W/enum8703173.txt" && grep -q 'node 1 (address 1) 0x00486E00' "$W/enum8703173.txt"
  grep -q 'hub info 0x08106E05' "$W/enum3742404.txt" && grep -q 'node 1 (address 1) 0x00406E00' "$W/enum3742404.txt" &&
    grep -q 'node 2 (address 2) 0x00486E00' "$W/enum3742404.txt"
  # 8703173: source/probe info ROM ("STAT", probe 80, source 1), a source write and read back.
  r=$($BFM exp "$W/cut8703173.json" "vir 5 11; vdr 4 0; vdr 4 0; vdr 4 0; vdr 4 0; vdr 4 0; vdr 4 0; vdr 4 0; vdr 4 0; vdr 4 0; vdr 4 0; vdr 4 0; vdr 4 0; vdr 4 0; vir 5 18; vdr 80 1; vir 5 14; vdr 80 0")
  echo "$r"
  info=$(echo "$r" | awk '$2=="vdr" && $3=="4" {print $NF}' | tac | tr -d '\n')
  [ "$info" = "0101001101010100010000010101010000000000010011110001" ] || { echo "8703173: info ROM $info"; exit 1; }
  echo "$r" | grep -q '018 vdr 80 0 .*1$' || { echo "8703173: source did not read back 1"; exit 1; }
  # 3742404: the host link's status word ends in the magic 0xFD2D.
  r=$($BFM exp "$W/cut3742404.json" "vir 7 21; vdr 168 0")
  echo "$r"
  echo "$r" | grep -q '1111110100101101$' || { echo "3742404: no FD2D magic"; exit 1; }
  ;;
*)
  echo "unknown mode $mode"; exit 2 ;;
esac
echo "B5 $mode: PASS"
