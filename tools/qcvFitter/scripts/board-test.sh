#!/usr/bin/env bash
# The only way qcvFitter bitstreams go onto the DE10-Nano (work package BRD,
# docs/board.md). Run inside the dev shell (quartus_jli, quartus_cpf, jtagconfig).
#
#   board-test.sh <build-dir> [--name N] [--qsf F] [--netlist J] [--allow-timing-fail] [--dry-run]
#   board-test.sh --quartus-sof <file.sof> <file.rbf>          (known-good Quartus reference)
#
# For a qcvFitter build it refuses to program unless, for the exact bytes it
# is about to load (sha256 recomputed here):
#   1. `qcvfitter drc` rerun now, with the netlist, .route, .sta, .pin and the
#      .qsf, passes every rule (exit 0, no rule failed or skipped). D11 (timing)
#      may be waived only with --allow-timing-fail, which is logged.
#   2. <build-dir>/bitsim.ok holds that sha256: written only by
#      board/bitsim-gate.sh after `qcvfitter bitsim` (or the pin-level
#      harness) passed on the same file.
# For the Quartus reference it refuses unless quartus_cpf turns the .sof into
# exactly the given .rbf (drc is run as information only; it is not our file).
#
# Loading: the .rbf is spliced into the JTAG stream of the user's qfit base
# (rbf2jam.py, tools/qfit) and played by quartus_jli, as `make program` does
# for qfit builds; no .sof is needed. Before and after, the JTAG chain must be
# exactly HPS 0x4BA00477 + 5CSEBA6 0x02D020DD on cable 1. The HPS UART (U-Boot
# reports each FPGA reconfiguration) is captured around the load.
# Every attempt is appended to board/logs/loads.log; drc reports are kept in
# board/logs/drc/<sha256>.drc.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
QROOT=$(cd "$HERE/.." && pwd)
ROOT=$(cd "$QROOT/../.." && pwd)
Q=${QCVFITTER:-$QROOT/build/qcvfitter}
LOGDIR=$QROOT/board/logs
MAIN=${QCV_MAIN_CHECKOUT:-/home/tyler/.t3/projects/fpga-cpu}
BASE_SVF=${QCV_BASE_SVF:-$MAIN/hw/fdtd2d/build/qfit-base/base.svf}
BASE_RBF=${QCV_BASE_RBF:-$MAIN/hw/fdtd2d/build/qfit-base/base.rbf}
RBF2JAM=$ROOT/tools/qfit/scripts/rbf2jam.py
UART=${QCV_UART:-/dev/ttyUSB0}
CABLE=1
mkdir -p "$LOGDIR/drc"

die() { echo "board-test: REFUSED: $*" >&2; log_line "REFUSED" "$*"; exit 2; }
log_line() { # status, detail
  printf '%s\t%s\t%s\t%s\t%s\n' "$(date -Is)" "${design:-?}" "${sha:-?}" "$1" "$2" >> "$LOGDIR/loads.log"
}

mode=fit dir= name= qsf= netlist= atf=0 dry=0 sof=
while [ $# -gt 0 ]; do
  case "$1" in
    --quartus-sof) mode=quartus; sof=$(realpath "$2"); shift 2 ;;
    --name) name=$2; shift 2 ;;
    --qsf) qsf=$(realpath "$2"); shift 2 ;;
    --netlist) netlist=$(realpath "$2"); shift 2 ;;
    --allow-timing-fail) atf=1; shift ;;
    --dry-run) dry=1; shift ;;
    -*) echo "board-test: unknown option $1" >&2; exit 1 ;;
    *) dir=$(realpath "$1"); shift ;;
  esac
done

# One board job at a time, across shells.
exec 9>/tmp/qcvfitter-board.lock
flock -n 9 || { echo "board-test: another board job holds /tmp/qcvfitter-board.lock" >&2; exit 3; }

if [ "$mode" = quartus ]; then
  rbf=$dir
  design="quartus:$(basename "$sof")"
  sha=$(sha256sum "$rbf" | cut -d' ' -f1)
  tmp=$(mktemp -d)
  quartus_cpf -c "$sof" "$tmp/ref.rbf" > "$tmp/cpf.log" 2>&1 || die "quartus_cpf failed on $sof"
  cmp -s "$tmp/ref.rbf" "$rbf" || die "$rbf is not quartus_cpf's conversion of $sof"
  echo "board-test: $rbf = quartus_cpf($sof), sha256 $sha"
  rm -rf "$tmp"
  drcinfo="quartus reference (sof sha256 $(sha256sum "$sof" | cut -c1-16)); drc not applicable"
else
  [ -d "$dir" ] || { echo "usage: board-test.sh <build-dir> ..." >&2; exit 1; }
  if [ -z "$name" ]; then
    n=$(ls "$dir"/*.rbf | grep -v '/rt.rbf$' | wc -l)
    [ "$n" = 1 ] || die "$dir holds $n .rbf files; give --name"
    name=$(basename "$(ls "$dir"/*.rbf | grep -v '/rt.rbf$')" .rbf)
  fi
  rbf=$dir/$name.rbf
  design=$(basename "$(dirname "$dir")")/$(basename "$dir")/$name
  sha=$(sha256sum "$rbf" | cut -d' ' -f1)
  # The .qsf and netlist the build used, from its report (absolute paths).
  if [ -z "$qsf" ]; then qsf=$(sed -n 's/^qsf //p' "$dir/report.txt"); fi
  if [ -z "$netlist" ]; then netlist=$(sed -n 's/^netlist //p' "$dir/report.txt"); fi
  for f in "$qsf" "$netlist" "$dir/$name.route" "$dir/$name.sta" "$dir/$name.pin"; do
    [ -f "$f" ] || die "missing $f (drc needs the .qsf, netlist, .route, .sta and .pin)"
  done
  # bitsim gate
  [ -f "$dir/bitsim.ok" ] || die "no bitsim.ok in $dir (run board/bitsim-gate.sh)"
  grep -q "^sha256 $sha\$" "$dir/bitsim.ok" || die "bitsim.ok is for another file (now $sha)"
  # drc gate, rerun now
  rep=$LOGDIR/drc/$sha.drc
  a=(); [ "$atf" = 1 ] && a=(--allow-timing-fail)
  set +e
  ( ulimit -v 8000000; "$Q" drc "$rbf" --qsf "$qsf" --netlist "$netlist" --pins "$dir/$name.pin" \
      --route "$dir/$name.route" --sta "$dir/$name.sta" "${a[@]}" -o "$rep" ) > "$rep.out" 2>&1
  rc=$?
  set -e
  if [ -s "$rep" ]; then rm -f "$rep.out"; else mv "$rep.out" "$rep"; fi
  [ "$rc" = 0 ] || die "drc exit $rc (report $rep)"
  grep -q '^drc: PASS' "$rep" || die "drc did not print PASS (report $rep)"
  ! grep -qE '^rule D[0-9]+ +(FAIL|NOT RUN)' "$rep" || die "a drc rule failed or did not run (report $rep)"
  nrules=$(grep -cE '^rule D[0-9]+ +pass' "$rep")
  [ "$nrules" -ge 14 ] || die "only $nrules drc rules passed (expected 14)"
  [ "$(sha256sum "$rbf" | cut -d' ' -f1)" = "$sha" ] || die "bitstream changed during drc"
  drcinfo="drc PASS $nrules rules$([ "$atf" = 1 ] && echo ' (D11 waived: --allow-timing-fail)'); bitsim.ok $(sed -n 's/^how //p' "$dir/bitsim.ok")"
  echo "board-test: $design sha256 $sha: $drcinfo"
fi

[ "$dry" = 1 ] && { log_line "DRY-RUN" "$drcinfo"; echo "board-test: dry run, not loaded"; exit 0; }

# The board: no other JTAG user, the expected chain.
if pgrep -f "fdtd2d-server/server.py" >/dev/null; then die "the fdtd2d web server is running (make serve); not fighting it for the cable"; fi
if pgrep -x quartus_stp >/dev/null || pgrep -x quartus_jli >/dev/null || pgrep -x quartus_pgm >/dev/null; then
  die "another quartus_stp/jli/pgm is running"
fi
chain() { { jtagconfig 2>&1 || true; } | sed -n '/^1)/,/^[0-9])/p' | { grep -oE '^ +[0-9A-F]{8} ' || true; } | tr -d ' ' | tr '\n' ' '; }
# jtagconfig has twice returned an empty list for one query right after a
# quartus_stp session (the next query was normal): an empty answer is retried,
# and logged; any non-empty answer other than the expected chain refuses.
c0=$(chain)
for i in 1 2 3; do
  [ -z "$c0" ] || break
  log_line "NOTE" "jtagconfig returned no devices (query $i); retrying in 3 s"
  sleep 3; c0=$(chain)
done
[ "$c0" = "4BA00477 02D020DD " ] || die "JTAG chain before load is '$c0', expected '4BA00477 02D020DD'"

work=$(mktemp -d)
python3 "$RBF2JAM" "$BASE_SVF" "$BASE_RBF" "$rbf" "$work/load.jam" > "$work/rbf2jam.log" 2>&1 || die "rbf2jam: $(tail -1 "$work/rbf2jam.log")"

# HPS UART: U-Boot prints the reconfiguration; capture it around the load.
upid=
if [ -r "$UART" ]; then
  stty -F "$UART" 115200 raw -echo -hupcl 2>/dev/null || true
  timeout 25 cat "$UART" > "$work/uart.txt" 2>/dev/null &
  upid=$!
  sleep 0.5
fi
t0=$(date +%s.%N)
set +e
quartus_jli -c "$CABLE" -a CONFIGURE "$work/load.jam" > "$work/jli.log" 2>&1
jrc=$?
set -e
t1=$(date +%s.%N)
sleep 3
c1=$(chain)
uart=
if [ -n "$upid" ]; then
  kill "$upid" 2>/dev/null || true; wait "$upid" 2>/dev/null || true
  uart=$(tr -d '\r' < "$work/uart.txt" | grep -a -v '^$' | tr '\n' '|' | cut -c1-300)
fi
secs=$(awk -v a="$t0" -v b="$t1" 'BEGIN{printf "%.1f", b-a}')
if [ "$jrc" != 0 ]; then
  grep -v '^ *Info' "$work/jli.log" | tail -5 >&2
  log_line "LOAD-FAILED" "quartus_jli rc $jrc after ${secs}s; $drcinfo; chain after '$c1'; uart '$uart'"
  rm -rf "$work"; exit 4
fi
if [ "$c1" != "$c0" ]; then
  log_line "CHAIN-CHANGED" "loaded in ${secs}s but chain is now '$c1'; uart '$uart'"
  echo "board-test: JTAG chain changed after load: '$c1'" >&2; rm -rf "$work"; exit 5
fi
log_line "LOADED" "quartus_jli ok in ${secs}s; $drcinfo; chain ok; uart '$uart'"
echo "board-test: loaded $design in ${secs}s; HPS UART: ${uart:-<nothing>}"
rm -rf "$work"
