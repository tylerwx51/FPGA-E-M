#!/usr/bin/env bash
# `make build` / `make fit`:
#   build.sh            qfit (tools/qfit) on top of the last Quartus compile;
#                       the Quartus compile when qfit cannot do the change
#   build.sh quartus    always the Quartus compile (FORCE_QUARTUS=1)
#   build.sh fit        always the Quartus compile with the full fitter (make fit)
#
# Results:
#   Quartus  output_files/fdtd2d.sof (+ fdtd2d.build_id), then recorded as the
#            qfit base (build/qfit-base, ~20 s) so the next edit can use qfit
#   qfit     build/qfit/fdtd2d.rbf and fdtd2d.jam, and build/qfit/active, which
#            makes `make program` load it; output_files/ is left alone (it stays
#            the base the qfit build is patched onto)
#
# Environment: QFIT, YOSYS, SLANG as for qfit-eco.sh (exported by the Makefile).
set -uo pipefail
cd "$(dirname "$0")/.."
QFIT_SCRIPTS=../../tools/qfit/scripts
base=build/qfit-base
out=build/qfit
mode=${1:-auto}

if [ -t 2 ]; then Y=$'\033[1;33m' G=$'\033[1;32m' N=$'\033[0m'; else Y= G= N=; fi
warn() { printf '%s\n' "${Y}warning:${N} $1" "${@:2}" >&2; }
src_id() { python3 scripts/build_id.py --print; }

record_base() {
  echo "build: recording this compile as the qfit base ($base)"
  if ! "$QFIT_SCRIPTS/qfit-base.sh" . "$base" > build/qfit-base.log 2>&1; then
    warn "could not record the qfit base, so the next build uses Quartus again." \
         "         $(tail -1 build/qfit-base.log)  (build/qfit-base.log)"
  fi
}

quartus() {
  mkdir -p build
  rm -f "$out/active"
  local id; id=$(src_id)
  if [ "$1" = fit ]; then
    QUARTUS_FULL_FIT=1 quartus_sh --flow compile fdtd2d || exit
  else
    quartus_sh --flow compile fdtd2d || exit
  fi
  cp gen/build_id.hex output_files/fdtd2d.build_id
  if [ "$(src_id)" = "$id" ]; then
    record_base
  else
    warn "the sources changed during the compile; not recording a qfit base."
  fi
}

# qfit; on failure sets $why and returns 1.
qfit() {
  mkdir -p build
  if [ ! -f output_files/fdtd2d.sof ]; then
    why="there is no Quartus build yet to patch (output_files/fdtd2d.sof)"; return 1
  fi
  local current=0
  [ "$(head -1 output_files/fdtd2d.build_id 2>/dev/null)" = "$(src_id)" ] && current=1
  # The base must belong to the .sof in output_files (a compile outside
  # `make build`, or no base yet). It can only be recorded while the sources
  # are still the ones that .sof was compiled from.
  if ! { [ -f "$base/sof.sha256" ] && [ -f "$base/inputs.sha256" ] && sha256sum -c --status "$base/sof.sha256"; } 2>/dev/null; then
    echo "build: output_files/fdtd2d.sof has no qfit base yet; recording it"
    if ! "$QFIT_SCRIPTS/qfit-base.sh" . "$base" > build/qfit-base.log 2>&1; then
      why="no qfit base for output_files/fdtd2d.sof: $(tail -1 build/qfit-base.log)"
      [ $current = 1 ] || return 1
      warn "could not record the qfit base, so the next build uses Quartus." "         $why"
    fi
  fi
  if [ $current = 1 ]; then
    rm -f "$out/active"
    echo "build: output_files/fdtd2d.sof is up to date (FORCE_QUARTUS=1 recompiles anyway)"
    return 0
  fi
  if [ ! -x "${QFIT:-}" ]; then
    why="the qfit binary is missing ($QFIT; see tools/qfit/README.md, Building)"; return 1
  fi
  echo "build: qfit (incremental fit onto the last Quartus compile)"
  mkdir -p "$out"
  rm -f "$out/active"
  "$QFIT_SCRIPTS/qfit-eco.sh" "$base" . "$out" 2>&1 | tee build/qfit.log
  local rc=${PIPESTATUS[0]}
  if [ "$rc" -eq 0 ]; then
    touch "$out/active"
    echo "${G}build: qfit done${N}: $out/fdtd2d.jam (\`make program\` loads it)"
    return 0
  fi
  local reason; reason=$(grep -h '^qfit: ' build/qfit.log | grep -v 'note:' | tail -3)
  if [ "$rc" -eq 3 ]; then
    why=${reason:-"qfit declined the change"}
  else
    why="qfit failed (exit status $rc)${reason:+: $reason}"
  fi
  return 1
}

case $mode in
  auto)
    if [ "${FORCE_QUARTUS:-0}" = 1 ]; then
      echo "build: FORCE_QUARTUS=1, Quartus compile"
      quartus compile
    elif ! qfit; then
      warn "qfit could not build this change; falling back to the full Quartus compile (~10 min)." \
           "         $why" "         (log: build/qfit.log; FORCE_QUARTUS=1 skips qfit)"
      quartus compile
      warn "this was a Quartus build because qfit could not do the change:" "         $why"
    fi ;;
  quartus) quartus compile ;;
  fit)     quartus fit ;;
  *) echo "usage: build.sh [quartus|fit]" >&2; exit 2 ;;
esac
