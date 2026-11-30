#!/usr/bin/env bash
# Records that a simulation proof passed on one exact bitstream, for
# scripts/board-test.sh (which refuses a build without it).
#
#   bitsim-gate.sh <build-dir>/<name>.rbf -- <command ...>
#
# Runs the command (qcvfitter bitsim, e2e_blocks.sh, or the pin-level harness),
# which must exit 0 and must not print FAIL; then writes <build-dir>/bitsim.ok
# with the file's sha256 as it is when the command has passed, and the command.
set -euo pipefail
# The command may build the file (and remove its directory first).
rbf=$(realpath -m "$1"); shift
[ "${1:-}" = -- ] && shift
dir=$(dirname "$rbf")
rm -f "$dir/bitsim.ok"
log=$(mktemp)
set +e
"$@" > "$log" 2>&1
rc=$?
set -e
s0=$(sha256sum "$rbf" 2>/dev/null | cut -d' ' -f1)
cp "$log" "$dir/bitsim-gate.log" 2>/dev/null || true
if [ "$rc" != 0 ] || grep -q 'FAIL' "$log" || [ -z "$s0" ]; then
  tail -20 "$log"
  echo "bitsim-gate: FAIL (rc $rc; log $log)"
  exit 1
fi
{ echo "sha256 $s0"; echo "how $(basename "$1") $(grep -E 'PASS|identical|differing|bitsim:' "$log" | tail -3 | tr '\n' ';')"; echo "cmd $*"; echo "date $(date -Is)"; } > "$dir/bitsim.ok"
grep -E 'PASS|identical|bitsim:|jtag:' "$log" | tail -6
echo "bitsim-gate: PASS, $dir/bitsim.ok"
