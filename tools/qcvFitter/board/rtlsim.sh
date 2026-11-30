#!/usr/bin/env bash
# The value the RTL gives: simulate a board design (iverilog, sim/tb.sv) for
# N cycles of FPGA_CLK1_50 and print its probes. Used for the expected values
# in checks/<design>.py (docs/board.md). RTLSIM_DEFS="-DBRD_ZERO_INIT" starts
# RAMs at zero, as the hardware has them after configuration.
#
#   rtlsim.sh <design> <cycles> [probe instance paths, default u_status]
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
QROOT=$(cd "$HERE/.." && pwd)
d=$1 n=$2; shift 2
DIR=$HERE/designs/$d
insts=${*:-u_status}
top=$(sed -n 's/^set_global_assignment -name TOP_LEVEL_ENTITY *"\{0,1\}\([^" ]*\).*/\1/p' "$DIR/$d.qsf" | head -1)
W=$QROOT/build/board/rtlsim/$d
mkdir -p "$W"
pr=
for i in $insts; do pr="$pr \$display(\"probe $i %b\", dut.$i.probe);"; done
iverilog -g2012 -o "$W/sim" ${RTLSIM_DEFS:-} -DTOP="$top" -DPRINT="$pr" -s tb \
  "$HERE/sim/tb.sv" "$HERE/sim/altsource_probe_stub.v" "$QROOT/src/blocks/pll/altera_pll_sim.v" \
  $(ls "$DIR"/*.sv "$DIR"/*.v 2>/dev/null) > "$W/iverilog.log" 2>&1 || { grep -v -i warning "$W/iverilog.log" >&2; exit 1; }
vvp -n "$W/sim" +cycles="$n" | grep '^probe '
