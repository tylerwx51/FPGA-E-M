#!/usr/bin/env bash
# Load a qfit bitstream over JTAG (volatile, like `make program`):
#   qfit-program.sh <fdtd2d.jam> [cable index, default 1]
# quartus_pgm only takes .sof files, so qfit writes a JAM/STAPL player file
# (rbf2jam.py) and quartus_jli plays it.
#
# quartus_jli needs the whole JTAG chain. If the fdtd2d web server
# (tools/fdtd2d-server) holds it, the server is paused and its quartus_stp
# link dropped for the few seconds this takes; when resumed it reconnects
# by itself.
set -euo pipefail
jam=$1
cable=${2:-1}
srv=$(pgrep -f "python3.* .*fdtd2d-server/server.py" | head -1 || true)
resume() { [ -n "$srv" ] && kill -CONT "$srv" 2>/dev/null || true; }
trap resume EXIT
if [ -n "$srv" ]; then
  kill -STOP "$srv"
  pkill -f "quartus_stp -t .*host_[j]tag" || true
  sleep 1
fi
set +e
log=$(quartus_jli -c "$cable" -a CONFIGURE "$jam" 2>&1)
rc=$?
set -e
echo "$log" | grep -v "Info" || true
exit $rc
