#!/usr/bin/env bash
# Records the project's HPS/DDR shell image (H1, docs/hps.md) from an existing
# Quartus fit. No Quartus is run: the fit and its uncompressed .rbf exist.
#   tools/qcvFitter/shell/record.sh [<main checkout>]
# Source: hw/fdtd2d's qfit base (G3's fit E, Quartus 25.1, 27 Nov), uncompressed;
# pins and .qsys from the same project. ddr_test (G3's fit H) gives the same key.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
main=${1:-/home/tyler/.t3/projects/fpga-cpu}
q=$here/../build/qcvfitter
"$q" shell extract "$main/hw/fdtd2d/build/qfit-base/base.rbf" \
  --pin "$main/hw/fdtd2d/output_files/fdtd2d.pin" \
  --qsys "$main/hw/fdtd2d/soc_system.qsys" \
  -o "$here/soc_system.shell"
