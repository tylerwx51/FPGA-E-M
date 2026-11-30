#!/usr/bin/env bash
# Build g2tiles. Run from the repo root inside the flake shell:
#   nix develop -c tools/qcvFitter/gates/G2/build.sh
# cmake and the xz headers are not in the dev shell, so they come from the
# flake's nixpkgs (same store paths tools/qfit was built with).
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../../../.." && pwd)
MISTRAL_ROOT=${MISTRAL_ROOT:-/nix/store/ysixl485l00xs6ss85rb9vprf9khrbw7-source}
read -r xzdev xzout cmakep < <(nix build --inputs-from "$root" nixpkgs#xz.dev nixpkgs#xz.out nixpkgs#cmake \
  --no-link --print-out-paths | tr "\n" " "; echo)
export CPATH="$xzdev/include${CPATH:+:$CPATH}"
export LIBRARY_PATH="$xzout/lib${LIBRARY_PATH:+:$LIBRARY_PATH}"
"$cmakep/bin/cmake" -S "$here" -B "$here/build" -DMISTRAL_ROOT="$MISTRAL_ROOT" -Wno-author >/dev/null
make -C "$here/build" -j"$(nproc)" g2tiles
