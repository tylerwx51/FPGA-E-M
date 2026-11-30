#!/usr/bin/env bash
# Build shellbits (G3) against the pinned Mistral source.
# The dev shell has no cmake, so the toolchain comes from nixpkgs.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
MISTRAL_ROOT=${MISTRAL_ROOT:-/nix/store/ysixl485l00xs6ss85rb9vprf9khrbw7-source}
xz_out=$(nix build --no-link --print-out-paths nixpkgs#xz.out)
xz_dev=$(nix build --no-link --print-out-paths nixpkgs#xz.dev)
nix shell nixpkgs#cmake nixpkgs#gnumake nixpkgs#gcc nixpkgs#python3 -c bash -c "
  export LIBRARY_PATH=$xz_out/lib CPATH=$xz_dev/include
  cmake -S '$here' -B '$here/build' -DMISTRAL_ROOT='$MISTRAL_ROOT' -DCMAKE_BUILD_TYPE=Release -Wno-dev >/dev/null
  make -C '$here/build' -j\$(nproc) shellbits 2>&1 | grep -E 'error|Built target shellbits'
"
