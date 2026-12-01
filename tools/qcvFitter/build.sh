#!/usr/bin/env bash
# Builds qcvfitter and its unit tests, then runs them.
#
#   nix develop -c tools/qcvFitter/build.sh [--no-test | --all] [cmake args...]
#   QCV_JOBS=N sets the number of parallel compile jobs (default 4).
#
# Tests: by default the `fast` ctest label (about 8 minutes: unit tests and one
# end-to-end design per block type, tests/CMakeLists.txt); --all runs every
# test (about 55 minutes). Either way serially, as the desktop is shared.
#
# Output: tools/qcvFitter/build/qcvfitter (build/ is ignored by git).
# The dev shell has no cmake and no liblzma headers (Mistral needs both), and
# flake.nix is not ours to change, so they come from the flake's own pinned
# nixpkgs (the same store paths tools/qfit was built with).
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
MISTRAL_ROOT=${MISTRAL_ROOT:-/nix/store/ysixl485l00xs6ss85rb9vprf9khrbw7-source} # rev ebfc0dd, as qfit
BUILD=${QCV_BUILD:-$HERE/build}

if ! command -v cmake >/dev/null; then
  exec nix shell --inputs-from "$ROOT" nixpkgs#cmake -c "$0" "$@"
fi
if [ -z "${QCV_XZ_DONE:-}" ]; then
  mapfile -t xz < <(nix build --inputs-from "$ROOT" --no-link --print-out-paths nixpkgs#xz.dev nixpkgs#xz.out)
  export CPATH="${xz[0]}/include${CPATH:+:$CPATH}"
  export LIBRARY_PATH="${xz[1]}/lib${LIBRARY_PATH:+:$LIBRARY_PATH}"
  export QCV_XZ_DONE=1
fi

test=1 label=(-L fast)
args=()
for a in "$@"; do
  case "$a" in
    --no-test) test=0 ;;
    --all) label=() ;;
    *) args+=("$a") ;;
  esac
done
cmake -S "$HERE" -B "$BUILD" -DMISTRAL_ROOT="$MISTRAL_ROOT" -DCMAKE_BUILD_TYPE=Release "${args[@]}" >/dev/null
# The machine is shared by several agents: 4 jobs unless QCV_JOBS says otherwise.
cmake --build "$BUILD" -j"${QCV_JOBS:-4}"
if [ "$test" = 1 ]; then
  ctest --test-dir "$BUILD" --output-on-failure "${label[@]}"
fi
