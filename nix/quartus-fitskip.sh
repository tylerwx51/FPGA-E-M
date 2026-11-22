# quartus_sh wrapper: skip the fitter when only ROM contents changed.
#
# Installed over quartus-prime-lite's bin/quartus_sh by nix/quartus-fitskip.nix.
#
# Intercepts exactly `quartus_sh --flow compile <proj> [-c <rev>]`; every other
# invocation goes straight to the real quartus_sh. After a successful full
# compile it records hashes of the logic inputs (the .qsf and every *_FILE it
# lists), of the ROM init files (*.mif in the project) and of the .sof. On the
# next compile, if the logic inputs and .sof are unchanged and only .mif
# contents differ, it skips synthesis and the fitter and runs
# `quartus_cdb --update_mif` + `quartus_asm` instead (under a minute instead of
# about 7.5). Placement and timing are unchanged because the netlist is.
# QUARTUS_FULL_FIT=1 forces the normal full flow.

# real_bin (the unwrapped Quartus bin/ directory) is prepended by quartus-fitskip.nix.
real=$real_bin/quartus_sh
bin=$real_bin

# Pass through anything that is not a plain project compile.
proj="" rev=""
if [ "$#" -eq 3 ] && [ "$1" = "--flow" ] && [ "$2" = "compile" ]; then
  proj=$3; rev=$3
elif [ "$#" -eq 5 ] && [ "$1" = "--flow" ] && [ "$2" = "compile" ] && [ "$4" = "-c" ]; then
  proj=$3; rev=$5
fi
proj=$(basename "$proj" .qpf)
if [ -z "$proj" ] || [ ! -f "$rev.qsf" ]; then
  exec "$real" "$@"
fi

out=$(sed -n 's/^[[:space:]]*set_global_assignment[[:space:]]\+-name[[:space:]]\+PROJECT_OUTPUT_DIRECTORY[[:space:]]\+"\{0,1\}\([^"[:space:]]*\).*/\1/p' "$rev.qsf" | tail -n 1)
[ -n "$out" ] || out=.
stamp="$out/.fit_stamp"
sof="$out/$rev.sof"

# Logic inputs: the qsf/qpf plus every *_FILE the qsf lists, minus ROM data.
logic_files() {
  echo "$rev.qsf"
  if [ -f "$proj.qpf" ]; then echo "$proj.qpf"; fi
  grep -E '^[[:space:]]*set_global_assignment[[:space:]]+-name[[:space:]]+[A-Z_]*_FILE[[:space:]]' "$rev.qsf" \
    | sed 's/.*_FILE[[:space:]]\+"\{0,1\}\([^"[:space:]]*\).*/\1/' \
    | grep -vE '\.(mif|hex)$' || true
}
# ROM contents: every .mif in the project tree outside Quartus' own dirs.
rom_files() {
  find . -name '*.mif' -not -path './db/*' -not -path './incremental_db/*' \
    -not -path "./$out/*" -not -path "$out/*" | sed 's|^\./||' | sort
}

record() {
  mkdir -p "$stamp"
  logic_files | xargs sha256sum -- > "$stamp/logic.sha256"
  rom_files > "$stamp/rom.list"
  if [ -s "$stamp/rom.list" ]; then
    xargs sha256sum -- < "$stamp/rom.list" > "$stamp/rom.sha256"
  else
    : > "$stamp/rom.sha256"
  fi
  sha256sum -- "$sof" > "$stamp/sof.sha256"
}

full_fit() {
  rm -rf "$stamp"
  rc=0
  "$real" "$@" || rc=$?
  if [ "$rc" -eq 0 ]; then record; fi
  exit "$rc"
}

if [ "${QUARTUS_FULL_FIT:-0}" = "1" ]; then
  echo "quartus_sh wrapper: QUARTUS_FULL_FIT=1, running the full flow with the fitter." >&2
  full_fit "$@"
fi

# A ROM-only update needs a previous successful full fit to patch, and
# the .sof must still be the one this wrapper produced (not a GUI build).
if [ ! -f "$stamp/logic.sha256" ] || [ ! -f "$sof" ] || [ ! -d db ] \
   || ! sha256sum --quiet --status -c "$stamp/logic.sha256" 2>/dev/null \
   || ! sha256sum --quiet --status -c "$stamp/sof.sha256" 2>/dev/null \
   || [ "$(rom_files)" != "$(cat "$stamp/rom.list")" ]; then
  full_fit "$@"
fi

changed=$(sha256sum -c "$stamp/rom.sha256" 2>/dev/null | sed -n 's/: FAILED$//p' || true)
if [ -z "$changed" ]; then
  echo "quartus_sh wrapper: nothing changed since the last full fit; $sof is up to date." >&2
  echo "                    Run 'make fit' (QUARTUS_FULL_FIT=1) to force a full compile." >&2
  exit 0
fi

warn() {
  {
    echo
    echo "############################################################################"
    echo "WARNING: NOT running the fitter. Fitting is disabled for layout/ROM-only"
    echo "changes, and only these ROM init files changed since the last full fit:"
    while IFS= read -r f; do echo "    $f"; done <<< "$changed"
    echo "The previous placement and routing were reused and the new ROM contents"
    echo "were patched into $sof (quartus_cdb --update_mif + quartus_asm)."
    echo "To rerun the fitter separately, run:  make fit"
    echo "    (or: QUARTUS_FULL_FIT=1 quartus_sh --flow compile $proj)"
    echo "############################################################################"
    echo
  } >&2
}
warn
if "$bin/quartus_cdb" "$proj" -c "$rev" --update_mif && "$bin/quartus_asm" "$proj" -c "$rev"; then
  mkdir -p "$stamp"
  xargs sha256sum -- < "$stamp/rom.list" > "$stamp/rom.sha256"
  sha256sum -- "$sof" > "$stamp/sof.sha256"
  warn
  exit 0
fi
echo "quartus_sh wrapper: ROM update failed; falling back to the full flow with the fitter." >&2
full_fit "$@"
