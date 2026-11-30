#!/usr/bin/env bash
# G4: Yosys synthesis of one fdtd2d commit tree, generalised from
# tools/qcvFitter/synth/run.sh (same flow, same black boxes, same stubs).
#
#   nix develop -c tools/qcvFitter/gates/G4/synth.sh <project-dir> <out-dir>
#
# Differences from the baseline:
#   - top module and RTL list come from the commit's fdtd2d.qsf
#     (TOP_LEVEL_ENTITY, SYSTEMVERILOG_FILE/VERILOG_FILE), not a fixed list;
#   - rom.sv gets the `ifdef VERILATOR -> QCV_HEXROM rename only if it has that guard
#     (8703173's rom.sv loads .hex unconditionally);
#   - if a ROM init file the RTL names is missing (gen/build_id.hex at the HPS
#     commits, whose build_id.py hashes the untracked soc_system.qip), a
#     placeholder ID 00000001 is written to <out-dir>/gen and the RTL copy points there;
#   - an extra elaboration pass without flattening (elab.json): memories
#     before mapping ($mem_v2) and the parameterised module variants.
#   - FLOW=fixed: vendor stubs read as parametric -lib black boxes after
#     read_slang, parameters kept, (* keep *) on the vendor cells. The baseline's
#     single non-parametric black box cuts width-parameterised ports to one
#     width (u_pll.outclk 2->1, u_snap_vjtag.ir_in 2->1); with ir_in[1] gone the
#     snap logic folds to constants and opt_clean deletes u_snap_vjtag.
#     FLOW=baseline (default) reproduces tools/qcvFitter/synth/run.sh.
# Writes: elab.log elab.json yosys.log stat.txt fdtd2d.json files.txt notes.txt
set -uo pipefail
ROOT=$(cd "$(dirname "$0")/../../../.." && pwd)
PROJ=$(realpath "$1")
O=$(realpath -m "$2")
SLANG=${SLANG:-/home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so}
STUBS=$ROOT/tools/qfit/yosys/stubs.sv
mkdir -p "$O/gen" "$O/rtl"
: > "$O/notes.txt"
cd "$PROJ"

top=$(sed -nE 's/^\s*set_global_assignment\s+-name\s+TOP_LEVEL_ENTITY\s+"?([^" ]+)"?.*/\1/p' fdtd2d.qsf | head -1)
mapfile -t src < <(sed -nE 's/^\s*set_global_assignment\s+-name\s+(SYSTEMVERILOG|VERILOG)_FILE\s+"?([^" ]+)"?.*/\2/p' fdtd2d.qsf)
printf '%s\n' "$top" "${src[@]}" > "$O/files.txt"

rtl=""
for f in "${src[@]}"; do
  if [ ! -f "$f" ]; then echo "missing source $f" >> "$O/notes.txt"; continue; fi
  c="$f"
  if [ "$(basename "$f")" = rom.sv ] && grep -q '`ifdef VERILATOR' "$f"; then
    sed 's/`ifdef VERILATOR/`ifdef QCV_HEXROM/' "$f" > "$O/rtl/rom.sv"; c="$O/rtl/rom.sv"
    echo "rom.sv: VERILATOR guard renamed to QCV_HEXROM in a copy" >> "$O/notes.txt"
  fi
  # ROM init paths named in the RTL ("gen/xxx" base names) that do not exist
  for b in $(grep -oE '\.INIT\("gen/[A-Za-z0-9_]+"\)' "$f" | sed -E 's/.*"(gen\/[A-Za-z0-9_]+)".*/\1/' | sort -u); do
    if [ ! -f "$b.hex" ] && [ ! -f "$b" ]; then
      echo 00000001 > "$O/$b.hex"; echo "  00000001" > /dev/null
      [ "$c" = "$f" ] && { mkdir -p "$O/$(dirname "$f")"; cp "$f" "$O/$f"; c="$O/$f"; }
      sed -i "s#\"$b\"#\"$O/$b\"#" "$c"
      echo "$b.hex missing (make gen does not produce it here): placeholder 00000001 in $O/$b.hex" >> "$O/notes.txt"
    fi
  done
  rtl="$rtl $c"
done

bb="--blackboxed-module soc_system --blackboxed-module altera_pll --blackboxed-module sld_virtual_jtag --blackboxed-module altsource_probe"
unset_p="sld_auto_instance_index sld_instance_index sld_ir_width instance_id probe_width source_width source_initial_value enable_metastability fractional_vco_multiplier reference_clock_frequency operation_mode number_of_clocks output_clock_frequency0 phase_shift0 duty_cycle0 output_clock_frequency1 phase_shift1 duty_cycle1 pll_type pll_subtype"
sp="setparam"; for p in $unset_p; do sp="$sp -unset $p"; done

# Pass 1: elaborate (slang flattens), infer memories but do not map them. ONLY=elab stops here.
/usr/bin/env time -f 'elab wall=%es maxrss=%MkB' -o "$O/elab.time" yosys -m "$SLANG" -l "$O/elab.log" -q -p "
  read_slang -DQCV_HEXROM --top $top $bb $STUBS $rtl
  hierarchy -top $top
  proc; opt_clean; memory -nomap; opt_clean
  tee -q -o $O/elab_stat.txt stat
  write_json $O/elab.json"
echo "elab rc=$?" >> "$O/notes.txt"
[ "${ONLY:-}" = elab ] && exit 0

# Pass 2: synthesis.
if [ "${FLOW:-baseline}" = fixed ]; then
  rd="read_slang -DQCV_HEXROM --top $top $bb $STUBS $rtl
  read_verilog -sv -lib $STUBS
  hierarchy -top $top
  setattr -set keep 1 t:altsource_probe t:sld_virtual_jtag t:altera_pll t:soc_system"
else
  rd="read_slang -DQCV_HEXROM --top $top $bb $STUBS $rtl
  $sp */t:altsource_probe */t:sld_virtual_jtag */t:altera_pll"
fi
/usr/bin/env time -f 'yosys wall=%es maxrss=%MkB' -o "$O/synth.time" yosys -m "$SLANG" -l "$O/yosys.log" -q -p "
  read_verilog -lib +/intel_alm/common/alm_sim.v +/intel_alm/common/misc_sim.v
  $rd
  synth_intel_alm -family cyclonev -top $top ${SYNTH_ARGS:-}
  tee -q -o $O/stat.txt stat
  write_json $O/fdtd2d.json"
rc=$?
echo "synth (${FLOW:-baseline}) rc=$rc" >> "$O/notes.txt"
cat "$O/synth.time" "$O/notes.txt"
exit $rc
