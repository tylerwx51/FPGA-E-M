# Source list of an fdtd2d tree for Yosys. Sourced by run.sh and simcheck.sh.
#
#   qcv_prep <project-dir> <out-dir>
#
# Sets QCV_TOP (TOP_LEVEL_ENTITY from fdtd2d.qsf) and QCV_RTL (the .qsf's
# SYSTEMVERILOG_FILE / VERILOG_FILE list, in order, absolute paths). Design
# sources are never edited; where a change is needed, a copy goes to
# <out-dir>/src and QCV_RTL names the copy:
#   - rom.sv loads its .hex only under `ifdef VERILATOR (from 3742404 on): the
#     copy renames the guard to QCV_HEXROM (8703173's rom.sv has no guard and is
#     used as it is);
#   - a ROM init file the RTL names that the tree does not have (gen/build_id.hex
#     at the HPS commits: build_id.py hashes the untracked soc_system.qip) gets
#     a placeholder 00000001 in <out-dir>/gen, and the copy points there. Its
#     value only fills a 32-bit status ROM. QCV_NOTES lists what was done.
qcv_prep() {
    local proj=$1 o=$2 f c b base
    QCV_TOP=$(sed -nE 's/^\s*set_global_assignment\s+-name\s+TOP_LEVEL_ENTITY\s+"?([^" ]+)"?.*/\1/p' "$proj/fdtd2d.qsf" | head -1)
    local src
    mapfile -t src < <(sed -nE 's/^\s*set_global_assignment\s+-name\s+(SYSTEMVERILOG|VERILOG)_FILE\s+"?([^" ]+)"?.*/\2/p' "$proj/fdtd2d.qsf")
    mkdir -p "$o/src" "$o/gen"
    QCV_RTL="" QCV_NOTES=""
    for f in "${src[@]}"; do
        [ -f "$proj/$f" ] || { echo "qcv_prep: missing source $f" >&2; return 1; }
        c=$proj/$f
        if [ "$(basename "$f")" = rom.sv ] && grep -q '`ifdef VERILATOR' "$c"; then
            sed 's/`ifdef VERILATOR/`ifdef QCV_HEXROM/' "$c" > "$o/src/rom.sv"; c=$o/src/rom.sv
            QCV_NOTES+="rom.sv: VERILATOR guard renamed to QCV_HEXROM in a copy; "
        fi
        for b in $(grep -oE '\.INIT\("gen/[A-Za-z0-9_.]+"\)' "$c" | sed -E 's/.*"(gen\/[A-Za-z0-9_.]+)".*/\1/' | sort -u); do
            base=${b%.hex}
            [ -f "$proj/$base.hex" ] && continue
            printf '00000001\n00000001\n' > "$o/$base.hex"
            if [ "$c" = "$proj/$f" ]; then cp "$c" "$o/src/$(basename "$f")"; c=$o/src/$(basename "$f"); fi
            sed -i "s#\"$base\"#\"$o/$base\"#" "$c"
            QCV_NOTES+="$base.hex missing: placeholder 00000001 in $o/$base.hex; "
        done
        QCV_RTL+=" $c"
    done
    printf '%s\n' "top $QCV_TOP" "rtl$QCV_RTL" "notes $QCV_NOTES" > "$o/files.txt"
}
