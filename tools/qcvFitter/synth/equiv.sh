#!/usr/bin/env bash
# Formal check that qcvFitter's extra maps (cmpconst.v, addlsb.v) keep each
# module's function: Yosys equiv_opt (equiv_make / equiv_simple / equiv_induct)
# between the module after synth_intel_alm's coarse steps up to `share` and the
# same module after the two maps.
#
#   nix develop -c tools/qcvFitter/synth/equiv.sh [project-dir] [out-dir] [module...]
#
# RAMs and ROMs (memories over 16 words) are cut out and their read data become
# free inputs: the maps do not touch them, and expanding 86 kbit of delay line
# or the source tables into FFs makes the proof slow. Smaller memories
# (register arrays) become FFs. fdtd_core itself (32 engines, wide FIFOs) is covered by
# simcheck.sh instead. Default modules: fdtd_engine fdtd_srcgen video snap
# jtag_frame_rx host_regs adv7513_init.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../.." && pwd)
PROJ=$(realpath "${1:-$ROOT/hw/fdtd2d}")
O=$(realpath -m "${2:-$PROJ/build/qcv-synth}")
shift $(( $# > 2 ? 2 : $# ))
MODS=${*:-fdtd_engine fdtd_srcgen video snap jtag_frame_rx host_regs adv7513_init}
SLANG=${SLANG:-/home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so}
D=$ROOT/tools/qcvFitter/synth
mkdir -p "$O/equiv"
cd "$PROJ"
[ -f gen/fdtd_pkg.sv ] || make gen
[ -f "$O/build_id.hex" ] || printf '00000001\n00000001\n' > "$O/build_id.hex"
sed -e 's/`ifdef VERILATOR/`ifdef QCV_HEXROM/' \
    -e "s|\$readmemh({INIT, \".hex\"}, mem)|\$readmemh(INIT == \"gen/build_id\" ? \"$O/build_id.hex\" : {INIT, \".hex\"}, mem)|" \
    rtl/rom.sv > "$O/equiv/rom.sv"
rtl="gen/fdtd_pkg.sv rtl/host_if.sv rtl/snap.sv rtl/ram_tdp.sv $O/equiv/rom.sv rtl/fifo.sv rtl/fdtd_engine.sv rtl/fdtd_srcgen.sv rtl/fdtd_core.sv rtl/video.sv rtl/adv7513_init.sv"

fail=0
for m in $MODS; do
    # register arrays (written, <= 16 entries: cz, cm, FIFO queues) become FFs;
    # RAMs and ROMs leave, their read data becoming free inputs
    mem='memory -nomap
memory_map t:$mem_v2 r:SIZE<17 %i r:WR_PORTS>0 %i
select -set rd t:$mem_v2 %co1:+[RD_DATA] w:* %i
expose -input @rd
delete t:$mem_v2'
    cat > "$O/equiv/$m.ys" <<YS
read_slang -DQCV_HEXROM --top $m $rtl
hierarchy -top $m
proc; flatten; opt_expr; opt_clean; opt -nodffe -nosdff; fsm; opt; wreduce; peepopt; opt_clean; share
$mem
opt_clean
check -assert
tee -o $O/equiv/$m.cells select -count t:\$lt t:\$le t:\$gt t:\$ge t:\$add t:\$sub
equiv_opt -assert techmap -map $D/cmpconst.v -map $D/addlsb.v
YS
    if /usr/bin/env time -f "%es" -o "$O/equiv/$m.time" yosys -m "$SLANG" -q -l "$O/equiv/$m.log" -s "$O/equiv/$m.ys" > /dev/null 2>&1; then
        n=$(grep -c "Using template.*_qcv_" "$O/equiv/$m.log" || true)
        st=$(grep -A1 "Found .* \$equiv cells" "$O/equiv/$m.log" | tail -1 | sed 's/^ *//')
        echo "$m: PASS ($n map templates used; $st) $(cat "$O/equiv/$m.time")"
    else
        echo "$m: FAIL (see $O/equiv/$m.log)"; fail=1
    fi
done
exit $fail
