#!/usr/bin/env bash
# System simulation of an fdtd2d tree (any commit) with its design modules
# replaced by their Yosys netlists.
#
#   nix develop -c tools/qcvFitter/synth/simcheck.sh [project-dir] [out-dir] [target...]
#
# The commit's own Verilator testbench (sim/sim_top.sv, sim/tb.cpp) and its
# own Makefile recipes run unchanged; only the RTL under sim_top is swapped:
#   1. the project is copied to out-dir/sim-$MODE/proj (the tree is not written;
#      a missing gen/build_id.hex gets the placeholder 00000001);
#   2. every module sim_top instantiates (fdtd_core, snap, video, host_regs,
#      jtag_frame_rx, the display buffer; not the testbench's ddr_model) is
#      synthesized on its own with that instance's parameters and the same flow
#      as run.sh (flow.sh), down to MISTRAL_* / QCV_M10K cells;
#   3. build/obj/Vsim_top is built from sim_top.sv, tb.cpp, those netlists and
#      the cell models (Yosys's, with mem_sim_vl.v for the M10K write-enable fix,
#      and src/blocks/m10k/qcv_m10k_sim.v);
#   4. `make -o build/obj/Vsim_top <target>` runs the commit's recipe, which
#      compares the fields and frames bit for bit with the NumPy model
#      (scripts/compare.py).
# Targets default to `test`, plus `test-live` where the Makefile has it.
# The tier-1 testbenches dump the field RAMs by hierarchical name
# (u_core.u_ez.mem); for those the netlist gets a simulation-only shadow array
# written from the RAM's port wires (simprep.py patch -s), while all reads go
# through the netlist's M10Ks.
# MODE=rtl runs the same targets on the RTL in the copy (reference).
# QCV_BASELINE=1 as in run.sh.
# QCV_HIER=1: each module is synthesized in run.sh's hierarchical mode (D1,
# docs/modules.md); its netlist is the JSON that qcvFitter reads (kept modules
# as module definitions, hier.py ties applied), turned into Verilog by Yosys.
set -euo pipefail
# shared desktop: cap each process at 8 GB virtual (QCV_VMEM, kB)
ulimit -v "${QCV_VMEM:-8000000}"
ROOT=$(cd "$(dirname "$0")/../../.." && pwd)
PROJ=$(realpath "${1:-$ROOT/hw/fdtd2d}")
O=$(realpath -m "${2:-$PROJ/build/qcv-synth}")
shift $(( $# > 2 ? 2 : $# ))
SLANG=${SLANG:-/home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so}
MODE=${MODE:-netlist}
D=$ROOT/tools/qcvFitter/synth
S=$O/sim-$MODE
CELLS=$(dirname "$(command -v yosys)")/../share/yosys/intel_alm/common

cd "$PROJ"
[ -f gen/fdtd_pkg.sv ] || make gen > /dev/null
targets=${*:-test $(grep -q '^test-live:' Makefile && echo test-live || true)}
rm -rf "$S"; mkdir -p "$S/proj" "$S/net"
tar -C "$PROJ" --exclude=./build -cf - . | tar -C "$S/proj" -xf -
P=$S/proj
mkdir -p "$P/build"
grep -q build_id "$P/Makefile" && [ ! -f "$P/gen/build_id.hex" ] && { printf '00000001\n00000001\n' > "$P/gen/build_id.hex"; echo "placeholder gen/build_id.hex"; }

if [ "$MODE" = netlist ]; then
    . "$D/prep.sh"
    qcv_prep "$P" "$S/syn"
    . "$D/flow.sh"
    export QCV_NOIOPAD=1 SYNTH_ARGS="${SYNTH_ARGS:-} -noiopad -noclkbuf"
    python3 "$D/simprep.py" insts "$P/sim/sim_top.sv" > "$S/insts.txt"
    cat "$S/insts.txt"
    nets=""
    while read -r mod inst rest; do
        [ "$mod" = mem ] && continue
        [ "$mod" = ddr_model ] && continue          # testbench model, stays RTL
        keep="" shadow="" params=""
        for sub in $(awk -v i="$inst" '$1 == "mem" && $2 == i {print $3}' "$S/insts.txt"); do
            keep+="setattr -set keep 1 w:$sub.clk w:$sub.addr_a w:$sub.we_a w:$sub.wd_a w:$sub.addr_b w:$sub.we_b w:$sub.wd_b
"
            shadow+=" -s $sub"
        done
        for g in $rest; do [ "$g" = -G ] || params+=" -p ${g%%=*}"; done
        cat > "$S/net/$inst.ys" <<YS
$(qcv_cells_lib)
read_slang -DQCV_HEXROM $(qcv_hier_slang) --top $mod $rest $QCV_RTL
hierarchy -top $mod
$(mkdir -p "$S/net/$inst.d"; qcv_hier_plan "$mod" "$S/net/$inst.d")
$keep
$(qcv_flow "$mod")
tee -q -o $S/net/$inst.stat stat
$([ "${QCV_HIER:-0}" = 1 ] && echo "write_json $S/net/$inst.raw.json" || echo "write_verilog -noattr $S/net/$inst.v")
YS
        ( cd "$P" && /usr/bin/env time -f "yosys ($inst: $mod) wall=%es" \
            yosys -m "$SLANG" -l "$S/net/$inst.log" -q -s "$S/net/$inst.ys" )
        if [ "${QCV_HIER:-0}" = 1 ]; then
            python3 "$D/hier.py" ties "$S/net/$inst.raw.json" "$S/net/$inst.json"
            yosys -q -p "read_json $S/net/$inst.json; write_verilog -noattr $S/net/$inst.v"
        fi
        # slang names a top with parameter overrides by its module name; check
        grep -q "^module \\\\\?$mod\\b" "$S/net/$inst.v" || { echo "no module $mod in $inst.v"; exit 1; }
        python3 "$D/simprep.py" patch "$S/net/$inst.v" "$mod" $params $shadow
        nets+=" $S/net/$inst.v"
    done < "$S/insts.txt"
    python3 "$D/simprep.py" packages "$S/net/pkgs.sv" $QCV_RTL
    src="$S/net/pkgs.sv $nets $CELLS/alm_sim.v $CELLS/dff_sim.v $D/mem_sim_vl.v $D/../src/blocks/m10k/qcv_m10k_sim.v $CELLS/dsp_sim.v $CELLS/misc_sim.v"
    tbsrc=""
    for f in sim/ddr_model.sv sim/sim_top.sv; do [ -f "$P/$f" ] && tbsrc+=" $P/$f"; done
    nowarn="-Wno-fatal -Wno-lint -Wno-style -Wno-MULTIDRIVEN -Wno-UNOPTFLAT -Wno-SPECIFYIGN"
    ( cd "$P" && /usr/bin/env time -f 'verilator build wall=%es' \
        verilator --cc --exe --build -O1 -j ${QCV_JOBS:-4} --top-module sim_top $nowarn \
        -Mdir build/obj -o Vsim_top $src $tbsrc sim/tb.cpp > "$S/verilator.log" 2>&1 ) \
        || { tail -30 "$S/verilator.log"; exit 1; }
    mk="make -o build/obj/Vsim_top"
else
    mk="make"
fi

cd "$P"
rc=0
for t in $targets; do
    echo "=== $MODE: make $t"
    if /usr/bin/env time -f "make $t wall=%es" $mk "$t" > "$S/$t.log" 2>&1; then
        echo "make $t: PASS"; tail -4 "$S/$t.log"
    else
        echo "make $t: FAIL (see $S/$t.log)"; tail -15 "$S/$t.log"; rc=1
    fi
done
exit $rc
