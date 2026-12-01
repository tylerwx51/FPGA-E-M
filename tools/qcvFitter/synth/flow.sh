# Yosys script for qcvFitter: synth_intel_alm -family cyclonev with extra
# passes in its coarse step. Sourced by run.sh and engine.sh.
#
#   qcv_flow <top>    prints the script (run it after the design is read)
# QCV_NOIOPAD=1 skips I/O buffer insertion, for a module synthesized alone
# (put -noiopad -noclkbuf in SYNTH_ARGS as well).
#
# The coarse step is written out here (it is synth_intel_alm's own, as listed
# by `yosys -h synth_intel_alm` for 0.71) so passes can go in before alumacc;
# begin and map_bram.. still run inside synth_intel_alm.
# QCV_BASELINE=1 gives the unmodified synth_intel_alm flow for comparison;
# QCV_NO_CMPCONST=1 / QCV_NO_ADDLSB=1 leave out one of the two maps.
# A1 (docs/area.md): map_ffs and map_luts are written out too, for the area
# passes of the Yosys plugin synth/qcv_area.cc (built on first use, qcv_plugin).
# Off switches: QCV_NO_BINADD (carry-save trees as before), QCV_NO_DSPSCLR,
# QCV_NO_TRUEPOL, QCV_NO_OUTREG, QCV_NO_ARITHFOLD; QCV_A1_OFF=1 sets all five,
# which gives the flow before A1 cell for cell.
# Q1 (docs/timing.md): QCV_NO_MACCMAP=1 leaves the multi-operand sums that A1's qcv_sumtree
# did not take to Yosys's generic lowering (LUT ripple adders) instead of carry-save + Sklansky.
QCV_SYNTH_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

qcv_flow() {
    local top=$1 d=$QCV_SYNTH_DIR
    if [ "${QCV_BASELINE:-0}" = 1 ]; then
        echo "synth_intel_alm -family cyclonev -top $top ${SYNTH_ARGS:-}"
        return
    fi
    if [ "${QCV_A1_OFF:-0}" = 1 ]; then
        local QCV_NO_BINADD=1 QCV_NO_DSPSCLR=1 QCV_NO_TRUEPOL=1 QCV_NO_OUTREG=1 QCV_NO_ARITHFOLD=1
    fi
    local mul="techmap -map +/mul2dsp.v"
    local plug
    # a failed build leaves a command Yosys does not know, so the run stops there
    plug=$(qcv_plugin) || plug="qcv_plugin_build_failed"
    cat <<EOF
$plug
synth_intel_alm -family cyclonev -top $top ${SYNTH_ARGS:-} -run begin:coarse
proc -latches error
check
flatten
tribuf -logic
deminout
opt_expr
check
opt_clean
opt -nodffe -nosdff
fsm
opt
wreduce
peepopt
opt_clean
share
# qcv: wide compares with a constant side -> LUT logic (cmp2lut below takes <= 6 bits)
${QCV_NO_CMPCONST:+# }techmap -map $d/cmpconst.v
# qcv: adders whose low bits add a constant zero -> shorter carry chain
${QCV_NO_ADDLSB:+# }techmap -map $d/addlsb.v
opt_expr
opt_clean
wreduce
techmap -map +/cmp2lut.v -D LUT_WIDTH=6
opt_expr
opt_clean
$mul -D DSP_A_MAXWIDTH=27 -D DSP_B_MAXWIDTH=27 -D DSP_A_MINWIDTH=19 -D DSP_B_MINWIDTH=4 -D DSP_NAME=__MUL27X27
chtype -set \$mul t:\$__soft_mul
$mul -D DSP_A_MAXWIDTH=27 -D DSP_B_MAXWIDTH=27 -D DSP_A_MINWIDTH=4 -D DSP_B_MINWIDTH=19 -D DSP_NAME=__MUL27X27
chtype -set \$mul t:\$__soft_mul
$mul -D DSP_A_MAXWIDTH=18 -D DSP_B_MAXWIDTH=18 -D DSP_A_MINWIDTH=10 -D DSP_B_MINWIDTH=4 -D DSP_NAME=__MUL18X18
chtype -set \$mul t:\$__soft_mul
$mul -D DSP_A_MAXWIDTH=18 -D DSP_B_MAXWIDTH=18 -D DSP_A_MINWIDTH=4 -D DSP_B_MINWIDTH=10 -D DSP_NAME=__MUL18X18
chtype -set \$mul t:\$__soft_mul
$mul -D DSP_A_MAXWIDTH=9 -D DSP_B_MAXWIDTH=9 -D DSP_A_MINWIDTH=4 -D DSP_B_MINWIDTH=4 -D DSP_NAME=__MUL9X9
chtype -set \$mul t:\$__soft_mul
# qcv (A1): sums of three or more variable operands stay binary adders on carry
# chains, not carry-save LUT trees (qcv_sumtree marks them, synth/addalu.v maps them)
${QCV_NO_BINADD:+# }qcv_sumtree -min 3
${QCV_NO_BINADD:+# }techmap -map $d/addalu.v a:qcv_binadd
alumacc
# qcv (Q1): sums of three or more operands (\$macc, e.g. the curl (a - b) - (c - d)) -> a
# carry-save layer and one final adder in LUTs as a Sklansky prefix adder (log depth). Left as
# \$macc they became LUT ripple adders (one LUT level per bit); on carry chains they routed
# badly (docs/timing.md 3.2)
${QCV_NO_MACCMAP:+# }maccmap
${QCV_NO_MACCMAP:+# }techmap -map +/techmap.v -map +/choices/sklansky.v t:\$alu n:*maccmap* %i
${QCV_NOIOPAD:+# }iopadmap -bits -outpad MISTRAL_OB I:PAD -inpad MISTRAL_IB O:PAD -toutpad MISTRAL_IO OE:O:PAD -tinoutpad MISTRAL_IO OE:O:I:PAD A:top
techmap -map +/intel_alm/common/arith_alm_map.v -map +/intel_alm/common/dsp_map.v
opt
memory -nomap
opt_clean
# qcv (G1b): small ROMs -> LUT logic (256 x 6 case ROMs would take a whole M10K each)
${QCV_NO_ROMLUT:+# }memory_map t:\$mem_v2 r:WR_PORTS=0 %i r:SIZE<=256 %i r:WIDTH<=8 %i
# qcv (G1b): one write and two read ports -> true dual port M10K (QCV_M10K MODE TDP);
# memory_bram would build a copy of the RAM per read port
${QCV_NO_TDP:+# }memory_libmap -lib $d/m10k_qcv.txt t:\$mem_v2 r:RD_PORTS>1 %i r:SIZE>32 %i
${QCV_NO_TDP:+# }techmap -map $d/m10k_qcv_map.v
opt_clean
synth_intel_alm -family cyclonev -top $top ${SYNTH_ARGS:-} -run map_bram:map_lutram
# qcv (G1b): what memory_bram left that is deeper than one MLAB: RAMs written on
# one clock and read on another -> simple dual port M10K with two clocks (QCV_M10K MODE SDP, RDCLK 1)
${QCV_NO_DC:+# }memory_libmap -lib $d/m10k_qcv.txt t:\$mem_v2 r:SIZE>32 %i
${QCV_NO_DC:+# }techmap -map $d/m10k_qcv_map.v
synth_intel_alm -family cyclonev -top $top ${SYNTH_ARGS:-} -run map_lutram:map_ffs
# map_ffs, written out (synth_intel_alm's own for 0.71) so that the A1 register
# passes (synth/qcv_area.cc, docs/area.md) see fine-grained FFs with their init
# values, before dfflegalize stores sync-set registers inverted and dff_map drops
# the init attributes
check -latchonly -assert
techmap
${QCV_NO_DSPSCLR:+# }qcv_dsp_sclr
${QCV_NO_TRUEPOL:+# }qcv_ff_truepol
${QCV_NO_OUTREG:+# }qcv_m10k_outreg
dfflegalize -cell \$_DFFE_PN0P_ 0 -cell \$_SDFFCE_PP0P_ 0
techmap -map +/intel_alm/common/dff_map.v
opt -full -undriven -mux_undef
clean -purge
$(case " ${SYNTH_ARGS:-} " in *" -noclkbuf "*) ;; *) echo "clkbufmap -buf MISTRAL_CLKBUF Q:A";; esac)
# map_luts, written out (synth_intel_alm's own for 0.71) for the LUT costs:
# QCV_ABC_LUTS gives abc9 -luts (cost per LUT size 1..6); empty: the stock -maxlut 6
techmap -map +/intel_alm/common/abc9_map.v
abc9 $( [ -n "${QCV_ABC_LUTS:-}" ] && echo "-luts $QCV_ABC_LUTS" || echo "-maxlut 6") -W 600
techmap -map +/intel_alm/common/abc9_unmap.v
techmap -map +/intel_alm/common/alm_map.v
opt -fast
autoname
clean
# qcv (A1): LUTs that only feed adder operands go into the adders' own LUTs
${QCV_NO_ARITHFOLD:+# }qcv_arith_fold
${QCV_NO_ARITHFOLD:+# }clean
synth_intel_alm -family cyclonev -top $top ${SYNTH_ARGS:-} -run check:
EOF
}

# The A1 Yosys plugin (synth/qcv_area.cc), built on first use into
# build/yosys-plugin/ next to the fitter's build directory (QCV_PLUGIN overrides
# the path). Prints the `plugin -i` line for the script.
qcv_plugin() {
    local src=$QCV_SYNTH_DIR/qcv_area.cc
    local so=${QCV_PLUGIN:-$QCV_SYNTH_DIR/../build/yosys-plugin/qcv_area.so}
    if [ ! -f "$so" ] || [ "$src" -nt "$so" ]; then
        mkdir -p "$(dirname "$so")"
        local tmp="$so.$$.tmp.so"
        yosys-config --build "$tmp" "$src" >&2 || { rm -f "$tmp"; echo "qcv_plugin: build of $src failed" >&2; return 1; }
        mv -f "$tmp" "$so"
    fi
    echo "plugin -i $so"
}

# Yosys commands that declare qcvFitter's own cells (QCV_M10K) as library modules;
# run them before the design is read.
# Without Yosys's own cell library read first, synth_intel_alm's later `opt -full`
# merges M10Ks whose only difference is their write data (seen on a RAM
# synthesized alone in simcheck.sh: 64 MISTRAL_M10K became one, then none).
qcv_cells_lib() {
    echo "read_verilog -lib +/intel_alm/common/alm_sim.v +/intel_alm/common/misc_sim.v"
    echo "read_verilog -lib $QCV_SYNTH_DIR/../src/blocks/m10k/qcv_m10k_sim.v"
}

# ---- D1 hierarchical mode (QCV_HIER=1; docs/modules.md). Each prints nothing
# when the mode is off, so the flat flow is unchanged.
# read_slang option: one module per instance, so hier.py can group them by content
qcv_hier_slang() { [ "${QCV_HIER:-0}" = 1 ] && echo "--keep-hierarchy" || true; }
# after `hierarchy -top`: pick the kept modules (hier.py plan), one module per
# variant, keep_hierarchy on them; flatten then stops at their boundaries
qcv_hier_plan() {
    [ "${QCV_HIER:-0}" = 1 ] || return 0
    local top=$1 out=$2
    cat <<YS
# --- D1: hierarchical mode (synth/hier.py)
proc
write_json $out/hier_elab.json
!python3 $QCV_SYNTH_DIR/hier.py plan $out/hier_elab.json $top $out/hier_plan
script $out/hier_plan.ys
# --- end D1
YS
}
# file name for write_json: the raw netlist before qcv_hier_ties in hierarchical mode
qcv_hier_out() { [ "${QCV_HIER:-0}" = 1 ] && echo "${1%.json}.raw.json" || echo "$1"; }
# after Yosys: driver cells for constant/open inputs of kept instances (hier.py ties)
qcv_hier_ties() {
    [ "${QCV_HIER:-0}" = 1 ] || return 0
    python3 "$QCV_SYNTH_DIR/hier.py" ties "$1/${2%.json}.raw.json" "$1/$2"
}
