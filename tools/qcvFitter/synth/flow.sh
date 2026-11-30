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
# QCV_NO_CMPCONST=1 / QCV_NO_ADDLSB=1 leave out one of the two maps; QCV_NO_MACCMAP=1
# leaves multi-operand sums to Yosys's generic lowering (LUT ripple adders).
QCV_SYNTH_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

qcv_flow() {
    local top=$1 d=$QCV_SYNTH_DIR
    if [ "${QCV_BASELINE:-0}" = 1 ]; then
        echo "synth_intel_alm -family cyclonev -top $top ${SYNTH_ARGS:-}"
        return
    fi
    local mul="techmap -map +/mul2dsp.v"
    cat <<EOF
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
synth_intel_alm -family cyclonev -top $top ${SYNTH_ARGS:-} -run map_lutram:
EOF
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
