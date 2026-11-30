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
${QCV_NOIOPAD:+# }iopadmap -bits -outpad MISTRAL_OB I:PAD -inpad MISTRAL_IB O:PAD -toutpad MISTRAL_IO OE:O:PAD -tinoutpad MISTRAL_IO OE:O:I:PAD A:top
techmap -map +/intel_alm/common/arith_alm_map.v -map +/intel_alm/common/dsp_map.v
opt
memory -nomap
opt_clean
synth_intel_alm -family cyclonev -top $top ${SYNTH_ARGS:-} -run map_bram:
EOF
}
