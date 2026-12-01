#!/usr/bin/env bash
# Formal check of the A1 netlist passes (synth/qcv_area.cc, docs/area.md) on one
# module: the module is synthesized with qcvFitter's flow (synth/flow.sh) up to
# each pass, and the netlist before the pass (gold) is proven equivalent to the
# netlist after it (gate) with Yosys's equiv_make / equiv_simple / equiv_induct.
#
#   nix develop -c tools/qcvFitter/synth/equiv_a1.sh <out-dir> <top> <rtl files...>
#
# Checks:
#   regs   qcv_dsp_sclr + qcv_ff_truepol, on fine-grained FFs before dfflegalize.
#          RAM, MLAB and multiplier cells are cut (their outputs become free
#          inputs, the same in gold and gate); every register is matched by name
#          and proven by induction, so the claim checked is: each register holds
#          the same value in every cycle.
#   fold   qcv_arith_fold, after LUT mapping. Registers and blackboxes are cut
#          (outputs to inputs, inputs to outputs), the MISTRAL LUT and adder cells are
#          replaced by Yosys's simulation models: a combinational proof of every
#          register input and output port.
# qcv_m10k_outreg moves registers into a blackbox cell and is not provable this
# way; tests/a1 (bitsim with mutants) and synth/simcheck.sh cover it.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../.." && pwd)
O=$(realpath -m "$1"); TOP=$2; shift 2
RTL="$*"
SLANG=${SLANG:-/home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so}
D=$ROOT/tools/qcvFitter/synth
mkdir -p "$O"
export QCV_NOIOPAD=1 SYNTH_ARGS="${SYNTH_ARGS:-} -noiopad -noclkbuf"
. "$D/flow.sh"
flow=$(qcv_flow "$TOP")
# the flow up to (not including) a line, and from a line on
upto() { printf '%s\n' "$flow" | sed -n "/^$1\$/q;p"; }
# cut <cell types>: each cell's outputs become free inputs and its inputs
# observed outputs (the same wire names in gold and gate), then the cells go
cut() {
  local sel="$*" o="[B1DATA,B_DATA,A_RDATA,Y,Q]"
  local i="[CLK1,A1ADDR,A1DATA,A1EN,B1ADDR,B1EN,CLK0,CE,A_ADDR,A_DATA,A_WE,A_RE,B_ADDR,B_RE,B_WE,B_WDATA,A,B,CLK,DATAIN,ACLR,ENA,SCLR,SLOAD,SDATA]"
  echo "select -set cuto $sel %co1:+$o w:* %i"
  echo "select -set cuti $sel %ci1:+$i w:* %i"
  echo "expose @cuti"
  echo "expose -input @cuto"
  echo "delete $sel"
}
bb="t:MISTRAL_M10K t:QCV_M10K t:MISTRAL_MLAB t:MISTRAL_MUL*"
prove() { # gold/gate already saved as designs "gold" and "gate"
  cat <<YS
design -reset
design -copy-from gold -as gold $TOP
design -copy-from gate -as gate $TOP
equiv_make gold gate equiv
hierarchy -top equiv
equiv_struct
equiv_simple -seq 5
equiv_induct -seq 5
equiv_status -assert
YS
}
read="$(qcv_cells_lib)
read_slang --top $TOP $RTL
hierarchy -top $TOP"

# regs
cat > "$O/regs.ys" <<YS
$read
$(upto qcv_dsp_sclr)
design -save pre
qcv_dsp_sclr
qcv_ff_truepol
$(cut $bb)
techmap -map +/intel_alm/common/alm_sim.v t:MISTRAL_ALUT_ARITH
opt_clean
design -save gate
design -load pre
$(cut $bb)
techmap -map +/intel_alm/common/alm_sim.v t:MISTRAL_ALUT_ARITH
opt_clean
design -save gold
$(prove)
YS
# fold
cat > "$O/fold.ys" <<YS
$read
$(upto qcv_arith_fold)
$(cut $bb t:MISTRAL_FF)
design -save pre
qcv_arith_fold
clean
techmap -map +/intel_alm/common/alm_sim.v t:MISTRAL_ALUT* t:MISTRAL_NOT
opt_clean
design -save gate
design -load pre
techmap -map +/intel_alm/common/alm_sim.v t:MISTRAL_ALUT* t:MISTRAL_NOT
opt_clean
design -save gold
$(prove)
YS
fail=0
for c in regs fold; do
  if yosys -m "$SLANG" -q -l "$O/$c.log" -s "$O/$c.ys" > /dev/null 2>&1; then
    st=$(grep -E "Found [0-9]+ \\\$equiv cells" "$O/$c.log" | tail -1 | sed 's/^ *//')
    pass=$(grep -hoE "qcv_[a-z_0-9]+: [0-9]+ [a-zA-Z]+" "$O/$c.log" | tr '\n' ';')
    echo "$TOP $c: PASS ($st; $pass)"
  else
    echo "$TOP $c: FAIL (see $O/$c.log)"; fail=1
  fi
done
exit $fail
