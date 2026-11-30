# qcvFitter's handling of the vendor modules in the Yosys flow (B5,
# docs/jtag.md). Sourced by synth/run.sh after it has set ROOT, rtl, bb and
# STUBS; it changes them so that
#   - sld_virtual_jtag and altsource_probe come from qcvFitter's library
#     (ip/jtag) and are synthesized, not black boxes;
#   - the black boxes that remain (altera_pll, soc_system) are declared by
#     synth/vendor_bb.sv, not tools/qfit/yosys/stubs.sv (full-length string
#     parameters), plus the hub placeholder and the hard JTAG cell;
# and defines qcv_jtag_hub, which prints the Yosys commands that put in the
# SLD hub (run them right after `hierarchy -top`):
#
#   qcv_jtag_hub <top> <out-dir>      (uses \$rtl for instance source positions)
#
# QCV_HUB_ARGS: extra sld_hub_gen.py options (--hash HEX, --hash-jdi f.jdi).
# QCV_HUB_BB=1: the hub core stays a black box (tests/b5 simulate it).
QCV_JTAG_IP=$ROOT/tools/qcvFitter/ip/jtag
QCV_SYNTH=$ROOT/tools/qcvFitter/synth
rtl="$rtl $QCV_JTAG_IP/sld_virtual_jtag.v $QCV_JTAG_IP/altsource_probe.v"
bb="--blackboxed-module soc_system --blackboxed-module altera_pll --blackboxed-module qcv_sld_node --blackboxed-module cyclonev_jtag"
STUBS="$QCV_SYNTH/vendor_bb.sv $QCV_JTAG_IP/qcv_sld_node.v $QCV_JTAG_IP/cyclonev_jtag.v"

qcv_jtag_hub() {
    local top=$1 out=$2 core=$QCV_JTAG_IP/qcv_sld_hub.v lib=
    if [ "${QCV_HUB_BB:-0}" = 1 ]; then core=$QCV_JTAG_IP/qcv_sld_hub_bb.v; lib=-lib; fi
    cat <<YS
# --- B5: SLD hub (synth/jtag.sh)
proc
flatten
select t:qcv_sld_node t:\$scopeinfo
write_json -selected $out/qcv_sld_nodes.json
select -clear
!python3 $QCV_SYNTH/sld_hub_gen.py $out/qcv_sld_nodes.json $top $out/qcv_sld_hub ${QCV_HUB_ARGS:-} --src $rtl
read_verilog -sv $lib $core
read_verilog -sv $out/qcv_sld_hub.v
script $out/qcv_sld_hub.ys
hierarchy -top $top
flatten
# --- end B5
YS
}
