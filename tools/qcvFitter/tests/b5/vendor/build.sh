#!/usr/bin/env bash
# Builds the vendor-source reference for tests/b5 (vendor/README.md) into
# <work>: altsource_probe_body.vhd (Quartus install) + sld_rom_sr.vhd through
# GHDL's Yosys plugin (flake-pinned nixpkgs#yosys-ghdl) into Verilog, and a
# wrapper with the VHDL generics as Verilog parameters (fixed to vtop's).
# Registers the VHDL leaves uninitialised power up at 0, as Quartus's
# (POWER_UP_LEVEL LOW): every reg of the netlist gets `= 0`.
# Prints the DUT spec for jtag_bfm.py: files.v,...:vtop
#   vendor/build.sh <work> [quartus megafunctions dir]
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../../../../.." && pwd)
W=$(realpath -m "$1")
M=${2:-/nix/store/a1slnc712x96as4hp71w8iymxiz66zsm-quartus-prime-lite-unwrapped-25.1std.0.1129/quartus/libraries/megafunctions}
for f in altsource_probe_body.vhd altsource_probe.v sld_virtual_jtag_basic.v; do
  [ -f "$M/$f" ] || { echo "no $M/$f: skipped" >&2; exit 77; }
done
mkdir -p "$W"
P=$(nix build --inputs-from "$ROOT" --no-link --print-out-paths nixpkgs#yosys-ghdl)/share/yosys/plugins/ghdl.so
cd "$W"
yosys -q -m "$P" -p "ghdl --std=08 -fsynopsys -frelaxed -gINSTANCE_ID=STAT -gPROBE_WIDTH=128 -gSOURCE_WIDTH=1 \
  -gSOURCE_INITIAL_VALUE=0 -gENABLE_METASTABILITY=NO $HERE/sld_rom_sr.vhd $M/altsource_probe_body.vhd -e altsource_probe_body;
  rename altsource_probe_body altsource_probe_body_ghdl; write_verilog -noattr $W/apb_ghdl.v" >/dev/null 2>&1 \
  || { yosys -m "$P" -p "ghdl --std=08 -fsynopsys -frelaxed -gINSTANCE_ID=STAT -gPROBE_WIDTH=128 -gSOURCE_WIDTH=1 -gSOURCE_INITIAL_VALUE=0 -gENABLE_METASTABILITY=NO $HERE/sld_rom_sr.vhd $M/altsource_probe_body.vhd -e altsource_probe_body" | tail -20; exit 1; }
sed -i -E 's/^(  reg (\[[0-9]+:0\] )?_[0-9]+_);$/\1 = 0;/' apb_ghdl.v
# Wrapper: the vendor altsource_probe.v passes the generics as parameters.
ports=$(sed -n 's/^module altsource_probe_body_ghdl(\(.*\));/\1/p' apb_ghdl.v)
cat > apb_wrap.v <<V
module altsource_probe_body #(parameter instance_id = "", parameter integer probe_width = 1,
    parameter integer source_width = 1, parameter source_initial_value = "", parameter enable_metastability = "")
  (input [127:0] probe, output [0:0] source, input source_clk, source_ena, raw_tck, tdi, usr1, jtag_state_cdr,
   jtag_state_sdr, jtag_state_e1dr, jtag_state_udr, jtag_state_cir, jtag_state_uir, jtag_state_tlr, clrn, ena,
   input [3:0] ir_in, output [3:0] ir_out, output tdo);
  altsource_probe_body_ghdl g (.probe(probe), .source(source), .source_clk(source_clk), .source_ena(source_ena),
    .raw_tck(raw_tck), .tdi(tdi), .usr1(usr1), .jtag_state_cdr(jtag_state_cdr), .jtag_state_sdr(jtag_state_sdr),
    .jtag_state_e1dr(jtag_state_e1dr), .jtag_state_udr(jtag_state_udr), .jtag_state_cir(jtag_state_cir),
    .jtag_state_uir(jtag_state_uir), .jtag_state_tlr(jtag_state_tlr), .clrn(clrn), .ena(ena), .ir_in(ir_in),
    .ir_out(ir_out), .tdo(tdo));
endmodule
V
echo "$HERE/vtop.v,$HERE/../../../ip/jtag/qcv_sld_hub.v,$HERE/sld_jtag_endpoint_adapter.v,$M/sld_virtual_jtag_basic.v,$M/altsource_probe.v,$W/apb_wrap.v,$W/apb_ghdl.v:vtop"
