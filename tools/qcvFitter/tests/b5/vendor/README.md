Test-only stand-ins used when simulating Quartus's readable library sources
(read from the Quartus install at test time; nothing of them is copied here):

- `sld_jtag_endpoint_adapter.v`: the adapter between a node and the hub is
  encrypted in the install; this passes every signal through, as the hub
  decoded from base.rbf shows it does.
- `sld_rom_sr.vhd`: the ROM shift register altsource_probe_body.vhd uses,
  also encrypted; behaviour as decoded from base.rbf and ddr_test.rbf.
- `vtop.v`: tests/b5/mini/top.sv wired by hand to the vendor nodes and
  qcvFitter's hub (qcv_sld_hub), with the parameters sld_hub_gen.py gives mini.
