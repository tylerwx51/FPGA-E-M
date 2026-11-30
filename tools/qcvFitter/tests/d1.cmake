# D1 (docs/modules.md): hierarchical synthesis, module hashes, per-module prepack.
# d1 (tests/test_d1.cc, found by the glob) runs on the committed synthetic
# design, tests/d1/synthetic.json (synth/generic.sh with QCV_HIER=1,
# QCV_HIER_MIN=64 of tests/d1/synthetic.sv). The others:
set(D1 ${CMAKE_CURRENT_SOURCE_DIR}/d1)
set(D1_WORK ${CMAKE_CURRENT_BINARY_DIR}/d1)
set_tests_properties(d1 PROPERTIES PASS_REGULAR_EXPRESSION "d1: ok" TIMEOUT 120)

# Hash: reversed JSON order keeps every hash; one flipped LUT bit in dly changes dly's only.
add_test(NAME d1_hash_variants
         COMMAND sh -c "mkdir -p ${D1_WORK} && python3 ${D1}/variants.py ${D1}/synthetic.json dly ${D1_WORK}/permuted.json ${D1_WORK}/mutated.json && $<TARGET_FILE:test_d1> ${D1}/synthetic.json --expect dly=4 --expect mac\\$hcbde340c=2 --expect mac\\$h4fc508a3=3 --permuted ${D1_WORK}/permuted.json --mutated ${D1_WORK}/mutated.json dly")
set_tests_properties(d1_hash_variants PROPERTIES PASS_REGULAR_EXPRESSION "d1: ok" TIMEOUT 120)

# The synthetic design synthesized again (Yosys + yosys-slang): same plan, the
# expansion equals Yosys's own flattening, prepack writes module packs.
add_test(NAME d1_synth COMMAND ${D1}/synth.sh $<TARGET_FILE:qcvfitter> ${D1_WORK}/synth)
set_tests_properties(d1_synth PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION "d1 synth: PASS" TIMEOUT 300)

# The hierarchical netlist of d204602 (synth/run.sh with QCV_HIER=1, in
# QCV_D1_NETLISTS/<sha>/fdtd2d.json or /tmp/d1/hier): 32 engines of one
# module, packing replicated, no ALM across a boundary. Skipped without it.
if(DEFINED ENV{QCV_D1_NETLISTS})
  set(D1_NL $ENV{QCV_D1_NETLISTS})
else()
  set(D1_NL /tmp/d1/hier)
endif()
add_test(NAME d1_d204602 COMMAND test_d1 ${D1_NL}/d204602/fdtd2d.json --expect fdtd_engine=32)
add_test(NAME d1_d204602_local COMMAND test_d1 ${D1_NL}/d204602/fdtd2d.json --expect fdtd_engine=32 --local)
set_tests_properties(d1_d204602 d1_d204602_local PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION "d1: ok" TIMEOUT 600)
