# Work package K3: the placer (docs/placer.md). Included by
# tests/CMakeLists.txt; test_place (tests/data/small.json) is added there by
# glob. Every `qcvfitter place` run below ends with the independent legality
# check and exits non-zero if it fails; `--check` reruns it on the file.
#
# Per calibration design: synthesize, prepack, then place in E2 (seeds 1, 2),
# E2 with the E4 knobs, and E1; seed 1 twice must give the same file. Pads
# Quartus chose for the unconstrained ports are taken from its calib.pin when
# /tmp/fitlab has it (otherwise the placer picks compatible pads).
# The 5-seed benchmark for the report is tests/place_bench.sh.
if(YOSYS)
  foreach(d calib1 calib_logic calib_arith)
    set(out ${CMAKE_CURRENT_BINARY_DIR}/k3_${d})
    set(pin /tmp/fitlab/${d}/output_files/calib.pin)
    set(pinarg "")
    if(EXISTS ${pin})
      set(pinarg "--pins ${pin}")
    endif()
    set(P "$<TARGET_FILE:qcvfitter> place ${out}/calib.json ${out}/calib.pack --qsf ${QCV_TEST_DIR}/designs/${d}/calib.qsf ${pinarg} --quiet")
    add_test(NAME place_${d}
             COMMAND sh -c "set -e; ${QCV_TEST_DIR}/synth.sh ${QCV_TEST_DIR}/designs/${d} ${out} >/dev/null; \
$<TARGET_FILE:qcvfitter> prepack ${out}/calib.json -o ${out}/calib.pack >/dev/null; \
for s in 1 2; do ${P} --seed $s -o ${out}/e2_$s.place; done; \
${P} --seed 1 -o ${out}/e2_1b.place >/dev/null; cmp ${out}/e2_1.place ${out}/e2_1b.place; \
${P} --chain-spare fill --chain-head 0,5 -o ${out}/e4.place; \
${P} --mode e1 -o ${out}/e1.place; \
$<TARGET_FILE:qcvfitter> place --check ${out}/e2_1.place ${out}/calib.json ${out}/calib.pack; \
$<TARGET_FILE:qcvfitter> place --check ${out}/e4.place ${out}/calib.json ${out}/calib.pack --chain-head 0,5 --chain-spare fill")
    set_tests_properties(place_${d} PROPERTIES FAIL_REGULAR_EXPRESSION "illegal:|differ")
  endforeach()

  # Dense: calib1 confined to a region of 224 LAB tiles (90% of its ALM sites).
  set(out ${CMAKE_CURRENT_BINARY_DIR}/k3_dense)
  set(pin /tmp/fitlab/calib1/output_files/calib.pin)
  set(pinarg "")
  if(EXISTS ${pin})
    set(pinarg "--pins ${pin}")
  endif()
  add_test(NAME place_dense_calib1
           COMMAND sh -c "set -e; ${QCV_TEST_DIR}/synth.sh ${QCV_TEST_DIR}/designs/calib1 ${out} >/dev/null; \
$<TARGET_FILE:qcvfitter> prepack ${out}/calib.json -o ${out}/calib.pack >/dev/null; \
$<TARGET_FILE:qcvfitter> place ${out}/calib.json ${out}/calib.pack --qsf ${QCV_TEST_DIR}/designs/calib1/calib.qsf ${pinarg} \
  --quiet --chain-spare fill --region 10,30,28,43 -o ${out}/dense.place; \
$<TARGET_FILE:qcvfitter> place --check ${out}/dense.place ${out}/calib.json ${out}/calib.pack --chain-spare fill --region 10,30,28,43; \
$<TARGET_FILE:test_place> ${out}/calib.json ${out}/calib.pack ${out}/dense.place ${pin}")
  set_tests_properties(place_dense_calib1 PROPERTIES FAIL_REGULAR_EXPRESSION "illegal:|failures"
                                                     PASS_REGULAR_EXPRESSION "ALM fill 9[0-9]")
endif()
