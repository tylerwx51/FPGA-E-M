# Work package M1: merge and split experiments (docs/m1.md).
#
# m1_caps: router-feedback caps in `place --cong` ('lab X Y alms|inputs N'):
# a --refine re-place obeys them, is legal, and --caps-out lists them.
# m1_e3_loop: calib_arith at the 46-input LAB limit fails to route in 40
# iterations; experiments/m1/e3_loop.py (route --cong-out, local re-place
# under caps, reroute) makes it route with the route check passing.
# m1_e3_region: two E3 passes on calib1 at 93% fill of a region (46 inputs,
# seed 3); every re-place must be legal (regression: the --refine start with
# --global best restored two ALMs into one slot after a legaliser ejection).
# m1_clocks: `qcvfitter clocks` (build's clock step as a command) on calib1.
if(YOSYS)
  set(M1 ${QCV_TEST_DIR}/../experiments/m1)
  set(out ${CMAKE_CURRENT_BINARY_DIR}/m1_calib1)
  add_test(NAME m1_caps
           COMMAND sh -c "set -e; ${QCV_TEST_DIR}/synth.sh ${QCV_TEST_DIR}/designs/calib1 ${out} >/dev/null; \
python3 ${M1}/test_e3.py caps $<TARGET_FILE:qcvfitter> ${out}/calib.json ${out}/caps")
  set_tests_properties(m1_caps PROPERTIES FAIL_REGULAR_EXPRESSION "FAIL" PASS_REGULAR_EXPRESSION "caps OK" TIMEOUT 300)

  add_test(NAME m1_clocks
           COMMAND sh -c "set -e; ${QCV_TEST_DIR}/synth.sh ${QCV_TEST_DIR}/designs/calib1 ${out}c >/dev/null; \
$<TARGET_FILE:qcvfitter> prepack ${out}c/calib.json --qsf ${QCV_TEST_DIR}/int/calib_board.qsf -o ${out}c/c.pack >/dev/null; \
$<TARGET_FILE:qcvfitter> place ${out}c/calib.json ${out}c/c.pack --qsf ${QCV_TEST_DIR}/int/calib_board.qsf \
  --skip-type CMUXHG,CMUXVG --quiet -o ${out}c/c.place >/dev/null; \
$<TARGET_FILE:qcvfitter> clocks ${out}c/calib.json ${out}c/c.pack ${out}c/c.place --pin ${out}c/c.pin; \
grep -q 'clk : V11 : input' ${out}c/c.pin && echo 'pin file OK'")
  set_tests_properties(m1_clocks PROPERTIES PASS_REGULAR_EXPRESSION "pin file OK" FAIL_REGULAR_EXPRESSION "clocks:.*(error|no free)" TIMEOUT 300)

  add_test(NAME m1_e3_region
           COMMAND sh -c "set -e; ${QCV_TEST_DIR}/synth.sh ${QCV_TEST_DIR}/designs/calib1 ${out}r >/dev/null; \
python3 ${M1}/test_e3.py region $<TARGET_FILE:qcvfitter> ${out}r/calib.json ${QCV_TEST_DIR}/designs/calib1/calib.sdc ${out}r")
  set_tests_properties(m1_e3_region PROPERTIES FAIL_REGULAR_EXPRESSION "FAIL" PASS_REGULAR_EXPRESSION "region OK" TIMEOUT 900)

  set(out ${CMAKE_CURRENT_BINARY_DIR}/m1_arith)
  add_test(NAME m1_e3_loop
           COMMAND sh -c "set -e; ${QCV_TEST_DIR}/synth.sh ${QCV_TEST_DIR}/designs/calib_arith ${out} >/dev/null; \
QCVFITTER=$<TARGET_FILE:qcvfitter> python3 ${M1}/test_e3.py loop $<TARGET_FILE:qcvfitter> ${out}/calib.json \
  ${QCV_TEST_DIR}/designs/calib_arith/calib.sdc ${out}")
  set_tests_properties(m1_e3_loop PROPERTIES FAIL_REGULAR_EXPRESSION "FAIL" PASS_REGULAR_EXPRESSION "loop OK" TIMEOUT 1200)
endif()
