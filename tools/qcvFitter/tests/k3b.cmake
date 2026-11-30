# Work package K3b: placement quality (docs/placer.md). Every `place` run
# ends with the independent legality check and exits non-zero if it fails;
# `--check` reruns it on the written file.
#
# place_k3b_<design>: the command defaults (chain spares filled, heads 0/5,
# carry bypass, best-of-two start), the min-cut start forced, and the strict
# LAB input rule of `qcvfitter build` (36 inputs, FFx1-only local drives).
# place_k3b_strict_partial: calib1 at 90% fill in a region under the strict
# count, then half the objects fixed and the rest re-placed (the case
# docs/flow.md 3.2 reported broken: a kept part of a legal LAB over the limit).
# place_k3b_unfit_calib1: Quartus's own calib1 (unfit) re-placed with its
# blocks fixed: derived chains, carry-initialiser heads anywhere.
# The full-design figures (docs/placer.md 8) are not a ctest: tens of minutes.
if(YOSYS)
  foreach(d calib1 calib_arith)
    set(out ${CMAKE_CURRENT_BINARY_DIR}/k3b_${d})
    set(pin /tmp/fitlab/${d}/output_files/calib.pin)
    set(pinarg "")
    if(EXISTS ${pin})
      set(pinarg "--pins ${pin}")
    endif()
    set(P "$<TARGET_FILE:qcvfitter> place ${out}/calib.json ${out}/calib.pack --qsf ${QCV_TEST_DIR}/designs/${d}/calib.qsf ${pinarg} --quiet")
    add_test(NAME place_k3b_${d}
             COMMAND sh -c "set -e; ${QCV_TEST_DIR}/synth.sh ${QCV_TEST_DIR}/designs/${d} ${out} >/dev/null; \
$<TARGET_FILE:qcvfitter> prepack ${out}/calib.json -o ${out}/calib.pack >/dev/null; \
${P} --seed 1 -o ${out}/dflt.place | grep -E '^(start|check)'; \
${P} --seed 1 --global mincut --threads 4 -o ${out}/mc.place | grep -E '^(start|check)'; \
$<TARGET_FILE:qcvfitter> place --check ${out}/dflt.place ${out}/calib.json ${out}/calib.pack; \
$<TARGET_FILE:qcvfitter> prepack ${out}/calib.json -o ${out}/strict.pack --local on >/dev/null; \
$<TARGET_FILE:qcvfitter> place ${out}/calib.json ${out}/strict.pack --qsf ${QCV_TEST_DIR}/designs/${d}/calib.qsf ${pinarg} \
  --quiet --lab-inputs 36 --strict-inputs -o ${out}/strict.place | grep -E '^check'; \
$<TARGET_FILE:qcvfitter> place --check ${out}/strict.place ${out}/calib.json ${out}/strict.pack --lab-inputs 36 --strict-inputs")
    set_tests_properties(place_k3b_${d} PROPERTIES FAIL_REGULAR_EXPRESSION "illegal:|problems|qcvfitter place:" TIMEOUT 600)
  endforeach()

  set(out ${CMAKE_CURRENT_BINARY_DIR}/k3b_strict)
  set(pin /tmp/fitlab/calib1/output_files/calib.pin)
  set(pinarg "")
  if(EXISTS ${pin})
    set(pinarg "--pins ${pin}")
  endif()
  add_test(NAME place_k3b_strict_partial
           COMMAND sh -c "set -e; ${QCV_TEST_DIR}/synth.sh ${QCV_TEST_DIR}/designs/calib1 ${out} >/dev/null; \
$<TARGET_FILE:qcvfitter> prepack ${out}/calib.json -o ${out}/calib.pack >/dev/null; \
$<TARGET_FILE:qcvfitter> place ${out}/calib.json ${out}/calib.pack --qsf ${QCV_TEST_DIR}/designs/calib1/calib.qsf ${pinarg} \
  --quiet --chain-head 0 --chain-bypass off --region 10,30,28,43 --strict-inputs -o ${out}/dense.place; \
QCV_LAB_INPUTS=46 $<TARGET_FILE:test_place> ${out}/calib.json ${out}/calib.pack ${out}/dense.place ${pin}")
  set_tests_properties(place_k3b_strict_partial PROPERTIES FAIL_REGULAR_EXPRESSION "illegal:|failures"
                                                           PASS_REGULAR_EXPRESSION "place_partial: ok" TIMEOUT 600)
endif()

set(rbf /tmp/fitlab/calib1/output_files/calib.rbf)
if(EXISTS ${rbf})
  set(out ${CMAKE_CURRENT_BINARY_DIR}/k3b_unfit)
  add_test(NAME place_k3b_unfit_calib1
           COMMAND sh -c "set -e; mkdir -p ${out}; $<TARGET_FILE:qcvfitter> unfit ${rbf} -o ${out}/q >/dev/null; \
grep -v '^obj a[0-9]' ${out}/q.place | awk '/^obj/{print $0\" L\"; next}{print}' > ${out}/fixed.place; \
$<TARGET_FILE:qcvfitter> place ${out}/q.json ${out}/q.pack --fixed ${out}/fixed.place --unfit-pack --chain-head any \
  --skip-type CMUXVG,CMUXHG --exclude GPIO_ --quiet -o ${out}/re.place | grep -E '^(wire|check)'; \
$<TARGET_FILE:qcvfitter> place --measure ${out}/q.place ${out}/q.json ${out}/q.pack")
  set_tests_properties(place_k3b_unfit_calib1 PROPERTIES FAIL_REGULAR_EXPRESSION "illegal:|problems|qcvfitter place:" TIMEOUT 600)
endif()
