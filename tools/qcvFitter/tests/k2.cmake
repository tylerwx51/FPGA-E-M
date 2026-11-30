# Work package K2: prepack and the ALM/LAB legality model (docs/alm.md).
# Included by tests/CMakeLists.txt; test_alm and test_prepack (no arguments)
# are added there by glob.

# prepack on qfit's calibration designs: synthesize (needs yosys), pack twice
# (byte-identical), then test_prepack checks validate(), cell accounting, ALM
# legality and the functional equivalence of every LUT and adder half.
if(YOSYS)
  foreach(d calib1 calib_logic calib_arith)
    set(out ${CMAKE_CURRENT_BINARY_DIR}/k2_${d})
    set(fit /tmp/fitlab/${d}/output_files/calib.fit.rpt)
    set(fitarg "")
    if(EXISTS ${fit})
      set(fitarg "--fit-rpt ${fit}")
    endif()
    add_test(NAME prepack_${d}
             COMMAND sh -c "set -e; ${QCV_TEST_DIR}/synth.sh ${QCV_TEST_DIR}/designs/${d} ${out} >/dev/null; \
$<TARGET_FILE:qcvfitter> prepack ${out}/calib.json --qsf ${QCV_TEST_DIR}/designs/${d}/calib.qsf -o ${out}/a.pack ${fitarg}; \
$<TARGET_FILE:qcvfitter> prepack ${out}/calib.json -o ${out}/b.pack >/dev/null; \
cmp ${out}/a.pack ${out}/b.pack; \
$<TARGET_FILE:test_prepack> ${out}/calib.json ${out}/a.pack")
    set_tests_properties(prepack_${d} PROPERTIES FAIL_REGULAR_EXPRESSION "failures|differ|illegal:")
  endforeach()
endif()

# Legality model against Quartus: every ALM and LAB of the existing Quartus
# fits must be accepted (reference data outside the repository; skipped when
# absent).
foreach(d calib1 calib_logic calib_arith)
  set(rbf /tmp/fitlab/${d}/output_files/calib.rbf)
  if(EXISTS ${rbf})
    add_test(NAME alm_quartus_${d} COMMAND qcvfitter prepack --validate-rbf ${rbf})
  endif()
endforeach()
set(fdtd_rbf ${QCV_REPO_ROOT}/hw/fdtd2d/build/qfit-base/base.rbf)
if(NOT EXISTS ${fdtd_rbf})
  set(fdtd_rbf /home/tyler/.t3/projects/fpga-cpu/hw/fdtd2d/build/qfit-base/base.rbf)
endif()
if(EXISTS ${fdtd_rbf})
  add_test(NAME alm_quartus_fdtd2d COMMAND qcvfitter prepack --validate-rbf ${fdtd_rbf})
endif()
