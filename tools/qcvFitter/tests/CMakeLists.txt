# Unit tests (ctest). Data: tests/data (small Yosys netlists), tests/designs
# (qfit's calibration designs), and hw/fdtd2d's .qsf/.sdc from this checkout.
set(QCV_TEST_DIR ${CMAKE_CURRENT_SOURCE_DIR})
set(QCV_REPO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../../..)

foreach(t formats netlist constraints device)
  add_executable(test_${t} test_${t}.cc)
  target_link_libraries(test_${t} PRIVATE qcv_core)
  target_compile_definitions(test_${t} PRIVATE QCV_TEST_DIR="${QCV_TEST_DIR}" QCV_REPO_ROOT="${QCV_REPO_ROOT}")
  add_test(NAME ${t} COMMAND test_${t})
endforeach()

# The binary itself on the small netlist and the calibration constraints.
add_test(NAME info_small COMMAND qcvfitter info ${QCV_TEST_DIR}/data/small.json --no-device
         --qsf ${QCV_TEST_DIR}/designs/calib1/calib.qsf --sdc ${QCV_TEST_DIR}/designs/calib1/calib.sdc)
set_tests_properties(info_small PROPERTIES PASS_REGULAR_EXPRESSION "total +ALUT2=9 ALUT_ARITH=8 NOT=2 FF=24 M10K=1")

# Synthesize qfit's calibration designs with tests/synth.sh and read them
# (needs yosys, as in the dev shell; about 10 s).
find_program(YOSYS yosys)
if(YOSYS)
  foreach(d calib1 calib_logic calib_arith)
    add_test(NAME calib_${d}
             COMMAND sh -c "${QCV_TEST_DIR}/synth.sh ${QCV_TEST_DIR}/designs/${d} ${CMAKE_CURRENT_BINARY_DIR}/${d} >/dev/null && $<TARGET_FILE:qcvfitter> info ${CMAKE_CURRENT_BINARY_DIR}/${d}/calib.json --no-device --qsf ${QCV_TEST_DIR}/designs/${d}/calib.qsf --sdc ${QCV_TEST_DIR}/designs/${d}/calib.sdc")
    set_tests_properties(calib_${d} PROPERTIES PASS_REGULAR_EXPRESSION "checks +0 multiply driven nets, 0 undriven nets"
                                               FAIL_REGULAR_EXPRESSION "not understood")
  endforeach()
endif()
