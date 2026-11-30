# B4 (PLL) tests. test_pll (unit test, found by glob) covers the solver, the
# codec, placement data and the from-parameters comparison with both
# reference bitstreams. Here: the round trip of hw/fdtd2d's base.rbf with the
# FPLL as an altera_pll cell, and the simulation stand-in driven by the
# decoded cell. Skipped (77) without the reference bitstream.
set(B4 ${CMAKE_CURRENT_SOURCE_DIR}/b4)
set(B4_WORK ${CMAKE_CURRENT_BINARY_DIR}/b4)
if(DEFINED ENV{QCV_BASE_RBF})
  set(B4_BASE_RBF $ENV{QCV_BASE_RBF})
else()
  set(B4_BASE_RBF /home/tyler/.t3/projects/fpga-cpu/hw/fdtd2d/build/qfit-base/base.rbf)
endif()
add_test(NAME b4_roundtrip_fdtd2d_pll
         COMMAND sh -c "mkdir -p ${B4_WORK} && ${B4}/roundtrip_pll.sh $<TARGET_FILE:qcvfitter> ${B4_BASE_RBF} ${B4_WORK}/rt")
set_tests_properties(b4_roundtrip_fdtd2d_pll PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION "pll round trip: PASS"
                     TIMEOUT 300)
find_program(B4_IVERILOG iverilog)
find_program(B4_PYTHON python3)
if(NOT B4_IVERILOG AND K6_IVERILOG)
  set(B4_IVERILOG ${K6_IVERILOG})
endif()
if(NOT B4_PYTHON AND K6_PYTHON)
  set(B4_PYTHON ${K6_PYTHON})
endif()
if(B4_IVERILOG AND B4_PYTHON)
  get_filename_component(B4_IVERILOG_DIR ${B4_IVERILOG} DIRECTORY)
  get_filename_component(B4_PYTHON_DIR ${B4_PYTHON} DIRECTORY)
  add_test(NAME b4_sim_pll
           COMMAND sh -c "test -f ${B4_BASE_RBF} || exit 77; mkdir -p ${B4_WORK}/sim && \
                          $<TARGET_FILE:qcvfitter> unfit ${B4_BASE_RBF} -o ${B4_WORK}/sim/x --no-verify >/dev/null && \
                          ${B4}/sim_pll.sh ${B4_WORK}/sim/x.json ${B4_WORK}/sim")
  set_tests_properties(b4_sim_pll PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION "pll simulation: PASS"
                       ENVIRONMENT "PATH=${B4_IVERILOG_DIR}:${B4_PYTHON_DIR}:$ENV{PATH}" TIMEOUT 300)
endif()
