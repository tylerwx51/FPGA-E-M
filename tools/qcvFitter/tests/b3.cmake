# B3 (DSP blocks) tests, docs/dsp.md section 6. `dsp` (unit tests, by glob)
# needs nothing; the others need Quartus's reference fit (hw/fdtd2d in the
# main checkout), the open-flow netlist (/tmp/qcv/ref) or yosys + iverilog,
# and report "skipped" (exit 77) without them.
set(B3 ${CMAKE_CURRENT_SOURCE_DIR}/b3)
set(B3_WORK ${CMAKE_CURRENT_BINARY_DIR}/b3)
set(B3_HW /home/tyler/.t3/projects/fpga-cpu/hw/fdtd2d)
if(DEFINED ENV{QCV_BASE_RBF})
  set(B3_BASE_RBF $ENV{QCV_BASE_RBF})
else()
  set(B3_BASE_RBF ${B3_HW}/build/qfit-base/base.rbf)
endif()
set(B3_FIT_RPT ${B3_HW}/output_files/fdtd2d.fit.rpt)
set(B3_OPEN_JSON /tmp/qcv/ref/fdtd2d-d204602.json)

# Quartus's 112 blocks decoded: against the fit report, the 32 engines, the RTL's constants.
add_test(NAME dsp_quartus COMMAND test_dsp quartus ${B3_BASE_RBF} ${B3_FIT_RPT})
set_tests_properties(dsp_quartus PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION "test_dsp quartus: ok")

# The full design's round trip with every DSP block as cells, none in the side file.
add_test(NAME dsp_roundtrip_fdtd2d
         COMMAND ${B3}/roundtrip_dsp.sh $<TARGET_FILE:qcvfitter> ${B3_BASE_RBF} ${B3_WORK}/rt_fdtd2d)
set_tests_properties(dsp_roundtrip_fdtd2d PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 300
                     PASS_REGULAR_EXPRESSION "dsp round trip: 112 decoded, 0 opaque, 0 in the side file, a 0 b 0 c 0 d 0 e 0 -> PASS")

# The open flow's multipliers: prepack, encode, decode, compare; settings against Quartus's.
add_test(NAME dsp_openflow COMMAND test_dsp openflow ${B3_OPEN_JSON} ${B3_BASE_RBF} ${B3_FIT_RPT})
set_tests_properties(dsp_openflow PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION "test_dsp openflow: ok")

if(YOSYS AND K6_IVERILOG)
  # Registered multipliers through Yosys, prepack absorption, encode and decode, against the RTL.
  add_test(NAME dsp_sim COMMAND ${B3}/sim_dsp.sh $<TARGET_FILE:test_dsp> ${B3_WORK}/sim 3000)
  set_tests_properties(dsp_sim PROPERTIES PASS_REGULAR_EXPRESSION "differing 0" ENVIRONMENT "${K6_ENV}")
  add_test(NAME dsp_sim_fault COMMAND ${B3}/sim_dsp.sh $<TARGET_FILE:test_dsp> ${B3_WORK}/sim_fault 500 --fault)
  set_tests_properties(dsp_sim_fault PROPERTIES ENVIRONMENT "${K6_ENV}")
endif()
