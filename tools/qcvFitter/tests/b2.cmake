# B2 (MLAB memory) tests. test_mlab and test_mlab_yosys are found by the glob
# in tests/CMakeLists.txt; the others need Quartus's fdtd2d bitstream and
# report (main checkout) or yosys + iverilog, and report "skipped" (77)
# without the reference data.
set(B2 ${CMAKE_CURRENT_SOURCE_DIR}/b2)
set(B2_WORK ${CMAKE_CURRENT_BINARY_DIR}/b2)
if(DEFINED ENV{QCV_BASE_RBF})
  set(B2_BASE_RBF $ENV{QCV_BASE_RBF})
else()
  set(B2_BASE_RBF /home/tyler/.t3/projects/fpga-cpu/hw/fdtd2d/build/qfit-base/base.rbf)
endif()
set(B2_RPT /home/tyler/.t3/projects/fpga-cpu/hw/fdtd2d/output_files/fdtd2d.fit.rpt)

set_tests_properties(mlab PROPERTIES PASS_REGULAR_EXPRESSION "mlab: ok" TIMEOUT 120)
# The Yosys netlist (d204602, /tmp/qcv/ref) and, for the comparison, base.rbf.
set_tests_properties(mlab_yosys PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION "mlab_yosys: ok" TIMEOUT 300)

# All 224 memory LABs of the fdtd2d bitstream as cells, asm gives the same
# configuration, the cells agree with the fit report and the RTL; the older
# G3 fits A and C decode too.
add_test(NAME b2_fdtd2d
         COMMAND ${B2}/fdtd2d.sh $<TARGET_FILE:qcvfitter> ${B2_BASE_RBF} ${B2_WORK}/fdtd2d ${B2_RPT}
                 /tmp/g3run/rbf/A.rbf /tmp/g3run/rbf/C.rbf)
set_tests_properties(b2_fdtd2d PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION "b2 fdtd2d: PASS" TIMEOUT 600)

# Function: a design with two 32x8 MLAB memories (one read through a register)
# through Yosys, prepack, encode, decode, simulated against its RTL.
find_program(B2_IVERILOG iverilog)
find_program(B2_YOSYS yosys)
if(B2_IVERILOG AND B2_YOSYS)
  add_test(NAME b2_sim COMMAND ${B2}/sim.sh $<TARGET_FILE:test_mlab> ${B2_WORK}/sim)
  set_tests_properties(b2_sim PROPERTIES PASS_REGULAR_EXPRESSION "mlab sim: PASS" TIMEOUT 300)
endif()
