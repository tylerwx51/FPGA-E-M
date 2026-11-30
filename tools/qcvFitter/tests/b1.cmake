# B1 (M10K) tests. test_m10k and test_m10k_yosys are found by the glob in
# tests/CMakeLists.txt; the rest need Quartus's fdtd2d bitstream and report
# (main checkout) or a simulator, and report "skipped" (77) without them.
set(B1 ${CMAKE_CURRENT_SOURCE_DIR}/b1)
set(B1_WORK ${CMAKE_CURRENT_BINARY_DIR}/b1)
if(DEFINED ENV{QCV_BASE_RBF})
  set(B1_BASE_RBF $ENV{QCV_BASE_RBF})
else()
  set(B1_BASE_RBF /home/tyler/.t3/projects/fpga-cpu/hw/fdtd2d/build/qfit-base/base.rbf)
endif()
set(B1_FDTD2D /home/tyler/.t3/projects/fpga-cpu/hw/fdtd2d)

# The Yosys netlist (d204602, /tmp/qcv/ref or QCV_B1_NETLIST) and the bitstream.
set_tests_properties(m10k_yosys PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION "m10k_yosys: ok" TIMEOUT 300)

# All 344 M10K blocks of the fdtd2d bitstream as cells, asm gives the same
# configuration, and the cells agree with the fit report and the ROM files.
find_program(B1_PYTHON python3)
add_test(NAME b1_fdtd2d
         COMMAND ${B1}/fdtd2d.sh $<TARGET_FILE:qcvfitter> ${B1_BASE_RBF} ${B1_WORK}/fdtd2d
                 ${B1_FDTD2D}/output_files/fdtd2d.fit.rpt ${B1_FDTD2D}/gen)
set_tests_properties(b1_fdtd2d PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION "b1 fdtd2d: PASS" TIMEOUT 300)

# The QCV_M10K model against a behavioural RAM, with both simulators.
find_program(B1_IVERILOG iverilog)
find_program(B1_VERILATOR verilator)
if(B1_IVERILOG)
  add_test(NAME b1_sim_iverilog COMMAND ${B1}/sim.sh iverilog ${B1_WORK}/sim_iverilog)
  set_tests_properties(b1_sim_iverilog PROPERTIES PASS_REGULAR_EXPRESSION "m10k sim: PASS" TIMEOUT 300)
endif()
if(B1_VERILATOR)
  add_test(NAME b1_sim_verilator COMMAND ${B1}/sim.sh verilator ${B1_WORK}/sim_verilator)
  set_tests_properties(b1_sim_verilator PROPERTIES PASS_REGULAR_EXPRESSION "m10k sim: PASS" TIMEOUT 600)
endif()
