# Work package F2c (docs/flow.md 9, docs/hps.md 5): MLAB memory and the HPS
# through the flow. test_f2c (the soc_system netlist rewrite) is added by
# glob; its drc-negative mode runs on the two builds below.
#
#   f2c_mlab           f2c_mlab (four MLAB memories): synthesis, build (drc), bitsim 2000 cycles against
#                      the RTL, round trip (tests/f2a/e2e_blocks.sh)
#   f2c_hps            f2c_hps (soc_system, h2f_reset, both f2sdram ports): build with the recorded shell
#                      chosen by the .qsys hash, drc D15-D17, bitsim with tests/f2c/soc_system_tb.v, round
#                      trip, decoded shell key = recorded = Quartus's base.rbf (tests/f2c/e2e_hps.sh). Needs
#                      the generated hw/fdtd2d/soc_system.qsys of the main checkout (skipped without it)
#   f2c_hps_ddr        hw/hps_ddr the same way, against its pre-fit netlist (timing waived: 150 MHz domain)
#   f2c_drc_negative   one corruption or more per new drc rule, on the two builds
set(F2C ${CMAKE_CURRENT_SOURCE_DIR}/f2c)
set(F2C_WORK ${CMAKE_CURRENT_BINARY_DIR}/f2c)
set(F2C_DESIGNS ${CMAKE_CURRENT_SOURCE_DIR}/designs)
set(F2C_SRC ${CMAKE_CURRENT_SOURCE_DIR}/..)
if(DEFINED ENV{QCV_SOC_QSYS})
  set(F2C_QSYS $ENV{QCV_SOC_QSYS})
else()
  set(F2C_QSYS /home/tyler/.t3/projects/fpga-cpu/hw/fdtd2d/soc_system.qsys)
endif()
set(F2C_HPS_DDR_QSYS /home/tyler/.t3/projects/fpga-cpu/hw/hps_ddr/soc_system.qsys)
if(DEFINED ENV{QCV_BASE_RBF})
  set(F2C_BASE_RBF $ENV{QCV_BASE_RBF})
else()
  set(F2C_BASE_RBF /home/tyler/.t3/projects/fpga-cpu/hw/fdtd2d/build/qfit-base/base.rbf)
endif()
find_program(F2C_IVERILOG iverilog)
find_program(F2C_PYTHON python3)
if(DEFINED ENV{SLANG})
  set(F2C_SLANG $ENV{SLANG})
else()
  set(F2C_SLANG /home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so)
endif()
if(YOSYS AND F2C_IVERILOG AND F2C_PYTHON)
  set(F2C_PATH "")
  foreach(p ${YOSYS} ${F2C_IVERILOG} ${F2C_PYTHON})
    get_filename_component(d ${p} DIRECTORY)
    set(F2C_PATH "${F2C_PATH}${d}:")
  endforeach()
  set(F2C_ENV "PATH=${F2C_PATH}$ENV{PATH}" "SLANG=${F2C_SLANG}" "QCV_SRC=${F2C_SRC}")
  add_test(NAME f2c_mlab
           COMMAND sh -c "test -f ${F2C_SLANG} || exit 77; exec \"$0\" \"$@\""
                   ${CMAKE_CURRENT_SOURCE_DIR}/f2a/e2e_blocks.sh $<TARGET_FILE:qcvfitter> ${F2C_DESIGNS}/f2c_mlab
                   ${F2C_WORK}/f2c_mlab 1 2000)
  set_tests_properties(f2c_mlab PROPERTIES PASS_REGULAR_EXPRESSION "e2e f2c_mlab seed 1: PASS" TIMEOUT 900
                       SKIP_RETURN_CODE 77 ENVIRONMENT "${F2C_ENV}" FIXTURES_SETUP f2c_mlab)
  add_test(NAME f2c_hps
           COMMAND sh -c "test -f ${F2C_SLANG} || exit 77; exec \"$0\" \"$@\""
                   ${F2C}/e2e_hps.sh $<TARGET_FILE:qcvfitter> ${F2C_DESIGNS}/f2c_hps ${F2C_WORK}/f2c_hps 1 2000
                   ${F2C_QSYS} ${F2C_BASE_RBF})
  set_tests_properties(f2c_hps PROPERTIES PASS_REGULAR_EXPRESSION "e2e f2c_hps seed 1: PASS" TIMEOUT 900
                       SKIP_RETURN_CODE 77 ENVIRONMENT "${F2C_ENV}" FIXTURES_SETUP f2c_hps)
  # hw/hps_ddr (h2f_reset to a register and a LED, the PLL at 150 MHz, a
  # source/probe node) through the open flow; its 150 MHz domain misses timing
  # (not this package's), so --allow-timing-fail; bitsim against the pre-fit netlist.
  add_test(NAME f2c_hps_ddr
           COMMAND sh -c "test -f ${F2C_SLANG} || exit 77; exec \"$0\" \"$@\""
                   ${F2C}/e2e_hps.sh $<TARGET_FILE:qcvfitter> ${QCV_REPO_ROOT}/hw/hps_ddr ${F2C_WORK}/hps_ddr 1 3000
                   ${F2C_HPS_DDR_QSYS} - --ref-netlist --allow-timing-fail)
  set_tests_properties(f2c_hps_ddr PROPERTIES PASS_REGULAR_EXPRESSION "e2e hps_ddr seed 1: PASS" TIMEOUT 900
                       SKIP_RETURN_CODE 77 ENVIRONMENT "${F2C_ENV}")
  # The board finding (docs/board.md 4.2): a 256x40 RAM whose write data has
  # constant-0 bits on DATAAIN.9/13/16/17; now each gets a constant-0 LUT
  # (m10k::tie_constant_data). Against the pre-fit netlist (it has a probe).
  add_test(NAME f2c_m10k_const0
           COMMAND sh -c "test -f ${F2C_SLANG} || exit 77; exec \"$0\" \"$@\""
                   ${CMAKE_CURRENT_SOURCE_DIR}/f2a/e2e_blocks.sh $<TARGET_FILE:qcvfitter>
                   ${F2C_SRC}/board/findings/dc40_const_data_design ${F2C_WORK}/m10k_const0 1 2000 --ref-netlist)
  set_tests_properties(f2c_m10k_const0 PROPERTIES PASS_REGULAR_EXPRESSION "seed 1: PASS" TIMEOUT 900
                       SKIP_RETURN_CODE 77 ENVIRONMENT "${F2C_ENV}")
  add_test(NAME f2c_drc_negative
           COMMAND sh -c "test -f ${F2C_WORK}/f2c_hps/out/f2c_hps.rbf || exit 77; exec \"$0\" \"$@\""
                   $<TARGET_FILE:test_f2c> drc-negative ${F2C_WORK} ${F2C_SRC}/shell/soc_system.shell)
  set_tests_properties(f2c_drc_negative PROPERTIES FIXTURES_REQUIRED "f2c_mlab;f2c_hps" TIMEOUT 1200
                       SKIP_RETURN_CODE 77 ENVIRONMENT "QCV_SRC=${F2C_SRC}"
                       PASS_REGULAR_EXPRESSION "drc negative tests \\(F2c rules\\): 15 of 15 corruptions caught")
endif()
set_tests_properties(f2c PROPERTIES TIMEOUT 120)
