# Work package F2a (docs/flow.md 8): block designs through the whole flow.
# Each e2e test: qcvFitter's synthesis flow -> qcvfitter build (drc
# included) -> bitsim of the decoded bitstream against the RTL (2000 cycles;
# blk_jtag against its pre-fit netlist, plus the TDO streams of the JTAG side)
# -> unfit + asm reproduce the bitstream byte for byte. test_f2a (unit checks)
# is added by glob; its drc-negative mode runs on these builds. They need
# yosys with the yosys-slang plugin ($SLANG), iverilog and python3; without the
# plugin they are skipped.
set(F2A ${CMAKE_CURRENT_SOURCE_DIR}/f2a)
set(F2A_WORK ${CMAKE_CURRENT_BINARY_DIR}/f2a)
set(F2A_DESIGNS ${CMAKE_CURRENT_SOURCE_DIR}/designs)
find_program(F2A_IVERILOG iverilog)
find_program(F2A_PYTHON python3)
if(DEFINED ENV{SLANG})
  set(F2A_SLANG $ENV{SLANG})
else()
  set(F2A_SLANG /home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so)
endif()
if(YOSYS AND F2A_IVERILOG AND F2A_PYTHON)
  set(F2A_PATH "")
  foreach(p ${YOSYS} ${F2A_IVERILOG} ${F2A_PYTHON})
    get_filename_component(d ${p} DIRECTORY)
    set(F2A_PATH "${F2A_PATH}${d}:")
  endforeach()
  set(F2A_ENV "PATH=${F2A_PATH}$ENV{PATH}" "SLANG=${F2A_SLANG}")
  set(F2A_JTAG_CFG "{\"n_nodes\": 1, \"addr_bits\": 1, \"vir_ir_bits\": 4, \"nodes\": [[1, \"sp\", 4, {\"probe_width\": 80, \"source_width\": 4}]]}")
  foreach(d blk_ram blk_mul blk_pll blk_od blk_jtag)
    set(extra "")
    if(d STREQUAL "blk_jtag")
      set(extra --ref-netlist --jtag ${F2A_JTAG_CFG})
    endif()
    add_test(NAME f2a_${d}
             COMMAND sh -c "test -f ${F2A_SLANG} || exit 77; exec \"$0\" \"$@\""
                     ${F2A}/e2e_blocks.sh $<TARGET_FILE:qcvfitter> ${F2A_DESIGNS}/${d} ${F2A_WORK}/${d} 1 2000 ${extra})
    set_tests_properties(f2a_${d} PROPERTIES PASS_REGULAR_EXPRESSION "e2e ${d} seed 1: PASS" TIMEOUT 900
                         SKIP_RETURN_CODE 77 ENVIRONMENT "${F2A_ENV}" FIXTURES_SETUP f2a_${d})
  endforeach()
  # drc must catch each corruption of the passing builds above (new rules).
  add_test(NAME f2a_drc_negative COMMAND test_f2a drc-negative ${F2A_WORK})
  set_tests_properties(f2a_drc_negative PROPERTIES
                       FIXTURES_REQUIRED "f2a_blk_ram;f2a_blk_pll;f2a_blk_od;f2a_blk_mul" TIMEOUT 900
                       PASS_REGULAR_EXPRESSION "drc negative tests \\(F2a rules\\): 9 of 9 corruptions caught")
endif()

# 8703173's RTL in the pin-level harness against the commit's NumPy model
# (opt-in: QCV_F2A_BS=1; about 2 minutes; needs verilator and the yosys-slang
# plugin). The decoded-bitstream run needs a full build of the commit and is
# run by hand: tests/f2a/bs_8703173.sh fit <work> <qcvfitter> <fit dir>.
add_test(NAME f2a_bs_8703173_rtl
         COMMAND sh -c "[ \"$QCV_F2A_BS\" = 1 ] || exit 77; exec ${F2A}/bs_8703173.sh rtl ${F2A_WORK}/bs_8703173")
set_tests_properties(f2a_bs_8703173_rtl PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 1800
                     PASS_REGULAR_EXPRESSION "run: rtl test-64: PASS")
