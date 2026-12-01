# Work package A1 (docs/area.md): the area passes of synth/qcv_area.cc.
#   a1_e2e     tests/designs/a1_area through synthesis, build, bitsim against the
#              RTL and the round trip; each absorption must show in the logs, and
#              one deliberately wrong variant per absorption (QCV_A1_MUTATE) must
#              fail bitsim (tests/a1/e2e_a1.sh).
#   a1_equiv   formal check of the register passes and the adder fold on the same
#              design (synth/equiv_a1.sh).
# They need yosys with the yosys-slang plugin ($SLANG), yosys-config, iverilog
# and python3; without the plugin they are skipped.
set(A1 ${CMAKE_CURRENT_SOURCE_DIR}/a1)
set(A1_WORK ${CMAKE_CURRENT_BINARY_DIR}/a1)
find_program(A1_IVERILOG iverilog)
find_program(A1_PYTHON python3)
find_program(A1_YOSYS_CONFIG yosys-config)
if(DEFINED ENV{SLANG})
  set(A1_SLANG $ENV{SLANG})
else()
  set(A1_SLANG /home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so)
endif()
if(YOSYS AND A1_IVERILOG AND A1_PYTHON AND A1_YOSYS_CONFIG)
  set(A1_PATH "")
  foreach(p ${YOSYS} ${A1_IVERILOG} ${A1_PYTHON} ${A1_YOSYS_CONFIG})
    get_filename_component(d ${p} DIRECTORY)
    set(A1_PATH "${A1_PATH}${d}:")
  endforeach()
  set(A1_ENV "PATH=${A1_PATH}$ENV{PATH}" "SLANG=${A1_SLANG}")
  add_test(NAME a1_e2e
           COMMAND sh -c "test -f ${A1_SLANG} || exit 77; exec \"$0\" \"$@\""
                   ${A1}/e2e_a1.sh $<TARGET_FILE:qcvfitter> ${A1_WORK}/e2e 3000)
  set_tests_properties(a1_e2e PROPERTIES PASS_REGULAR_EXPRESSION "a1 e2e: PASS" TIMEOUT 2400
                       SKIP_RETURN_CODE 77 ENVIRONMENT "${A1_ENV}")
  set(A1_DESIGN ${CMAKE_CURRENT_SOURCE_DIR}/designs/a1_area/a1_area.sv)
  add_test(NAME a1_equiv
           COMMAND sh -c "test -f ${A1_SLANG} || exit 77; exec \"$0\" \"$@\""
                   ${CMAKE_CURRENT_SOURCE_DIR}/../synth/equiv_a1.sh ${A1_WORK}/equiv a1_area ${A1_DESIGN})
  set_tests_properties(a1_equiv PROPERTIES PASS_REGULAR_EXPRESSION "a1_area fold: PASS" TIMEOUT 900
                       FAIL_REGULAR_EXPRESSION "FAIL" SKIP_RETURN_CODE 77 ENVIRONMENT "${A1_ENV}")
endif()
