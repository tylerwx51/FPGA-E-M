# Work package BRD (docs/board.md): what of the board tests runs without the
# board.
#   brd_expected_<d>  the RTL simulation (board/rtlsim.sh) still gives the
#                     expected probe values the board was judged against
#   brd_e2e_<d>       the design through synthesis, build (drc), bitsim and
#                     the round trip, as board/run.sh --no-load (needs the
#                     yosys-slang plugin, else skipped)
#   brd_judge         board/check.py on the recorded board readings
#                     (board/logs/*.txt) still says PASS for each design
set(BRD ${CMAKE_CURRENT_SOURCE_DIR}/../board)
find_program(BRD_IVERILOG iverilog)
find_program(BRD_PYTHON python3)
if(DEFINED ENV{SLANG})
  set(BRD_SLANG $ENV{SLANG})
else()
  set(BRD_SLANG /home/tyler/.t3/projects/fpga-cpu-oss/oss/src/yosys-slang/build/slang.so)
endif()
# design, RTL cycles, RTLSIM_DEFS
set(BRD_DESIGNS
  "brd_regs|4200|"
  "brd_m10k_sdp|17000|-DBRD_ZERO_INIT"
  "brd_m10k_rom|17000|-DBRD_ZERO_INIT"
  "brd_m10k_dc|30000|-DBRD_ZERO_INIT"
  "brd_m10k_tdp|17000|-DBRD_ZERO_INIT"
  "brd_dsp|4200|")
if(BRD_IVERILOG AND BRD_PYTHON)
  get_filename_component(BRD_IV_DIR ${BRD_IVERILOG} DIRECTORY)
  foreach(e ${BRD_DESIGNS})
    string(REPLACE "|" ";" f "${e}")
    list(GET f 0 d)
    list(GET f 1 n)
    list(LENGTH f nf)
    set(defs "")
    if(nf GREATER 2)
      list(GET f 2 defs)
    endif()
    add_test(NAME brd_expected_${d}
             COMMAND sh -c "RTLSIM_DEFS='${defs}' ${BRD}/rtlsim.sh ${d} ${n} | cmp - ${BRD}/checks/${d}.expected")
    set_tests_properties(brd_expected_${d} PROPERTIES TIMEOUT 600 ENVIRONMENT "PATH=${BRD_IV_DIR}:$ENV{PATH}")
  endforeach()
endif()
if(YOSYS AND BRD_IVERILOG AND BRD_PYTHON)
  set(BRD_PATH "")
  foreach(p ${YOSYS} ${BRD_IVERILOG} ${BRD_PYTHON})
    get_filename_component(dd ${p} DIRECTORY)
    set(BRD_PATH "${BRD_PATH}${dd}:")
  endforeach()
  foreach(d blk_jtag brd_regs brd_pll brd_m10k_sdp brd_m10k_rom brd_m10k_dc brd_m10k_tdp brd_dsp brd_pads)
    add_test(NAME brd_e2e_${d}
             COMMAND sh -c "test -f ${BRD_SLANG} || exit 77; exec ${BRD}/run.sh ${d} --rebuild --no-load")
    set_tests_properties(brd_e2e_${d} PROPERTIES PASS_REGULAR_EXPRESSION "bitsim-gate: PASS" TIMEOUT 1200
                         SKIP_RETURN_CODE 77 ENVIRONMENT "PATH=${BRD_PATH}$ENV{PATH};SLANG=${BRD_SLANG};QCVFITTER=$<TARGET_FILE:qcvfitter>")
  endforeach()
endif()
if(BRD_PYTHON)
  add_test(NAME brd_judge COMMAND ${BRD_PYTHON} ${BRD}/judge_logs.py)
  set_tests_properties(brd_judge PROPERTIES PASS_REGULAR_EXPRESSION "judge: all [0-9]+ recorded board runs PASS")
endif()
