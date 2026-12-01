# Work package INT (docs/flow.md): the whole flow on designs that never went
# through Quartus. Each e2e test: RTL -> Yosys -> qcvfitter build (drc
# included) -> bitsim against the RTL (2000 cycles) -> unfit + asm reproduce
# the bitstream byte for byte. test_int (unit checks) is added by glob.
set(INT ${CMAKE_CURRENT_SOURCE_DIR}/int)
set(INT_WORK ${CMAKE_CURRENT_BINARY_DIR}/int)
set(INT_DESIGNS ${CMAKE_CURRENT_SOURCE_DIR}/designs)
find_program(INT_IVERILOG iverilog)
find_program(INT_VERILATOR verilator)
if(YOSYS AND INT_IVERILOG)
  get_filename_component(INT_YOSYS_DIR ${YOSYS} DIRECTORY)
  get_filename_component(INT_IVERILOG_DIR ${INT_IVERILOG} DIRECTORY)
  set(INT_ENV "PATH=${INT_YOSYS_DIR}:${INT_IVERILOG_DIR}:$ENV{PATH}")
  # Small designs on DE10-Nano pins, seed 1.
  foreach(d counter_leds sync_ctl async_rst two_clocks wide_lut comb_path)
    add_test(NAME int_${d}
             COMMAND ${INT}/e2e.sh $<TARGET_FILE:qcvfitter> ${INT_DESIGNS}/${d} ${INT_WORK}/${d} 1 2000)
    set_tests_properties(int_${d} PROPERTIES PASS_REGULAR_EXPRESSION "e2e ${d} seed 1: PASS" TIMEOUT 600
                         ENVIRONMENT "${INT_ENV}")
  endforeach()
  set_tests_properties(int_counter_leds PROPERTIES FIXTURES_SETUP int_counter)
  # The calibration designs (long carry chains), three placement seeds each,
  # on board-safe pins (tests/int/calib_board.qsf).
  foreach(d calib1 calib_logic calib_arith)
    foreach(s 1 2 3)
      add_test(NAME int_${d}_s${s}
               COMMAND ${INT}/e2e.sh $<TARGET_FILE:qcvfitter> ${INT_DESIGNS}/${d} ${INT_WORK}/${d}_s${s} ${s} 2000
                       --qsf ${INT}/calib_board.qsf)
      set_tests_properties(int_${d}_s${s} PROPERTIES PASS_REGULAR_EXPRESSION "e2e ${d} seed ${s}: PASS" TIMEOUT 900
                           ENVIRONMENT "${INT_ENV}")
    endforeach()
  endforeach()
  # T1: two builds with the same seed and 4 threads are byte-identical
  # (a mid-size design, so the placer runs its parallel phases).
  add_test(NAME int_det_mid_twice
           COMMAND ${INT}/det_twice.sh $<TARGET_FILE:qcvfitter> ${INT_DESIGNS}/det_mid ${INT_WORK}/det_mid 1 4)
  set_tests_properties(int_det_mid_twice PROPERTIES PASS_REGULAR_EXPRESSION "det det_mid seed 1 threads 4: PASS"
                       TIMEOUT 900 ENVIRONMENT "${INT_ENV}")
  # drc must catch each corruption of a passing build (counter_leds above).
  add_test(NAME int_drc_negative
           COMMAND test_int drc-negative ${INT_WORK}/counter_leds/out counter_leds
                   ${INT_DESIGNS}/counter_leds/counter_leds.qsf)
  set_tests_properties(int_drc_negative PROPERTIES FIXTURES_REQUIRED int_counter TIMEOUT 900
                       PASS_REGULAR_EXPRESSION "drc negative tests: 12 of 12 corruptions caught")
endif()

# Quartus's own calibration fits with their calib.pin: drc passes the
# assigned- and unused-pad rules (Quartus's unused-pin state is Mistral's
# default) on both; on calib_logic it catches the four outputs Quartus put on
# the slide switches (D10).
set(INT_FITLAB /tmp/fitlab)
foreach(d calib1 calib_logic)
  if(d STREQUAL "calib1")
    set(rx "rule D8  pass.*rule D9  pass.*rule D10 pass")
  else()
    set(rx "rule D8  pass.*rule D9  pass.*rule D10 FAIL.*SW.0.")
  endif()
  add_test(NAME int_drc_quartus_${d}
           COMMAND sh -c "test -f ${INT_FITLAB}/${d}/output_files/calib.rbf || exit 77; \
                          $<TARGET_FILE:qcvfitter> drc ${INT_FITLAB}/${d}/output_files/calib.rbf --compressed-ok \
                            --qsf ${INT_DESIGNS}/${d}/calib.qsf --pins ${INT_FITLAB}/${d}/output_files/calib.pin; true")
  set_tests_properties(int_drc_quartus_${d} PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 300 PASS_REGULAR_EXPRESSION "${rx}")
endforeach()

# Reference bitstreams the gaps were reported on (docs/flow.md 6): ddr_test
# (async clears, HPS) and the two fits unfit was reported to crash on.
foreach(r H A C)
  set(pin "")
  if(r STREQUAL "H")
    set(pin --pin /tmp/qcv/g3check/rbf/H.pin)
  endif()
  add_test(NAME int_roundtrip_${r}
           COMMAND ${INT}/roundtrip_ref.sh $<TARGET_FILE:qcvfitter> /tmp/qcv/g3check/rbf/${r}.rbf ${INT_WORK}/rt_${r} ${pin})
  set(rx "round trip: identical -> PASS")
  if(NOT r STREQUAL "H")
    set(rx "unfit exit 0.*round trip: identical -> PASS") # decoded with no problem left
  endif()
  set_tests_properties(int_roundtrip_${r} PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 600 PASS_REGULAR_EXPRESSION "${rx}")
endforeach()
