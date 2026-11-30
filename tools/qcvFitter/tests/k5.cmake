# Work package K5: timing analysis (docs/sta.md). test_sta (the hand-checked
# circuit, exceptions, the delay model) is added by glob in CMakeLists.txt.
# The tests below need Quartus's reference fits (/tmp/fitlab/calib*, the main
# checkout's hw/fdtd2d qfit base); without them they report skipped (77).
# Every qcvfitter run is capped at 8 GB of virtual memory.
set(K5 ${CMAKE_CURRENT_SOURCE_DIR}/k5)
set(K5_WORK ${CMAKE_CURRENT_BINARY_DIR}/k5)
find_program(K5_PYTHON python3)

if(K5_PYTHON)
  # Against Quartus on the same placement and routing: worst setup path delay
  # per clock within 10 % (calibration designs, and fdtd2d held out of the fit).
  add_test(NAME k5_vs_quartus
           COMMAND ${K5_PYTHON} ${K5}/compare.py $<TARGET_FILE:qcvfitter> ${K5_WORK} --max-err 10)
  set_tests_properties(k5_vs_quartus PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION "PASS" TIMEOUT 900)
endif()

# Incremental update equals a full analysis (50 nets unrouted in calib1).
add_test(NAME k5_incremental_calib1
         COMMAND sh -c "ulimit -v 8000000; f=/tmp/fitlab/calib1/output_files; test -f $f/calib.rbf || exit 77; mkdir -p ${K5_WORK}; \
test -f ${K5_WORK}/inc1.route || $<TARGET_FILE:qcvfitter> unfit $f/calib.rbf --pin $f/calib.pin -o ${K5_WORK}/inc1 >/dev/null || exit 1; \
$<TARGET_FILE:qcvfitter> sta ${K5_WORK}/inc1.json ${K5_WORK}/inc1.pack ${K5_WORK}/inc1.place ${K5_WORK}/inc1.route \
  --sdc ${CMAKE_CURRENT_SOURCE_DIR}/designs/calib1/calib.sdc -o ${K5_WORK}/inc1.sta --threads 4 \
  --delay-cache ${K5_WORK}/delays.bin --check-incremental 50")
set_tests_properties(k5_incremental_calib1 PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION "-> PASS" TIMEOUT 300)

# Placement only (no .route): every connection from the estimate, still analysed.
add_test(NAME k5_placed_only_calib_logic
         COMMAND sh -c "ulimit -v 8000000; f=/tmp/fitlab/calib_logic/output_files; test -f $f/calib.rbf || exit 77; mkdir -p ${K5_WORK}; \
test -f ${K5_WORK}/po.route || $<TARGET_FILE:qcvfitter> unfit $f/calib.rbf --pin $f/calib.pin -o ${K5_WORK}/po >/dev/null || exit 1; \
$<TARGET_FILE:qcvfitter> sta ${K5_WORK}/po.json ${K5_WORK}/po.pack ${K5_WORK}/po.place \
  --sdc ${CMAKE_CURRENT_SOURCE_DIR}/designs/calib_logic/calib.sdc -o ${K5_WORK}/po.sta --threads 4 --no-delay-cache")
set_tests_properties(k5_placed_only_calib_logic PROPERTIES SKIP_RETURN_CODE 77
                     PASS_REGULAR_EXPRESSION "clk +20.000 +[0-9]" FAIL_REGULAR_EXPRESSION "no constrained" TIMEOUT 300)
