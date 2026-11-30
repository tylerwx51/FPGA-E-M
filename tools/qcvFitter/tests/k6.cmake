# K6 (unfit / asm) tests. The round trips and the simulations need Quartus's
# reference bitstreams (/tmp/fitlab/calib*, hw/fdtd2d's qfit base in the main
# checkout); without them they report "skipped" (exit 77). The simulations
# need yosys and iverilog (the dev shell has both).
set(K6 ${CMAKE_CURRENT_SOURCE_DIR}/k6)
set(K6_WORK ${CMAKE_CURRENT_BINARY_DIR}/k6)
set(K6_FITLAB /tmp/fitlab)
if(DEFINED ENV{QCV_BASE_RBF})
  set(K6_BASE_RBF $ENV{QCV_BASE_RBF})
else()
  set(K6_BASE_RBF /home/tyler/.t3/projects/fpga-cpu/hw/fdtd2d/build/qfit-base/base.rbf)
endif()

foreach(d calib1 calib_logic calib_arith)
  add_test(NAME k6_roundtrip_${d}
           COMMAND ${K6}/roundtrip.sh $<TARGET_FILE:qcvfitter> ${K6_FITLAB}/${d}/output_files/calib.rbf
                   ${K6_WORK}/rt_${d} --pin ${K6_FITLAB}/${d}/output_files/calib.pin)
  set_tests_properties(k6_roundtrip_${d} PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION "round trip: .* PASS")
endforeach()

# The full design (uncompressed): every class must be identical.
add_test(NAME k6_roundtrip_fdtd2d
         COMMAND ${K6}/roundtrip.sh $<TARGET_FILE:qcvfitter> ${K6_BASE_RBF} ${K6_WORK}/rt_fdtd2d)
set_tests_properties(k6_roundtrip_fdtd2d PROPERTIES SKIP_RETURN_CODE 77
                     PASS_REGULAR_EXPRESSION "round trip: a 0 b 0 c 0 d 0 e 0 -> PASS" TIMEOUT 300)

find_program(K6_IVERILOG iverilog)
find_program(K6_PYTHON python3)
if(YOSYS AND K6_IVERILOG AND K6_PYTHON)
  # The scripts find yosys, iverilog and python3 on PATH; pin the ones found here.
  get_filename_component(K6_YOSYS_DIR ${YOSYS} DIRECTORY)
  get_filename_component(K6_IVERILOG_DIR ${K6_IVERILOG} DIRECTORY)
  get_filename_component(K6_PYTHON_DIR ${K6_PYTHON} DIRECTORY)
  set(K6_ENV "PATH=${K6_YOSYS_DIR}:${K6_IVERILOG_DIR}:${K6_PYTHON_DIR}:$ENV{PATH}")
  foreach(d calib1 calib_logic calib_arith)
    # The unfit netlist against the design's RTL, 2000 cycles of the free-running clock.
    add_test(NAME k6_sim_${d}
             COMMAND sh -c "test -f ${K6_FITLAB}/${d}/output_files/calib.rbf || exit 77; mkdir -p ${K6_WORK}/sim_${d}; \
                            $<TARGET_FILE:qcvfitter> unfit ${K6_FITLAB}/${d}/output_files/calib.rbf -o ${K6_WORK}/sim_${d}/x \
                              --pin ${K6_FITLAB}/${d}/output_files/calib.pin >/dev/null && \
                            ${K6}/sim_calib.sh ${CMAKE_CURRENT_SOURCE_DIR}/designs/${d}/calib.v ${K6_WORK}/sim_${d}/x.json 2000 ${K6_WORK}/sim_${d}")
    set_tests_properties(k6_sim_${d} PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION "cycles 2000 differing 0"
                         ENVIRONMENT "${K6_ENV}")
  endforeach()
  add_test(NAME k6_edit_calib1
           COMMAND ${K6}/edit_test.sh $<TARGET_FILE:qcvfitter> ${K6_FITLAB}/calib1/output_files/calib.rbf
                   ${K6_FITLAB}/calib1/output_files/calib.pin ${CMAKE_CURRENT_SOURCE_DIR}/designs/calib1/calib.v
                   ${K6_WORK}/edit_calib1 1000)
  set_tests_properties(k6_edit_calib1 PROPERTIES SKIP_RETURN_CODE 77 ENVIRONMENT "${K6_ENV}")
  # A design written here (test_asm_handmade.cc), assembled, decoded, simulated.
  add_test(NAME k6_handmade_sim
           COMMAND sh -c "mkdir -p ${K6_WORK}/hand && $<TARGET_FILE:test_asm_handmade> ${K6_WORK}/hand && \
                          ${K6}/sim_calib.sh ${K6_WORK}/hand/hand_ref.v ${K6_WORK}/hand/hand_unfit.json 200 ${K6_WORK}/hand/sim")
  set_tests_properties(k6_handmade_sim PROPERTIES PASS_REGULAR_EXPRESSION "cycles 200 differing 0"
                       ENVIRONMENT "${K6_ENV}")
endif()
