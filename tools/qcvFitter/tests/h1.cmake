# H1/H2 (HPS/DDR shell image, soc_system port mapping; docs/hps.md).
# test_hps (unit test, found by glob) covers the map, the shell format, both
# reference designs against the map, and the soc_system-only assembly. Here:
# round trips with the shell as a file, the stitch in both directions, the
# recorded project shell against both bitstreams, the blank state of the
# no-HPS designs, the refusals, and the simulation hook's elaboration.
# Skipped (77) without the reference bitstreams.
set(H1 ${CMAKE_CURRENT_SOURCE_DIR}/h1)
set(H1_WORK ${CMAKE_CURRENT_BINARY_DIR}/h1)
set(H1_MAIN /home/tyler/.t3/projects/fpga-cpu)
set(H1_SHELL ${CMAKE_CURRENT_SOURCE_DIR}/../shell/soc_system.shell)
if(DEFINED ENV{QCV_BASE_RBF})
  set(H1_BASE_RBF $ENV{QCV_BASE_RBF})
else()
  set(H1_BASE_RBF ${H1_MAIN}/hw/fdtd2d/build/qfit-base/base.rbf)
endif()
if(DEFINED ENV{QCV_DDR_RBF})
  set(H1_DDR_RBF $ENV{QCV_DDR_RBF})
else()
  set(H1_DDR_RBF /tmp/qcv/g3check/rbf/H.rbf)
endif()
set(H1_BASE_PIN ${H1_MAIN}/hw/fdtd2d/output_files/fdtd2d.pin)
set(H1_DDR_PIN ${H1_MAIN}/hw/hps_ddr/output_files/ddr_test.pin)
set(Q $<TARGET_FILE:qcvfitter>)

add_test(NAME h1_roundtrip_fdtd2d
         COMMAND ${H1}/roundtrip.sh ${Q} ${H1_BASE_RBF} ${H1_BASE_PIN} ${H1_SHELL} ${H1_WORK}/rt_fdtd2d)
set_tests_properties(h1_roundtrip_fdtd2d PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 300
  PASS_REGULAR_EXPRESSION "h1 round trip: a 0 b 0 c 0 d 0 e 0 .*PASS.*h1 refusals: PASS")
# ddr_test: asm cannot encode its LABs' asynchronous clears yet (K6), so its
# round trip and stitch leave the LAB logic out and compare classes b-e.
add_test(NAME h1_roundtrip_ddr_test
         COMMAND ${H1}/roundtrip.sh ${Q} ${H1_DDR_RBF} ${H1_DDR_PIN} ${H1_SHELL} ${H1_WORK}/rt_ddr --no-labs)
set_tests_properties(h1_roundtrip_ddr_test PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 300
  PASS_REGULAR_EXPRESSION "h1 round trip: .* b 0 c 0 d 0 e 0 .*PASS.*h1 refusals: PASS")

# The stitch: ddr_test's shell with fdtd2d's stage files gives base.rbf; and the reverse.
add_test(NAME h1_stitch_ddr_shell_fdtd2d
         COMMAND ${H1}/stitch.sh ${Q} ${H1_DDR_RBF} ${H1_DDR_PIN} ${H1_BASE_RBF} ${H1_BASE_PIN} ${H1_WORK}/stitch1)
set_tests_properties(h1_stitch_ddr_shell_fdtd2d PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 300
  PASS_REGULAR_EXPRESSION "h1 stitch: a 0 b 0 c 0 d 0 e 0 .*PASS")
add_test(NAME h1_stitch_fdtd2d_shell_ddr
         COMMAND ${H1}/stitch.sh ${Q} ${H1_BASE_RBF} ${H1_BASE_PIN} ${H1_DDR_RBF} ${H1_DDR_PIN} ${H1_WORK}/stitch2 --no-labs)
set_tests_properties(h1_stitch_fdtd2d_shell_ddr PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 300
  PASS_REGULAR_EXPRESSION "h1 stitch: .* b 0 c 0 d 0 e 0 .*PASS")

# The recorded shell equals the shell-owned settings of every same-.qsys fit here.
foreach(f base ddr)
  if(f STREQUAL base)
    set(r ${H1_BASE_RBF})
  else()
    set(r ${H1_DDR_RBF})
  endif()
  add_test(NAME h1_shell_check_${f}
           COMMAND sh -c "test -f ${r} || exit 77; ${Q} shell check ${H1_SHELL} ${r}")
  set_tests_properties(h1_shell_check_${f} PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION ": 0 differing shell settings")
endforeach()

# Designs without the HPS (Quartus's calibration fits): blank state, and asm refuses a shell for them.
foreach(d calib1 calib_logic calib_arith)
  add_test(NAME h1_blank_${d}
           COMMAND sh -c "test -f /tmp/fitlab/${d}/output_files/calib.rbf || exit 77; \
                          ${Q} shell blank ${H1_SHELL} /tmp/fitlab/${d}/output_files/calib.rbf")
  set_tests_properties(h1_blank_${d} PROPERTIES SKIP_RETURN_CODE 77
    PASS_REGULAR_EXPRESSION ": 0 shell-owned or HPS settings not at their defaults")
endforeach()
add_test(NAME h1_refuse_shell_without_hps
         COMMAND sh -c "test -f /tmp/fitlab/calib1/output_files/calib.rbf || exit 77; mkdir -p ${H1_WORK}/nohps; \
                        ${Q} unfit /tmp/fitlab/calib1/output_files/calib.rbf -o ${H1_WORK}/nohps/x --no-verify >/dev/null; \
                        test ! -e ${H1_WORK}/nohps/x.shell || exit 1; \
                        ${Q} asm ${H1_WORK}/nohps/x.json ${H1_WORK}/nohps/x.pack ${H1_WORK}/nohps/x.place ${H1_WORK}/nohps/x.route \
                          --shell ${H1_SHELL} -o ${H1_WORK}/nohps/x.rbf 2>&1; true")
set_tests_properties(h1_refuse_shell_without_hps PROPERTIES SKIP_RETURN_CODE 77
  PASS_REGULAR_EXPRESSION "the design has no soc_system.*no bitstream written")

# Simulation hook: the decoded soc_system cell has the stub's ports and elaborates with ddr_model.sv.
find_program(H1_VERILATOR verilator)
find_program(H1_PYTHON python3)
if(H1_VERILATOR AND H1_PYTHON)
  get_filename_component(H1_VERILATOR_DIR ${H1_VERILATOR} DIRECTORY)
  get_filename_component(H1_PYTHON_DIR ${H1_PYTHON} DIRECTORY)
  add_test(NAME h1_sim_elab
           COMMAND ${H1}/sim_elab.sh ${Q} ${H1_BASE_RBF} ${H1_BASE_PIN} ${H1_MAIN} ${H1_WORK}/elab)
  set_tests_properties(h1_sim_elab PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 300
    PASS_REGULAR_EXPRESSION "0 differences.*elaboration: PASS"
    ENVIRONMENT "PATH=${H1_VERILATOR_DIR}:${H1_PYTHON_DIR}:$ENV{PATH}")
endif()
