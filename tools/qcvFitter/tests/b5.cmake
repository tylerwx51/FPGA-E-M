# B5 (JTAG debug IP) tests; docs/jtag.md section 4. They need yosys with the
# yosys-slang plugin, iverilog, python3, nix (GHDL's Yosys plugin from the
# flake's nixpkgs) and the reference data of the main checkout (Quartus's
# bitstreams and .jdi files, the Quartus install's library sources); without
# them they report "skipped" (exit 77). b5_fdtd2d synthesizes the whole of
# d204602 (about 2 minutes, 2.3 GB); b5_commits two more commits (opt-in:
# QCV_B5_COMMITS=1, about 5 minutes).
set(B5 ${CMAKE_CURRENT_SOURCE_DIR}/b5)
if(DEFINED ENV{QCV_BASE_RBF})
  set(B5_BASE_RBF $ENV{QCV_BASE_RBF})
else()
  set(B5_BASE_RBF /home/tyler/.t3/projects/fpga-cpu/hw/fdtd2d/build/qfit-base/base.rbf)
endif()
set(B5_WORK ${CMAKE_CURRENT_BINARY_DIR}/b5)
find_program(B5_IVERILOG iverilog)
find_program(B5_PYTHON python3)
find_program(B5_NIX nix)
if(YOSYS AND B5_IVERILOG AND B5_PYTHON)
  set(B5_PATH "")
  foreach(p ${YOSYS} ${B5_IVERILOG} ${B5_PYTHON} ${B5_NIX})
    get_filename_component(d ${p} DIRECTORY)
    set(B5_PATH "${B5_PATH}${d}:")
  endforeach()
  set(B5_ENV "PATH=${B5_PATH}$ENV{PATH}")
  # The hard JTAG block of base.rbf decodes as a cyclonev_jtag cell.
  add_test(NAME b5_unfit_ctrl
           COMMAND sh -c "test -f ${B5_BASE_RBF} || exit 77; mkdir -p ${B5_WORK}/unfit && \
                          $<TARGET_FILE:qcvfitter> unfit ${B5_BASE_RBF} -o ${B5_WORK}/unfit/base >/dev/null && \
                          grep '^block CTRL_0_2 CTRL jtag=CTRL_0_2$' ${B5_WORK}/unfit/base.pack && \
                          grep -c '\"type\": \"cyclonev_jtag\"' ${B5_WORK}/unfit/base.json")
  set_tests_properties(b5_unfit_ctrl PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION "jtag=CTRL_0_2\n1\n")
  add_test(NAME b5_vendor COMMAND ${B5}/check.sh vendor ${B5_WORK}/vendor)
  add_test(NAME b5_ddr COMMAND ${B5}/check.sh ddr ${B5_WORK}/ddr $<TARGET_FILE:qcvfitter>)
  add_test(NAME b5_fdtd2d COMMAND ${B5}/check.sh fdtd2d ${B5_WORK}/fdtd2d $<TARGET_FILE:qcvfitter>)
  add_test(NAME b5_commits COMMAND sh -c "[ \"$QCV_B5_COMMITS\" = 1 ] || exit 77; ${B5}/check.sh commits ${B5_WORK}/commits")
  foreach(t vendor ddr fdtd2d commits)
    set_tests_properties(b5_${t} PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION "B5 ${t}: PASS"
                         ENVIRONMENT "${B5_ENV}" TIMEOUT 1200)
  endforeach()
  set_tests_properties(b5_fdtd2d b5_commits PROPERTIES RUN_SERIAL TRUE)
endif()
