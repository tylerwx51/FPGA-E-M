# BS: whole-design bitstream simulation at the pins (docs/bitsim.md).
# Default tests (a minute together):
#   bs_unfit_pads   unfit of base.rbf: every input pad of the design decoded with
#                   its data path (regression for unfit's DATAIN.1 / HMC-bypass inputs)
#   bs_rtl_status   the RTL control: hub enumeration and the status probe over JTAG
#   bs_rtl_test     the RTL control: `make test` at the pins, 64 steps of scene 0
# Opt-in (QCV_BS=1; the decoded netlist simulates at about 12,000 pixel clocks/s,
# docs/bitsim.md section 6 has the times):
#   bs_rtl_live          the RTL control: `make test-live` at the pins, exact steps (716 with
#                        DDR stalls, 800)
#   bs_unfit_test        the decoded Quartus bitstream: `make test`, 64 steps
#   bs_unfit_live        the decoded bitstream: the live scenario, events on multiples of 32 steps
#   bs_mutate_*          mutation checks: a flipped cell-model property must make bs_unfit_test fail
# All skip (77) without the reference bitstream or the yosys-slang plugin.
set(BS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../bitsim)
set(BS_WORK ${CMAKE_CURRENT_BINARY_DIR}/bs)
set(BS_Q $<TARGET_FILE:qcvfitter>)

add_test(NAME bs_unfit_pads COMMAND ${BS_DIR}/ctest.sh ${BS_Q} ${BS_WORK} pads)
set_tests_properties(bs_unfit_pads PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 300 PASS_REGULAR_EXPRESSION "check_pads: .*PASS")

add_test(NAME bs_rtl_status COMMAND ${BS_DIR}/ctest.sh ${BS_Q} ${BS_WORK} rtl status)
set_tests_properties(bs_rtl_status PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 900
  PASS_REGULAR_EXPRESSION "enum: hub 0x08186E05: 3 nodes.*status b: ddr_status=0x35.*init_ok=0x1.*status PASS")
add_test(NAME bs_rtl_test COMMAND ${BS_DIR}/ctest.sh ${BS_Q} ${BS_WORK} rtl test)
set_tests_properties(bs_rtl_test PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 900 DEPENDS bs_rtl_status
  PASS_REGULAR_EXPRESSION "rtl test-64: PASS")

if(DEFINED ENV{QCV_BS})
  add_test(NAME bs_rtl_live_716 COMMAND ${BS_DIR}/ctest.sh ${BS_Q} ${BS_WORK} rtl live --stop 716 --ddr-stalls)
  set_tests_properties(bs_rtl_live_716 PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 3600 DEPENDS bs_rtl_test
    PASS_REGULAR_EXPRESSION "rtl live-716-stalls: PASS")
  add_test(NAME bs_rtl_live_800 COMMAND ${BS_DIR}/ctest.sh ${BS_Q} ${BS_WORK} rtl live)
  set_tests_properties(bs_rtl_live_800 PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 3600 DEPENDS bs_rtl_live_716
    PASS_REGULAR_EXPRESSION "rtl live-800: PASS")
  add_test(NAME bs_unfit_test COMMAND ${BS_DIR}/ctest.sh ${BS_Q} ${BS_WORK} unfit test)
  set_tests_properties(bs_unfit_test PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 7200 DEPENDS bs_unfit_pads
    PASS_REGULAR_EXPRESSION "unfit_base test-64: PASS")
  add_test(NAME bs_unfit_live_704 COMMAND ${BS_DIR}/ctest.sh ${BS_Q} ${BS_WORK} unfit live --stop 704 --quantum 32 --ddr-stalls)
  set_tests_properties(bs_unfit_live_704 PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 14400 DEPENDS bs_unfit_test
    PASS_REGULAR_EXPRESSION "unfit_base live-704-q32-stalls: PASS")
  add_test(NAME bs_unfit_live_800 COMMAND ${BS_DIR}/ctest.sh ${BS_Q} ${BS_WORK} unfit live --quantum 32)
  set_tests_properties(bs_unfit_live_800 PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 14400 DEPENDS bs_unfit_live_704
    PASS_REGULAR_EXPRESSION "unfit_base live-800-q32: PASS")
endif()
