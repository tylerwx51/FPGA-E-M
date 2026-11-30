# K4 router tests (included by tests/CMakeLists.txt).
# Calibration designs: Quartus's routing reduced to endpoints (roots + pins,
# tests/data/route/*.ep.route, made by `qcvfitter route endpoints` from
# rbf2route output), routed from scratch and checked by the independent checker.
foreach(d calib1 calib_logic calib_arith)
  add_test(NAME route_${d}
           COMMAND qcvfitter route --from-route ${QCV_TEST_DIR}/data/route/${d}.ep.route --reroute --threads 8
                   -o ${CMAKE_CURRENT_BINARY_DIR}/${d}.route --check)
  set_tests_properties(route_${d} PROPERTIES PASS_REGULAR_EXPRESSION "check OK: [0-9]+ nets .* 0 errors"
                                             FAIL_REGULAR_EXPRESSION "FAILED")
  # LUT input permutation, test mode (all 8 data inputs of an ALM permutable).
  add_test(NAME route_${d}_permute
           COMMAND qcvfitter route --from-route ${QCV_TEST_DIR}/data/route/${d}.ep.route --reroute --permute-alm
                   --threads 8 -o ${CMAKE_CURRENT_BINARY_DIR}/${d}.perm.route --check)
  set_tests_properties(route_${d}_permute PROPERTIES PASS_REGULAR_EXPRESSION "check OK: [0-9]+ nets .* 0 errors"
                                                     FAIL_REGULAR_EXPRESSION "FAILED")
endforeach()
# Clock nets kept at their Quartus trees (the endpoint files keep clock trees,
# --reroute drops them unless --lock-clocks locks them).
add_test(NAME route_calib1_lock_clocks
         COMMAND qcvfitter route --from-route ${QCV_TEST_DIR}/data/route/calib1.ep.route --reroute --lock-clocks
                 --threads 8 -o ${CMAKE_CURRENT_BINARY_DIR}/calib1.lc.route --check)
set_tests_properties(route_calib1_lock_clocks PROPERTIES
                     PASS_REGULAR_EXPRESSION "1 clock nets \\(1 locked.*check OK: [0-9]+ nets \\(1 locked\\).* 0 errors"
                     FAIL_REGULAR_EXPRESSION "FAILED")
