# D2-D4 (docs/tiles.md): floorplan, tile fit, stamping, cache.
# tile (tests/test_tile.cc, found by the glob): region check against G2's
# table, floorplan of the D2 test design, a tile fit and stamp with negative
# checks.
set(D2 ${CMAKE_CURRENT_SOURCE_DIR}/d2)
set_tests_properties(tile PROPERTIES TIMEOUT 300)

# The synthetic two-module design end to end with build --tiles: drc, bitsim
# against the RTL, stamped copies identical when decoded, the cache.
add_test(NAME d2_e2e COMMAND ${D2}/e2e.sh $<TARGET_FILE:qcvfitter> ${CMAKE_CURRENT_BINARY_DIR}/d2/e2e)
set_tests_properties(d2_e2e PROPERTIES PASS_REGULAR_EXPRESSION "d2 e2e: PASS" TIMEOUT 900)

# d204602's floorplan (hierarchical netlist from synth/run.sh with QCV_HIER=1,
# in QCV_D1_NETLISTS/d204602 or /tmp/d1/hier/d204602): all 32 engines in
# verified classes. Skipped without the netlist.
if(DEFINED ENV{QCV_D1_NETLISTS})
  set(D2_NL $ENV{QCV_D1_NETLISTS})
else()
  set(D2_NL /tmp/d1/hier)
endif()
add_test(NAME d2_d204602_floorplan
         COMMAND sh -c "[ -f ${D2_NL}/d204602/fdtd2d.json ] || exit 77; $<TARGET_FILE:qcvfitter> tile floorplan ${D2_NL}/d204602/fdtd2d.json --only fdtd_engine -o ${CMAKE_CURRENT_BINARY_DIR}/d2/d204602.floorplan")
set_tests_properties(d2_d204602_floorplan PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 300
                     PASS_REGULAR_EXPRESSION "32 of 32 instances tiled")
