# F2b (M10K: the live-view and 8-lane Quartus fits; the Yosys flow's cells).
# m10k_flow (tests/test_m10k_flow.cc, found by the glob) runs on the committed
# sample of every configuration, tests/f2b/flow_cells.json. The rest need data
# outside the repository and report "skipped" (77) without it.
set(F2B ${CMAKE_CURRENT_SOURCE_DIR}/f2b)
set(F2B_WORK ${CMAKE_CURRENT_BINARY_DIR}/f2b)
if(DEFINED ENV{QCV_F2B_RBF_DIR})
  set(F2B_RBF $ENV{QCV_F2B_RBF_DIR})
else()
  set(F2B_RBF /tmp/f2b/rbf)   # quartus_cpf copies of the two .sof (docs/m10k.md 8)
endif()
set(F2B_OSS /home/tyler/.t3/projects/fpga-cpu-oss/hw)
set_tests_properties(m10k_flow PROPERTIES PASS_REGULAR_EXPRESSION "m10k_flow: ok" TIMEOUT 120)

# Every M10K block as a cell, round trip, fit report. live: the 8 differing
# bits are LAB(67,3)'s clock selects (LAB codec, docs/m10k.md 7).
add_test(NAME f2b_live
         COMMAND ${F2B}/fit.sh $<TARGET_FILE:qcvfitter> ${F2B_RBF}/live.rbf ${F2B_WORK}/live 546 8
                 ${F2B_OSS}/fdtd2d/output_files/fdtd2d.fit.rpt ${F2B_OSS}/fdtd2d/gen:${F2B_OSS}/fdtd2d/db)
add_test(NAME f2b_l8
         COMMAND ${F2B}/fit.sh $<TARGET_FILE:qcvfitter> ${F2B_RBF}/l8.rbf ${F2B_WORK}/l8 512 0
                 ${F2B_OSS}/fdtd2d_l8/output_files/fdtd2d.fit.rpt ${F2B_OSS}/fdtd2d_l8/gen:${F2B_OSS}/fdtd2d_l8/db)
set_tests_properties(f2b_live f2b_l8 PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION "f2b fit: PASS" TIMEOUT 600)

# The flow's full netlists of the ten commits (synth/run.sh <tree> <dir>/<sha>,
# QCV_F2B_NETLISTS or /tmp/f2b/after), and ba384c5's cells against the
# Quartus blocks of the same memories in the live fit (after f2b_live).
if(DEFINED ENV{QCV_F2B_NETLISTS})
  set(F2B_NL $ENV{QCV_F2B_NETLISTS})
else()
  set(F2B_NL /tmp/f2b/after)
endif()
foreach(sha 8703173 3742404 464b3d3 4e11b2c c4cd91c 4beca2d 3e99f5d 018451f d204602)
  add_test(NAME f2b_flow_${sha} COMMAND test_m10k_flow ${F2B_NL}/${sha}/fdtd2d.json)
endforeach()
set(F2B_LIVE ${F2B_RBF}/live.rbf ${F2B_WORK}/live/x.json)
add_test(NAME f2b_flow_ba384c5
         COMMAND test_m10k_flow ${F2B_NL}/ba384c5/fdtd2d.json
                 --quartus ${F2B_LIVE} M10K_58_3 u_snap.mem.0.0
                 --quartus ${F2B_LIVE} M10K_41_14 u_disp.mem.0.0
                 --quartus ${F2B_LIVE} M10K_49_66 u_core.u_ez.mem.0.0.0
                 --quartus ${F2B_LIVE} M10K_38_51 u_core.u_mat.mem.0.0.0
                 --quartus ${F2B_LIVE} M10K_38_33 u_core.u_ramp.mem.0.0.0
                 --quartus ${F2B_LIVE} M10K_38_2 u_video.u_cmap.mem.0.0.0
                 --quartus ${F2B_RBF}/l8.rbf ${F2B_WORK}/l8/x.json M10K_14_60 u_core.u_ez.mem.0.0.0)
set_tests_properties(f2b_flow_ba384c5 PROPERTIES DEPENDS "f2b_live;f2b_l8")
foreach(sha 8703173 3742404 464b3d3 4e11b2c c4cd91c 4beca2d ba384c5 3e99f5d 018451f d204602)
  set_tests_properties(f2b_flow_${sha} PROPERTIES SKIP_RETURN_CODE 77 PASS_REGULAR_EXPRESSION "m10k_flow: ok" TIMEOUT 600)
endforeach()
