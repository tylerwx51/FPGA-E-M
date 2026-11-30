| commit | ALUT halves (≤71,000) | M10K (≤553) | DSP blocks (≤112) | MLAB LABs (≤600) | QCV_M10K | FF | vendor cells (after) | fits | netlist sim |
|---|---|---|---|---|---|---|---|---|---|
| 8703173 | 91,292 → **56,291** | 479 → **479** | 97 → **97** | 0 → **0** | 0 | 79,431 → **73,250** | PLL outclk 2, SP 80/1 | yes | test PASS |
| 3742404 | 91,503 → **56,726** | 505 → **505** | 98 → **98** | 0 → **0** | 0 | 80,886 → **74,712** | PLL outclk 2, vJTAG u_vjtag ir 1, SP 80/1 | yes | test PASS, test-live PASS |
| 464b3d3 | 112,272 → **59,956** | 633 → **544** | 98 → **98** | 640 → **0** | 103 | 83,130 → **76,314** | PLL outclk 2, vJTAG u_vjtag ir 1, vJTAG u_snap_vjtag ir 2, SP 80/1 | yes | test PASS, test-live PASS |
| 4e11b2c | 112,272 → **59,956** | 633 → **544** | 98 → **98** | 640 → **0** | 103 | 83,130 → **76,314** | PLL outclk 2, vJTAG u_vjtag ir 1, vJTAG u_snap_vjtag ir 2, SP 80/1 | yes | test PASS, test-live PASS |
| c4cd91c | 112,272 → **59,956** | 633 → **544** | 98 → **98** | 640 → **0** | 103 | 83,130 → **76,314** | PLL outclk 2, vJTAG u_vjtag ir 1, vJTAG u_snap_vjtag ir 2, SP 80/1 | yes | test PASS, test-live PASS |
| 4beca2d | 112,355 → **59,925** | 634 → **545** | 98 → **98** | 832 → **192** | 103 | 83,412 → **76,596** | PLL outclk 2, vJTAG u_vjtag ir 1, vJTAG u_snap_vjtag ir 2, SP 80/1 | yes | test PASS, test-live PASS |
| ba384c5 | 112,850 → **60,471** | 634 → **545** | 98 → **98** | 832 → **192** | 103 | 83,678 → **76,862** | PLL outclk 2, vJTAG u_vjtag ir 1, vJTAG u_snap_vjtag ir 2, SP 80/1 | yes | test PASS, test-live PASS |
| 3e99f5d | 89,708 → **58,477** | 350 → **357** | 99 → **99** | 221 → **195** | 7 | 83,436 → **76,997** | PLL outclk 2, vJTAG u_vjtag ir 1, vJTAG u_snap_vjtag ir 2, SP 128/1, HPS 30 ports | yes | test PASS, test-live PASS |
| 018451f | 89,708 → **58,477** | 350 → **357** | 99 → **99** | 221 → **195** | 7 | 83,436 → **76,997** | PLL outclk 2, vJTAG u_vjtag ir 1, vJTAG u_snap_vjtag ir 2, SP 128/1, HPS 30 ports | yes | test PASS, test-live PASS |
| d204602 | 90,079 → **58,803** | 370 → **377** | 99 → **99** | 221 → **195** | 7 | 83,890 → **77,440** | PLL outclk 2, vJTAG u_vjtag ir 1, vJTAG u_snap_vjtag ir 2, SP 128/1, HPS 30 ports | yes | test PASS, test-live PASS |

Before: gates/G4/synth.sh FLOW=fixed (stock synth_intel_alm with the vendor-stub fix). After: tools/qcvFitter/synth/run.sh. ALUT halves = LUT + MISTRAL_ALUT_ARITH + MISTRAL_MLAB cells. DSP blocks = ceil(MUL18X18/2) + MUL27X27 + ceil(MUL9X9/3). MLAB LABs: 20 cells behind one write port and read address per LAB. QCV_M10K: M10K blocks in the new dual-clock / true-dual-port configurations (included in the M10K column).

All ten inside the limits: yes
