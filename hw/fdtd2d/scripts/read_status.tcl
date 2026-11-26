# quartus_stp -t scripts/read_status.tcl
# Reads the 128-bit status probe twice, one second apart, and decodes it.
# probe = {ddr_status[15:0], passes[31:0], reg42[7:0], nack_count[7:0], init_count[7:0],
#          reg3E[7:0], reg9E[7:0], scene[6:0], init_ok, step_count[31:0]}
# ddr_status = {probe retries[7:0], 2'b0, maps loaded, DDR probe passed, core state[3:0]}
# Optional argument: turbo 0|1 sets source bit 0 (unlimited steps) before measuring.

set hw ""
foreach h [get_hardware_names] { if {[string match "*DE-SoC*" $h]} { set hw $h } }
if {$hw eq ""} { set hw [lindex [get_hardware_names] 0] }
set dev ""
foreach d [get_device_names -hardware_name $hw] { if {[string match "*5CSE*" $d]} { set dev $d } }

start_insystem_source_probe -device_name $dev -hardware_name $hw
if {[llength $quartus(args)] > 0} {
    write_source_data -instance_index 0 -value [lindex $quartus(args) 0] -value_in_hex
    after 200
}
proc rd {} { return [read_probe_data -instance_index 0 -value_in_hex] }
set a [rd]
after 1000
set b [rd]
end_insystem_source_probe

proc field {hex hi lo} {
    set v [expr {"0x$hex" + 0}]
    return [expr {($v >> $lo) & ((1 << ($hi - $lo + 1)) - 1)}]
}
set reg42 [field $b 79 72]
puts "hardware          : $hw / $dev"
puts "raw probe         : $a -> $b"
puts [format "ADV7513 reg 0x42  : 0x%02x  (HPD=%d, monitor sense=%d)" $reg42 [expr {($reg42 >> 6) & 1}] [expr {($reg42 >> 5) & 1}]]
puts "I2C NACKs         : [field $b 71 64]"
puts "init passes       : [field $b 63 56]"
puts "init_ok           : [field $b 32 32]"
puts "scene             : [field $b 39 33]  (slot; 0 double slit, 1 grating, 2-4 the 512 x 512 scenes)"
set vic [field $b 55 48]
set pll [field $b 47 40]
puts [format "ADV7513 reg 0x3E  : 0x%02x  (detected VIC %d; 4 = 1280x720p60)" $vic [expr {$vic >> 2}]]
puts [format "ADV7513 reg 0x9E  : 0x%02x  (internal PLL locked=%d)" $pll [expr {($pll >> 4) & 1}]]
set s0 [field $a 31 0]
set s1 [field $b 31 0]
puts "FDTD step_count   : $s0 -> $s1  ([expr {($s1 - $s0) & 0xFFFFFFFF}] steps/s)"
set states {probe-write probe-wait probe-read probe-check "load maps" idle pass guard}
set ds [field $b 127 112]
set st [expr {$ds & 15}]
puts [format "DDR               : state %s, probe %s, maps %s, %d probe retries" \
    [expr {$st < 8 ? [lindex $states $st] : $st}] \
    [expr {($ds >> 4) & 1 ? "passed" : "not yet"}] [expr {($ds >> 5) & 1 ? "loaded" : "not loaded"}] \
    [expr {($ds >> 8) & 255}]]
set p0 [field $a 111 80]
set p1 [field $b 111 80]
puts "passes            : $p0 -> $p1  ([expr {($p1 - $p0) & 0xFFFFFFFF}] passes/s, up to 32 steps each)"
