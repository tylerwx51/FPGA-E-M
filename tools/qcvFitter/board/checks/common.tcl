# Shared by the board checks: find the DE10-Nano's FPGA, open source/probe,
# print results as "R <key> <value>" lines (judged by board/check.py).
set hw ""
foreach h [get_hardware_names] { if {[string match "*DE-SoC*" $h]} { set hw $h } }
if {$hw eq ""} { puts "E no DE-SoC cable"; exit 1 }
set dev ""
foreach d [get_device_names -hardware_name $hw] { if {[string match "*5CSE*" $d]} { set dev $d } }
if {$dev eq ""} { puts "E no 5CSE device"; exit 1 }
puts "R hardware {$hw} {$dev}"
proc sp_info {} {
    global hw dev
    if {[catch {get_insystem_source_probe_instance_info -hardware_name $hw -device_name $dev} r]} {
        puts "E sp_info [string map {"\n" " "} $r]"; return {}
    }
    foreach i $r { puts "R sp_instance {$i}" }
    return $r
}
proc sp_open {} {
    global hw dev
    if {[catch {start_insystem_source_probe -device_name $dev -hardware_name $hw} r]} {
        puts "E sp_open [string map {"\n" " "} $r]"; return 0
    }
    return 1
}
proc rd {{i 0}} { return [read_probe_data -instance_index $i -value_in_hex] }
proc wr {v {i 0}} { write_source_data -instance_index $i -value $v -value_in_hex }
proc rds {{i 0}} { return [read_source_data -instance_index $i -value_in_hex] }
# probe read with a timestamp (us) taken around it
proc trd {{i 0}} {
    set t0 [clock microseconds]; set v [rd $i]; set t1 [clock microseconds]
    return [list [expr {($t0 + $t1) / 2}] $v]
}
proc hexfield {hex hi lo} {
    set v [expr {"0x$hex" + 0}]
    return [expr {($v >> $lo) & ((1 << ($hi - $lo + 1)) - 1)}]
}
