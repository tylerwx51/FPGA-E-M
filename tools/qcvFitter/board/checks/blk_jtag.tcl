# Step 2: tests/designs/blk_jtag. probe[79:0] = {16'hF2A0, src[3:0], 28'h1234567, cnt[31:0]},
# cnt += src + 1 per 50 MHz clock; source 4 bits, initial 0.
source [file join [file dirname [info script]] common.tcl]
sp_info
if {![sp_open]} { exit 1 }
proc rate {} {
    set a [trd]; after 1000; set b [trd]
    set c0 [hexfield [lindex $a 1] 31 0]; set c1 [hexfield [lindex $b 1] 31 0]
    set dt [expr {([lindex $b 0] - [lindex $a 0]) / 1e6}]
    return [list [lindex $b 1] [expr {(($c1 - $c0) & 0xFFFFFFFF) / $dt}]]
}
set r [rate]
puts "R probe0 [lindex $r 0]"
puts "R const [format %04X [hexfield [lindex $r 0] 79 64]] [format %07X [hexfield [lindex $r 0] 59 32]]"
puts "R src0 [hexfield [lindex $r 0] 63 60]"
puts "R rate0 [format %.0f [lindex $r 1]]"
foreach v {5 A F 0} {
    wr $v; after 100
    set r [rate]
    puts "R src_rd_$v [rds]"
    puts "R src_probe_$v [format %X [hexfield [lindex $r 0] 63 60]]"
    puts "R rate_$v [format %.0f [lindex $r 1]]"
}
end_insystem_source_probe
