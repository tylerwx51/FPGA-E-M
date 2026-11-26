# quartus_stp -t host_jtag.tcl [<command fifo> <reply fifo>]
# Line-based bridge to the host link's Virtual JTAG node (hw/fdtd2d/rtl/host_if.sv).
# server.py runs this as a child process and talks to it through two
# named pipes: the Nix sandbox around quartus_stp holds its stdout back until
# exit, so stdin/stdout (the default without arguments) only suits batch use.
#
# Startup prints "@@OK ready <instance> <snap instance> <cable>|<device>" or
# "@@ERR nocable|nodevice|nonode <message>". <snap instance> is the live-view
# node (hw/fdtd2d/rtl/snap.sv), -1 if the bitstream has none. Then:
# Commands (one per line), each answered by one "@@OK <value>" or "@@ERR <msg>":
#   status                 168-bit status word, hex
#   shift <bits> <hex>     shift <bits> bits (frames, see hostproto.py) into the
#                          data register; returns the status captured at its start
#   frame <bits> [<ir>]    pin the newest display frame (REQ scan, IR 2, or 3 for
#                          half resolution) and read it back: a <bits>-long READ
#                          scan (256-bit header + NX*NY bytes, hostproto.snap_read_bits), hex
#   quit
# The device is locked only for the duration of each command, so other tools
# (make status, make turbo) can still use the cable between commands.

set status_bits 168
if {[llength $quartus(args)] >= 2} {
    set cmd_ch [open [lindex $quartus(args) 0] r]
    set out_ch [open [lindex $quartus(args) 1] w]
} else {
    set cmd_ch stdin
    set out_ch stdout
}
proc reply {msg} { global out_ch; puts $out_ch $msg; flush $out_ch }

# Startup failures say which step failed (first word after @@ERR), so the
# server can tell "plug the board in" from "load the bitstream".
set hw ""
if {[catch {get_hardware_names} hws]} { set hws {} }
foreach h $hws { if {[string match "*DE-SoC*" $h]} { set hw $h } }
if {$hw eq ""} { set hw [lindex $hws 0] }
if {$hw eq ""} { reply "@@ERR nocable no JTAG cable found"; exit 1 }
set dev ""
if {[catch {get_device_names -hardware_name $hw} devs]} { set devs {} }
foreach d $devs { if {[string match "*5CSE*" $d]} { set dev $d } }
if {$dev eq ""} { reply "@@ERR nodevice $hw: no Cyclone V 5CSE on the chain"; exit 1 }
if {[catch {open_device -hardware_name $hw -device_name $dev} msg]} {
    reply "@@ERR nodevice $hw: [string map {"\n" " "} $msg]"; exit 1
}

proc shift_at {idx bits hex} {
    device_virtual_ir_shift -instance_index $idx -ir_value 1 -no_captured_ir_value
    return [device_virtual_dr_shift -instance_index $idx -length $bits -dr_value $hex -value_in_hex]
}

proc locked {script} {
    device_lock -timeout 10000
    set rc [catch {uplevel 1 $script} res]
    device_unlock
    if {$rc} { error $res }
    return $res
}

# Find our nodes: the virtual JTAG instances whose captured word ends in the
# host-link magic (fd2d) or the snapshot header magic (f1d6).
set zeros [string repeat 0 [expr {$status_bits / 4}]]
set vj -1
set sj -1
for {set i 0} {$i < 8 && ($vj < 0 || $sj < 0)} {incr i} {
    if {![catch {locked { shift_at $i $status_bits $zeros }} v]} {
        if {[string match -nocase "*fd2d" $v]} { set vj $i }
        if {[string match -nocase "*f1d6" $v]} { set sj $i }
    }
}

# Snapshot: a short REQ scan (its capture pins the newest frame and starts the
# prefetch from DDR), then the READ scan. Nothing waits for the core.
set snap_req_bits 64
set snap_req_zeros [string repeat 0 [expr {$snap_req_bits / 4}]]
proc snapshot {bits ir} {
    global sj snap_req_bits snap_req_zeros
    if {$sj < 0} { error "bitstream has no snapshot node" }
    device_virtual_ir_shift -instance_index $sj -ir_value $ir -no_captured_ir_value
    device_virtual_dr_shift -instance_index $sj -length $snap_req_bits -dr_value $snap_req_zeros \
        -value_in_hex -no_captured_dr_value
    device_virtual_ir_shift -instance_index $sj -ir_value 1 -no_captured_ir_value
    return [device_virtual_dr_shift -instance_index $sj -length $bits \
        -dr_value [string repeat 0 [expr {($bits + 3) / 4}]] -value_in_hex]
}
if {$vj < 0} {
    reply "@@ERR nonode $hw|$dev: no host-link node (fdtd2d bitstream not loaded)"
    exit 1
}
reply "@@OK ready $vj $sj $hw|$dev"

while {[gets $cmd_ch line] >= 0} {
    set cmd [lindex $line 0]
    if {$cmd eq "quit"} { break }
    if {[catch {
        switch -- $cmd {
            status  { set r [locked { shift_at $vj $status_bits $zeros }] }
            shift   {
                set bits [lindex $line 1]
                set hex  [lindex $line 2]
                set r [locked { shift_at $vj $bits $hex }]
                set r [string range $r end-[expr {$status_bits / 4 - 1}] end]
            }
            frame   {
                set bits [lindex $line 1]
                if {![string is integer -strict $bits] || $bits < 256 || $bits % 256} {
                    error "frame: bits must be a multiple of 256"
                }
                set ir [expr {[llength $line] > 2 ? [lindex $line 2] : 2}]
                if {$ir ne "2" && $ir ne "3"} { error "frame: ir must be 2 or 3" }
                set r [locked { snapshot $bits $ir }]
            }
            default { error "unknown command: $cmd" }
        }
    } msg]} {
        reply "@@ERR [string map {"\n" " "} $msg]"
    } else {
        reply "@@OK $r"
    }
}
close_device
