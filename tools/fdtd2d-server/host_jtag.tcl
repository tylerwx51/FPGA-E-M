# quartus_stp -t host_jtag.tcl [<command fifo> <reply fifo>]
# Line-based bridge to the host link's Virtual JTAG node (hw/fdtd2d/rtl/host_if.sv).
# server.py runs this as a child process and talks to it through two
# named pipes: the Nix sandbox around quartus_stp holds its stdout back until
# exit, so stdin/stdout (the default without arguments) only suits batch use.
#
# Startup prints "@@OK ready <instance> <cable>|<device>" or
# "@@ERR nocable|nodevice|nonode <message>". Then:
# Commands (one per line), each answered by one "@@OK <value>" or "@@ERR <msg>":
#   status                 136-bit status word, hex
#   shift <bits> <hex>     shift <bits> bits (frames, see hostproto.py) into the
#                          data register; returns the status captured at its start
#   quit
# The device is locked only for the duration of each command, so other tools
# (make status, make turbo) can still use the cable between commands.

set status_bits 136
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

# Find our node: the virtual JTAG instance whose status starts with the magic.
set zeros [string repeat 0 [expr {$status_bits / 4}]]
set vj -1
for {set i 0} {$i < 8 && $vj < 0} {incr i} {
    if {![catch {locked { shift_at $i $status_bits $zeros }} v]} {
        if {[string match -nocase "*fd2d" $v]} { set vj $i }
    }
}
if {$vj < 0} {
    reply "@@ERR nonode $hw|$dev: no host-link node (fdtd2d bitstream not loaded)"
    exit 1
}
reply "@@OK ready $vj $hw|$dev"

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
            default { error "unknown command: $cmd" }
        }
    } msg]} {
        reply "@@ERR [string map {"\n" " "} $msg]"
    } else {
        reply "@@OK $r"
    }
}
close_device
