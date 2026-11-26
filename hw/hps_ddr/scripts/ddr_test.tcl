# quartus_stp -t scripts/ddr_test.tcl [status | run <mode> <burst> <size_mib> <seed> | sweep]
#
# Drives the "DDRT" source/probe of ddr_test_top over JTAG.
#   status                        decode the probe as it is now (no run started)
#   run <mode> <burst> <mib> <seed>
#                                 mode 0 write+verify, 1 read+verify, 2 write, 3 read+write
#                                 burst 1..128 beats, mib 1|2|4|8, seed 0..255
#   sweep                         write+verify, then read / write / read+write at
#                                 bursts 1..128 (4 MiB), and print a throughput table
# Default with no argument: status.
#
# Clock of the tester and both f2sdram ports: CLK_MHZ below (ddr_test_top.sv PLL).

set CLK_MHZ 150.0

set hw ""
foreach h [get_hardware_names] { if {[string match "*DE-SoC*" $h]} { set hw $h } }
if {$hw eq ""} { set hw [lindex [get_hardware_names] 0] }
set dev ""
foreach d [get_device_names -hardware_name $hw] { if {[string match "*5CSE*" $d]} { set dev $d } }

set idx -1
set info [get_insystem_source_probe_instance_info -device_name $dev -hardware_name $hw]
foreach inst $info {
    # {index source_width probe_width instance_id}
    if {[lsearch -exact $inst DDRT] >= 0} { set idx [lindex $inst 0] }
}
if {$idx < 0} {
    puts "no source/probe instance named DDRT on $dev (instances: $info); is ddr_test.sof loaded?"
    exit 1
}

start_insystem_source_probe -device_name $dev -hardware_name $hw

proc rd {} { return [read_probe_data -instance_index $::idx -value_in_hex] }
proc wr {v} { write_source_data -instance_index $::idx -value [format %04X $v] -value_in_hex }

proc field {hex hi lo} {
    # hex string can be 312 bits; Tcl 8.5+ has bignums
    set v [expr {"0x$hex" + 0}]
    return [expr {($v >> $lo) & ((1 << ($hi - $lo + 1)) - 1)}]
}
proc decode {hex} {
    set d [dict create]
    dict set d errors     [field $hex  31   0]
    dict set d rd_beats   [field $hex  63  32]
    dict set d wr_beats   [field $hex  95  64]
    dict set d cycles     [field $hex 127  96]
    dict set d wr_cycles  [field $hex 159 128]
    dict set d rd_cycles  [field $hex 191 160]
    dict set d first_idx  [field $hex 223 192]
    dict set d first_got  [field $hex 255 224]
    dict set d first_exp  [field $hex 287 256]
    dict set d max_pend   [field $hex 295 288]
    dict set d runs       [field $hex 303 296]
    set st [field $hex 311 304]
    foreach {name bit} {auto 0 busy 1 done 2 timed_out 3 rd_wait 4 wr_wait 5 h2f_rst_n 6 locked 7} {
        dict set d $name [expr {($st >> $bit) & 1}]
    }
    return $d
}
proc show {d} {
    puts [format "  status: locked=%d h2f_rst_n=%d busy=%d done=%d timed_out=%d auto=%d  waitrequest rd=%d wr=%d  runs=%d" \
        [dict get $d locked] [dict get $d h2f_rst_n] [dict get $d busy] [dict get $d done] [dict get $d timed_out] \
        [dict get $d auto] [dict get $d rd_wait] [dict get $d wr_wait] [dict get $d runs]]
    puts [format "  errors=%d rd_beats=%d wr_beats=%d cycles=%d wr_cycles=%d rd_cycles=%d max_rd_pending=%d" \
        [dict get $d errors] [dict get $d rd_beats] [dict get $d wr_beats] [dict get $d cycles] \
        [dict get $d wr_cycles] [dict get $d rd_cycles] [dict get $d max_pend]]
    if {[dict get $d errors] > 0} {
        puts [format "  first error: beat %d (byte addr 0x%08X) got 0x%08X expected 0x%08X (lane 0)" \
            [dict get $d first_idx] [expr {0x20000000 + 32 * [dict get $d first_idx]}] \
            [dict get $d first_got] [dict get $d first_exp]]
    }
}
proc bpc {beats cyc} { if {$cyc == 0} { return 0.0 } ; return [expr {double($beats) / $cyc}] }
proc mbs {beats cyc} { if {$cyc == 0} { return 0.0 } ; return [expr {$beats * 32.0 / $cyc * $::CLK_MHZ}] }

set src 0
proc run {mode burst mib seed} {
    set blog [expr {int(round(log($burst) / log(2)))}]
    set slog [expr {int(round(log($mib) / log(2)))}]
    set v [expr {($seed << 8) | ($slog << 6) | ($blog << 3) | ($mode << 1)}]
    wr $v
    after 20
    wr [expr {$v | 1}]
    after 20
    # wait for busy to drop (timeout ~0.45 s without progress)
    for {set i 0} {$i < 400} {incr i} {
        set d [decode [rd]]
        if {![dict get $d busy]} break
        after 10
    }
    wr $v
    return $d
}

set cmd [expr {[llength $quartus(args)] > 0 ? [lindex $quartus(args) 0] : "status"}]
puts "hardware: $hw / $dev, DDRT instance $idx, clock $CLK_MHZ MHz"
switch -- $cmd {
    status {
        show [decode [rd]]
    }
    run {
        lassign [lrange $quartus(args) 1 4] mode burst mib seed
        set d [run $mode $burst $mib $seed]
        show $d
        if {[dict get $d done]} {
            puts [format "  write: %.3f beats/cycle (%.0f MB/s)   read: %.3f beats/cycle (%.0f MB/s)   total: %.3f beats/cycle (%.0f MB/s)" \
                [bpc [dict get $d wr_beats] [dict get $d wr_cycles]] [mbs [dict get $d wr_beats] [dict get $d wr_cycles]] \
                [bpc [dict get $d rd_beats] [dict get $d rd_cycles]] [mbs [dict get $d rd_beats] [dict get $d rd_cycles]] \
                [bpc [expr {[dict get $d rd_beats] + [dict get $d wr_beats]}] [dict get $d cycles]] \
                [mbs [expr {[dict get $d rd_beats] + [dict get $d wr_beats]}] [dict get $d cycles]]]
        }
    }
    sweep {
        set seed 0x3C
        puts "write+verify 4 MiB, burst 32:"
        set d [run 0 32 4 $seed]
        show $d
        if {![dict get $d done] || [dict get $d errors] != 0} {
            puts "write+verify failed; not sweeping"
        } else {
            puts ""
            puts [format "%-6s %-22s %-22s %-34s %s" burst "read-only b/c MB/s" "write-only b/c MB/s" "read+write b/c (rd+wr) MB/s" errors]
            foreach b {1 2 4 8 16 32 64 128} {
                set r [run 1 $b 4 $seed]
                set w [run 2 $b 4 $seed]
                set c [run 3 $b 4 $seed]
                set ok [expr {[dict get $r done] && [dict get $w done] && [dict get $c done]}]
                puts [format "%-6d %.3f %6.0f           %.3f %6.0f           %.3f (%.3f+%.3f) %6.0f       %s" $b \
                    [bpc [dict get $r rd_beats] [dict get $r rd_cycles]] [mbs [dict get $r rd_beats] [dict get $r rd_cycles]] \
                    [bpc [dict get $w wr_beats] [dict get $w wr_cycles]] [mbs [dict get $w wr_beats] [dict get $w wr_cycles]] \
                    [bpc [expr {[dict get $c rd_beats] + [dict get $c wr_beats]}] [dict get $c cycles]] \
                    [bpc [dict get $c rd_beats] [dict get $c cycles]] [bpc [dict get $c wr_beats] [dict get $c cycles]] \
                    [mbs [expr {[dict get $c rd_beats] + [dict get $c wr_beats]}] [dict get $c cycles]] \
                    [expr {$ok ? "rd [dict get $r errors] / both [dict get $c errors]" : "TIMEOUT"}]]
            }
        }
    }
    default { puts "unknown command $cmd" }
}
end_insystem_source_probe
