# Generic BRD check: list the source/probe instances, read every probe twice,
# 2 s apart (the self-test windows advance in between).
source [file join [file dirname [info script]] common.tcl]
set info [sp_info]
if {![sp_open]} { exit 1 }
foreach i $info { set idx [lindex $i 0]; puts "R probe_a$idx [rd $idx]" }
after 2000
foreach i $info { set idx [lindex $i 0]; puts "R probe_b$idx [rd $idx]" }
end_insystem_source_probe
