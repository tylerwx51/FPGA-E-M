# quartus_cdb -t scripts/dump_placement.tcl   (after make build)
# Dump every placed atom as: type<TAB>location<TAB>name
package require ::quartus::chip_planner
package require ::quartus::project
project_open fdtd2d
read_netlist
set fh [open build/placement.tsv w]
foreach t {lcell dsp ram pll io} {
  foreach_in_collection n [get_nodes -type $t] {
    puts $fh "$t\t[get_node_info -node $n -info {Location String}]\t[get_node_info -node $n -info name]"
  }
}
close $fh
project_close
