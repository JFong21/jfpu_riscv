# ooc_impl.tcl - place and route an OOC synth checkpoint and report post-route timing.
#
#   vivado -mode batch -source scripts/ooc_impl.tcl -tclargs build/ooc_i1d1
#
# Takes a folder holding rv32i_core_ooc.dcp (what ooc_synth.tcl writes). Writes
# synth_/route_ timing summaries and utilization next to it, plus route.dcp. The
# post-synth number is an estimate, and the post-route one is what to close against.

set dir [lindex $argv 0]

proc rep {tag dir} {
    set s [get_timing_paths -max_paths 1 -setup]
    puts "### $tag WNS_all=[get_property SLACK $s]"
    report_timing_summary -file $dir/${tag}_timing_summary.rpt
    report_utilization    -file $dir/${tag}_util.rpt
    report_timing -from [all_registers] -to [all_registers] -max_paths 5 -nworst 1 \
        -file $dir/${tag}_reg2reg.rpt
    foreach p [get_timing_paths -from [all_registers] -to [all_registers] -max_paths 5 \
                   -nworst 1 -sort_by slack -setup] {
        puts [format "### %s R2R %s | %s -> %s | lvl=%s | dp=%.3f" $tag [get_property SLACK $p] \
            [get_property STARTPOINT_PIN $p] [get_property ENDPOINT_PIN $p] \
            [get_property LOGIC_LEVELS $p] [get_property DATAPATH_DELAY $p]]
    }
}

open_checkpoint $dir/rv32i_core_ooc.dcp
rep synth $dir
opt_design
place_design
route_design
rep route $dir
write_checkpoint -force $dir/route.dcp
