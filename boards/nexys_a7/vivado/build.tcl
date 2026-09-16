# Non-project build for the Nexys A7-100T LED demo: synth, implement, bitstream.
#
#   cd <repo root>
#   vivado -mode batch -source boards/nexys_a7/vivado/build.tcl
#
# Everything lands in boards/nexys_a7/vivado/build/. No .xpr, so nothing goes stale
# when files get renamed - the source list comes from rv32i_core.f every run.
#
# LUTRAM instead of block RAM, to compare:
#   vivado -mode batch -source boards/nexys_a7/vivado/build.tcl -tclargs -imem_sync 0 -dmem_sync 0

set part      xc7a100tcsg324-1
set top       board_top
set imem_sync 1
set dmem_sync 1

for {set i 0} {$i < [llength $argv]} {incr i 2} {
    switch -- [lindex $argv $i] {
        -part      { set part      [lindex $argv [expr {$i + 1}]] }
        -imem_sync { set imem_sync [lindex $argv [expr {$i + 1}]] }
        -dmem_sync { set dmem_sync [lindex $argv [expr {$i + 1}]] }
        default    { puts "ignoring unknown option [lindex $argv $i]" }
    }
}

set script_dir [file normalize [file dirname [info script]]]
set board_dir  [file normalize $script_dir/..]
set repo_root  [file normalize $board_dir/../..]
set outdir     $script_dir/build
file mkdir $outdir

# $readmemh resolves against the process working directory, so sit in the repo root.
# board_top's default HEXFILE is relative to that, and passing a path as a string
# generic is fiddly to quote - get it wrong and you get an all-zero memory that
# still builds and does nothing on the board
cd $repo_root

set hexfile $board_dir/fw/blink.hex
if {![file exists $hexfile]} {
    error "no $hexfile - build it first with 'make blink'"
}

source $repo_root/rv32i_core.tcl
read_verilog -sv $board_dir/gpio.sv
read_verilog -sv $board_dir/board_top.sv
read_xdc $board_dir/nexys_a7_100t.xdc

synth_design -top $top -part $part \
    -generic IMEM_SYNC=$imem_sync \
    -generic DMEM_SYNC=$dmem_sync
write_checkpoint -force $outdir/post_synth.dcp
report_utilization -file $outdir/post_synth_util.rpt

opt_design
place_design
phys_opt_design
route_design

write_checkpoint -force $outdir/post_route.dcp
report_utilization        -file $outdir/post_route_util.rpt
report_timing_summary -max_paths 10 -file $outdir/post_route_timing.rpt
report_drc                -file $outdir/post_route_drc.rpt

write_bitstream -force $outdir/board_top.bit

# the two numbers worth seeing without opening a report
set wns   "?"
set brams "?"
catch { set wns   [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]] }
catch { set brams [llength [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ BMEM.*.*}]] }
puts "=========================================================="
puts " WNS        : $wns ns   (negative means it missed 100 MHz)"
puts " block RAMs : $brams    (0 means the memories went to LUTs)"
puts " bitstream  : $outdir/board_top.bit"
puts "=========================================================="
