# Synthesize rv32i_core on its own, out of context - utilization and Fmax for the
# CPU with no board design around it.
#
#   cd <repo root>
#   vivado -mode batch -source scripts/ooc_synth.tcl
#
# LUTRAM instead of block RAM:
#   vivado -mode batch -source scripts/ooc_synth.tcl -tclargs -imem_sync 0 -dmem_sync 0
#
# Non-project: no .xpr to go stale, sources come from rv32i_core.f every run.
# Reports land in build/ooc/. Open the checkpoint to poke at it:
#   vivado build/ooc/rv32i_core_ooc.dcp

set part      xc7a100tcsg324-1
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
set repo_root  [file normalize $script_dir/..]
set outdir     $repo_root/build/ooc
file mkdir $outdir

# $readmemh resolves against the working directory, and IMEM_HEXFILE defaults to
# tests/hand_asm/program1.hex, so sit in the repo root and the memories fill up
cd $repo_root

source $repo_root/rv32i_core.tcl
read_xdc $repo_root/constraints/rv32i_core_ooc.xdc

synth_design -top rv32i_core -part $part -mode out_of_context \
    -generic IMEM_SYNC=$imem_sync \
    -generic DMEM_SYNC=$dmem_sync

write_checkpoint -force $outdir/rv32i_core_ooc.dcp
report_utilization        -file $outdir/utilization.rpt
report_timing_summary -max_paths 10 -file $outdir/timing.rpt

# the number that means something: register to register, inside the core. paths off
# the bus ports mostly measure the made-up I/O budget in the xdc, since out of
# context there is no peripheral on the other end
report_timing -from [all_registers] -to [all_registers] -max_paths 5 -nworst 5 \
    -file $outdir/timing_reg2reg.rpt

set wns   "?"
set r2r   "?"
set fmax  "?"
set brams "?"
set luts  "?"
catch { set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]] }
catch {
    set r2r  [get_property SLACK [get_timing_paths -from [all_registers] \
                                     -to [all_registers] -max_paths 1 -nworst 1 -setup]]
    set fmax [format %.1f [expr {1000.0 / (10.0 - $r2r)}]]
}
catch { set brams [llength [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ BMEM.*.*}]] }
catch { set luts  [llength [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ LUT.*}]] }

puts "=================================================================="
puts " IMEM_SYNC=$imem_sync DMEM_SYNC=$dmem_sync   (1 = block RAM)"
puts " WNS all      : $wns ns   includes bus ports and their xdc budget"
puts " WNS reg2reg  : $r2r ns   the core itself"
puts " Fmax reg2reg : $fmax MHz  post-synth estimate, routing not final"
puts " block RAMs   : $brams"
puts " LUTs         : $luts"
puts " reports      : $outdir"
puts "=================================================================="
puts " post-synth only - no pins, so this cannot be implemented or"
puts " turned into a bitstream. that needs a top with real I/O."
puts "=================================================================="
