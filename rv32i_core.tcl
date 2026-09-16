# Sources the rv32i_core RTL into an open Vivado design, in dependency order.
#   source /path/to/riscv-core/rv32i_core.tcl
# Paths resolve against this script, so it works from a submodule at any depth.
# Non-Vivado flows want rv32i_core.f instead: verilator -f rv32i_core.f, or read_verilog -f.

set rv32i_dir [file normalize [file dirname [info script]]]
set fh [open [file join $rv32i_dir rv32i_core.f] r]
set files [split [string trim [read $fh]] "\n"]
close $fh

foreach f $files {
    if {[string trim $f] eq "" || [string match "#*" $f]} { continue }
    read_verilog -sv [file join $rv32i_dir $f]
}
