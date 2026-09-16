# Program the board over USB-JTAG with whatever build.tcl last produced.
#   vivado -mode batch -source boards/nexys_a7/vivado/program.tcl
# Board powered on, JP1 set to JTAG, USB in the PROG port.

set script_dir [file normalize [file dirname [info script]]]
set bit        $script_dir/build/board_top.bit
if {![file exists $bit]} { error "no $bit - run build.tcl first" }

open_hw_manager
connect_hw_server
open_hw_target
current_hw_device [lindex [get_hw_devices xc7a100t_0] 0]
set_property PROGRAM.FILE $bit [current_hw_device]
program_hw_devices [current_hw_device]
puts "programmed $bit"
