# rv32i_core_ooc.xdc - synthesize the CPU on its own, out of context.
#
# rv32i_core has no board I/O: just clk, rst_n and the Wishbone master. So there are
# no pins to assign - this only gives the tool a clock and a budget for the bus, which
# is all it needs to report utilization and Fmax for the core by itself.
#
# In Vivado: set rv32i_core as the top module, add this file as a constraint, and set
# the synth run to out-of-context (Settings > Synthesis > More Options:
#   -mode out_of_context
# ) so it does not try to insert I/O buffers on the bus.
#
# 10 ns = 100 MHz. Loosen it if you just want a number rather than a pass.

create_clock -name clk -period 10.000 [get_ports clk]

# async pushbutton-style reset, synchronized by whatever wraps the core
set_false_path -from [get_ports rst_n]

# A budget for the bus, so those paths are constrained rather than ignored. 2 ns is a
# guess at what a peripheral inside the same device costs; the real number depends on
# your slave, and out of context there is nothing on the other end to measure.
#
# Watch out when reading the report: with any budget at all, the port paths tend to
# dominate the worst-slack list and say more about this number than about the core.
# For the CPU's own speed, ask for register-to-register only:
#   report_timing -from [all_registers] -to [all_registers]
set_input_delay  -clock clk 2.000 [get_ports {wb_ack_i wb_stall_i}]
set_input_delay  -clock clk 2.000 [get_ports {wb_dat_i[*]}]
set_output_delay -clock clk 2.000 [get_ports {wb_cyc_o wb_stb_o wb_we_o}]
set_output_delay -clock clk 2.000 [get_ports {wb_adr_o[*] wb_dat_o[*] wb_sel_o[*]}]
