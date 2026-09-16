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

# half the period each way for the bus, so the MEM/WB paths to and from a peripheral
# are constrained rather than ignored. tighten if your slave is slow to respond.
set_input_delay  -clock clk 5.000 [get_ports {wb_ack_i wb_stall_i}]
set_input_delay  -clock clk 5.000 [get_ports {wb_dat_i[*]}]
set_output_delay -clock clk 5.000 [get_ports {wb_cyc_o wb_stb_o wb_we_o}]
set_output_delay -clock clk 5.000 [get_ports {wb_adr_o[*] wb_dat_o[*] wb_sel_o[*]}]
