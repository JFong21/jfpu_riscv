# nexys_a7_100t.xdc - Placeholder Xilinx constraints file for the
# Digilent Nexys A7-100T (XC7A100T-1CSG324C).
#
# TODO: fill in once cpu_top.sv has real board I/O (clock, reset, LEDs,
# switches, etc.). Pin numbers below are the well-known Nexys A7 100 MHz
# clock and a couple of buttons/LEDs as a starting reference - verify
# against the official Digilent Nexys A7 reference .xdc before use.

## Clock signal (100 MHz)
# set_property -dict { PACKAGE_PIN E3    IOSTANDARD LVCMOS33 } [get_ports { clk }];
# create_clock -add -name sys_clk_pin -period 10.00 -waveform {0 5} [get_ports { clk }];

## Reset (active-low pushbutton, e.g. CPU_RESET on Nexys A7)
# set_property -dict { PACKAGE_PIN C12   IOSTANDARD LVCMOS33 } [get_ports { rst_n }];

## LEDs (example: led[0])
# set_property -dict { PACKAGE_PIN H17   IOSTANDARD LVCMOS33 } [get_ports { led[0] }];
