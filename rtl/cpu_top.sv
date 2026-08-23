// cpu_top.sv - FPGA-facing top module for Nexys A7-100T
//
// STUB: wraps datapath.sv with board-level clock/reset ports. Instruction
// and data memory (block RAM) are not yet instantiated here.

module cpu_top (
    input  logic clk,      // 100 MHz board oscillator (net CLK100MHZ on Nexys A7)
    input  logic rst_n     // active-low reset (wire to a pushbutton/switch)

    // TODO: add board I/O as needed once the datapath can execute programs,
    // e.g. LEDs for debug output:
    // output logic [15:0] led
);

    // TODO: instantiate imem/dmem (block RAM, loaded via $readmemh for sim,
    // or IP-generated BRAM for synthesis) and connect to datapath below.

    // datapath dp (
    //     .clk        (clk),
    //     .rst_n      (rst_n),
    //     .imem_addr  (),
    //     .imem_rdata (),
    //     .dmem_addr  (),
    //     .dmem_wdata (),
    //     .dmem_we    (),
    //     .dmem_rdata ()
    // );

endmodule
