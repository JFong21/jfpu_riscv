// cpu_top.sv - FPGA-facing top module for Nexys A7-100T


module cpu_top #(
    parameter IMEM_HEXFILE = "tests/hand_asm/program1.hex"
)(
    input  logic clk,      // 100 MHz board oscillator (net CLK100MHZ on Nexys A7)
    input  logic rst_n     // active-low reset (wire to a pushbutton/switch)
);

    logic  [31:0]   imem_addr;
    logic  [31:0]   imem_rdata;
    logic  [31:0]   dmem_addr;
    logic  [31:0]   dmem_wdata;
    logic  dmem_re;
    logic  dmem_we;
    logic  [31:0]   dmem_rdata;
    logic  [2:0]    funct3;


    data_mem dm (
        .clk (clk),
        .addr(dmem_addr),
        .write_data(dmem_wdata),
        .MemRead(dmem_re),
        .MemWrite(dmem_we),
        .funct3(funct3),
        .read_data(dmem_rdata)
    );

    instr_mem #(.DEPTH ( 256 ), .HEXFILE(IMEM_HEXFILE))  u_instr_mem (
        .clk       (clk       ),
        .addr      (imem_addr ),
        .instr     (imem_rdata)
    );

    datapath dp (
        .clk        (clk),
        .rst_n      (rst_n),
        .imem_addr  (imem_addr),
        .imem_rdata (imem_rdata),
        .dmem_addr  (dmem_addr),
        .dmem_wdata (dmem_wdata),
        .dmem_re    (dmem_re),
        .dmem_we    (dmem_we),
        .dmem_rdata (dmem_rdata),
        .funct3     (funct3)
    );

endmodule
