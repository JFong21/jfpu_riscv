// datapath.sv - Top-level single-cycle RV32I datapath
//
// STUB: this is where alu, regfile, imm_gen, control_unit and pc_reg get
// wired together. Leave as a passthrough stub until each submodule above
// is individually implemented and simulated (see README.md build order),
// then come back and do the integration here.

module datapath (
    input  logic         clk,
    input  logic         rst_n,

    // Instruction memory interface
    output logic [31:0]  imem_addr,
    input  logic [31:0]  imem_rdata,

    // Data memory interface
    output logic [31:0]  dmem_addr,
    output logic [31:0]  dmem_wdata,
    output logic         dmem_we,
    input  logic [31:0]  dmem_rdata
);

    // TODO: instantiate pc_reg, alu, regfile, imm_gen, control_unit and
    // wire up the single-cycle datapath.
    assign imem_addr  = 32'b0;
    assign dmem_addr  = 32'b0;
    assign dmem_wdata = 32'b0;
    assign dmem_we    = 1'b0;

endmodule
