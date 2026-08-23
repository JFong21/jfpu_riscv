// control_unit.sv - RV32I single-cycle main control unit
//
// STUB: port list only, no logic yet. Fourth module to implement per the
// build order in README.md.

module control_unit (
    input  logic [6:0] opcode,
    input  logic [2:0] funct3,
    input  logic [6:0] funct7,

    output logic        reg_write,
    output logic        mem_write,
    output logic        mem_to_reg,
    output logic        alu_src,      // 0: rs2, 1: immediate
    output logic        branch,
    output logic        jump,
    output logic [3:0]  alu_op
);

    // TODO: decode opcode/funct3/funct7 into datapath control signals.
    assign reg_write  = 1'b0;
    assign mem_write  = 1'b0;
    assign mem_to_reg = 1'b0;
    assign alu_src    = 1'b0;
    assign branch     = 1'b0;
    assign jump       = 1'b0;
    assign alu_op     = 4'b0;

endmodule
