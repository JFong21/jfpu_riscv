// alu.sv - RV32I Arithmetic Logic Unit
//
// STUB: port list only, no logic yet. First module to implement per the
// build order in README.md.
//
// alu_op encoding (suggested, finalize when control_unit.sv is written):
//   0000 ADD   0001 SUB    0010 SLL   0011 SLT
//   0100 SLTU  0101 XOR    0110 SRL   0111 SRA
//   1000 OR    1001 AND

module alu (
    input  logic [31:0] a,
    input  logic [31:0] b,
    input  logic [3:0]  alu_op,
    output logic [31:0] result,
    output logic        zero
);

    // TODO: implement ALU operations
    assign result = 32'b0;
    assign zero   = (result == 32'b0);

endmodule
