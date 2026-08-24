// alu.sv - RV32I Arithmetic Logic Unit
//
// alu_op encoding (suggested, finalize when control_unit.sv is written):
//   0000 ADD   0001 SUB    0010 SLL   0011 SLT
//   0100 SLTU  0101 XOR    0110 SRL   0111 SRA
//   1000 OR    1001 AND

`define ADD     4'b0000
`define SUB     4'b0001
`define SLL     4'b0010
`define SLT     4'b0011
`define SLTU    4'b0100
`define XOR     4'b0101
`define SRL     4'b0110
`define SRA     4'b0111
`define OR      4'b1000
`define AND     4'b1001

module alu (
    input  logic [31:0] a,
    input  logic [31:0] b,
    input  logic [3:0]  alu_op,
    output logic [31:0] result,
    output logic        zero
);

    // Computed as a separate assign so the arithmetic (sign-extending)
    // shift is evaluated in its own self-contained signed context.
    // Inlined directly into the ternary chain below, `$signed(a) >>> ...`
    // silently loses its sign extension because the chain's overall
    // result type gets unified as unsigned (most other branches are
    // plain unsigned arithmetic) - a classic SystemVerilog gotcha.
    logic [31:0] sra_result;
    assign sra_result = $signed(a) >>> b[4:0];

    assign zero   = (result == 32'b0);
    assign result = alu_op == `ADD  ? a + b :
                alu_op == `SUB  ? a - b :
                alu_op == `SLL  ? a << b[4:0] :
                alu_op == `SLT  ? {31'd0, $signed(a) < $signed(b)} :
                alu_op == `SLTU ? {31'd0, $unsigned(a) < $unsigned(b)} :
                alu_op == `XOR  ? a ^ b :
                alu_op == `SRL  ? a >> b[4:0] :
                alu_op == `SRA  ? sra_result :
                alu_op == `OR   ? a | b :
                alu_op == `AND  ? a & b : '0;

endmodule
