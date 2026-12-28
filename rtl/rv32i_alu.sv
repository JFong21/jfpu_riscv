// rv32i rv32i_alu. op encoding lives in rv32i_pkg, rv32i_control_unit picks from the same list

module rv32i_alu import rv32i_pkg::*; (
    input  logic [31:0] a,
    input  logic [31:0] b,
    input  logic [3:0]  alu_op,
    output logic [31:0] result
);

    // Computed sperate due to SV inline casting behaviour
    logic [31:0] sra_result;
    logic        slt, sltu;
    assign sra_result = $signed(a) >>> b[4:0];
    assign slt        = $signed(a) < $signed(b);
    assign sltu       = a < b;

`ifdef RV32I_ALU_ALTOPS
    // formal only (formal/ooo.sby): a cheap stand-in for every operation, so the out-of-order
    // core's checks are about where operands and results go, not arithmetic. It tells a from b
    // (b is rotated) and one op from another. The real ALU is proved in formal/isa.sby, which
    // checks this same module in the in-order core
    assign result = a ^ {b[7:0], b[31:8]} ^ {28'd0, alu_op};
`else
    assign result = alu_op == ALU_ADD  ? a + b :
                alu_op == ALU_SUB  ? a - b :
                alu_op == ALU_SLL  ? a << b[4:0] :
                alu_op == ALU_SLT  ? {31'd0, slt} :
                alu_op == ALU_SLTU ? {31'd0, sltu} :
                alu_op == ALU_XOR  ? a ^ b :
                alu_op == ALU_SRL  ? a >> b[4:0] :
                alu_op == ALU_SRA  ? sra_result :
                alu_op == ALU_OR   ? a | b :
                alu_op == ALU_AND  ? a & b : '0;
`endif

endmodule
