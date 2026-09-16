module rv32i_target_adder (
    input  logic [31:0] pc,
    input  logic [31:0] rs1,
    input  logic [31:0] imm,
    input  logic        jumpsrc,
    output logic [31:0] target
);

    assign target = jumpsrc ? (rs1 + imm) & ~32'b1 : pc + imm;
endmodule