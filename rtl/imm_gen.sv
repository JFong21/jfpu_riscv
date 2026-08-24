// imm_gen.sv - RV32I Immediate Generator
//
// Decodes and sign-extends the immediate for I/S/B/U/J-type instructions
// from the raw 32-bit instruction word.

`define ITYPE 3'b000
`define STYPE 3'b001
`define BTYPE 3'b010
`define UTYPE 3'b011
`define JTYPE 3'b100

module imm_gen (
    input  logic [31:0] instr,
    input  logic [2:0]  imm_format,
    output logic [31:0] imm_out
);

    assign imm_out =    imm_format == `ITYPE ? {{21{instr[31]}}, instr[30:20]} :
                        imm_format == `STYPE ? {{21{instr[31]}}, instr[30:25], instr[11:7]} :
                        imm_format == `BTYPE ? {{20{instr[31]}}, instr[7], instr[30:25], instr[11:8], 1'b0} :
                        imm_format == `UTYPE ? {instr[31:12], {12{1'b0}}} :
                        imm_format == `JTYPE ? {{12{instr[31]}},instr[19:12], instr[20], instr[30:21], 1'b0} :
                        '0;

endmodule
