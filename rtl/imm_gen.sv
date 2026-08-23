// imm_gen.sv - RV32I Immediate Generator
//
// STUB: port list only, no logic yet. Third module to implement per the
// build order in README.md.
//
// Decodes and sign-extends the immediate for I/S/B/U/J-type instructions
// from the raw 32-bit instruction word.

module imm_gen (
    input  logic [31:0] instr,
    output logic [31:0] imm_out
);

    // TODO: decode instr[6:0] opcode to select I/S/B/U/J immediate format
    // and sign-extend to 32 bits.
    assign imm_out = 32'b0;

endmodule
