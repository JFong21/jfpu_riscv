// immediate decode + sign extend, I/S/B/U/J

module rv32i_imm_gen import rv32i_pkg::*; (
    input  logic [31:0] instr,
    input  logic [2:0]  imm_format,
    output logic [31:0] imm_out
);

    assign imm_out =    imm_format == IMM_I ? {{21{instr[31]}}, instr[30:20]} :
                        imm_format == IMM_S ? {{21{instr[31]}}, instr[30:25], instr[11:7]} :
                        imm_format == IMM_B ? {{20{instr[31]}}, instr[7], instr[30:25], instr[11:8], 1'b0} :
                        imm_format == IMM_U ? {instr[31:12], {12{1'b0}}} :
                        imm_format == IMM_J ? {{12{instr[31]}},instr[19:12], instr[20], instr[30:21], 1'b0} :
                        imm_format == IMM_4 ? 32'd4 :
                        imm_format == IMM_Z ? 32'd0 :
                        '0;

endmodule
