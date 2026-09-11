// main control - opcode/funct3/funct7 in, every datapath control signal out

`define OP_RTYPE   7'b0110011
`define OP_ITYPE   7'b0010011
`define OP_LOAD    7'b0000011
`define OP_STORE   7'b0100011
`define OP_BRANCH  7'b1100011
`define OP_JAL     7'b1101111
`define OP_JALR    7'b1100111
`define OP_LUI     7'b0110111
`define OP_AUIPC   7'b0010111
`define OP_FENCE   7'b0001111
`define OP_SYSTEM  7'b1110011

module control_unit (
    input  logic [6:0] opcode,
    input  logic [2:0] funct3,
    input  logic [6:0] funct7,

    output logic [3:0] ALUOp,
    output logic       ALUSrcA,
    output logic       ALUSrcB,
    output logic [2:0] imm_fmt,
    output logic       RegWrite,
    output logic       MemRead,
    output logic       MemWrite,
    output logic [1:0] WBSel,
    output logic       Branch,
    output logic       Jump,
    output logic       JumpSrc,
    // lui/auipc/jal park immediate bits where rs1/rs2 live - these say when the field is really a register
    output logic       uses_rs1,   // so hazard_unit doesn't stall on a coincidence
    output logic       uses_rs2
);


    always_comb begin
        ALUOp    = 4'b0000;
        ALUSrcA  = 1'b0;
        ALUSrcB  = 1'b0;
        imm_fmt  = 3'b000;
        RegWrite = 1'b0;
        MemRead  = 1'b0;
        MemWrite = 1'b0;
        WBSel    = 2'b00;
        Branch   = 1'b0;
        Jump     = 1'b0;
        JumpSrc  = 1'b0;
        uses_rs1 = 1'b0;
        uses_rs2 = 1'b0;

        case (opcode)
            `OP_RTYPE: begin
                RegWrite = 1'b1;
                uses_rs1 = 1'b1;
                uses_rs2 = 1'b1;
                case (funct3)
                    3'b000:  ALUOp = (funct7 == 7'b0100000) ? 4'b0001 : 4'b0000; // sub : add
                    3'b001:  ALUOp = 4'b0010; // sll
                    3'b010:  ALUOp = 4'b0011; // slt
                    3'b011:  ALUOp = 4'b0100; // sltu
                    3'b100:  ALUOp = 4'b0101; // xor
                    3'b101:  ALUOp = (funct7 == 7'b0100000) ? 4'b0111 : 4'b0110; // sra : srl
                    3'b110:  ALUOp = 4'b1000; // or
                    3'b111:  ALUOp = 4'b1001; // and
                    default: ALUOp = 4'b0000;
                endcase
            end

            `OP_ITYPE: begin
                ALUSrcB  = 1'b1;
                RegWrite = 1'b1;
                uses_rs1 = 1'b1;
                case (funct3)
                    3'b000:  ALUOp = 4'b0000; // addi
                    3'b010:  ALUOp = 4'b0011; // slti
                    3'b011:  ALUOp = 4'b0100; // sltiu
                    3'b100:  ALUOp = 4'b0101; // xori
                    3'b110:  ALUOp = 4'b1000; // ori
                    3'b111:  ALUOp = 4'b1001; // andi
                    3'b001:  ALUOp = 4'b0010; // slli
                    3'b101:  ALUOp = (funct7 == 7'b0100000) ? 4'b0111 : 4'b0110; // srai : srli
                    default: ALUOp = 4'b0000;
                endcase
            end

            `OP_LOAD: begin
                ALUSrcB  = 1'b1;
                RegWrite = 1'b1;
                MemRead  = 1'b1;
                WBSel    = 2'b01;
                uses_rs1 = 1'b1;
            end

            `OP_STORE: begin
                ALUSrcB  = 1'b1;
                imm_fmt  = 3'b001;
                MemWrite = 1'b1;
                uses_rs1 = 1'b1;
                uses_rs2 = 1'b1;
            end

            `OP_BRANCH: begin
                imm_fmt  = 3'b010;
                Branch   = 1'b1;
                uses_rs1 = 1'b1;
                uses_rs2 = 1'b1;
                case (funct3)
                    3'b000:  ALUOp = 4'b0001; // beq  -> SUB
                    3'b001:  ALUOp = 4'b0001; // bne  -> SUB
                    3'b100:  ALUOp = 4'b0011; // blt  -> SLT
                    3'b101:  ALUOp = 4'b0011; // bge  -> SLT
                    3'b110:  ALUOp = 4'b0100; // bltu -> SLTU
                    3'b111:  ALUOp = 4'b0100; // bgeu -> SLTU
                    default: ALUOp = 4'b0000;
                endcase
            end

            `OP_JAL: begin
                imm_fmt  = 3'b100;
                RegWrite = 1'b1;
                WBSel    = 2'b10;
                Jump     = 1'b1;
            end

            `OP_JALR: begin
                ALUSrcB  = 1'b1;
                RegWrite = 1'b1;
                WBSel    = 2'b10;
                Jump     = 1'b1;
                JumpSrc  = 1'b1;
                uses_rs1 = 1'b1;
            end

            `OP_LUI: begin
                imm_fmt  = 3'b011;
                RegWrite = 1'b1;
                WBSel    = 2'b11;
            end

            `OP_AUIPC: begin
                ALUSrcA  = 1'b1;
                ALUSrcB  = 1'b1;
                imm_fmt  = 3'b011;
                RegWrite = 1'b1;
            end

            `OP_FENCE, `OP_SYSTEM: ; // treated as nops for now

            default: ;
        endcase
    end

endmodule
