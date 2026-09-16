// main control - opcode/funct3/funct7 in, every rv32i_datapath control signal out


module rv32i_control_unit import rv32i_pkg::*; (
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
    output logic       uses_rs1,   // so rv32i_hazard_unit doesn't stall on a coincidence
    output logic       uses_rs2
);


    always_comb begin
        ALUOp    = ALU_ADD;
        ALUSrcA  = 1'b0;
        ALUSrcB  = 1'b0;
        imm_fmt  = IMM_I;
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
            OP_RTYPE: begin
                RegWrite = 1'b1;
                uses_rs1 = 1'b1;
                uses_rs2 = 1'b1;
                case (funct3)
                    3'b000:  ALUOp = (funct7 == 7'b0100000) ? ALU_SUB : ALU_ADD;
                    3'b001:  ALUOp = ALU_SLL;  // sll
                    3'b010:  ALUOp = ALU_SLT;  // slt
                    3'b011:  ALUOp = ALU_SLTU; // sltu
                    3'b100:  ALUOp = ALU_XOR;  // xor
                    3'b101:  ALUOp = (funct7 == 7'b0100000) ? ALU_SRA : ALU_SRL;
                    3'b110:  ALUOp = ALU_OR;   // or
                    3'b111:  ALUOp = ALU_AND;  // and
                    default: ALUOp = ALU_ADD;
                endcase
            end

            OP_ITYPE: begin
                ALUSrcB  = 1'b1;
                RegWrite = 1'b1;
                uses_rs1 = 1'b1;
                case (funct3)
                    3'b000:  ALUOp = ALU_ADD;  // addi
                    3'b010:  ALUOp = ALU_SLT;  // slti
                    3'b011:  ALUOp = ALU_SLTU; // sltiu
                    3'b100:  ALUOp = ALU_XOR;  // xori
                    3'b110:  ALUOp = ALU_OR;   // ori
                    3'b111:  ALUOp = ALU_AND;  // andi
                    3'b001:  ALUOp = ALU_SLL;  // slli
                    3'b101:  ALUOp = (funct7 == 7'b0100000) ? ALU_SRA : ALU_SRL;
                    default: ALUOp = ALU_ADD;
                endcase
            end

            OP_LOAD: begin
                ALUSrcB  = 1'b1;
                RegWrite = 1'b1;
                MemRead  = 1'b1;
                WBSel    = 2'b01;
                uses_rs1 = 1'b1;
            end

            OP_STORE: begin
                ALUSrcB  = 1'b1;
                imm_fmt  = IMM_S;
                MemWrite = 1'b1;
                uses_rs1 = 1'b1;
                uses_rs2 = 1'b1;
            end

            OP_BRANCH: begin
                imm_fmt  = IMM_B;
                Branch   = 1'b1;
                uses_rs1 = 1'b1;
                uses_rs2 = 1'b1;
                case (funct3)
                    3'b000:  ALUOp = ALU_SUB;  // beq  -> SUB
                    3'b001:  ALUOp = ALU_SUB;  // bne  -> SUB
                    3'b100:  ALUOp = ALU_SLT;  // blt  -> SLT
                    3'b101:  ALUOp = ALU_SLT;  // bge  -> SLT
                    3'b110:  ALUOp = ALU_SLTU; // bltu -> SLTU
                    3'b111:  ALUOp = ALU_SLTU; // bgeu -> SLTU
                    default: ALUOp = ALU_ADD;
                endcase
            end

            OP_JAL: begin
                imm_fmt  = IMM_J;
                RegWrite = 1'b1;
                WBSel    = 2'b10;
                Jump     = 1'b1;
            end

            OP_JALR: begin
                ALUSrcB  = 1'b1;
                RegWrite = 1'b1;
                WBSel    = 2'b10;
                Jump     = 1'b1;
                JumpSrc  = 1'b1;
                uses_rs1 = 1'b1;
            end

            OP_LUI: begin
                imm_fmt  = IMM_U;
                RegWrite = 1'b1;
                WBSel    = 2'b11;
            end

            OP_AUIPC: begin
                ALUSrcA  = 1'b1;
                ALUSrcB  = 1'b1;
                imm_fmt  = IMM_U;
                RegWrite = 1'b1;
            end

            OP_FENCE, OP_SYSTEM: ; // treated as nops for now

            default: ;
        endcase
    end

endmodule
