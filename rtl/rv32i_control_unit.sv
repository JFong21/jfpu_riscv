// main control - opcode/funct3/funct7 in, every rv32i_datapath control signal out
//
// M_EXT=1 adds the M extension: R-type with funct7 0000001 is mul/mulh/mulhsu/mulhu/div/divu/
// rem/remu (funct3), run by rv32i_mdu. With M_EXT=0 those encodings are illegal.
//
// NN_EXT=1 adds Xjfnn (rv32i_nnu, docs/nn_extension.md): custom-0 (0001011), funct7 00000aa,
// funct3 000 nn.mac (rd must be x0), 001 nn.acc (rs2 must be x0), 010 nn.rq. Anything else
// in custom-0 stays illegal, and with NN_EXT=0 all of it is.
//
// MMU=1 adds S and U modes (docs/mmu.md): sret, sfence.vma, the supervisor CSRs, and the
// privilege rules for all of them, from the current privilege level (priv) and mstatus TVM,
// TW, TSR. A CSR is legal only at or above the level in its address bits 9:8; satp and
// sfence.vma trap in S-mode with TVM; sret with TSR; wfi below M with TW; the user counters
// (cycle, time, instret) below M only where mcounteren (and in U-mode scounteren) let them.
// sfence.vma runs as a jump to pc + 4, like fence.i, so what was fetched behind it under the
// old translations is fetched again; rv32i_datapath flushes the TLBs as it retires. A CSR
// instruction naming satp, or writing mstatus/sstatus, is marked CsrFl: rv32i_datapath refetches
// after it too (and flushes the TLBs after satp).
// priv only changes with a trap or an xret, which flush everything younger, so the level an
// instruction is decoded with is the level it runs at.
//
// A_EXT=1 adds the A extension's word forms: lr.w, sc.w, amoswap/add/xor/and/or/min/max/minu/
// maxu.w (aq/rl are accepted and mean nothing on one in-order hart). They address rs1 alone
// (IMM_Z) and rv32i_datapath runs them over several cycles in EX (docs/mmu.md, "atomics").
//
// also the illegal-instruction check: anything that isn't an rv32i(m) + Zicsr encoding this core
// runs raises Illegal and none of the other outputs, so it reaches EX as a pure bubble that
// rv32i_datapath turns into a trap. instr is only read for that and for SYSTEM


module rv32i_control_unit import rv32i_pkg::*; #(
    parameter bit M_EXT  = 1'b1,
    parameter bit NN_EXT = 1'b1,
    parameter bit FENCEI = 1'b0,   // fence.i is legal (rv32i_core with caches)
    parameter bit MMU    = 1'b0,   // S and U modes, Sv32
    parameter bit A_EXT  = 1'b0    // lr/sc/amo
)(
    input  logic [6:0] opcode,
    input  logic [2:0] funct3,
    input  logic [6:0] funct7,
    input  logic [31:0] instr,     // the whole word, for SYSTEM and the CSR address
    // MMU: the current privilege level and the mstatus bits that trap things below M, all
    // flops (rv32i_csr). cnt_en: cycle, time, instret readable at this level (bits 0-2)
    input  logic [1:0] priv,
    input  logic       tvm,
    input  logic       tw,
    input  logic       tsr,
    input  logic [2:0] cnt_en,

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
    output logic       uses_rs2,
    output logic       Mdu,        // an M-extension op, funct3 says which
    output logic       Nn,         // an Xjfnn op (rv32i_nnu), funct3 says which
    output logic       Csr,        // csrrw/csrrs/csrrc and their immediate forms
    output logic       Mret,
    output logic       Sret,       // MMU
    output logic       Sfence,     // MMU: sfence.vma (also a jump to pc + 4)
    output logic       CsrFl,      // MMU: a CSR instruction on satp, or writing m/sstatus: refetch after it
    output logic       Amo,        // A_EXT: lr/sc/amo, instr[31:27] says which
    output logic       Ecall,
    output logic       Ebreak,
    output logic       Illegal
);

    logic legal;     // the encoding exists; Illegal is its inverse, with every other output off

    // a CSR instruction writes unless it is csrrs/csrrc with rs1 (or uimm) = 0
    logic       csr_writes;
    logic [11:0] csr_addr;
    assign csr_addr   = instr[31:20];
    assign csr_writes = (funct3[1:0] == 2'b01) || (instr[19:15] != 5'd0);

    // MMU privilege rules (see the header). With MMU = 0 priv is always M and these all pass
    logic       is_m, csr_ok, cnt_ok;
    assign is_m   = !MMU || priv == PRV_M;
    assign cnt_ok = !(csr_addr[11:8] == 4'hC && csr_addr[6:2] == 5'd0 && csr_addr[1:0] != 2'b11) ||
                    cnt_en[csr_addr[1:0]];
    assign csr_ok = (csr_exists(csr_addr) || (MMU && csr_exists_mmu(csr_addr))) &&
                    (is_m || priv >= csr_addr[9:8]) &&
                    !(MMU && csr_addr == CSR_SATP && priv == PRV_S && tvm) && (is_m || cnt_ok);

    // the A extension's word encodings (funct3 010), by funct5
    logic amo_lr, amo_sc, amo_rmw;
    assign amo_lr  = instr[31:27] == 5'b00010 && instr[24:20] == 5'd0;
    assign amo_sc  = instr[31:27] == 5'b00011;
    assign amo_rmw = instr[31:27] inside {5'b00001, 5'b00000, 5'b00100, 5'b01100, 5'b01000,
                                          5'b10000, 5'b10100, 5'b11000, 5'b11100};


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
        Mdu      = 1'b0;
        Nn       = 1'b0;
        Csr      = 1'b0;
        Mret     = 1'b0;
        Sret     = 1'b0;
        Sfence   = 1'b0;
        CsrFl    = 1'b0;
        Amo      = 1'b0;
        Ecall    = 1'b0;
        Ebreak   = 1'b0;
        legal    = 1'b1;

        case (opcode)
            OP_RTYPE: begin
                Mdu      = M_EXT && funct7 == 7'b0000001;
                legal    = (funct7 == 7'b0000000) || Mdu ||
                           (funct7 == 7'b0100000 && (funct3 == 3'b000 || funct3 == 3'b101));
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
                // shift amounts are 5 bits: slli needs funct7 0, srli/srai 0 or 0100000
                legal    = funct3 == 3'b001 ? (funct7 == 7'b0000000) :
                           funct3 == 3'b101 ? (funct7 == 7'b0000000 || funct7 == 7'b0100000) : 1'b1;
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
                legal    = funct3 != 3'b011 && funct3 != 3'b110 && funct3 != 3'b111;
                ALUSrcB  = 1'b1;
                RegWrite = 1'b1;
                MemRead  = 1'b1;
                WBSel    = 2'b01;
                uses_rs1 = 1'b1;
            end

            OP_STORE: begin
                legal    = funct3[2:1] == 2'b00 || funct3 == 3'b010;
                ALUSrcB  = 1'b1;
                imm_fmt  = IMM_S;
                MemWrite = 1'b1;
                uses_rs1 = 1'b1;
                uses_rs2 = 1'b1;
            end

            OP_BRANCH: begin
                legal    = funct3[2:1] != 2'b01;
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
                legal    = funct3 == 3'b000;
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

            // fence orders nothing on a single in-order hart (the data cache, if any, is the only
            // path to cached memory, and peripherals are never cached), so it runs as a nop.
            // fence.i (funct3 001) only exists with FENCEI (rv32i_core with caches; without them
            // nothing can write the instruction memory but the debugger). It runs as a jump to
            // pc + 4, so everything fetched behind it is thrown away and fetched again, and
            // rv32i_datapath marks it for MEM, where rv32i_core cleans the data cache and
            // invalidates the instruction cache before the jump's target is fetched
            OP_FENCE: begin
                legal = funct3 == 3'b000 || (FENCEI && funct3 == 3'b001);
                if (FENCEI && funct3 == 3'b001) begin
                    imm_fmt = IMM_4;
                    Jump    = 1'b1;
                end
            end

            OP_SYSTEM: begin
                if (funct3 == 3'b000) begin
                    // wfi is a legal nop: the spec lets it return at once (below M, with TW
                    // set, it traps instead: a time limit of zero)
                    Ecall  = instr == INSN_ECALL;
                    Ebreak = instr == INSN_EBREAK;
                    Mret   = instr == INSN_MRET && is_m;
                    Sret   = MMU && instr == INSN_SRET && (is_m || (priv == PRV_S && !tsr));
                    Sfence = MMU && (instr & SFENCE_MASK) == SFENCE_BITS &&
                             (is_m || (priv == PRV_S && !tvm));
                    legal  = Ecall || Ebreak || Mret || Sret || Sfence ||
                             (instr == INSN_WFI && (is_m || !tw));
                    if (Sfence) begin
                        imm_fmt = IMM_4;
                        Jump    = 1'b1;
                    end
                end else begin
                    // funct3 100 is not a CSR op. The top two address bits 11 mean read-only
                    legal    = funct3 != 3'b100 && csr_ok &&
                               !(csr_addr[11:10] == 2'b11 && csr_writes);
                    Csr      = 1'b1;
                    // satp (flushes the TLBs too), and writes to mstatus/sstatus: the
                    // datapath keeps "is a load translated" (MPRV, MPP) in a flop, which the
                    // refetch gives a cycle to catch up
                    CsrFl    = MMU && (csr_addr == CSR_SATP ||
                                       (csr_writes && (csr_addr == CSR_MSTATUS ||
                                                       csr_addr == CSR_SSTATUS)));
                    RegWrite = 1'b1;
                    uses_rs1 = !funct3[2];          // csrrwi/si/ci take uimm from the rs1 field
                end
            end

            // Xjfnn. nn.mac writes no register; nn.acc reads only rs1
            OP_CUSTOM0: begin
                Nn       = NN_EXT && funct7[6:2] == 5'd0 &&
                           (funct3 == 3'b000 ? instr[11:7] == 5'd0 :
                            funct3 == 3'b001 ? instr[24:20] == 5'd0 :
                            funct3 == 3'b010);
                legal    = Nn;
                RegWrite = funct3 != 3'b000;
                uses_rs1 = 1'b1;
                uses_rs2 = funct3 != 3'b001;
            end

            // A extension: an address in rs1 alone (IMM_Z), word size (funct3 010). lr loads,
            // sc stores and writes rd (0 if it stored), amo* load into rd and store
            OP_AMO: begin
                legal    = A_EXT && funct3 == 3'b010 && (amo_lr || amo_sc || amo_rmw);
                Amo      = 1'b1;
                ALUSrcB  = 1'b1;
                imm_fmt  = IMM_Z;
                RegWrite = 1'b1;
                MemRead  = !amo_sc;
                MemWrite = !amo_lr;
                WBSel    = amo_sc ? 2'b00 : 2'b01;
                uses_rs1 = 1'b1;
                uses_rs2 = !amo_lr;
            end
            default: legal = 1'b0;
        endcase

        // an illegal instruction does nothing on its way down the pipe
        if (!legal) begin
            RegWrite = 1'b0;
            MemRead  = 1'b0;
            MemWrite = 1'b0;
            Branch   = 1'b0;
            Jump     = 1'b0;
            WBSel    = 2'b00;
            uses_rs1 = 1'b0;
            uses_rs2 = 1'b0;
            Mdu      = 1'b0;
            Nn       = 1'b0;
            Csr      = 1'b0;
            CsrFl    = 1'b0;
            Amo      = 1'b0;
            Sfence   = 1'b0;
            Sret     = 1'b0;
            Mret     = 1'b0;
        end
    end

    assign Illegal = !legal;

endmodule
