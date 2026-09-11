// pipeline register payloads, one struct per stage boundary

package riscv_pkg;

    typedef struct packed {
        logic [31:0] pc;
        logic [31:0] pc_plus_4;
        logic [31:0] instr;
        logic        valid;
    } if_id_t;

    typedef struct packed {
        logic [31:0] pc;
        logic [31:0] pc_plus_4;
        logic [31:0] rs1_val;
        logic [31:0] rs2_val;
        logic [31:0] imm;
        logic [4:0]  rs1;        // carried for the forwarding compares
        logic [4:0]  rs2;
        logic [4:0]  rd;
        logic [2:0]  funct3;
        logic [3:0]  ALUOp;
        logic        ALUSrcA;
        logic        ALUSrcB;
        logic        RegWrite;
        logic        MemRead;
        logic        MemWrite;
        logic        Branch;
        logic        Jump;
        logic        JumpSrc;
        logic [1:0]  WBSel;
        logic        valid;
    } id_ex_t;

    // Branch, Jump, JumpSrc, ALUOp, imm and pc all die at EX
    typedef struct packed {
        logic [31:0] ex_result;
        logic [31:0] store_data;
        logic [4:0]  rd;
        logic [2:0]  funct3;
        logic [1:0]  WBSel;
        logic        RegWrite;
        logic        MemRead;
        logic        MemWrite;
        logic        valid;
    } ex_mem_t;

    typedef struct packed {
        logic [31:0] ex_result;
        logic [31:0] mem_data;
        logic [4:0]  rd;
        logic [1:0]  WBSel;
        logic        RegWrite;
        logic        valid;
    } mem_wb_t;

endpackage
