// pipeline register payloads, one struct per stage boundary, plus the encodings the
// modules have to agree on. these were `defines once - global macros in an IP that other
// designs compile alongside their own code is asking for a collision

package rv32i_pkg;

    // alu_op. rv32i_control_unit picks it, rv32i_alu decodes it
    localparam logic [3:0] ALU_ADD  = 4'b0000;
    localparam logic [3:0] ALU_SUB  = 4'b0001;
    localparam logic [3:0] ALU_SLL  = 4'b0010;
    localparam logic [3:0] ALU_SLT  = 4'b0011;
    localparam logic [3:0] ALU_SLTU = 4'b0100;
    localparam logic [3:0] ALU_XOR  = 4'b0101;
    localparam logic [3:0] ALU_SRL  = 4'b0110;
    localparam logic [3:0] ALU_SRA  = 4'b0111;
    localparam logic [3:0] ALU_OR   = 4'b1000;
    localparam logic [3:0] ALU_AND  = 4'b1001;

    localparam logic [6:0] OP_RTYPE  = 7'b0110011;
    localparam logic [6:0] OP_ITYPE  = 7'b0010011;
    localparam logic [6:0] OP_LOAD   = 7'b0000011;
    localparam logic [6:0] OP_STORE  = 7'b0100011;
    localparam logic [6:0] OP_BRANCH = 7'b1100011;
    localparam logic [6:0] OP_JAL    = 7'b1101111;
    localparam logic [6:0] OP_JALR   = 7'b1100111;
    localparam logic [6:0] OP_LUI    = 7'b0110111;
    localparam logic [6:0] OP_AUIPC  = 7'b0010111;
    localparam logic [6:0] OP_FENCE  = 7'b0001111;
    localparam logic [6:0] OP_SYSTEM = 7'b1110011;

    // imm_fmt, rv32i_control_unit to rv32i_imm_gen
    localparam logic [2:0] IMM_I = 3'b000;
    localparam logic [2:0] IMM_S = 3'b001;
    localparam logic [2:0] IMM_B = 3'b010;
    localparam logic [2:0] IMM_U = 3'b011;
    localparam logic [2:0] IMM_J = 3'b100;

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

    // no mem_data - load data reaches WB straight from rv32i_dbus, which owns the read latency
    typedef struct packed {
        logic [31:0] ex_result;
        logic [4:0]  rd;
        logic [1:0]  WBSel;
        logic        RegWrite;
        logic        valid;
    } mem_wb_t;

    // load/store widths, shared by rv32i_data_mem and rv32i_dbus so RAM and MMIO can't disagree
    // funct3: LB/SB 000, LH/SH 001, LW/SW 010, LBU 100, LHU 101. anything else touches nothing

    function automatic logic [3:0] store_lanes(input logic [2:0] funct3, input logic [1:0] off);
        case (funct3)
            3'b000:  return 4'b0001 << off;
            3'b001:  return off[1] ? 4'b1100 : 4'b0011;
            3'b010:  return 4'b1111;
            default: return 4'b0000;
        endcase
    endfunction

    // write data moved up onto its lanes, e.g. sb at offset 2 lands in [23:16]
    function automatic logic [31:0] store_align(input logic [2:0]  funct3, input logic [1:0] off,
                                                input logic [31:0] data);
        logic [31:0] aligned;
        aligned = '0;
        case (funct3)
            3'b000:  aligned[8*off +: 8]      = data[7:0];
            3'b001:  aligned[16*off[1] +: 16] = data[15:0];
            3'b010:  aligned                  = data;
            default: ;
        endcase
        return aligned;
    endfunction

    function automatic logic [3:0] load_lanes(input logic [2:0] funct3, input logic [1:0] off);
        case (funct3)
            3'b000, 3'b100: return 4'b0001 << off;
            3'b001, 3'b101: return off[1] ? 4'b1100 : 4'b0011;
            3'b010:         return 4'b1111;
            default:        return 4'b0000;
        endcase
    endfunction

    // pull the addressed lanes out of a full word and sign/zero extend them
    function automatic logic [31:0] load_extend(input logic [2:0]  funct3, input logic [1:0] off,
                                                input logic [31:0] word);
        logic [7:0]  b;
        logic [15:0] h;
        b = word[8*off +: 8];
        h = word[16*off[1] +: 16];
        case (funct3)
            3'b000:  return {{24{b[7]}},  b};
            3'b001:  return {{16{h[15]}}, h};
            3'b010:  return word;
            3'b100:  return {24'd0, b};
            3'b101:  return {16'd0, h};
            default: return 32'd0;
        endcase
    endfunction

endpackage
