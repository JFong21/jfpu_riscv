// 5-stage in-order rv32i datapath

module datapath import riscv_pkg::*; (
    input  logic         clk,
    input  logic         rst_n,

    // Instruction memory interface
    output logic [31:0]  imem_addr,
    input  logic [31:0]  imem_rdata,

    // Data memory interface
    output logic [31:0]  dmem_addr,
    output logic [31:0]  dmem_wdata,
    output logic         dmem_re,
    output logic         dmem_we,
    input  logic [31:0]  dmem_rdata,
    output logic [2:0]   funct3
);

    if_id_t  if_id_d,  if_id_q;
    id_ex_t  id_ex_d,  id_ex_q;
    ex_mem_t ex_mem_d, ex_mem_q;
    mem_wb_t mem_wb_d, mem_wb_q;

    logic        pc_en, if_id_en, if_id_flush, id_ex_flush;
    logic        redirect_taken;
    logic [31:0] redirect_target;
    logic [31:0] wb_data;

    // IF stage
    logic [31:0] pc, pc_next, pc_plus_4;

    pc_reg  u_pc_reg (
        .clk       (clk       ),
        .rst_n     (rst_n     ),
        .en        (pc_en     ),
        .pc_next   (pc_next   ),
        .pc        (pc        )
    );

    pc_mux  u_pc_mux (
        .pc_plus_4        (pc_plus_4      ),
        .redirect_target  (redirect_target),
        .redirect_taken   (redirect_taken ),
        .pc_next          (pc_next        )
    );

    assign imem_addr = pc;
    assign pc_plus_4 = pc + 32'h4;

    assign if_id_d = '{
        pc:        pc,
        pc_plus_4: pc_plus_4,
        instr:     imem_rdata,
        valid:     1'b1
    };

    pipe_if_id  u_pipe_if_id (
        .clk    (clk        ),
        .rst_n  (rst_n      ),
        .en     (if_id_en   ),
        .flush  (if_id_flush),
        .d      (if_id_d    ),
        .q      (if_id_q    )
    );


    // ID stage
    logic [6:0]  opcode, funct7;
    logic [2:0]  id_funct3;
    logic [4:0]  id_rs1, id_rs2, id_rd;
    logic [31:0] rd1, rd2, imm;

    logic [2:0] imm_fmt;
    logic [3:0] ALUOp;
    logic       ALUSrcA, ALUSrcB, RegWrite, MemRead, MemWrite, Branch, Jump, JumpSrc;
    logic [1:0] WBSel;
    logic       uses_rs1, uses_rs2;

    assign opcode    = if_id_q.instr[6:0];
    assign id_funct3 = if_id_q.instr[14:12];
    assign funct7    = if_id_q.instr[31:25];
    assign id_rs1    = if_id_q.instr[19:15];
    assign id_rs2    = if_id_q.instr[24:20];
    assign id_rd     = if_id_q.instr[11:7];

    control_unit  u_control_unit (
        .opcode      (opcode   ),
        .funct3      (id_funct3),
        .funct7      (funct7   ),

        .ALUOp       (ALUOp    ),
        .ALUSrcA     (ALUSrcA  ),
        .ALUSrcB     (ALUSrcB  ),
        .imm_fmt     (imm_fmt  ),
        .RegWrite    (RegWrite ),
        .MemRead     (MemRead  ),
        .MemWrite    (MemWrite ),
        .WBSel       (WBSel    ),
        .Branch      (Branch   ),
        .Jump        (Jump     ),
        .JumpSrc     (JumpSrc  ),
        .uses_rs1    (uses_rs1 ),
        .uses_rs2    (uses_rs2 )
    );

    regfile  u_regfile (
        .clk    (clk              ),
        .rst_n  (rst_n            ),
        .we     (mem_wb_q.RegWrite),
        .rs1    (id_rs1           ),
        .rs2    (id_rs2           ),
        .rd     (mem_wb_q.rd      ),
        .wd     (wb_data          ),
        .rd1    (rd1              ),
        .rd2    (rd2              )
    );

    imm_gen  u_imm_gen (
        .instr       (if_id_q.instr),
        .imm_format  (imm_fmt      ),
        .imm_out     (imm          )
    );

    assign id_ex_d = '{
        pc:        if_id_q.pc,
        pc_plus_4: if_id_q.pc_plus_4,
        rs1_val:   rd1,
        rs2_val:   rd2,
        imm:       imm,
        rs1:       id_rs1,
        rs2:       id_rs2,
        rd:        id_rd,
        funct3:    id_funct3,
        ALUOp:     ALUOp,
        ALUSrcA:   ALUSrcA,
        ALUSrcB:   ALUSrcB,
        RegWrite:  RegWrite,
        MemRead:   MemRead,
        MemWrite:  MemWrite,
        Branch:    Branch,
        Jump:      Jump,
        JumpSrc:   JumpSrc,
        WBSel:     WBSel,
        valid:     if_id_q.valid
    };

    hazard_unit  u_hazard_unit (
        .id_rs1          (id_rs1          ),
        .id_rs2          (id_rs2          ),
        .id_uses_rs1     (uses_rs1        ),
        .id_uses_rs2     (uses_rs2        ),
        .ex_MemRead      (id_ex_q.MemRead ),
        .ex_rd           (id_ex_q.rd      ),
        .redirect_taken  (redirect_taken  ),
        .pc_en           (pc_en           ),
        .if_id_en        (if_id_en        ),
        .if_id_flush     (if_id_flush     ),
        .id_ex_flush     (id_ex_flush     )
    );

    pipe_id_ex  u_pipe_id_ex (
        .clk    (clk        ),
        .rst_n  (rst_n      ),
        .en     (1'b1       ),
        .flush  (id_ex_flush),
        .d      (id_ex_d    ),
        .q      (id_ex_q    )
    );


    // EX stage
    logic [1:0]  fwd_a, fwd_b;
    logic [31:0] op_a, op_b;
    logic [31:0] alu_op_a, alu_op_b, alu_result, ex_result;
    logic        zero, less_than;

    forwarding_unit  u_forwarding_unit (
        .ex_rs1        (id_ex_q.rs1      ),
        .ex_rs2        (id_ex_q.rs2      ),
        .mem_rd        (ex_mem_q.rd      ),
        .mem_RegWrite  (ex_mem_q.RegWrite),
        .wb_rd         (mem_wb_q.rd      ),
        .wb_RegWrite   (mem_wb_q.RegWrite),
        .fwd_a         (fwd_a            ),
        .fwd_b         (fwd_b            )
    );

    always_comb begin
        case (fwd_a)
            2'b01:   op_a = ex_mem_q.ex_result;
            2'b10:   op_a = wb_data;
            default: op_a = id_ex_q.rs1_val;
        endcase
        case (fwd_b)
            2'b01:   op_b = ex_mem_q.ex_result;
            2'b10:   op_b = wb_data;
            default: op_b = id_ex_q.rs2_val;
        endcase
    end

    assign alu_op_a = id_ex_q.ALUSrcA ? id_ex_q.pc  : op_a;
    assign alu_op_b = id_ex_q.ALUSrcB ? id_ex_q.imm : op_b;

    alu  u_alu (
        .a          (alu_op_a  ),
        .b          (alu_op_b  ),
        .alu_op     (id_ex_q.ALUOp),
        .result     (alu_result),
        .less_than  (less_than ),
        .zero       (zero      )
    );

    target_adder  u_target_adder (
        .pc       (id_ex_q.pc     ),
        .rs1      (op_a           ),
        .imm      (id_ex_q.imm    ),
        .jumpsrc  (id_ex_q.JumpSrc),
        .target   (redirect_target)
    );

    branch_unit  u_branch_unit (
        .zero            (zero          ),
        .less_than       (less_than     ),
        .funct3          (id_ex_q.funct3),
        .Branch          (id_ex_q.Branch),
        .Jump            (id_ex_q.Jump  ),
        .redirect_taken  (redirect_taken)
    );

    // lui/jal/jalr writeback values are already known at EX, so fold them in here
    // otherwise forwarding ex_result hands the consumer raw ALU garbage
    always_comb begin
        case (id_ex_q.WBSel)
            2'b10:   ex_result = id_ex_q.pc_plus_4;
            2'b11:   ex_result = id_ex_q.imm;
            default: ex_result = alu_result;
        endcase
    end

    // store_data taps op_b, upstream of the ALUSrcB mux
    // a store sets ALUSrcB, so the ALU never sees rs2 at all
    assign ex_mem_d = '{
        ex_result:  ex_result,
        store_data: op_b,
        rd:         id_ex_q.rd,
        funct3:     id_ex_q.funct3,
        WBSel:      id_ex_q.WBSel,
        RegWrite:   id_ex_q.RegWrite,
        MemRead:    id_ex_q.MemRead,
        MemWrite:   id_ex_q.MemWrite,
        valid:      id_ex_q.valid
    };

    pipe_ex_mem  u_pipe_ex_mem (
        .clk    (clk     ),
        .rst_n  (rst_n   ),
        .d      (ex_mem_d),
        .q      (ex_mem_q)
    );


    assign dmem_addr  = ex_mem_q.ex_result;
    assign dmem_wdata = ex_mem_q.store_data;
    assign dmem_re    = ex_mem_q.MemRead;
    assign dmem_we    = ex_mem_q.MemWrite;
    assign funct3     = ex_mem_q.funct3;   // sizes the access, so it's MEM's funct3 and not IF's

    assign mem_wb_d = '{
        ex_result: ex_mem_q.ex_result,
        mem_data:  dmem_rdata,
        rd:        ex_mem_q.rd,
        WBSel:     ex_mem_q.WBSel,
        RegWrite:  ex_mem_q.RegWrite,
        valid:     ex_mem_q.valid
    };

    pipe_mem_wb  u_pipe_mem_wb (
        .clk    (clk     ),
        .rst_n  (rst_n   ),
        .d      (mem_wb_d),
        .q      (mem_wb_q)
    );


    wb_mux  u_wb_mux (
        .ex_result   (mem_wb_q.ex_result),
        .mem_data    (mem_wb_q.mem_data ),
        .WBSel       (mem_wb_q.WBSel    ),
        .wb_data     (wb_data           )
    );

endmodule
