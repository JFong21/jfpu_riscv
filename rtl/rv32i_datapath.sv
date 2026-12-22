// 5-stage in-order rv32i rv32i_datapath
// IMEM_SYNC has to match rv32i_instr_mem's SYNCHRONOUS - rv32i_core passes the same value to both
// data reads always come back in WB, see rv32i_dbus
//
// traps and interrupts are taken in EX, see rv32i_csr for why that is the commit point. A trap
// kills the instruction in EX (nothing it does reaches EX/MEM) and everything younger, and
// redirects fetch the same way a taken branch does

module rv32i_datapath import rv32i_pkg::*; #(
    parameter IMEM_SYNC = 0,
    parameter DMEM_SYNC = 0     // only changes the hazard rules, see rv32i_hazard_unit LATE_LOAD
)(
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
    input  logic [31:0]  dmem_rdata,        // the WB-stage load's data, not the MEM one's
    output logic [2:0]   funct3,

    // interrupt lines, each straight from a flop in clk's domain - see rv32i_csr
    input  logic         irq_soft,
    input  logic         irq_timer,
    input  logic         irq_ext,
    input  logic [63:0]  mtime
);

    if_id_t  if_id_d,  if_id_q;
    id_ex_t  id_ex_d,  id_ex_q;
    ex_mem_t ex_mem_d, ex_mem_q;
    mem_wb_t mem_wb_d, mem_wb_q;

    logic        pc_en, if_id_en, if_id_flush, id_ex_flush, load_use;
    logic        redirect_taken;            // a branch or jump in EX
    logic [31:0] redirect_target;
    logic        sys_redirect;              // a trap or mret in EX
    logic [31:0] sys_target;
    logic        redirect_any;              // either: what the PC and the flushes act on
    logic [31:0] redirect_any_target;
    logic [31:0] wb_data;

    // IF stage
    logic [31:0] pc, pc_next, pc_plus_4;

    rv32i_pc_reg  u_pc_reg (
        .clk       (clk       ),
        .rst_n     (rst_n     ),
        .en        (pc_en     ),
        .pc_next   (pc_next   ),
        .pc        (pc        )
    );

    rv32i_pc_mux  u_pc_mux (
        .pc_plus_4        (pc_plus_4          ),
        .redirect_target  (redirect_any_target),
        .redirect_taken   (redirect_any       ),
        .pc_next          (pc_next        )
    );

    assign pc_plus_4 = pc + 32'h4;

    logic [31:0] id_instr;

    generate
        if (IMEM_SYNC) begin : g_imem_sync
            // the BRAM's read register is IF/ID's instruction field - it clocks mem[pc] on the
            // same edge IF/ID takes pc, so the two land together
            // a stall has to hold it too, so re-read the instruction already sitting in ID
            // steered off load_use, not if_id_en: that one carries redirect_taken, and a
            // redirect flushes whatever comes out anyway
            assign imem_addr = load_use ? if_id_q.pc : pc;

            // a flushed or reset IF/ID has valid=0, and the BRAM output under it is stale
            assign id_instr = if_id_q.valid ? imem_rdata : 32'h00000013;
        end else begin : g_imem_async
            assign imem_addr = pc;

            // same valid gate as the sync side: the flush leaves instr alone, so this
            // is what makes a killed instruction inert here
            assign id_instr  = if_id_q.valid ? if_id_q.instr : 32'h00000013;
        end
    endgenerate

    assign if_id_d = '{
        pc:        pc,
        pc_plus_4: pc_plus_4,
        instr:     IMEM_SYNC ? 32'h0 : imem_rdata,   // unused with a sync imem, trims away
        valid:     1'b1
    };

    rv32i_pipe_if_id  u_pipe_if_id (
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
    logic       Csr, Mret, Ecall, Ebreak, Illegal;

    assign opcode    = id_instr[6:0];
    assign id_funct3 = id_instr[14:12];
    assign funct7    = id_instr[31:25];
    assign id_rs1    = id_instr[19:15];
    assign id_rs2    = id_instr[24:20];
    assign id_rd     = id_instr[11:7];

    rv32i_control_unit  u_control_unit (
        .opcode      (opcode   ),
        .funct3      (id_funct3),
        .funct7      (funct7   ),
        .instr       (id_instr ),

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
        .uses_rs2    (uses_rs2 ),
        .Csr         (Csr      ),
        .Mret        (Mret     ),
        .Ecall       (Ecall    ),
        .Ebreak      (Ebreak   ),
        .Illegal     (Illegal  )
    );

    rv32i_regfile  u_regfile (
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

    rv32i_imm_gen  u_imm_gen (
        .instr       (id_instr     ),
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
        Csr:       Csr,
        Mret:      Mret,
        Trap:      Illegal || Ecall || Ebreak,
        TrapCause: Illegal ? EXC_ILLEGAL : Ebreak ? EXC_EBREAK : EXC_ECALL,
        instr:     id_instr,
        valid:     if_id_q.valid
    };

    rv32i_hazard_unit #(.LATE_LOAD(DMEM_SYNC)) u_hazard_unit (
        .id_rs1          (id_rs1          ),
        .id_rs2          (id_rs2          ),
        .id_uses_rs1     (uses_rs1        ),
        .id_uses_rs2     (uses_rs2        ),
        .ex_MemRead      (id_ex_q.MemRead ),
        .ex_rd           (id_ex_q.rd      ),
        .mem_MemRead     (ex_mem_q.MemRead),
        .mem_rd          (ex_mem_q.rd     ),
        .redirect_taken  (redirect_any    ),
        .pc_en           (pc_en           ),
        .if_id_en        (if_id_en        ),
        .if_id_flush     (if_id_flush     ),
        .id_ex_flush     (id_ex_flush     ),
        .load_use        (load_use        )
    );

    rv32i_pipe_id_ex  u_pipe_id_ex (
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

    rv32i_forwarding_unit  u_forwarding_unit (
        .ex_rs1        (id_ex_q.rs1      ),
        .ex_rs2        (id_ex_q.rs2      ),
        .mem_rd        (ex_mem_q.rd      ),
        .mem_RegWrite  (ex_mem_q.RegWrite),
        .wb_rd         (mem_wb_q.rd      ),
        .wb_RegWrite   (mem_wb_q.RegWrite),
        .fwd_a         (fwd_a            ),
        .fwd_b         (fwd_b            )
    );

    // what WB forwards. With DMEM_SYNC the hazard unit never lets a load's consumer
    // into EX while that load sits in WB, so WB only ever forwards a non-load. Its value
    // is ex_result, and taking that rather than wb_data keeps the block RAM's read off
    // the EX paths altogether
    logic [31:0] wb_fwd;
    assign wb_fwd = DMEM_SYNC ? mem_wb_q.ex_result : wb_data;

    always_comb begin
        case (fwd_a)
            2'b01:   op_a = ex_mem_q.ex_result;
            2'b10:   op_a = wb_fwd;
            default: op_a = id_ex_q.rs1_val;
        endcase
        case (fwd_b)
            2'b01:   op_b = ex_mem_q.ex_result;
            2'b10:   op_b = wb_fwd;
            default: op_b = id_ex_q.rs2_val;
        endcase
    end

    assign alu_op_a = id_ex_q.ALUSrcA ? id_ex_q.pc  : op_a;
    assign alu_op_b = id_ex_q.ALUSrcB ? id_ex_q.imm : op_b;

    rv32i_alu  u_alu (
        .a          (alu_op_a  ),
        .b          (alu_op_b  ),
        .alu_op     (id_ex_q.ALUOp),
        .result     (alu_result)
    );

    rv32i_target_adder  u_target_adder (
        .pc       (id_ex_q.pc     ),
        .rs1      (op_a           ),
        .imm      (id_ex_q.imm    ),
        .jumpsrc  (id_ex_q.JumpSrc),
        .target   (redirect_target)
    );

    // op_a/op_b, not alu_op_a/b - branches never take the ALUSrc muxes, so skip their delay
    rv32i_branch_unit  u_branch_unit (
        .a               (op_a          ),
        .b               (op_b          ),
        .funct3          (id_ex_q.funct3),
        .Branch          (id_ex_q.Branch),
        .Jump            (id_ex_q.Jump  ),
        .redirect_taken  (redirect_taken)
    );

    // ---- traps
    // an interrupt goes on the next valid instruction to reach EX; it beats that instruction's
    // own exception, which comes back after mret re-runs it. irq_pending is all flops, so the
    // trap decision is early; only redirect_taken is late, and it just gets OR'd in after
    logic        irq_pending, ex_v, irq_take, exc_take, trap, mret_take, retire;
    logic [3:0]  irq_code, trap_code;
    logic [31:0] trap_vector, mepc, trap_tval, csr_rdata;

    assign ex_v      = id_ex_q.valid;
    assign irq_take  = ex_v && irq_pending;
    assign exc_take  = ex_v && id_ex_q.Trap && !irq_pending;
    assign trap      = irq_take || exc_take;
    assign mret_take = ex_v && id_ex_q.Mret && !irq_pending;
    assign trap_code = irq_take ? irq_code : id_ex_q.TrapCause;
    // mtval: the instruction bits for an illegal one (only the low 16 for a 16-bit-length
    // encoding, bits 1:0 != 11), the pc for ebreak, 0 otherwise
    assign trap_tval = irq_take                         ? 32'd0         :
                       id_ex_q.TrapCause == EXC_ILLEGAL ? (id_ex_q.instr[1:0] == 2'b11 ? id_ex_q.instr
                                                          : {16'd0, id_ex_q.instr[15:0]}) :
                       id_ex_q.TrapCause == EXC_EBREAK  ? id_ex_q.pc    : 32'd0;

    assign sys_redirect        = trap || mret_take;
    assign sys_target          = mret_take ? mepc : trap_vector;
    assign redirect_any        = sys_redirect || redirect_taken;
    assign redirect_any_target = sys_redirect ? sys_target : redirect_target;
    assign retire              = ex_v && !trap;

    rv32i_csr  u_csr (
        .clk         (clk                       ),
        .rst_n       (rst_n                     ),
        .csr_en      (ex_v && id_ex_q.Csr && !irq_pending),
        .csr_op      (id_ex_q.funct3            ),
        .csr_addr    (id_ex_q.imm[11:0]         ),
        .csr_zimm    (id_ex_q.rs1               ),
        .csr_src     (op_a                      ),
        .csr_rdata   (csr_rdata                 ),
        .trap        (trap                      ),
        .trap_irq    (irq_take                  ),
        .trap_code   (trap_code                 ),
        .trap_pc     (id_ex_q.pc                ),
        .trap_tval   (trap_tval                 ),
        .mret        (mret_take                 ),
        .retire      (retire                    ),
        .irq_soft    (irq_soft                  ),
        .irq_timer   (irq_timer                 ),
        .irq_ext     (irq_ext                   ),
        .mtime       (mtime                     ),
        .irq_pending (irq_pending               ),
        .irq_code    (irq_code                  ),
        .trap_vector (trap_vector               ),
        .mepc_o      (mepc                      )
    );

    // lui/jal/jalr writeback values are already known at EX, so fold them in here
    // otherwise forwarding ex_result hands the consumer raw ALU garbage. a CSR read too
    always_comb begin
        if (id_ex_q.Csr) ex_result = csr_rdata;
        else case (id_ex_q.WBSel)
            2'b10:   ex_result = id_ex_q.pc_plus_4;
            2'b11:   ex_result = id_ex_q.imm;
            default: ex_result = alu_result;
        endcase
    end

    // store_data taps op_b, upstream of the ALUSrcB mux
    // a store sets ALUSrcB, so the ALU never sees rs2 at all
    // a trap kills the instruction here: none of its effects go on to MEM
    assign ex_mem_d = '{
        ex_result:  ex_result,
        store_data: op_b,
        rd:         id_ex_q.rd,
        funct3:     id_ex_q.funct3,
        WBSel:      id_ex_q.WBSel,
        RegWrite:   id_ex_q.RegWrite && !trap,
        MemRead:    id_ex_q.MemRead  && !trap,
        MemWrite:   id_ex_q.MemWrite && !trap,
        valid:      retire
    };

    rv32i_pipe_ex_mem  u_pipe_ex_mem (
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
        rd:        ex_mem_q.rd,
        WBSel:     ex_mem_q.WBSel,
        RegWrite:  ex_mem_q.RegWrite,
        valid:     ex_mem_q.valid
    };

    rv32i_pipe_mem_wb  u_pipe_mem_wb (
        .clk    (clk     ),
        .rst_n  (rst_n   ),
        .d      (mem_wb_d),
        .q      (mem_wb_q)
    );


    // dmem_rdata is the load's data in WB, a cycle after the request - rv32i_dbus makes it so for
    // RAM of either style and for MMIO
    // load-use still costs one bubble: the consumer reaches EX right as the load hits WB
    rv32i_wb_mux  u_wb_mux (
        .ex_result   (mem_wb_q.ex_result),
        .mem_data    (dmem_rdata        ),
        .WBSel       (mem_wb_q.WBSel    ),
        .wb_data     (wb_data           )
    );

endmodule
