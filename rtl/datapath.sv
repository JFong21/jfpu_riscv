//Top-level single-cycle RV32I datapath

module datapath (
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


    // alu inputs
    logic [31:0] alu_op_a;
    logic [31:0] alu_op_b;

    // alu Outputs
    logic [31:0] result;
    logic        zero;
    logic        less_than;

    // regfile Inputs

    logic         we;
    logic [4:0]   rs1;
    logic [4:0]   rs2;
    logic [4:0]   rd;
    logic [31:0]  wd;

    // regfile Outputs
    logic [31:0]  rd1;
    logic [31:0]  rd2;

    // imm_gen Outputs
    logic [31:0]  imm;

    // wb_mux Outputs
    logic [31:0]  wb_data;

    // control_unit Inputs
    logic [6:0] opcode;
    logic [6:0] funct7;

    // control_unit Outputs
    logic [3:0] ALUOp;
    logic       ALUSrcA;
    logic       ALUSrcB;
    logic [2:0] imm_fmt;
    logic       RegWrite;
    logic       MemRead;
    logic       MemWrite;
    logic [1:0] WBSel;
    logic       Branch;
    logic       Jump;
    logic       JumpSrc;

    // pc_reg Inputs
    logic [31:0]  pc_next;

    // pc_reg Outputs
    logic [31:0]  pc;

    // pc_mux Inputs
    logic [31:0] pc_plus_4;
    logic [31:0] target;

    assign dmem_re = MemRead;

    assign imem_addr  = pc;
    assign dmem_addr  = result;
    assign dmem_wdata = rd2;
    assign dmem_we    = MemWrite;

    assign opcode = imem_rdata[6:0];
    assign funct3 = imem_rdata[14:12];
    assign funct7 = imem_rdata[31:25];
    assign rs1    = imem_rdata[19:15];
    assign rs2    = imem_rdata[24:20];
    assign rd     = imem_rdata[11:7];


    control_unit  u_control_unit (
        .opcode      (opcode  ),
        .funct3      (funct3  ),
        .funct7      (funct7  ),

        .ALUOp       (ALUOp   ),
        .ALUSrcA     (ALUSrcA ),
        .ALUSrcB     (ALUSrcB ),
        .imm_fmt     (imm_fmt ),
        .RegWrite    (RegWrite),
        .MemRead     (MemRead ),
        .MemWrite    (MemWrite),
        .WBSel       (WBSel   ),
        .Branch      (Branch  ),
        .Jump        (Jump    ),
        .JumpSrc     (JumpSrc )
    );
    
    pc_reg  u_pc_reg (
        // input
        .clk       (clk       ),
        .rst_n     (rst_n     ),
        .pc_next   (pc_next   ),
        // output
        .pc        (pc        )
    );

    assign we = RegWrite;
    assign wd = wb_data;

    regfile  u_regfile (
        .clk    (clk),
        .rst_n  (rst_n),
        .we     (we),
        .rs1    (rs1),
        .rs2    (rs2),
        .rd     (rd),
        .wd     (wd),
        .rd1    (rd1),
        .rd2    (rd2)
    );

    imm_gen  u_imm_gen (
        .instr       (imem_rdata),
        .imm_format  (imm_fmt),
        .imm_out     (imm)
    );

    assign pc_plus_4 = pc + 32'h4;

    target_adder  u_target_adder (
        .pc       (pc),
        .rs1      (rd1),
        .imm      (imm),
        .jumpsrc  (JumpSrc),
        .target   (target)
    );

    pc_mux  u_pc_mux (
        // inputs
        .pc_plus_4  (pc_plus_4),
        .target     (target),
        .zero       (zero),
        .less_than  (less_than),
        .funct3     (funct3),
        .Jump       (Jump),
        .Branch     (Branch),
        // outputs
        .pc_next    (pc_next)
    );

    assign alu_op_a = ALUSrcA ? pc : rd1;
    assign alu_op_b = ALUSrcB ? imm : rd2;

    alu  u_alu (
        .a          (alu_op_a),
        .b          (alu_op_b),
        .alu_op     (ALUOp),
        .result     (result),
        .less_than  (less_than),
        .zero       (zero)
    );

    wb_mux  u_wb_mux (
        .alu_result  (result),
        .mem_data    (dmem_rdata),
        .pc_plus_4   (pc_plus_4),
        .imm         (imm),
        .WBSel       (WBSel),
        .wb_data     (wb_data)
    );

endmodule
