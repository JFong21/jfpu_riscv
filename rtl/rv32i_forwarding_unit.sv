// EX operand select - 00 = ID/EX value, 01 = EX/MEM ex_result, 10 = MEM/WB wb_data

module rv32i_forwarding_unit (
    input  logic [4:0] ex_rs1,
    input  logic [4:0] ex_rs2,
    input  logic [4:0] mem_rd,
    input  logic       mem_RegWrite,
    input  logic [4:0] wb_rd,
    input  logic       wb_RegWrite,
    output logic [1:0] fwd_a,
    output logic [1:0] fwd_b
);

    // EX/MEM checked first: if both are writing the same rd, EX/MEM is the younger one.
    // rd != x0 is load-bearing, not paranoia - a write discarded into x0 must never forward
    assign fwd_a = (mem_RegWrite && (mem_rd != 5'd0) && (mem_rd == ex_rs1)) ? 2'b01 :
                   (wb_RegWrite  && (wb_rd  != 5'd0) && (wb_rd  == ex_rs1)) ? 2'b10 :
                                                                             2'b00;

    assign fwd_b = (mem_RegWrite && (mem_rd != 5'd0) && (mem_rd == ex_rs2)) ? 2'b01 :
                   (wb_RegWrite  && (wb_rd  != 5'd0) && (wb_rd  == ex_rs2)) ? 2'b10 :
                                                                             2'b00;

endmodule
