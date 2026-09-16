// writeback select - ALU/PC+4/imm already got folded into ex_result back in EX,
// so the load is the only case left

module rv32i_wb_mux (
    input  logic [31:0] ex_result,
    input  logic [31:0] mem_data,
    input  logic [1:0]  WBSel,
    output logic [31:0] wb_data
);

    assign wb_data = (WBSel == 2'b01) ? mem_data : ex_result;

endmodule
