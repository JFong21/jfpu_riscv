module wb_mux (
    input  logic [31:0] alu_result,
    input  logic [31:0] mem_data,
    input  logic [31:0] pc_plus_4,
    input  logic [31:0] imm,
    input  logic [1:0]  WBSel,
    output logic [31:0] wb_data
);

    always_comb begin
        case (WBSel)
            2'b00:   wb_data = alu_result;
            2'b01:   wb_data = mem_data;
            2'b10:   wb_data = pc_plus_4;
            2'b11:   wb_data = imm;
            default: wb_data = 32'd0;
        endcase
    end

endmodule