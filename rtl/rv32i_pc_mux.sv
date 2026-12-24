// next-PC select. the taken/not-taken decision itself is over in rv32i_branch_unit
// a redirect from EX wins; otherwise IF follows the branch predictor (rv32i_btb)

module rv32i_pc_mux (
    input  logic [31:0] pc_plus_4,
    input  logic [31:0] pred_target,
    input  logic        pred_taken,
    input  logic [31:0] redirect_target,
    input  logic        redirect_taken,
    output logic [31:0] pc_next
);

    assign pc_next = redirect_taken ? redirect_target :
                     pred_taken     ? pred_target     : pc_plus_4;

endmodule
