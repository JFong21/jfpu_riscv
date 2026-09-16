// branch/jump resolve, in EX
// compares the forwarded operands itself - going through the rv32i_alu's result mux and zero check was the critical path

module rv32i_branch_unit (
    input  logic [31:0] a,
    input  logic [31:0] b,
    input  logic [2:0]  funct3,
    input  logic        Branch,
    input  logic        Jump,
    output logic        redirect_taken
);

    logic eq, lt, ltu, branch_taken;

    assign eq  = (a == b);
    assign lt  = $signed(a) < $signed(b);
    assign ltu = a < b;

    always_comb begin
        case (funct3)
            3'b000:  branch_taken =  eq;    // beq
            3'b001:  branch_taken = !eq;    // bne
            3'b100:  branch_taken =  lt;    // blt
            3'b101:  branch_taken = !lt;    // bge
            3'b110:  branch_taken =  ltu;   // bltu
            3'b111:  branch_taken = !ltu;   // bgeu
            default: branch_taken = 1'b0;   // 010/011 aren't branches
        endcase
    end

    assign redirect_taken = Jump || (Branch && branch_taken);

endmodule
