// branch/jump resolve, in EX

module branch_unit (
    input  logic       zero,
    input  logic       less_than,
    input  logic [2:0] funct3,
    input  logic       Branch,
    input  logic       Jump,
    output logic       redirect_taken
);

    logic raw_flag, branch_taken;
    // bit 2 encodes equality vs magnitude check
    assign raw_flag     = funct3[2] ? less_than : zero;
    // bit zero encodes positive vs negative check (0 -> lessthan/equal, 1 -> greater/ne)
    assign branch_taken = raw_flag ^ funct3[0];

    assign redirect_taken = Jump || (Branch && branch_taken);

endmodule
