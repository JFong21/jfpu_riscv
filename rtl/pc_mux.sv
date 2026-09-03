module pc_mux (
    input  logic [31:0] pc_plus_4,
    input  logic [31:0] target,
    input  logic        zero,
    input  logic        less_than,
    input  logic [2:0]  funct3,
    input  logic        Jump,
    input  logic        Branch,
    output logic [31:0] pc_next
);

    logic raw_flag, branch_taken;
    // bit 2 encodes equality vs magnitude check
    assign raw_flag     = funct3[2] ? less_than : zero;
    // bit zero encodes positive vs negative check (0 -> lessthan/equal, 1 -> greater/ne)
    assign branch_taken = raw_flag ^ funct3[0];

    always_comb begin
        if(Jump) begin
            pc_next = target;
        end else if(Branch && branch_taken) begin 
            pc_next = target;
        end else begin
            pc_next = pc_plus_4;
        end
    end

endmodule