// pc_reg.sv - Program Counter register
//
// STUB: port list only, no logic yet.

module pc_reg (
    input  logic         clk,
    input  logic         rst_n,
    input  logic [31:0]  pc_next,
    output logic [31:0]  pc
);

    // TODO: synchronous register, reset to 32'h0000_0000.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) pc <= 32'b0;
        else        pc <= pc_next;
    end

endmodule
