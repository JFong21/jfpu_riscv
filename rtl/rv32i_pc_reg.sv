// program counter

module rv32i_pc_reg (
    input  logic         clk,
    input  logic         rst_n,
    input  logic         en,        // 0 holds the PC for a stall
    input  logic [31:0]  pc_next,
    output logic [31:0]  pc
);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)  pc <= 32'b0;
        else if (en) pc <= pc_next;
    end

endmodule
