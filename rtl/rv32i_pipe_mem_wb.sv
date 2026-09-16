// MEM/WB boundary - never stalls, never flushes

module rv32i_pipe_mem_wb import rv32i_pkg::*; (
    input  logic    clk,
    input  logic    rst_n,
    input  mem_wb_t d,
    output mem_wb_t q
);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) q <= '0;
        else        q <= d;
    end

endmodule
