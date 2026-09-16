// EX/MEM boundary - never stalls, never flushes

module rv32i_pipe_ex_mem import rv32i_pkg::*; (
    input  logic    clk,
    input  logic    rst_n,
    input  ex_mem_t d,
    output ex_mem_t q
);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) q <= '0;
        else        q <= d;
    end

endmodule
