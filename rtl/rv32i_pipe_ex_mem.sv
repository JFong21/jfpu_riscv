// EX/MEM boundary - never flushes; holds while rv32i_dbus stalls the pipeline

module rv32i_pipe_ex_mem import rv32i_pkg::*; (
    input  logic    clk,
    input  logic    rst_n,
    input  logic    en,
    input  ex_mem_t d,
    output ex_mem_t q
);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) q <= '0;
        else if (en) q <= d;
    end

endmodule
