// ID/EX boundary. flush and bubble are the same thing here - all-zero control
// is already control_unit's inactive default

module pipe_id_ex import riscv_pkg::*; (
    input  logic   clk,
    input  logic   rst_n,
    input  logic   en,
    input  logic   flush,
    input  id_ex_t d,
    output id_ex_t q
);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)     q <= '0;
        else if (flush) q <= '0;
        else if (en)    q <= d;
    end

endmodule
