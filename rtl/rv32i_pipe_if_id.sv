// IF/ID boundary

module rv32i_pipe_if_id import rv32i_pkg::*; (
    input  logic   clk,
    input  logic   rst_n,
    input  logic   en,
    input  logic   flush,
    input  if_id_t d,
    output if_id_t q
);

    // real addi x0,x0,0 rather than an all-zero word, so bubbles read as nops in the waves
    localparam if_id_t BUBBLE = '{pc: '0, pc_plus_4: '0, instr: 32'h00000013, valid: 1'b0};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)     q <= BUBBLE;
        else if (flush) q <= BUBBLE;
        else if (en)    q <= d;
    end

endmodule
