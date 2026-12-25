// IF/ID boundary
//
// like rv32i_pipe_id_ex, the flush only clears valid. pc, pc_plus_4 and instr ride
// through it: rv32i_datapath reads none of them when valid is low, so redirect_taken
// stays off 96 flops and their D-side logic. instr is already tied off entirely when
// IMEM_SYNC=1, which leaves the flush driving exactly one flop in that config.

module rv32i_pipe_if_id import rv32i_pkg::*; (
    input  logic   clk,
    input  logic   rst_n,
    input  logic   en,
    input  logic   flush,
    input  if_id_t d,
    output if_id_t q
);

    // real addi x0,x0,0 rather than an all-zero word, so a reset bubble reads as a nop
    // in the waves. a flushed one shows the instruction it killed, with valid low
    localparam if_id_t BUBBLE = '{xl: 1'b0, it_hit: 1'b0, it_pf: 1'b0, it_wf: 1'b0, it_pa: '0, bp_hit: 1'b0, bp_taken: 1'b0, bp_ctr: '0, bp_off: '0, pc: '0, pc_plus_4: '0, instr: 32'h00000013, valid: 1'b0};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            q <= BUBBLE;
        end else begin
            if (en) q <= d;

            // after the en, so a flush still wins when both land together
            if (flush) q.valid <= 1'b0;
        end
    end

endmodule
