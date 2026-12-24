// instruction memory: read by fetch, written only by the debugger (WRITABLE, docs/debug.md),
// through its own port so the fetch address keeps the read port to itself
module rv32i_instr_mem #(
    parameter DEPTH       = 256,
    parameter SYNCHRONOUS = 0,
    parameter HEXFILE     = "",
    parameter WRITABLE    = 0
)(
    input  logic         clk,
    input  logic  [31:0] addr,
    output logic [31:0]  instr,

    input  logic  [31:0] wr_addr,      // WRITABLE: a store the debugger makes to RAM
    input  logic  [3:0]  wr_be,
    input  logic  [31:0] wr_data       // already on its lanes
);

    logic [$clog2(DEPTH)-1:0] word_addr;
    assign word_addr = addr[31:2];

    rv32i_base_mem #(.DEPTH(DEPTH), .SYNCHRONOUS(SYNCHRONOUS), .HEXFILE(HEXFILE),
                     .WR_PORT(WRITABLE)) u_base_mem (
        .clk          (clk),
        .word_addr    (word_addr),
        .wr_word_addr (wr_addr[$clog2(DEPTH)+1:2]),
        .byte_we      (WRITABLE ? wr_be : 4'b0000),
        .write_data   (wr_data),
        .read_data    (instr)
    );

endmodule
