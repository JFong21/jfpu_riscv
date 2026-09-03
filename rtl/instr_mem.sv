module instr_mem #(
    parameter DEPTH   = 256,
    parameter HEXFILE = ""
)(
    input  logic         clk,
    input  logic  [31:0] addr,
    output logic [31:0]  instr
);

    logic [$clog2(DEPTH)-1:0] word_addr;
    assign word_addr = addr[31:2];

    base_mem #(.DEPTH(DEPTH), .SYNCHRONOUS(0), .HEXFILE(HEXFILE)) u_base_mem (
        .clk        (clk),
        .word_addr  (word_addr),
        .byte_we    (4'b0000),
        .write_data (32'd0),
        .read_data  (instr)
    );

endmodule