module rv32i_data_mem import rv32i_pkg::*; #(
    parameter DEPTH       = 1024,
    parameter SYNCHRONOUS = 0,
    parameter HEXFILE     = ""
)(
    input  logic         clk,
    input  logic  [31:0] addr,
    input  logic  [31:0] write_data,
    input  logic         MemRead,
    input  logic         MemWrite,
    input  logic  [2:0]  funct3,
    output logic [31:0]  read_data
);

    logic [$clog2(DEPTH)-1:0] word_addr;
    logic [1:0]               byte_offset;
    logic [31:0]              current_word;

    assign word_addr   = addr[31:2];
    assign byte_offset = addr[1:0];

    // byte enables + lane-aligned data, straight out of funct3/byte_offset
    // no read-modify-write on purpose - merging off current_word breaks under SYNCHRONOUS=1
    rv32i_base_mem #(.DEPTH(DEPTH), .SYNCHRONOUS(SYNCHRONOUS), .HEXFILE(HEXFILE)) u_base_mem (
        .clk        (clk),
        .word_addr  (word_addr),
        .wr_word_addr(word_addr),
        .byte_we    (MemWrite ? store_lanes(funct3, byte_offset) : 4'b0000),
        .write_data (store_align(funct3, byte_offset, write_data)),
        .read_data  (current_word),
        .word_addr2 ('0),
        .read_data2 ()
    );

    // the extend has to use the funct3/offset that went in with the address
    // sync read comes out a cycle later, by which point those inputs belong to the next access
    logic [2:0] rd_funct3;
    logic [1:0] rd_offset;

    generate
        if (SYNCHRONOUS) begin : g_sync_ext
            always_ff @(posedge clk) begin
                rd_funct3 <= funct3;
                rd_offset <= byte_offset;
            end
        end else begin : g_async_ext
            assign rd_funct3 = funct3;
            assign rd_offset = byte_offset;
        end
    endgenerate

    assign read_data = load_extend(rd_funct3, rd_offset, current_word);

endmodule
