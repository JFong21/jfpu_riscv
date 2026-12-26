// WR_PORT = 1: writes go to wr_word_addr instead of word_addr, so the read side keeps its port
// to itself (a simple dual-port RAM: LUTRAM with a second address, or the BRAM's other port).
// rv32i_instr_mem uses it for the debugger's writes (docs/debug.md)
module rv32i_base_mem #(
    parameter DEPTH       = 1024,
    parameter SYNCHRONOUS = 0,
    parameter HEXFILE     = "",
    parameter WR_PORT     = 0,
    parameter RD2         = 0     // a second read port (the dual-issue core fetches two words)
)(
    input  logic                      clk,
    input  logic [$clog2(DEPTH)-1:0]  word_addr,
    input  logic [$clog2(DEPTH)-1:0]  wr_word_addr,    // WR_PORT only
    input  logic [3:0]                byte_we,     // one bit per byte lane
    input  logic [31:0]               write_data,
    output logic [31:0]               read_data,
    input  logic [$clog2(DEPTH)-1:0]  word_addr2,      // RD2 only
    output logic [31:0]               read_data2
);

    logic [31:0] mem [0:DEPTH-1] /* verilator public */;

    initial if (HEXFILE != "") $readmemh(HEXFILE, mem);


    // one lane at a time, the way 7-series BRAM byte-write-enable actually works
    // partial-word store lands in one cycle, no read-modify-write
    logic [$clog2(DEPTH)-1:0] wa;
    assign wa = WR_PORT ? wr_word_addr : word_addr;

    always_ff @(posedge clk) begin
        for (int i = 0; i < 4; i++) begin
            if (byte_we[i])
                mem[wa][8*i +: 8] <= write_data[8*i +: 8];
        end
    end

    // sync vs async picked once here, rv32i_data_mem and rv32i_instr_mem inherit it
    generate
        if (SYNCHRONOUS) begin : g_sync
            always_ff @(posedge clk) begin
                read_data <= mem[word_addr];
            end
        end else begin : g_async
            assign read_data = mem[word_addr];
        end
        if (RD2 && SYNCHRONOUS) begin : g_sync2
            always_ff @(posedge clk) begin
                read_data2 <= mem[word_addr2];
            end
        end else if (RD2) begin : g_async2
            assign read_data2 = mem[word_addr2];
        end else begin : g_no_rd2
            assign read_data2 = '0;
        end
    endgenerate

endmodule
