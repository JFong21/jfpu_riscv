module base_mem #(
    parameter DEPTH       = 1024,
    parameter SYNCHRONOUS = 0,
    parameter HEXFILE     = ""
)(
    input  logic                      clk,
    input  logic [$clog2(DEPTH)-1:0]  word_addr,
    input  logic [3:0]                byte_we,     // one bit per byte lane
    input  logic [31:0]               write_data,
    output logic [31:0]               read_data
);

    logic [31:0] mem [0:DEPTH-1] /* verilator public */;

    initial if (HEXFILE != "") $readmemh(HEXFILE, mem);


    // write: per-byte enable, one lane at a time - matches how 7-series
    // BRAM byte-write-enable mode actually works, so a partial-word
    // store lands in a single cycle with no read-modify-write needed.
    always_ff @(posedge clk) begin
        for (int i = 0; i < 4; i++) begin
            if (byte_we[i])
                mem[word_addr][8*i +: 8] <= write_data[8*i +: 8];
        end
    end

    // read: sync vs async, selected once, here, for both data_mem and
    // instr_mem to inherit
    generate
        if (SYNCHRONOUS) begin : g_sync
            always_ff @(posedge clk) begin
                read_data <= mem[word_addr];
            end
        end else begin : g_async
            assign read_data = mem[word_addr];
        end
    endgenerate

endmodule
