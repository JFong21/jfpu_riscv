module rv32i_base_mem #(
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


    // one lane at a time, the way 7-series BRAM byte-write-enable actually works
    // partial-word store lands in one cycle, no read-modify-write
    always_ff @(posedge clk) begin
        for (int i = 0; i < 4; i++) begin
            if (byte_we[i])
                mem[word_addr][8*i +: 8] <= write_data[8*i +: 8];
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
    endgenerate

endmodule
