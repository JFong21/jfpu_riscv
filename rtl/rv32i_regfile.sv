// 32x32 register file, x0 hardwired to 0


module rv32i_regfile #(
    parameter WIDTH   = 32,
    parameter DEPTH  = 32,
    // 1: every register clears at reset, which makes them flip-flops (31 x 32) with 31-to-1 read
    // muxes. 0: no reset, so synthesis builds distributed RAM (LUTRAM) instead, about 1,100
    // fewer LUTs and 990 fewer flip-flops on a 7-series part; the values after reset are then
    // whatever was there (undefined, as the RISC-V spec allows)
    parameter bit RESET  = 1'b1
)(
    input  logic         clk,
    input  logic         rst_n,     // neg edge sync reset
    input  logic         we,        // write enable
    input  logic [4:0]   rs1,       // source register 1
    input  logic [4:0]   rs2,       // source register 2
    input  logic [4:0]   rd,        // destination register
    input  logic [31:0]  wd,        // write data
    output logic [31:0]  rd1,       // read data 1
    output logic [31:0]  rd2        // read data 2
);

    logic [WIDTH-1:0] reg_list [1:DEPTH-1] /* verilator public */;

    // the reset choice is a generate branch, not "if (RESET && !rst_n)" in one block: Vivado
    // 2023.2 keeps that reset loop even with RESET = 0 and builds 992 flip-flops; with no reset
    // in the block at all it builds 12 RAM32M. Either way reg_list keeps its name (debug, tbs)
    if (RESET) begin : g_rst
        always_ff @(posedge clk) begin
            if (!rst_n) begin
                for (int i = 1; i < DEPTH; i++) reg_list[i] <= '0;
            end else if (we && rd != 5'h00) begin
                reg_list[rd] <= wd;
            end
        end
    end else begin : g_ram
        always_ff @(posedge clk) begin
            if (we && rd != 5'h00) reg_list[rd] <= wd;
        end
    end

    // write-first bypass. WB and ID of two instrs 3 apart land in the same cycle,
    // so the read has to see the write committing on this edge.
    // same thing as BRAM WRITE_FIRST, free in synthesis
    always_comb begin : readDriver
        rd1 = rs1 == 5'h00        ? '0 :
              we && (rd == rs1)   ? wd  : reg_list[rs1];
        rd2 = rs2 == 5'h00        ? '0 :
              we && (rd == rs2)   ? wd  : reg_list[rs2];
    end

endmodule
