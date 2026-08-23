// regfile.sv - RV32I Register File (32 x 32-bit, x0 hardwired to 0)
//
// STUB: port list only, no logic yet. Second module to implement per the
// build order in README.md.

module regfile (
    input  logic        clk,
    input  logic         rst_n,
    input  logic         we,        // write enable
    input  logic [4:0]   rs1,       // source register 1
    input  logic [4:0]   rs2,       // source register 2
    input  logic [4:0]   rd,        // destination register
    input  logic [31:0]  wd,        // write data
    output logic [31:0]  rd1,       // read data 1
    output logic [31:0]  rd2        // read data 2
);

    // TODO: implement 32x32 register array, x0 hardwired to 0,
    // synchronous write / combinational (or registered) read.
    assign rd1 = 32'b0;
    assign rd2 = 32'b0;

endmodule
