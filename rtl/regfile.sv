// regfile.sv - RV32I Register File (32 x 32-bit, x0 hardwired to 0)


module regfile #(
    parameter WIDTH   = 32,
    parameter DEPTH  = 32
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

    always_ff @(posedge clk) begin
        if(!rst_n) begin
            for(int i=1; i<DEPTH; i++) begin
                reg_list[i] <= '0;
            end
        end else begin
            if (we && rd != 5'h00) begin
                reg_list[rd] <= wd;
            end
        end
    end

    always_comb begin : readDriver
        rd1 = rs1 == 5'h00 ? '0 : reg_list[rs1];
        rd2 = rs2 == 5'h00 ? '0 : reg_list[rs2];
    end

endmodule
