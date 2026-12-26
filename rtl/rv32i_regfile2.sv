// 32x32 register file for the dual-issue core (ISSUE = 2): four read ports (two per issue slot)
// and two write ports (one per WB lane), x0 hardwired to 0
//
// Flops, not distributed RAM: an FPGA LUTRAM has one write port, and two writes a cycle would
// need a live-value table or replicated banks. 31 x 32 flops with four 31-to-1 read muxes is
// the plain way (about 4 x 32 x 11 LUTs on a 6-input-LUT part).
//
// The two lanes never write the same register in the same cycle (rv32i_dual never pairs two
// instructions with the same rd), but if they did lane 1, the younger, would win. Reads see a
// write committing on this edge (write-first), like rv32i_regfile.

module rv32i_regfile2 (
    input  logic         clk,
    input  logic         rst_n,
    input  logic         we0,
    input  logic [4:0]   rd0,
    input  logic [31:0]  wd0,
    input  logic         we1,
    input  logic [4:0]   rd1,
    input  logic [31:0]  wd1,
    input  logic [4:0]   ra [4],    // read addresses: slot 0 rs1, rs2, slot 1 rs1, rs2
    output logic [31:0]  rv [4]
);

    logic [31:0] reg_list [1:31] /* verilator public */;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            for (int i = 1; i < 32; i++) reg_list[i] <= '0;
        end else begin
            if (we0 && rd0 != 5'd0) reg_list[rd0] <= wd0;
            if (we1 && rd1 != 5'd0) reg_list[rd1] <= wd1;
        end
    end

    always_comb begin
        for (int p = 0; p < 4; p++)
            rv[p] = ra[p] == 5'd0                  ? '0  :
                    (we1 && rd1 == ra[p])          ? wd1 :
                    (we0 && rd0 == ra[p])          ? wd0 : reg_list[ra[p]];
    end

endmodule
