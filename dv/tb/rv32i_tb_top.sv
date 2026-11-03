// cocotb toplevel: rv32i_core plus a flat trace of what retires, pulled out of the pipeline
// with hierarchical references, so the RTL needs no debug ports.
//
// Sample everything on the falling edge. By then the flops have settled and the
// combinational WB data is valid.
//   tr_rf_*  the register write committing in WB this cycle (rd != 0 only)
//   tr_st_*  the store leaving MEM this cycle, RAM or MMIO alike, before lane alignment
//   tr_ret   WB holds a real instruction rather than a bubble
//
// Memories are loaded through the backdoor: u_core.u_instr_mem.u_base_mem.mem and
// u_core.dm.u_base_mem.mem are marked verilator public.

module rv32i_tb_top #(
    parameter IMEM_SYNC = 0,
    parameter DMEM_SYNC = 0
)(
    input  logic        clk,
    input  logic        rst_n,

    output logic        wb_cyc_o,
    output logic        wb_stb_o,
    output logic        wb_we_o,
    output logic [31:0] wb_adr_o,
    output logic [31:0] wb_dat_o,
    output logic [3:0]  wb_sel_o,
    input  logic        wb_ack_i,
    input  logic [31:0] wb_dat_i,
    input  logic        wb_stall_i,

    output logic        tr_ret,
    output logic        tr_rf_we,
    output logic [4:0]  tr_rf_rd,
    output logic [31:0] tr_rf_data,
    output logic        tr_st_we,
    output logic [31:0] tr_st_addr,
    output logic [31:0] tr_st_data,
    output logic [2:0]  tr_st_funct3
);

    rv32i_core #(
        .IMEM_HEXFILE (""),
        .DMEM_HEXFILE (""),
        .IMEM_SYNC    (IMEM_SYNC),
        .DMEM_SYNC    (DMEM_SYNC)
    ) u_core (
        .clk        (clk),
        .rst_n      (rst_n),
        .wb_cyc_o   (wb_cyc_o),
        .wb_stb_o   (wb_stb_o),
        .wb_we_o    (wb_we_o),
        .wb_adr_o   (wb_adr_o),
        .wb_dat_o   (wb_dat_o),
        .wb_sel_o   (wb_sel_o),
        .wb_ack_i   (wb_ack_i),
        .wb_dat_i   (wb_dat_i),
        .wb_stall_i (wb_stall_i)
    );

    assign tr_ret       = u_core.dp.mem_wb_q.valid;
    assign tr_rf_we     = u_core.dp.mem_wb_q.RegWrite && (u_core.dp.mem_wb_q.rd != 5'd0);
    assign tr_rf_rd     = u_core.dp.mem_wb_q.rd;
    assign tr_rf_data   = u_core.dp.wb_data;
    assign tr_st_we     = u_core.dp.ex_mem_q.MemWrite;
    assign tr_st_addr   = u_core.dp.ex_mem_q.ex_result;
    assign tr_st_data   = u_core.dp.ex_mem_q.store_data;
    assign tr_st_funct3 = u_core.dp.ex_mem_q.funct3;

endmodule
