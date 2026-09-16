// Nexys A7-100T example design: rv32i_core with the LEDs hung off its Wishbone port
// this is what Vivado synthesizes. $readmemh resolves relative to wherever synthesis runs,
// so HEXFILE usually wants an absolute path set in Generics/Parameters
// block RAM by default; set either SYNC to 0 for LUTRAM, e.g. to compare utilization and Fmax

module board_top #(
    parameter HEXFILE   = "boards/nexys_a7/fw/blink.hex",
    parameter IMEM_SYNC = 1,
    parameter DMEM_SYNC = 1
)(
    input  logic       clk,
    input  logic       rst_n,
    output logic [7:0] leds
);

    logic        wb_cyc, wb_stb, wb_we, wb_ack, wb_stall;
    logic [31:0] wb_adr, wb_dat_w, wb_dat_r;
    logic [3:0]  wb_sel;

    // the same image goes in both memories: text for fetch, rodata/data for loads
    rv32i_core #(
        .IMEM_HEXFILE (HEXFILE     ),
        .DMEM_HEXFILE (HEXFILE     ),
        .IMEM_SYNC    (IMEM_SYNC   ),
        .DMEM_SYNC    (DMEM_SYNC   ),
        .IO_BASE      (32'h1000_0000),
        .IO_MASK      (32'hF000_0000)
    ) u_cpu (
        .clk        (clk     ),
        .rst_n      (rst_n   ),
        .wb_cyc_o   (wb_cyc  ),
        .wb_stb_o   (wb_stb  ),
        .wb_we_o    (wb_we   ),
        .wb_adr_o   (wb_adr  ),
        .wb_dat_o   (wb_dat_w),
        .wb_sel_o   (wb_sel  ),
        .wb_ack_i   (wb_ack  ),
        .wb_dat_i   (wb_dat_r),
        .wb_stall_i (wb_stall)
    );

    gpio #(.NLEDS(8)) u_gpio (
        .clk        (clk     ),
        .rst_n      (rst_n   ),
        .wb_cyc_i   (wb_cyc  ),
        .wb_stb_i   (wb_stb  ),
        .wb_we_i    (wb_we   ),
        .wb_adr_i   (wb_adr  ),
        .wb_dat_i   (wb_dat_w),
        .wb_sel_i   (wb_sel  ),
        .wb_ack_o   (wb_ack  ),
        .wb_dat_o   (wb_dat_r),
        .wb_stall_o (wb_stall),
        .leds       (leds    )
    );

endmodule
