// the CPU as a drop-in block: rv32i pipeline, instruction + data memory, and a Wishbone B4
// pipelined master for everything at IO_BASE. no board knowledge in here - see boards/
//
// IMEM_SYNC/DMEM_SYNC: 0 is LUTRAM with a combinational read, 1 is block RAM
// set here only, each one reaches both its memory and whatever depends on the read timing
// DMEM_HEXFILE should normally be the same image as IMEM_HEXFILE, or .rodata/.data start out zero
// an address is MMIO when (addr & IO_MASK) == IO_BASE. everything else is RAM, aliased into its 4 KiB

module rv32i_core #(
    parameter              IMEM_HEXFILE = "tests/hand_asm/program1.hex",
    parameter              DMEM_HEXFILE = "",
    parameter              IMEM_WORDS   = 1024,
    parameter              DMEM_WORDS   = 1024,
    parameter              IMEM_SYNC    = 0,
    parameter              DMEM_SYNC    = 0,
    parameter logic [31:0] IO_BASE      = 32'h1000_0000,
    parameter logic [31:0] IO_MASK      = 32'hF000_0000
)(
    input  logic        clk,
    input  logic        rst_n,

    // Wishbone B4 pipelined master - slaves must ack the cycle after stb, see rv32i_dbus.sv
    output logic        wb_cyc_o,
    output logic        wb_stb_o,
    output logic        wb_we_o,
    output logic [31:0] wb_adr_o,
    output logic [31:0] wb_dat_o,
    output logic [3:0]  wb_sel_o,
    input  logic        wb_ack_i,
    input  logic [31:0] wb_dat_i,
    input  logic        wb_stall_i
);

    logic  [31:0]   imem_addr;
    logic  [31:0]   imem_rdata;
    logic  [31:0]   dmem_addr;
    logic  [31:0]   dmem_wdata;
    logic  dmem_re;
    logic  dmem_we;
    logic  [31:0]   dmem_rdata;
    logic  [2:0]    funct3;

    logic         ram_re, ram_we;
    logic  [31:0] ram_rdata;


    rv32i_data_mem #(.DEPTH(DMEM_WORDS), .SYNCHRONOUS(DMEM_SYNC), .HEXFILE(DMEM_HEXFILE)) dm (
        .clk (clk),
        .addr(dmem_addr),
        .write_data(dmem_wdata),
        .MemRead(ram_re),
        .MemWrite(ram_we),
        .funct3(funct3),
        .read_data(ram_rdata)
    );

    rv32i_instr_mem #(.DEPTH(IMEM_WORDS), .SYNCHRONOUS(IMEM_SYNC), .HEXFILE(IMEM_HEXFILE))  u_instr_mem (
        .clk       (clk       ),
        .addr      (imem_addr ),
        .instr     (imem_rdata)
    );

    rv32i_dbus #(.DMEM_SYNC(DMEM_SYNC), .IO_BASE(IO_BASE), .IO_MASK(IO_MASK)) u_dbus (
        .clk        (clk       ),
        .rst_n      (rst_n     ),
        .addr       (dmem_addr ),
        .wdata      (dmem_wdata),
        .re         (dmem_re   ),
        .we         (dmem_we   ),
        .funct3     (funct3    ),
        .rdata      (dmem_rdata),
        .ram_re     (ram_re    ),
        .ram_we     (ram_we    ),
        .ram_rdata  (ram_rdata ),
        .wb_cyc_o   (wb_cyc_o  ),
        .wb_stb_o   (wb_stb_o  ),
        .wb_we_o    (wb_we_o   ),
        .wb_adr_o   (wb_adr_o  ),
        .wb_dat_o   (wb_dat_o  ),
        .wb_sel_o   (wb_sel_o  ),
        .wb_ack_i   (wb_ack_i  ),
        .wb_dat_i   (wb_dat_i  ),
        .wb_stall_i (wb_stall_i)
    );

    rv32i_datapath #(.IMEM_SYNC(IMEM_SYNC), .DMEM_SYNC(DMEM_SYNC)) dp (
        .clk        (clk),
        .rst_n      (rst_n),
        .imem_addr  (imem_addr),
        .imem_rdata (imem_rdata),
        .dmem_addr  (dmem_addr),
        .dmem_wdata (dmem_wdata),
        .dmem_re    (dmem_re),
        .dmem_we    (dmem_we),
        .dmem_rdata (dmem_rdata),
        .funct3     (funct3)
    );

endmodule
