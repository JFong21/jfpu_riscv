// the CPU as a drop-in block: rv32i(m) pipeline, instruction + data memory, and a Wishbone B4
// pipelined master for everything at IO_BASE. no board knowledge in here - see boards/
//
// IMEM_SYNC/DMEM_SYNC: 0 is LUTRAM with a combinational read, 1 is block RAM
// set here only, each one reaches both its memory and whatever depends on the read timing
// DMEM_HEXFILE should normally be the same image as IMEM_HEXFILE, or .rodata/.data start out zero
// an address is MMIO when (addr & IO_MASK) == IO_BASE. everything else is RAM, aliased into its 4 KiB
//
// interrupts (docs/interrupts.md): machine-mode traps and CSRs live in rv32i_csr. With TIMER_EN
// the core carries its own CLINT-style timer (rv32i_timer) at TIMER_BASE, which raises the timer
// and software interrupts; irq_ext_i is the machine external interrupt. It has to come straight
// from a flop in clk's domain, and the device should drop it on the edge that takes the write
// (or read) that acknowledges it: an instruction right behind that access that turns interrupts
// on (csrsi mstatus, 8) makes the next one see a line that is a cycle late
//
// debug (DEBUG, docs/debug.md): a RISC-V Debug Module (rv32i_dm) and its JTAG transport
// (rv32i_dtm), so OpenOCD and GDB can halt, step, set breakpoints and watchpoints, and read and
// write registers and memory. The JTAG pins are sampled with clk (TCK at most clk/8). dbg_rst_n
// resets only the debug logic and should be the board's power-on reset; ndmreset_o is the
// debugger asking for everything else to be reset, so the SoC ORs it into this core's rst_n
// (and its peripherals'). The debugger's memory accesses go through the same data bus as the
// core's loads and stores, in cycles the MEM stage leaves free, and its RAM writes also land in
// the instruction memory. With DEBUG = 0 none of it is built and the pins do nothing

module rv32i_core import rv32i_pkg::*; #(
    parameter              IMEM_HEXFILE = "tests/hand_asm/program1.hex",
    parameter              DMEM_HEXFILE = "",
    parameter              IMEM_WORDS   = 1024,
    parameter              DMEM_WORDS   = 1024,
    parameter              IMEM_SYNC    = 0,
    parameter              DMEM_SYNC    = 0,
    parameter logic [31:0] IO_BASE      = 32'h1000_0000,
    parameter logic [31:0] IO_MASK      = 32'hF000_0000,
    parameter bit          TIMER_EN     = 1'b1,
    parameter logic [31:0] TIMER_BASE   = 32'h1F00_0000,  // 64 KiB aligned, inside the IO window
    parameter int          TIMER_DIV    = 1,              // mtime counts every TIMER_DIV clocks
    parameter bit          M_EXT        = 1'b1,           // M extension: hardware mul/div
    parameter int          BTB_ENTRIES  = 32,             // branch predictor size, 0 = none
    parameter bit          DEBUG        = 1'b0,           // JTAG debug (rv32i_dm, rv32i_dtm)
    parameter logic [31:0] JTAG_IDCODE  = 32'h1DEB_0001
)(
    input  logic        clk,
    input  logic        rst_n,

    input  logic        irq_ext_i,      // machine external interrupt, level, from a flop

    // Wishbone B4 pipelined master, one access at a time - an ack the cycle after stb costs
    // nothing, a later ack or stall_i holds the pipeline, see rv32i_dbus.sv
    output logic        wb_cyc_o,
    output logic        wb_stb_o,
    output logic        wb_we_o,
    output logic [31:0] wb_adr_o,
    output logic [31:0] wb_dat_o,
    output logic [3:0]  wb_sel_o,
    input  logic        wb_ack_i,
    input  logic [31:0] wb_dat_i,
    input  logic        wb_stall_i,

    // JTAG debug (DEBUG). Tie tck/tms/tdi to 0 and dbg_rst_n to rst_n when unused
    input  logic        dbg_rst_n,      // debug logic only: power-on reset, never ndmreset_o
    input  logic        jtag_tck,
    input  logic        jtag_tms,
    input  logic        jtag_tdi,
    output logic        jtag_tdo,
    output logic        ndmreset_o      // the debugger resets the system (OR into rst_n)
);

    logic  [31:0]   imem_addr;
    logic  [31:0]   imem_rdata;
    logic  [31:0]   dmem_addr;      // the data bus request: the MEM stage's, or the debugger's
    logic  [31:0]   dmem_wdata;
    logic  dmem_re;
    logic  dmem_we;
    logic  [31:0]   dmem_rdata;
    logic  [2:0]    funct3;
    logic           mem_stall;
    logic  [31:0]   dp_addr, dp_wdata;  // the MEM stage's own
    logic           dp_re, dp_we;
    logic  [2:0]    dp_funct3;

    // debug module <-> core
    logic           d_halt_req, d_resume_req, d_halted, d_resume_ack;
    logic           d_reg_req, d_reg_wr, d_reg_ack, d_reg_err;
    logic  [15:0]   d_reg_addr;
    logic  [31:0]   d_reg_wdata, d_reg_rdata;
    logic           d_mem_req, d_mem_wr, d_mem_ack;
    logic           dbus_alt;          // the data bus is the debugger's this cycle
    logic  [1:0]    d_mem_size;
    logic  [31:0]   d_mem_addr, d_mem_wdata;
    logic  [31:0]   imem_wr_addr, imem_wr_data;
    logic  [3:0]    imem_wr_be;

    logic         ram_re, ram_we;
    logic  [31:0] ram_rdata;

    logic         tmr_sel, irq_timer, irq_soft;
    logic  [31:0] tmr_rdata;
    logic  [63:0] mtime;

    generate
        if (TIMER_EN) begin : g_timer
            rv32i_timer #(.DIV(TIMER_DIV)) u_timer (
                .clk       (clk       ),
                .rst_n     (rst_n     ),
                .sel       (tmr_sel   ),
                .we        (dmem_we   ),
                .addr      (dmem_addr[15:0]),
                .be        (store_lanes(funct3, dmem_addr[1:0])),
                .wdata     (store_align(funct3, dmem_addr[1:0], dmem_wdata)),
                .rdata     (tmr_rdata ),
                .mtime     (mtime     ),
                .irq_timer (irq_timer ),
                .irq_soft  (irq_soft  )
            );
        end else begin : g_no_timer
            assign tmr_rdata = '0;
            assign mtime     = '0;
            assign irq_timer = 1'b0;
            assign irq_soft  = 1'b0;
        end
    endgenerate


    rv32i_data_mem #(.DEPTH(DMEM_WORDS), .SYNCHRONOUS(DMEM_SYNC), .HEXFILE(DMEM_HEXFILE)) dm (
        .clk (clk),
        .addr(dmem_addr),
        .write_data(dmem_wdata),
        .MemRead(ram_re),
        .MemWrite(ram_we),
        .funct3(funct3),
        .read_data(ram_rdata)
    );

    rv32i_instr_mem #(.DEPTH(IMEM_WORDS), .SYNCHRONOUS(IMEM_SYNC), .HEXFILE(IMEM_HEXFILE),
                      .WRITABLE(DEBUG))  u_instr_mem (
        .clk       (clk       ),
        .addr      (imem_addr ),
        .instr     (imem_rdata),
        .wr_addr   (imem_wr_addr),
        .wr_be     (imem_wr_be  ),
        .wr_data   (imem_wr_data)
    );

    // ---- debug
    generate
        if (DEBUG) begin : g_debug
            logic       dmi_req, dmi_wr;
            logic [6:0] dmi_addr;
            logic [31:0] dmi_wdata, dmi_rdata;

            rv32i_dtm #(.IDCODE(JTAG_IDCODE), .ABITS(7)) u_dtm (
                .clk (clk), .rst_n (dbg_rst_n),
                .tck (jtag_tck), .tms (jtag_tms), .tdi (jtag_tdi), .tdo (jtag_tdo),
                .dmi_req (dmi_req), .dmi_wr (dmi_wr), .dmi_addr (dmi_addr),
                .dmi_wdata (dmi_wdata), .dmi_rdata (dmi_rdata)
            );

            rv32i_dm u_dm (
                .clk (clk), .rst_n (dbg_rst_n),
                .dmi_req (dmi_req), .dmi_wr (dmi_wr), .dmi_addr (dmi_addr),
                .dmi_wdata (dmi_wdata), .dmi_rdata (dmi_rdata),
                .ndmreset (ndmreset_o),
                .halt_req (d_halt_req), .resume_req (d_resume_req),
                .halted (d_halted), .resume_ack (d_resume_ack),
                .reg_req (d_reg_req), .reg_wr (d_reg_wr), .reg_addr (d_reg_addr),
                .reg_wdata (d_reg_wdata), .reg_ack (d_reg_ack), .reg_err (d_reg_err),
                .reg_rdata (d_reg_rdata),
                .mem_req (d_mem_req), .mem_wr (d_mem_wr), .mem_addr (d_mem_addr),
                .mem_size (d_mem_size), .mem_wdata (d_mem_wdata), .mem_ack (d_mem_ack),
                .mem_rdata (dmem_rdata)
            );

            // a debugger access goes out in a cycle the MEM stage has no access of its own
            // (and none of the debugger's is still finishing), and comes back a cycle later,
            // in WB, like a load. While a slave keeps it waiting the pipeline holds as usual.
            // The MEM stage's next access simply follows it on the bus
            logic go, in_wb;
            assign go = d_mem_req && !dp_re && !dp_we && !in_wb;
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n)                 in_wb <= 1'b0;
                else if (!mem_stall)        in_wb <= go;
            end
            assign d_mem_ack  = in_wb && !mem_stall;
            assign dbus_alt   = go;

            assign dmem_addr  = go ? d_mem_addr  : dp_addr;
            assign dmem_wdata = go ? d_mem_wdata : dp_wdata;
            assign dmem_re    = dp_re || (go && !d_mem_wr);
            assign dmem_we    = dp_we || (go &&  d_mem_wr);
            // reads zero-extend (lbu/lhu/lw), writes are sb/sh/sw
            assign funct3     = go ? {!d_mem_wr && d_mem_size != 2'd2, d_mem_size} : dp_funct3;

            // ... and a write to RAM goes to the instruction memory too, once
            // (only inside the instruction memory: with DMEM_WORDS > IMEM_WORDS a write past
            // its end would otherwise wrap around onto the code)
            logic to_ram;
            assign to_ram       = (d_mem_addr & IO_MASK) != IO_BASE &&
                                  d_mem_addr[31:2] < 30'(IMEM_WORDS);
            assign imem_wr_addr = d_mem_addr;
            assign imem_wr_be   = (go && d_mem_wr && to_ram && !mem_stall) ?
                                  store_lanes({1'b0, d_mem_size}, d_mem_addr[1:0]) : 4'b0000;
            assign imem_wr_data = store_align({1'b0, d_mem_size}, d_mem_addr[1:0], d_mem_wdata);
        end else begin : g_no_debug
            assign jtag_tdo     = 1'b0;
            assign ndmreset_o   = 1'b0;
            assign d_halt_req   = 1'b0;
            assign d_resume_req = 1'b0;
            assign d_reg_req    = 1'b0;
            assign d_reg_wr     = 1'b0;
            assign d_reg_addr   = '0;
            assign d_reg_wdata  = '0;
            assign d_mem_ack    = 1'b0;
            assign dbus_alt     = 1'b0;
            assign d_mem_addr   = '0;
            assign dmem_addr    = dp_addr;
            assign dmem_wdata   = dp_wdata;
            assign dmem_re      = dp_re;
            assign dmem_we      = dp_we;
            assign funct3       = dp_funct3;
            assign imem_wr_addr = '0;
            assign imem_wr_be   = 4'b0000;
            assign imem_wr_data = '0;
        end
    endgenerate

    rv32i_dbus #(.DMEM_SYNC(DMEM_SYNC), .IO_BASE(IO_BASE), .IO_MASK(IO_MASK),
                 .TIMER_EN(TIMER_EN), .TIMER_BASE(TIMER_BASE)) u_dbus (
        .clk        (clk       ),
        .rst_n      (rst_n     ),
        .addr       (dmem_addr ),
        .wdata      (dmem_wdata),
        .re         (dmem_re   ),
        .we         (dmem_we   ),
        .funct3     (funct3    ),
        .rdata      (dmem_rdata),
        .stall      (mem_stall ),
        .dec_addr   (dp_addr   ),
        .alt        (dbus_alt  ),
        .alt_addr   (d_mem_addr),
        .tmr_sel    (tmr_sel   ),
        .tmr_rdata  (tmr_rdata ),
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

    rv32i_datapath #(.IMEM_SYNC(IMEM_SYNC), .DMEM_SYNC(DMEM_SYNC), .M_EXT(M_EXT),
                     .BTB_ENTRIES(BTB_ENTRIES), .DEBUG(DEBUG)) dp (
        .clk        (clk),
        .rst_n      (rst_n),
        .imem_addr  (imem_addr),
        .imem_rdata (imem_rdata),
        .dmem_addr  (dp_addr),
        .dmem_wdata (dp_wdata),
        .dmem_re    (dp_re),
        .dmem_we    (dp_we),
        .dmem_rdata (dmem_rdata),
        .funct3     (dp_funct3),
        .mem_stall  (mem_stall),
        .irq_soft   (irq_soft),
        .irq_timer  (irq_timer),
        .irq_ext    (irq_ext_i),
        .mtime      (mtime),
        .dbg_halt_req   (d_halt_req  ),
        .dbg_resume_req (d_resume_req),
        .dbg_halted     (d_halted    ),
        .dbg_resume_ack (d_resume_ack),
        .dbg_reg_req    (d_reg_req   ),
        .dbg_reg_wr     (d_reg_wr    ),
        .dbg_reg_addr   (d_reg_addr  ),
        .dbg_reg_wdata  (d_reg_wdata ),
        .dbg_reg_ack    (d_reg_ack   ),
        .dbg_reg_err    (d_reg_err   ),
        .dbg_reg_rdata  (d_reg_rdata )
    );

endmodule
