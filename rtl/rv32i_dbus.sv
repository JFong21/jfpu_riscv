// data bus - steers the rv32i_datapath's MEM-stage access to rv32i_data_mem or out the Wishbone port,
// and hands the read back in WB. every read lands a cycle after its request, RAM or MMIO,
// so the rv32i_datapath sees one timing no matter what's on the other end
//
// Wishbone B4 pipelined master. a request is one cycle of stb, cyc holds through the ack
// the slave must ack on the very next cycle - there's no MEM-stage stall yet, so stall_i
// can't be honored and a late ack reads back as 0
//
// with TIMER_EN, the 64 KiB at TIMER_BASE goes to rv32i_timer instead of Wishbone. it sits
// inside the IO window but never reaches the bus

module rv32i_dbus import rv32i_pkg::*; #(
    parameter              DMEM_SYNC = 0,
    parameter logic [31:0] IO_BASE   = 32'h1000_0000,
    parameter logic [31:0] IO_MASK   = 32'hF000_0000,
    parameter bit          TIMER_EN   = 1'b0,
    parameter logic [31:0] TIMER_BASE = 32'h1F00_0000
)(
    input  logic        clk,
    input  logic        rst_n,

    // rv32i_datapath, MEM stage in / WB stage out
    input  logic [31:0] addr,
    input  logic [31:0] wdata,
    input  logic        re,
    input  logic        we,
    input  logic [2:0]  funct3,
    output logic [31:0] rdata,

    // rv32i_timer: the request in MEM, its read data in WB
    output logic        tmr_sel,
    input  logic [31:0] tmr_rdata,

    // rv32i_data_mem - addr/wdata/funct3 go to it straight from the rv32i_datapath
    output logic        ram_re,
    output logic        ram_we,
    input  logic [31:0] ram_rdata,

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

    logic is_io, is_tmr, io_req;

    assign is_tmr  = TIMER_EN && (addr[31:16] == TIMER_BASE[31:16]);
    assign is_io   = (addr & IO_MASK) == IO_BASE;
    assign io_req  = is_io && !is_tmr && (re || we);
    assign tmr_sel = is_tmr && (re || we);

    // an MMIO store must never also land in RAM - rv32i_data_mem aliases every address into its depth
    assign ram_re = re && !is_io && !is_tmr;
    assign ram_we = we && !is_io && !is_tmr;

    assign wb_stb_o = io_req;
    assign wb_we_o  = we;
    assign wb_adr_o = {addr[31:2], 2'b00};
    assign wb_sel_o = we ? store_lanes(funct3, addr[1:0]) : load_lanes(funct3, addr[1:0]);
    assign wb_dat_o = store_align(funct3, addr[1:0], wdata);

    // WB-stage copies of what the MEM request was. MEM/WB never stalls or flushes, so a plain
    // register lines up with the instruction exactly
    logic       io_pending, io_read, tmr_read;
    logic [2:0] io_funct3;
    logic [1:0] io_off;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            io_pending <= 1'b0;
            io_read    <= 1'b0;
            tmr_read   <= 1'b0;
        end else begin
            io_pending <= io_req;
            io_read    <= io_req && re;
            tmr_read   <= tmr_sel && re;
        end
    end

    always_ff @(posedge clk) begin
        io_funct3 <= funct3;
        io_off    <= addr[1:0];
    end

    assign wb_cyc_o = io_req || io_pending;

    logic [31:0] ram_rdata_wb;

    generate
        if (DMEM_SYNC) begin : g_dmem_sync
            // BRAM already registered it, comes out in WB on its own
            assign ram_rdata_wb = ram_rdata;
        end else begin : g_dmem_async
            // LUTRAM reads combinationally in MEM, so hold it a cycle - this is the register
            // MEM/WB's mem_data field used to be
            always_ff @(posedge clk) ram_rdata_wb <= ram_rdata;
        end
    endgenerate

    assign rdata = tmr_read ? load_extend(io_funct3, io_off, tmr_rdata) :
                   !io_read ? ram_rdata_wb :
                   wb_ack_i ? load_extend(io_funct3, io_off, wb_dat_i) : 32'd0;

endmodule
