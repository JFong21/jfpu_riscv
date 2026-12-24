// data bus - steers the rv32i_datapath's MEM-stage access to rv32i_data_mem or out the Wishbone port,
// and hands the read back in WB. every read lands a cycle after its request, RAM or MMIO,
// so the rv32i_datapath sees one timing no matter what's on the other end
//
// Wishbone B4 pipelined master, one access in flight at a time. The request goes out in MEM
// (stb), cyc holds through the ack. A slave that acks on the very next cycle costs nothing: the
// access is in WB by then and the pipeline never notices. A slave may also take longer:
//   - wb_stall_i: the slave can't take the request this cycle. stb stays up and the whole
//     pipeline holds (stall) until it is taken
//   - a late ack: the access sits in WB waiting for it, and the pipeline holds meanwhile.
//     No new request goes out until it arrives (wb_stb_o stays low)
// There is no timeout: a slave that never acks hangs the core, as on any Wishbone bus.
//
// stall is the datapath's mem_stall. While it is high nothing moves, so the MEM-stage access is
// presented again the next cycle: a RAM store just repeats (same address, same data), a timer
// access waits, and the Wishbone request is issued once, in the cycle the slave takes it.
// The WB-stage read data is kept in held_d once it is valid, since the RAM and the bus stop
// presenting it after a cycle; the register file is written once, as WB moves on.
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
    output logic        stall,          // hold the whole pipeline this cycle
    // which slave an access goes to is decoded from these instead of addr: the MEM stage's own
    // address, or with alt the debugger's (rv32i_core muxes addr between the two). Both are
    // flops, so the mux lands after the decode and stays off the bus -> stall path. Without a
    // debugger: dec_addr = addr, alt = 0
    input  logic [31:0] dec_addr,
    input  logic        alt,
    input  logic [31:0] alt_addr,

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
    logic io_out;                       // a request the slave has taken, not acked yet
    logic wb_wait, mem_wait;

    assign is_tmr  = TIMER_EN && (alt ? alt_addr[31:16] == TIMER_BASE[31:16]
                                      : dec_addr[31:16] == TIMER_BASE[31:16]);
    assign is_io   = alt ? (alt_addr & IO_MASK) == IO_BASE : (dec_addr & IO_MASK) == IO_BASE;
    assign io_req  = is_io && !is_tmr && (re || we);

    assign wb_wait  = io_out && !wb_ack_i;          // WB's access isn't done
    assign mem_wait = wb_stb_o && wb_stall_i;       // MEM's request isn't taken
    assign stall    = wb_wait || mem_wait;

    // only the access in WB can be waiting (mem_wait means MEM is a bus access, not the
    // timer), so this is enough to make a timer write happen exactly once
    assign tmr_sel = is_tmr && (re || we) && !wb_wait;

    // an MMIO store must never also land in RAM - rv32i_data_mem aliases every address into its depth
    assign ram_re = re && !is_io && !is_tmr;
    assign ram_we = we && !is_io && !is_tmr;

    assign wb_stb_o = io_req && !wb_wait;
    assign wb_we_o  = we;
    assign wb_adr_o = {addr[31:2], 2'b00};
    assign wb_sel_o = we ? store_lanes(funct3, addr[1:0]) : load_lanes(funct3, addr[1:0]);
    assign wb_dat_o = store_align(funct3, addr[1:0], wdata);

    // WB-stage copies of what the MEM request was. They move with MEM/WB (both hold on stall),
    // so they line up with the instruction exactly
    logic       io_read, tmr_read;
    logic [2:0] io_funct3;
    logic [1:0] io_off;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            io_out   <= 1'b0;
            io_read  <= 1'b0;
            tmr_read <= 1'b0;
        end else begin
            if (wb_stb_o && !wb_stall_i) io_out <= 1'b1;
            else if (wb_ack_i)           io_out <= 1'b0;
            if (!stall) begin
                io_read  <= io_req && re;
                tmr_read <= tmr_sel && re;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (!stall) begin
            io_funct3 <= funct3;
            io_off    <= addr[1:0];
        end
    end

    assign wb_cyc_o = io_req || io_out;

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

    // the WB load's data as it arrives (a bus read: in the ack cycle, garbage before it; the
    // register file isn't written until then anyway)
    logic [31:0] rdata_now, held_d;
    logic        held;
    assign rdata_now = tmr_read ? load_extend(io_funct3, io_off, tmr_rdata) :
                       !io_read ? ram_rdata_wb :
                                  load_extend(io_funct3, io_off, wb_dat_i);

    // frozen with the data already valid (only behind a stalled MEM request): keep it, the
    // RAM read register and the bus move on
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)        held <= 1'b0;
        else if (!stall)   held <= 1'b0;
        else if (!wb_wait) held <= 1'b1;
    end
    always_ff @(posedge clk) if (stall && !wb_wait && !held) held_d <= rdata_now;

    assign rdata = held ? held_d : rdata_now;

endmodule
