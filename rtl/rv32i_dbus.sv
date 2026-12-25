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
//
// with DCACHE_SETS > 0, addresses with (addr & CACHE_MASK) == CACHE_BASE go to rv32i_dcache
// (docs/caches.md), which answers in WB like everything else: a hit costs nothing, a miss holds
// the pipeline (dc_wait) until its line is in. fence_wait (rv32i_core: a fence.i in MEM while the
// caches are brought in step) holds it too. Neither may let a Wishbone request out meanwhile,
// since the slave's ack would arrive before the access reaches WB

module rv32i_dbus import rv32i_pkg::*; #(
    parameter              DMEM_SYNC = 0,
    parameter logic [31:0] IO_BASE   = 32'h1000_0000,
    parameter logic [31:0] IO_MASK   = 32'hF000_0000,
    parameter bit          TIMER_EN   = 1'b0,
    parameter logic [31:0] TIMER_BASE = 32'h1F00_0000,
    parameter int          DCACHE_SETS = 0,         // 0: no data cache
    parameter bit          DC_WB      = 1'b1,
    parameter logic [31:0] CACHE_BASE = 32'h8000_0000,
    parameter logic [31:0] CACHE_MASK = 32'hF800_0000,
    parameter int          CACHE_ABITS = 27,
    parameter bit          SNOOP      = 1'b0        // several harts: rv32i_dcache snooping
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
    // address, or with alt the debugger's or the page-table walker's access (rv32i_core muxes
    // addr between them), whose slave rv32i_core has already decoded into alt_dec = {timer, IO
    // window, cached}. dec_addr is a flop and alt_dec comes from flops (the walker's is
    // registered a cycle ahead), so the mux lands after the decode and stays off the bus ->
    // stall path. Without a debugger or walker: dec_addr = addr, alt = 0
    input  logic [31:0] dec_addr,
    input  logic        alt,
    input  logic [2:0]  alt_dec,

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
    input  logic        wb_stall_i,

    // data cache (DCACHE_SETS > 0)
    input  logic        fence_wait,     // hold: a fence.i in MEM (rv32i_core)
    input  logic        dc_sync_req,
    output logic        dc_sync_done,
    output logic        dc_valid,
    input  logic        dc_ready,
    output logic        dc_we,
    output logic [27:0] dc_addr,
    output logic [127:0] dc_wdata,
    output logic [15:0] dc_wbe,
    input  logic        dc_rvalid,
    input  logic [127:0] dc_rdata,
    output logic [2:0]  dc_ev,          // performance events: {write-back, miss, access}
    // several harts (SNOOP): another hart's write, and none of this hart's stores on the way
    input  logic        snp_v,
    input  logic [27:0] snp_line,
    output logic        wt_idle
);

    logic is_io, is_tmr, io_req, is_c, c_req;
    logic io_out;                       // a request the slave has taken, not acked yet
    logic wb_wait, mem_wait, dc_wait, wait_any;

    assign is_tmr  = TIMER_EN && (alt ? alt_dec[2] : dec_addr[31:16] == TIMER_BASE[31:16]);
    assign is_io   = alt ? alt_dec[1] : (dec_addr & IO_MASK) == IO_BASE;
    assign io_req  = is_io && !is_tmr && (re || we);
    assign is_c    = DCACHE_SETS > 0 && (alt ? alt_dec[0] : (dec_addr & CACHE_MASK) == CACHE_BASE);
    assign c_req   = is_c && !is_io && (re || we);     // the IO window wins

    assign wb_wait  = io_out && !wb_ack_i;          // WB's access isn't done
    assign mem_wait = wb_stb_o && wb_stall_i;       // MEM's request isn't taken
    assign wait_any = wb_wait || dc_wait;           // WB's access, of either kind, isn't done
    assign stall    = wait_any || mem_wait || fence_wait;

    // only the access in WB can be waiting (mem_wait means MEM is a bus access, not the
    // timer), so this is enough to make a timer write happen exactly once
    assign tmr_sel = is_tmr && (re || we) && !wait_any;

    // an MMIO store must never also land in RAM - rv32i_data_mem aliases every address into its depth
    assign ram_re = re && !is_io && !is_tmr && !is_c;
    assign ram_we = we && !is_io && !is_tmr && !is_c;

    assign wb_stb_o = io_req && !wait_any;
    assign wb_we_o  = we;
    assign wb_adr_o = {addr[31:2], 2'b00};
    assign wb_sel_o = we ? store_lanes(funct3, addr[1:0]) : load_lanes(funct3, addr[1:0]);
    assign wb_dat_o = store_align(funct3, addr[1:0], wdata);

    // WB-stage copies of what the MEM request was. They move with MEM/WB (both hold on stall),
    // so they line up with the instruction exactly
    logic       io_read, tmr_read, dc_read;
    logic [2:0] io_funct3;
    logic [1:0] io_off;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            io_out   <= 1'b0;
            io_read  <= 1'b0;
            tmr_read <= 1'b0;
            dc_read  <= 1'b0;
        end else begin
            if (wb_stb_o && !wb_stall_i) io_out <= 1'b1;
            else if (wb_ack_i)           io_out <= 1'b0;
            if (!stall) begin
                io_read  <= io_req && re;
                tmr_read <= tmr_sel && re;
                dc_read  <= c_req && re;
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
    logic [31:0] rdata_now, held_d, dc_rdata_wb;
    logic        held;
    assign rdata_now = dc_read  ? dc_rdata_wb :
                       tmr_read ? load_extend(io_funct3, io_off, tmr_rdata) :
                       !io_read ? ram_rdata_wb :
                                  load_extend(io_funct3, io_off, wb_dat_i);

    // frozen with the data already valid (only behind a stalled MEM request): keep it, the
    // RAM read register and the bus move on
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)        held <= 1'b0;
        else if (!stall)   held <= 1'b0;
        else if (!wait_any) held <= 1'b1;
    end
    always_ff @(posedge clk) if (stall && !wait_any && !held) held_d <= rdata_now;

    generate
        if (DCACHE_SETS > 0) begin : g_dcache
            rv32i_dcache #(.SETS(DCACHE_SETS), .WB(DC_WB), .ABITS(CACHE_ABITS),
                           .SNOOP(SNOOP)) u_dcache (
                .clk       (clk),
                .rst_n     (rst_n),
                .m_req     (c_req),
                .m_we      (we),
                .m_addr    (addr),
                .m_wd      (store_align(funct3, addr[1:0], wdata)),
                .m_be      (store_lanes(funct3, addr[1:0])),
                .m_f3      (funct3),
                .adv       (!stall),
                .rdata     (dc_rdata_wb),
                .wait_o    (dc_wait),
                .sync_req  (dc_sync_req),
                .sync_done (dc_sync_done),
                .snp_v     (snp_v),
                .snp_line  (snp_line),
                .wt_idle   (wt_idle),
                .c_valid   (dc_valid),
                .c_ready   (dc_ready),
                .c_we      (dc_we),
                .c_addr    (dc_addr),
                .c_wdata   (dc_wdata),
                .c_wbe     (dc_wbe),
                .r_valid   (dc_rvalid),
                .r_data    (dc_rdata),
                .ev_ref    (dc_ev[0]),
                .ev_miss   (dc_ev[1]),
                .ev_wb     (dc_ev[2])
            );
        end else begin : g_no_dcache
            assign dc_rdata_wb  = '0;
            assign dc_wait      = 1'b0;
            assign dc_sync_done = 1'b1;
            assign dc_valid     = 1'b0;
            assign dc_we        = 1'b0;
            assign dc_addr      = '0;
            assign dc_wdata     = '0;
            assign dc_wbe       = '0;
            assign dc_ev        = '0;
            assign wt_idle      = 1'b1;
        end
    endgenerate

    assign rdata = held ? held_d : rdata_now;

endmodule
