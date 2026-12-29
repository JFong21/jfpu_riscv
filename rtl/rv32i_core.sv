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
//
// caches (docs/caches.md): with ICACHE_SETS / DCACHE_SETS > 0, the region where
// (addr & CACHE_MASK) == CACHE_BASE is cached memory behind the m_* port (DDR2 in the SoC):
// rv32i_icache fetches from it and rv32i_dcache loads and stores to it, 16-byte lines, one
// 128-bit word of the port each. Everything else stays as it was: the IO window is never cached,
// and the rest of the address space is the instruction and data memories. The IO window wins
// where the two overlap (CACHE_MASK = 0 caches every address outside it). Only the low
// CACHE_ABITS address bits take part, the memory's size, so the tags are no wider than they
// need to be, and an address the memory aliases is the same line in the cache. The port is a simple
// command/response pair: m_valid/m_ready take one command (a line read, or a write of the bytes
// in m_wbe), and reads come back on m_rvalid in order. This core keeps at most one read in
// flight. The caches need the block-RAM memory timing (IMEM_SYNC = DMEM_SYNC = 1).
// fence.i, and a debugger resuming the hart, clean the data cache (write every dirty line
// back) and then invalidate the instruction cache, so code written as data (a loader, GDB's
// software breakpoints) is what gets fetched. cache_ev pulses once per cache event, for
// performance counters outside

// MMU (docs/mmu.md): S and U privilege modes and Sv32 virtual memory (rv32i_mmu: instruction and
// data TLBs and a hardware page-table walker), for an operating system with processes. It needs
// both caches (so IMEM_SYNC = DMEM_SYNC = 1), and an instruction cache of at most 4 KiB: the
// cache is indexed with the virtual address and tagged with the physical one, which only works
// while the index stays inside the page offset. Translated code must run from the cached region
// (anything else is an instruction access fault); translated loads and stores may go anywhere.
// The walker reads page tables through the data bus, like the debugger, in cycles the MEM stage
// leaves free, so it sees the data cache. A_EXT adds lr/sc/amo (word forms); an lr, sc or amo
// to the IO window is an access fault. With MMU = A_EXT = 0 the core is the one it was before.

// several harts (HARTS > 1, docs/smp.md): this core is hart HART_ID of HARTS, sharing memory with
// the others through rv32i_coh. Its data cache is write-through (DC_WB = 0), and rv32i_coh tells
// it about every line another hart writes (snp_valid_i, snp_line_i), which both caches and the lr
// reservation drop. An amo or sc holds the bus lock (lk_req_o/lk_gnt_i) from before it checks the
// reservation until its store has been taken for memory, so nothing another hart writes can come
// in between. The timer is shared too: rv32i_clint, outside, drives irq_timer_i, irq_soft_i and
// mtime_i (TIMER_EN must be 0), so one hart's msip write interrupts another. With HARTS = 1 the
// new ports are ignored and the core is the one it was before.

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
    parameter bit          NN_EXT       = 1'b1,           // Xjfnn: packed int8 MAC (rv32i_nnu)
    parameter bit          F_EXT        = 1'b0,           // F extension: single-precision FP (rv32i_fpu)
    parameter bit          V_EXT        = 1'b0,           // vectors, Zve32x (rv32i_vec, docs/vector.md)
    parameter int          VLANES       = 4,              // V_EXT: elements a cycle (1, 2, 4, 8, 16)
    parameter int          BTB_ENTRIES  = 32,             // branch predictor size, 0 = none
    parameter bit          DEBUG        = 1'b0,           // JTAG debug (rv32i_dm, rv32i_dtm)
    parameter logic [31:0] JTAG_IDCODE  = 32'h1DEB_0001,
    parameter int          ICACHE_SETS  = 0,              // instruction cache lines, 0 = none
    parameter int          DCACHE_SETS  = 0,              // data cache lines, 0 = none
    parameter bit          DC_WB        = 1'b1,           // data cache: write-back (1) or -through (0)
    parameter logic [31:0] CACHE_BASE   = 32'h8000_0000,  // the cached region
    parameter logic [31:0] CACHE_MASK   = 32'hF800_0000,
    parameter int          CACHE_ABITS  = 27,             // cached memory size: 2^27 = 128 MB
    parameter bit          MMU          = 1'b0,           // S and U modes, Sv32 (docs/mmu.md)
    parameter bit          A_EXT        = 1'b0,           // A extension: lr/sc/amo (word forms)
    parameter int          ITLB_ENTRIES = 8,              // instruction TLB, fully associative
    parameter int          DTLB_ENTRIES = 8,              // data TLB
    parameter int          HART_ID      = 0,              // mhartid
    parameter int          HARTS        = 1,              // > 1: coherent caches, bus lock, outside CLINT
    parameter int          ISSUE        = 1,              // 2: dual issue, rv32i_dual (docs/dual_issue.md)
    parameter bit          OOO          = 1'b0,           // out of order, rv32i_ooo (docs/out_of_order.md)
    // OOO = 1: IO addresses that read like memory (IOMEM_LO <= addr < IOMEM_HI, bits 31:24):
    // loads there may go before they are the oldest instruction, even on a path thrown away, so
    // a read there must have no side effect at any time. Empty by default
    parameter logic [31:0] IOMEM_LO     = 32'h0,
    parameter logic [31:0] IOMEM_HI     = 32'h0,
    // 0: the integer registers aren't cleared at reset (their reset values are undefined, as
    // the RISC-V spec allows; crt0 sets sp and gp). Without the reset they fit in distributed
    // RAM: about 1,100 fewer LUTs and 990 fewer flip-flops (single issue only)
    parameter bit          RF_RESET     = 1'b1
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
    output logic        ndmreset_o,     // the debugger resets the system (OR into rst_n)

    // cached memory (ICACHE_SETS or DCACHE_SETS > 0). Tie m_ready, m_rvalid low when unused
    output logic         m_valid,
    input  logic         m_ready,
    output logic         m_we,
    output logic [27:0]  m_addr,        // line address: byte address >> 4
    output logic [127:0] m_wdata,
    output logic [15:0]  m_wbe,         // writes: 1 = write that byte
    input  logic         m_rvalid,
    input  logic [127:0] m_rdata,
    // one pulse per event: {dcache write-back, dcache miss, dcache access, icache miss, icache access}
    output logic [4:0]   cache_ev,

    // several harts (HARTS > 1, docs/smp.md). Tie the inputs low when HARTS = 1
    input  logic         irq_timer_i,   // from rv32i_clint: this hart's timer, software interrupt
    input  logic         irq_soft_i,
    input  logic [63:0]  mtime_i,
    output logic         lk_req_o,      // rv32i_coh: the bus lock
    input  logic         lk_gnt_i,
    input  logic         snp_valid_i,   // rv32i_coh: another hart wrote this line (byte address >> 4)
    input  logic [27:0]  snp_line_i
);

    localparam bit CACHED = ICACHE_SETS > 0 || DCACHE_SETS > 0;
    localparam bit COH    = HARTS > 1;

    initial begin
        if (ICACHE_SETS > 0 && !IMEM_SYNC) $fatal(1, "rv32i_core: the instruction cache needs IMEM_SYNC = 1");
        if (DCACHE_SETS > 0 && !DMEM_SYNC) $fatal(1, "rv32i_core: the data cache needs DMEM_SYNC = 1");
        // with one cache only, the other side's accesses to the cached region would go to the
        // on-chip memory instead (it decodes only the low address bits) and quietly read or
        // write the wrong thing: fetching code that loads stored to DDR2, or loading data that
        // was fetched from there, would see the TCM. No program here wants that
        if ((ICACHE_SETS > 0) != (DCACHE_SETS > 0))
            $fatal(1, "rv32i_core: ICACHE_SETS and DCACHE_SETS must both be 0 or both > 0");
        // the instruction cache is virtually indexed, physically tagged: the index has to stay
        // inside the 4 KiB page offset (16-byte lines: at most 256 of them)
        if (MMU && (ICACHE_SETS == 0 || ICACHE_SETS > 256))
            $fatal(1, "rv32i_core: MMU needs the caches, with ICACHE_SETS <= 256");
        // several harts share memory through the caches: write-through, snooped (docs/smp.md)
        if (COH && (DCACHE_SETS == 0 || DC_WB || TIMER_EN))
            $fatal(1, "rv32i_core: HARTS > 1 needs the caches, DC_WB = 0 and TIMER_EN = 0 (rv32i_clint)");
        // the dual-issue datapath (docs/dual_issue.md) fetches two words a cycle from a block-RAM
        // instruction memory, and has none of the options below
        if (ISSUE != 1 && ISSUE != 2)
            $fatal(1, "rv32i_core: ISSUE must be 1 or 2");
        if (ISSUE == 2 && (!IMEM_SYNC || DEBUG || CACHED || MMU || A_EXT || F_EXT || V_EXT || COH))
            $fatal(1, "rv32i_core: ISSUE = 2 needs IMEM_SYNC = 1, and has no DEBUG, caches, MMU, A_EXT, F_EXT, V_EXT or HARTS > 1");
        // the out-of-order datapath (docs/out_of_order.md): the same limits, and it is two-wide
        // itself, so ISSUE stays 1
        if (OOO && (ISSUE != 1 || !IMEM_SYNC || DEBUG || CACHED || MMU || A_EXT || F_EXT || V_EXT || COH))
            $fatal(1, "rv32i_core: OOO = 1 needs ISSUE = 1 and IMEM_SYNC = 1, and has no DEBUG, caches, MMU, A_EXT, F_EXT, V_EXT or HARTS > 1");
        // RF_RESET reaches rv32i_regfile only: rv32i_dual and rv32i_ooo keep their resets, so
        // asking them for RF_RESET = 0 would quietly save nothing
        if (!RF_RESET && (ISSUE != 1 || OOO))
            $fatal(1, "rv32i_core: RF_RESET = 0 is for the single-issue core only (ISSUE = 1, OOO = 0)");
    end
    // the same ISSUE checks again at elaboration: a $fatal in an initial block only stops a
    // simulation when it starts, while synthesis may skip it, so these stop the build itself
    // (Verilator reports them as USERFATAL, which -Wno-fatal turns into a warning: the initial
    // block above still stops its simulations)
    if (ISSUE != 1 && ISSUE != 2) begin : g_issue_bad
        $fatal(1, "rv32i_core: ISSUE must be 1 or 2");
    end
    if (ISSUE == 2 && (!IMEM_SYNC || DEBUG || CACHED || MMU || A_EXT || F_EXT || V_EXT || COH)) begin : g_dual_bad
        $fatal(1, "rv32i_core: ISSUE = 2 needs IMEM_SYNC = 1, and has no DEBUG, caches, MMU, A_EXT, F_EXT, V_EXT or HARTS > 1");
    end
    if (OOO && (ISSUE != 1 || !IMEM_SYNC || DEBUG || CACHED || MMU || A_EXT || F_EXT || V_EXT || COH)) begin : g_ooo_bad
        $fatal(1, "rv32i_core: OOO = 1 needs ISSUE = 1 and IMEM_SYNC = 1, and has no DEBUG, caches, MMU, A_EXT, F_EXT, V_EXT or HARTS > 1");
    end
    if (!RF_RESET && (ISSUE != 1 || OOO)) begin : g_rf_reset_bad
        $fatal(1, "rv32i_core: RF_RESET = 0 is for the single-issue core only (ISSUE = 1, OOO = 0)");
    end

    logic  [31:0]   imem_addr;
    logic  [31:0]   imem_rdata;     // what fetch gets: the instruction memory's, or the cache's
    logic  [31:0]   tcm_rdata;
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
    logic           dbus_alt;          // the data bus is the debugger's or the walker's this cycle
    logic           go, in_wb, sel_w, own_w;   // see "the data bus's other users"
    logic  [2:0]    alt_dec;
    logic  [2:0]    dual_dec;          // ISSUE = 2 / OOO: the MEM access's slave, from rv32i_dual / rv32i_ooo
    // the slave an address goes to, as rv32i_dbus decodes it: {timer, IO window, cached}
    function automatic logic [2:0] slave_of(input logic [31:0] a);
        return {TIMER_EN && a[31:16] == TIMER_BASE[31:16], (a & IO_MASK) == IO_BASE,
                DCACHE_SETS > 0 && (a & CACHE_MASK) == CACHE_BASE};
    endfunction
    logic  [1:0]    d_mem_size;
    logic  [31:0]   d_mem_addr, d_mem_wdata;
    logic  [31:0]   imem_wr_addr, imem_wr_data;
    logic  [3:0]    imem_wr_be;

    // caches
    logic        if_miss, if_fill_req, if_issue, fence_mem, fence_wait;
    logic [31:0] if_fill_addr;
    logic        dc_sync_req, dc_sync_done, ic_inv_req, ic_inv_done;
    logic        dc_valid, dc_ready, dc_we, dc_rvalid;
    logic [27:0] dc_addr;
    logic [127:0] dc_wdata;
    logic [15:0] dc_wbe;
    logic        ic_valid, ic_ready, ic_rvalid;
    logic [27:0] ic_addr;
    logic        dp_resume_req;

    // MMU: the instruction in ID came through translation, from this physical address; the
    // walker's page-table reads
    logic        if_xl, w_slot;
    logic [31:0] if_pa;
    logic        w_req, w_ack;
    logic [31:0] w_addr;

    logic         ram_re, ram_we;
    logic         dp_lk_req, dp_lk_st, snp_v, wt_idle;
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
        end else if (COH) begin : g_clint
            // the shared timer outside (rv32i_clint), reached over Wishbone like any device
            assign tmr_rdata = '0;
            assign mtime     = mtime_i;
            assign irq_timer = irq_timer_i;
            assign irq_soft  = irq_soft_i;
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

    logic  [31:0]   imem_addr2, imem_rdata2;   // the second fetch slot (ISSUE = 2)

    rv32i_instr_mem #(.DEPTH(IMEM_WORDS), .SYNCHRONOUS(IMEM_SYNC), .HEXFILE(IMEM_HEXFILE),
                      .WRITABLE(DEBUG), .RD2(ISSUE == 2 || OOO))  u_instr_mem (
        .clk       (clk       ),
        .addr      (imem_addr ),
        .instr     (tcm_rdata ),
        .addr2     (imem_addr2),
        .instr2    (imem_rdata2),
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

            // its memory accesses share the data bus with the walker: see "the data bus's other users"

            // ... and a write to RAM goes to the instruction memory too, once
            // (only inside the instruction memory: with DMEM_WORDS > IMEM_WORDS a write past
            // its end would otherwise wrap around onto the code)
            logic to_ram;
            assign to_ram       = (d_mem_addr & IO_MASK) != IO_BASE &&
                                  d_mem_addr[31:2] < 30'(IMEM_WORDS);
            assign imem_wr_addr = d_mem_addr;
            assign imem_wr_be   = (go && !sel_w && d_mem_wr && to_ram && !mem_stall) ?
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
            assign d_mem_req    = 1'b0;
            assign d_mem_wr     = 1'b0;
            assign d_mem_size   = 2'd0;
            assign d_mem_addr   = '0;
            assign d_mem_wdata  = '0;
            assign imem_wr_addr = '0;
            assign imem_wr_be   = 4'b0000;
            assign imem_wr_data = '0;
        end
    endgenerate

    // ---- the data bus's other users: the debugger's memory accesses (DEBUG) and the walker's
    // page-table reads (MMU). One goes out in a cycle the MEM stage has no access of its own (and
    // none of theirs is still finishing), and comes back a cycle later, in WB, like a load.
    // While a slave keeps it waiting the pipeline holds as usual. The MEM stage's next access
    // simply follows it on the bus. The walker goes first: the core is waiting on it
    generate
        if (DEBUG || MMU) begin : g_alt
            // The walker's PTE read gets MEM when the MEM stage has no access of its own. Its
            // grant (go_w) is a flop decided a cycle ahead from flops (the datapath's w_slot), so
            // the address mux in front of the data cache's lookup, on the bus-stall path, is
            // selected by a flop. The debugger's request is still granted the cycle it comes
            // (DEBUG builds), after the walker's.
            logic go_w, go_d;
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n)          go_w <= 1'b0;
                else if (!mem_stall) go_w <= MMU && w_req && w_slot && !go && !in_wb;
            end
            assign go_d  = DEBUG && d_mem_req && !go_w && !dp_re && !dp_we && !in_wb && !fence_mem;
            assign go    = go_w || go_d;
            assign sel_w = go_w;
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    in_wb <= 1'b0;
                    own_w <= 1'b0;
                end else if (!mem_stall) begin
                    in_wb <= go;
                    own_w <= go_w;
                end
            end
            assign d_mem_ack  = in_wb && !own_w && !mem_stall;
            assign w_ack      = in_wb &&  own_w && !mem_stall;
            assign dbus_alt   = go;

            // which slave the alt access goes to, for rv32i_dbus (alt_dec): the walker's from a
            // flop, decoded a cycle ahead from its address (w_addr holds still from the cycle the
            // grant is decided until the read is acked, so this is the address go_w puts out).
            // That keeps go_w to a mux select behind the decode, not in front of it: the bus
            // stall, and from it nearly every pipeline enable, no longer waits for the walker's
            // address to be muxed in and compared. The debugger's is decoded as it comes, as before
            logic [2:0] w_dec_q;
            always_ff @(posedge clk or negedge rst_n)
                if (!rst_n) w_dec_q <= '0;
                else        w_dec_q <= slave_of(w_addr);
            assign alt_dec    = sel_w ? w_dec_q : slave_of(d_mem_addr);

            assign dmem_addr  = go ? (sel_w ? w_addr : d_mem_addr) : dp_addr;
            assign dmem_wdata = go ? d_mem_wdata : dp_wdata;
            assign dmem_re    = dp_re || (go && (sel_w || !d_mem_wr));
            assign dmem_we    = dp_we || (go && !sel_w && d_mem_wr);
            // the walker's reads are lw; the debugger's zero-extend (lbu/lhu/lw), writes are sb/sh/sw
            assign funct3     = !go ? dp_funct3 : sel_w ? 3'b010 :
                                {!d_mem_wr && d_mem_size != 2'd2, d_mem_size};
        end else begin : g_no_alt
            assign sel_w      = 1'b0;
            assign go         = 1'b0;
            assign in_wb      = 1'b0;
            assign own_w      = 1'b0;
            assign d_mem_ack  = 1'b0;
            assign w_ack      = 1'b0;
            // the dual-issue datapath decodes its MEM access's slave in EX, into a flop next to the
            // address (dual_dec), so the bus stall comes from flops (guide 48)
            // (and so does the out-of-order one, from its M-stage flops)
            assign dbus_alt   = ISSUE == 2 || OOO;
            assign alt_dec    = (ISSUE == 2 || OOO) ? dual_dec : 3'b000;
            assign dmem_addr  = dp_addr;
            assign dmem_wdata = dp_wdata;
            assign dmem_re    = dp_re;
            assign dmem_we    = dp_we;
            assign funct3     = dp_funct3;
        end
    endgenerate

    rv32i_dbus #(.DMEM_SYNC(DMEM_SYNC), .IO_BASE(IO_BASE), .IO_MASK(IO_MASK),
                 .TIMER_EN(TIMER_EN), .TIMER_BASE(TIMER_BASE),
                 .DCACHE_SETS(DCACHE_SETS), .DC_WB(DC_WB),
                 .CACHE_BASE(CACHE_BASE), .CACHE_MASK(CACHE_MASK),
                 .CACHE_ABITS(CACHE_ABITS), .SNOOP(COH)) u_dbus (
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
        .alt_dec    (alt_dec   ),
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
        .wb_stall_i (wb_stall_i),
        .fence_wait (fence_wait),
        .dc_sync_req  (dc_sync_req ),
        .dc_sync_done (dc_sync_done),
        .dc_valid   (dc_valid  ),
        .dc_ready   (dc_ready  ),
        .dc_we      (dc_we     ),
        .dc_addr    (dc_addr   ),
        .dc_wdata   (dc_wdata  ),
        .dc_wbe     (dc_wbe    ),
        .dc_rvalid  (dc_rvalid ),
        .dc_rdata   (m_rdata   ),
        .dc_ev      (cache_ev[4:2]),
        .snp_v      (snp_v      ),
        .snp_line   (snp_line_i ),
        .wt_idle    (wt_idle    )
    );

    generate
        if (OOO) begin : g_ooo
            // out of order (docs/out_of_order.md). Like the dual-issue datapath, none of the
            // options it lacks is built, so their datapath outputs are constants
            rv32i_ooo #(.IMEM_SYNC(IMEM_SYNC), .DMEM_SYNC(DMEM_SYNC), .M_EXT(M_EXT), .NN_EXT(NN_EXT),
                        .BTB_ENTRIES(BTB_ENTRIES), .HART_ID(HART_ID), .IO_BASE(IO_BASE),
                        .IO_MASK(IO_MASK), .TIMER_EN(TIMER_EN), .TIMER_BASE(TIMER_BASE),
                        .IOMEM_LO(IOMEM_LO), .IOMEM_HI(IOMEM_HI)) dp (
                .clk        (clk),
                .rst_n      (rst_n),
                .imem_addr  (imem_addr),
                .imem_rdata (imem_rdata),
                .imem_addr2 (imem_addr2),
                .imem_rdata2(imem_rdata2),
                .dmem_addr  (dp_addr),
                .dmem_wdata (dp_wdata),
                .dmem_re    (dp_re),
                .dmem_we    (dp_we),
                .dmem_rdata (dmem_rdata),
                .dmem_dec   (dual_dec),
                .funct3     (dp_funct3),
                .mem_stall  (mem_stall),
                .irq_soft   (irq_soft),
                .irq_timer  (irq_timer),
                .irq_ext    (irq_ext_i),
                .mtime      (mtime)
            );
            assign d_halted     = 1'b0;
            assign d_resume_ack = 1'b0;
            assign d_reg_ack    = 1'b0;
            assign d_reg_err    = 1'b0;
            assign d_reg_rdata  = '0;
            assign if_fill_req  = 1'b0;
            assign if_fill_addr = '0;
            assign if_issue     = 1'b0;
            assign fence_mem    = 1'b0;
            assign if_xl        = 1'b0;
            assign if_pa        = '0;
            assign w_req        = 1'b0;
            assign w_addr       = '0;
            assign w_slot       = 1'b0;
            assign dp_lk_req    = 1'b0;
            assign dp_lk_st     = 1'b0;
        end else if (ISSUE == 2) begin : g_dual
            // two instructions a cycle (docs/dual_issue.md). None of the options it lacks is
            // built (checked above), so their datapath outputs are constants
            rv32i_dual #(.IMEM_SYNC(IMEM_SYNC), .DMEM_SYNC(DMEM_SYNC), .M_EXT(M_EXT), .NN_EXT(NN_EXT),
                         .BTB_ENTRIES(BTB_ENTRIES), .HART_ID(HART_ID), .IO_BASE(IO_BASE),
                         .IO_MASK(IO_MASK), .TIMER_EN(TIMER_EN), .TIMER_BASE(TIMER_BASE)) dp (
                .clk        (clk),
                .rst_n      (rst_n),
                .imem_addr  (imem_addr),
                .imem_rdata (imem_rdata),
                .imem_addr2 (imem_addr2),
                .imem_rdata2(imem_rdata2),
                .dmem_addr  (dp_addr),
                .dmem_wdata (dp_wdata),
                .dmem_re    (dp_re),
                .dmem_we    (dp_we),
                .dmem_rdata (dmem_rdata),
                .dmem_dec   (dual_dec),
                .funct3     (dp_funct3),
                .mem_stall  (mem_stall),
                .irq_soft   (irq_soft),
                .irq_timer  (irq_timer),
                .irq_ext    (irq_ext_i),
                .mtime      (mtime)
            );
            assign d_halted     = 1'b0;
            assign d_resume_ack = 1'b0;
            assign d_reg_ack    = 1'b0;
            assign d_reg_err    = 1'b0;
            assign d_reg_rdata  = '0;
            assign if_fill_req  = 1'b0;
            assign if_fill_addr = '0;
            assign if_issue     = 1'b0;
            assign fence_mem    = 1'b0;
            assign if_xl        = 1'b0;
            assign if_pa        = '0;
            assign w_req        = 1'b0;
            assign w_addr       = '0;
            assign w_slot       = 1'b0;
            assign dp_lk_req    = 1'b0;
            assign dp_lk_st     = 1'b0;
        end else begin : g_single
            assign imem_addr2 = '0;
            assign dual_dec   = '0;
        rv32i_datapath #(.IMEM_SYNC(IMEM_SYNC), .DMEM_SYNC(DMEM_SYNC), .M_EXT(M_EXT), .NN_EXT(NN_EXT),
                         .BTB_ENTRIES(BTB_ENTRIES), .DEBUG(DEBUG),
                         .ICACHE(ICACHE_SETS > 0), .FENCEI(CACHED), .MMU(MMU), .A_EXT(A_EXT),
                         .ITLB_ENTRIES(ITLB_ENTRIES), .DTLB_ENTRIES(DTLB_ENTRIES),
                         .IO_BASE(IO_BASE), .IO_MASK(IO_MASK),
                         .CACHE_BASE(CACHE_BASE), .CACHE_MASK(CACHE_MASK),
                         .HART_ID(HART_ID), .COH(COH), .SNP_ABITS(CACHE_ABITS),
                         .F_EXT(F_EXT), .V_EXT(V_EXT), .VLANES(VLANES), .RF_RESET(RF_RESET)) dp (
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
            .dbg_resume_req (dp_resume_req),
            .dbg_halted     (d_halted    ),
            .dbg_resume_ack (d_resume_ack),
            .dbg_reg_req    (d_reg_req   ),
            .dbg_reg_wr     (d_reg_wr    ),
            .dbg_reg_addr   (d_reg_addr  ),
            .dbg_reg_wdata  (d_reg_wdata ),
            .dbg_reg_ack    (d_reg_ack   ),
            .dbg_reg_err    (d_reg_err   ),
            .dbg_reg_rdata  (d_reg_rdata ),
            .if_miss        (if_miss     ),
            .if_fill_req    (if_fill_req ),
            .if_fill_addr   (if_fill_addr),
            .if_issue       (if_issue    ),
            .fence_mem      (fence_mem   ),
            .if_xl          (if_xl       ),
            .if_pa          (if_pa       ),
            .w_req          (w_req       ),
            .w_addr         (w_addr      ),
            .w_ack          (w_ack       ),
            .w_slot         (w_slot      ),
            .w_rdata        (dmem_rdata  ),
            .lk_req         (dp_lk_req   ),
            .lk_gnt         (lk_gnt_i    ),
            .lk_st          (dp_lk_st    ),
            .lk_wdone       (dc_valid && dc_we && dc_ready),
            .snp_v          (snp_v       ),
            .snp_line       (snp_line_i  ),
            .wt_idle        (wt_idle     )
        );
        end
    endgenerate

    // ---- several harts (docs/smp.md): the datapath keeps the lock after the locked amo's or
    // sc's store has gone down the pipe until the data cache's write of it is taken for memory.
    // The write buffer was empty when the lock was taken and nothing stores in between, so that
    // is the first write the data cache sends after it
    assign lk_req_o = COH && dp_lk_req;
    assign snp_v    = COH && snp_valid_i;

    // ---- caches (docs/caches.md)
    // instruction fetch: the cache answers for the cached region, the instruction memory for
    // the rest. Both are read on the edge IF/ID takes the pc, so the choice is a flop too
    generate
        if (ICACHE_SETS > 0) begin : g_icache
            logic        ic_sel_q, ic_hit;
            logic [31:0] ic_rdata;
            always_ff @(posedge clk) ic_sel_q <= (imem_addr & CACHE_MASK) == CACHE_BASE &&
                                                 (imem_addr & IO_MASK) != IO_BASE;

            // a translated fetch (if_xl, MMU) always comes from the cache, and its tag is
            // checked against the physical address the instruction TLB gave in ID
            logic ic_sel;
            assign ic_sel = ic_sel_q || if_xl;

            rv32i_icache #(.SETS(ICACHE_SETS), .ABITS(CACHE_ABITS), .SNOOP(COH)) u_icache (
                .clk       (clk         ),
                .rst_n     (rst_n       ),
                .addr      (imem_addr   ),
                .ptag_en   (if_xl       ),
                .ptag      (if_pa       ),
                .rdata     (ic_rdata    ),
                .hit       (ic_hit      ),
                .fill_req  (if_fill_req ),
                .fill_addr (if_fill_addr),
                .busy      (            ),
                .inv_req   (ic_inv_req  ),
                .inv_done  (ic_inv_done ),
                .snp_v     (snp_v       ),
                .snp_line  (snp_line_i  ),
                .m_valid   (ic_valid    ),
                .m_ready   (ic_ready    ),
                .m_addr    (ic_addr     ),
                .m_rvalid  (ic_rvalid   ),
                .m_rdata   (m_rdata     ),
                .ev_miss   (cache_ev[1] )
            );
            assign imem_rdata  = ic_sel ? ic_rdata : tcm_rdata;
            assign if_miss     = ic_sel && !ic_hit;
            // an instruction from the cached region moving on from ID
            assign cache_ev[0] = ic_sel && if_issue;
        end else begin : g_no_icache
            assign imem_rdata  = tcm_rdata;
            assign if_miss     = 1'b0;
            assign ic_inv_done = 1'b1;
            assign ic_valid    = 1'b0;
            assign ic_addr     = '0;
            assign cache_ev[1:0] = 2'b00;
        end
    endgenerate

    // memory port: the data cache first (a miss there holds the whole pipeline), then the
    // instruction cache. One read in flight at a time; rd_dc says whose it is
    generate
        if (CACHED) begin : g_port
            logic rd_busy, rd_dc, pick_dc;
            assign pick_dc  = dc_valid && (dc_we || !rd_busy);
            assign m_valid  = pick_dc || (ic_valid && !rd_busy);
            assign m_we     = pick_dc && dc_we;
            assign m_addr   = pick_dc ? dc_addr : ic_addr;
            assign m_wdata  = dc_wdata;
            assign m_wbe    = pick_dc ? dc_wbe : 16'hFFFF;
            assign dc_ready = pick_dc && m_ready;
            assign ic_ready = !pick_dc && ic_valid && !rd_busy && m_ready;
            assign dc_rvalid = m_rvalid && rd_dc;
            assign ic_rvalid = m_rvalid && !rd_dc;
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    rd_busy <= 1'b0;
                    rd_dc   <= 1'b0;
                end else if (m_valid && m_ready && !m_we) begin
                    rd_busy <= 1'b1;
                    rd_dc   <= pick_dc;
                end else if (m_rvalid) begin
                    rd_busy <= 1'b0;
                end
            end

            // bringing the caches in step: clean the data cache, then invalidate the instruction
            // cache. For a fence.i in MEM (which holds the pipeline meanwhile, and goes on at the
            // next edge the pipeline moves once it is done), and for a debugger's resume (passed
            // on to the datapath once done, since the debugger may have written code while the
            // hart was halted)
            typedef enum logic [1:0] {Y_IDLE, Y_DCLEAN, Y_IINV, Y_DONE} y_t;
            y_t   y;
            logic y_resume;          // this round is for a resume
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    y        <= Y_IDLE;
                    y_resume <= 1'b0;
                end else case (y)
                    Y_IDLE:   if (fence_mem || d_resume_req) begin
                                  y        <= Y_DCLEAN;
                                  y_resume <= !fence_mem;
                              end
                    Y_DCLEAN: if (dc_sync_done) y <= Y_IINV;
                    Y_IINV:   if (ic_inv_done)  y <= Y_DONE;
                    Y_DONE:   if (y_resume || !mem_stall) y <= Y_IDLE;
                    default:  y <= Y_IDLE;
                endcase
            end
            assign dc_sync_req   = y == Y_DCLEAN;
            assign ic_inv_req    = y == Y_IINV;
            assign fence_wait    = fence_mem && !(y == Y_DONE && !y_resume);
            assign dp_resume_req = y == Y_DONE && y_resume;
        end else begin : g_no_port
            assign m_valid  = 1'b0;
            assign m_we     = 1'b0;
            assign m_addr   = '0;
            assign m_wdata  = '0;
            assign m_wbe    = '0;
            assign dc_ready = 1'b0;
            assign ic_ready = 1'b0;
            assign dc_rvalid = 1'b0;
            assign ic_rvalid = 1'b0;
            assign dc_sync_req   = 1'b0;
            assign ic_inv_req    = 1'b0;
            assign fence_wait    = 1'b0;
            assign dp_resume_req = d_resume_req;
        end
    endgenerate

endmodule
