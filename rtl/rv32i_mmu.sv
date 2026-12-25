// Sv32 address translation (MMU = 1 in rv32i_core, docs/mmu.md): an instruction TLB, a data
// TLB and the page-table walker that fills them.
//
// Both TLBs are fully associative, entries in flops, and hold 4 KiB pages and 4 MiB megapages.
// An entry keeps the page's permissions (R W X U A D) rather than a yes/no, so the check is
// made at lookup against the current privilege level and mstatus SUM/MXR, and changing those
// needs no flush. The G bit and ASIDs are not kept: satp has no ASID bits, and sfence.vma
// empties both TLBs whatever its operands say (flushing more than asked is allowed).
//
// A and D are not updated by hardware (the spec's Svade behaviour): a page with A = 0, or a
// store to one with D = 0, is a page fault, and the trap handler sets the bit. xv6 and the
// riscv-tests vm environment both do. That keeps the walker to reads only.
//
// Instruction side, in IF: the pc is looked up every cycle and the result goes into IF/ID with
// the instruction (rv32i_datapath turns a miss into a refetch, like an instruction cache miss,
// and a fault into a trap in ID). The lookup is a compare against flops from the pc, a flop.
// Data side, in EX: rv32i_datapath registers the lookup of the address it has latched (one of
// the extra cycles a translated load or store spends in EX), so every decision there comes
// from flops.
//
// The walker serves one request at a time, the data side first (it is the older instruction,
// and waits in EX for it). It reads each page-table entry with a word load through the core's
// data bus, in a cycle the MEM stage leaves free (rv32i_core), so the walk sees the data cache:
// page tables just written by stores are read correctly without any cleaning. Walk, the
// spec's algorithm with LEVELS = 2:
//   - a = satp.PPN * 4096; read the entry at a + VPN[1] * 4
//   - V = 0, or W without R: page fault
//   - R or X: a leaf. At level 1 (a megapage) its PPN[0] must be 0, else page fault
//   - otherwise a pointer: at level 0 that is a page fault, else go down with a = PPN * 4096
// Physical addresses are 34 bits in Sv32, this core's are 32: an entry (or satp) that points
// past 4 GiB is an access fault. A leaf found fills the TLB, a fault goes back to the asker:
// the data side gets d_done with the fault; the instruction side remembers the page (i_wf),
// and ID turns the fetch into an instruction page fault (or access fault) trap.
//
// sfence.vma and satp writes (flush) empty both TLBs and the remembered fetch fault, and a
// walk running then is finished but thrown away: it may have read entries from before the
// change. A trap clears the remembered fetch fault too (i_clr). Both the flush and the fill
// happen a cycle late, from flops (fl_q; the PTE registered in pte_q, W_PTE), so the pipeline's
// hold never reaches the entries' enables; while fl_q is set lookups miss.

module rv32i_mmu import rv32i_pkg::*; #(
    parameter int ITLB = 8,             // entries, at least 1
    parameter int DTLB = 8
)(
    input  logic        clk,
    input  logic        rst_n,

    // rv32i_csr, all flops
    input  logic [1:0]  priv,           // fetches run at this level
    input  logic [1:0]  dpriv,          // loads and stores at this one (mstatus.MPRV)
    input  logic        satp_mode,
    input  logic [21:0] satp_ppn,
    input  logic        sum,
    input  logic        mxr,

    // fetch lookup, in IF
    input  logic [31:0] i_va,
    output logic        i_xl,           // fetches are translated
    output logic        i_hit,
    output logic        i_pf,           // ... but this level may not execute the page
    output logic        i_wf,           // the walk for this page found no translation
    output logic        i_af,           // ... because of an access fault (with i_wf)
    output logic [19:0] i_pa,           // physical page
    // walk for the instruction in ID (its lookup missed)
    input  logic        i_req,
    input  logic [31:0] i_req_va,

    // data lookup, for rv32i_datapath to register
    input  logic [31:0] d_va,
    input  logic        d_st,           // a store, sc or amo: needs W (and D)
    output logic        d_hit,
    output logic        d_pf,
    output logic [31:0] d_pa,
    // walk for d_va: held until d_done
    input  logic        d_req,
    output logic        d_done,         // a pulse, the cycle after the TLB is written
    output logic [1:0]  d_flt,          // with d_done: 0 none (look again), 1 page fault, 2 access fault

    input  logic        flush,          // sfence.vma or a satp write retires
    input  logic        i_clr,          // a trap: forget the fetch fault

    // page-table entry reads (rv32i_core puts them on the data bus)
    output logic        w_req,          // held until w_ack
    output logic [31:0] w_addr,
    input  logic        w_ack,          // w_rdata is the entry
    input  logic [31:0] w_rdata
);

    // ---------------------------------------------------------------- entries
    typedef struct packed {
        logic        v;
        logic        mega;              // a 4 MiB page: only VPN[1] is compared
        logic [19:0] vpn;
        logic [19:0] ppn;               // physical address bits 31:12 (PPN[0] is 0 for mega)
        logic        r, w, x, u, a, d;
    } ent_t;

    ent_t ient [ITLB];
    ent_t dent [DTLB];

    function automatic logic match(input ent_t e, input logic [31:0] va);
        return e.v && e.vpn[19:10] == va[31:22] && (e.mega || e.vpn[9:0] == va[21:12]);
    endfunction

    // a hit's physical address: a megapage keeps VPN[0] from the virtual address
    function automatic logic [19:0] pa_of(input ent_t e, input logic [31:0] va);
        return e.mega ? {e.ppn[19:10], va[21:12]} : e.ppn;
    endfunction

    // may an access at level p use this page? (Svade: A = 0, or a store with D = 0, faults)
    function automatic logic denied(input ent_t e, input logic [1:0] p, input logic fetch,
                                    input logic st);
        logic ok;
        if (fetch)   ok = e.x;
        else if (st) ok = e.w && e.d;
        else         ok = e.r || (mxr && e.x);
        // U-mode only touches U pages; S-mode never runs them, and loads/stores them only with SUM
        if (p == PRV_U && !e.u)                    ok = 1'b0;
        if (p == PRV_S && e.u && (fetch || !sum))  ok = 1'b0;
        return !ok || !e.a;
    endfunction

    // ---------------------------------------------------------------- fetch lookup
    logic        ifault_v, ifault_af;
    logic        fl_q;                  // a flush retired last cycle: the entries go now
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) fl_q <= 1'b0;
        else        fl_q <= flush;
    logic [19:0] ifault_vpn;

    assign i_xl = satp_mode && priv != PRV_M;

    always_comb begin
        ent_t sel;
        sel   = '0;
        i_hit = 1'b0;
        // one entry matches at most (a page is only put in after a miss), so an OR picks it
        for (int k = 0; k < ITLB; k++)
            if (match(ient[k], i_va)) begin
                i_hit = !fl_q;
                sel   = sel | ient[k];
            end
        i_pa = pa_of(sel, i_va);
        i_pf = denied(sel, priv, 1'b1, 1'b0);
    end
    assign i_wf = ifault_v && ifault_vpn == i_va[31:12] && !fl_q;
    assign i_af = ifault_af;

    // ---------------------------------------------------------------- data lookup
    always_comb begin
        ent_t sel;
        sel   = '0;
        d_hit = 1'b0;
        for (int k = 0; k < DTLB; k++)
            if (match(dent[k], d_va)) begin
                d_hit = !fl_q;
                sel   = sel | dent[k];
            end
        d_pa = {pa_of(sel, d_va), d_va[11:0]};
        d_pf = denied(sel, dpriv, 1'b0, d_st);
    end

    // ---------------------------------------------------------------- walker
    typedef enum logic [1:0] {W_IDLE, W_RD, W_PTE, W_COOL} ws_t;
    ws_t         ws;
    logic        is_d, lvl, kill;
    logic [31:0] va;
    logic [31:0] a;
    logic [1:0]  flt;
    localparam int IW = ITLB > 1 ? $clog2(ITLB) : 1;
    localparam int DW = DTLB > 1 ? $clog2(DTLB) : 1;
    logic [IW-1:0] irr;                 // round-robin victims
    logic [DW-1:0] drr;

    assign w_req  = ws == W_RD;
    assign w_addr = a;
    assign d_done = ws == W_COOL && is_d;
    assign d_flt  = flt;

    // the entry just read
    logic        pv, pr, pw, px;
    logic [31:0] pte;                   // registered as it arrives: the fill and its enables come
    logic [31:0] pte_q;                 // from flops, off the bus-stall path (w_ack)
    assign pte = pte_q;
    assign pv  = pte[0];
    assign pr  = pte[1];
    assign pw  = pte[2];
    assign px  = pte[3];

    ent_t fill;
    assign fill = '{v: 1'b1, mega: lvl, vpn: va[31:12], ppn: pte[29:10],
                    r: pte[1], w: pte[2], x: pte[3], u: pte[4], a: pte[6], d: pte[7]};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ws        <= W_IDLE;
            is_d      <= 1'b0;
            lvl       <= 1'b1;
            kill      <= 1'b0;
            flt       <= 2'd0;
            irr       <= '0;
            drr       <= '0;
            ifault_v  <= 1'b0;
            ifault_af <= 1'b0;
            for (int k = 0; k < ITLB; k++) ient[k] <= '0;
            for (int k = 0; k < DTLB; k++) dent[k] <= '0;
        end else begin
            case (ws)
                W_IDLE: if (d_req || i_req) begin
                    is_d <= d_req;
                    va   <= d_req ? d_va : i_req_va;
                    lvl  <= 1'b1;
                    // a flush retiring now (satp written on this very edge: the root is stale)
                    // is caught by the fl_q kill below, next cycle, before anything is filled;
                    // one landing now (fl_q) is too late for that, so it kills here. Keeps the
                    // retire logic off the walker's state (timing)
                    kill <= fl_q;
                    flt  <= 2'd0;
                    a    <= {satp_ppn[19:0], (d_req ? d_va[31:22] : i_req_va[31:22]), 2'b00};
                    if (satp_ppn[21:20] != 2'b00) begin
                        // the root table is past 4 GiB
                        flt <= 2'd2;
                        ws  <= W_COOL;
                        if (!d_req) begin
                            ifault_v   <= 1'b1;
                            ifault_af  <= 1'b1;
                            ifault_vpn <= i_req_va[31:12];
                        end
                    end else
                        ws <= W_RD;
                end
                W_RD: if (w_ack) begin
                    pte_q <= w_rdata;
                    ws    <= W_PTE;
                end
                W_PTE: begin
                    logic [1:0] f;
                    logic       leaf;
                    leaf = pr || px;
                    f    = 2'd0;
                    if (!pv || (!pr && pw))                 f = 2'd1;
                    else if (leaf && lvl && pte[19:10] != 0) f = 2'd1;   // misaligned megapage
                    else if (!leaf && !lvl)                 f = 2'd1;   // a pointer at level 0
                    else if (pte[31:30] != 2'b00)           f = 2'd2;   // past 4 GiB
                    if (f == 2'd0 && !leaf) begin
                        a   <= {pte[29:10], va[21:12], 2'b00};
                        lvl <= 1'b0;
                        ws  <= W_RD;
                    end else begin
                        flt <= f;
                        ws  <= W_COOL;
                        if (!kill) begin
                            if (f != 2'd0) begin
                                if (!is_d) begin
                                    ifault_v   <= 1'b1;
                                    ifault_af  <= f == 2'd2;
                                    ifault_vpn <= va[31:12];
                                end
                            end else if (is_d) begin
                                dent[drr] <= fill;
                                drr       <= (32'(drr) == DTLB - 1) ? '0 : drr + 1'b1;
                            end else begin
                                ient[irr] <= fill;
                                irr       <= (32'(irr) == ITLB - 1) ? '0 : irr + 1'b1;
                            end
                        end
                    end
                end
                // one cycle out: the fetch lookup now in ID was made before the fill, and must
                // not start a second walk for the same page
                W_COOL: ws <= W_IDLE;
                default: ws <= W_IDLE;
            endcase

            // the flush lands a cycle after the retire (fl_q), so the retire's hold-dependent
            // timing doesn't reach every entry's enable; lookups are masked meanwhile
            if (fl_q) begin
                for (int k = 0; k < ITLB; k++) ient[k].v <= 1'b0;
                for (int k = 0; k < DTLB; k++) dent[k].v <= 1'b0;
                if (ws != W_IDLE) kill <= 1'b1;
            end
            if (fl_q || i_clr) ifault_v <= 1'b0;
        end
    end

endmodule
