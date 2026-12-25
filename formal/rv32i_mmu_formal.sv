// Formal check of rv32i_mmu: Sv32 address translation (MMU = 1, docs/mmu.md), the instruction
// and data TLBs, the page-table walker, permission faults and the late flush, against the
// spec's translation algorithm (privileged spec 20211203, 4.3.2) written out here from scratch.
//
// The idea: pick one virtual page, any page (tv, a free constant), and give the walker a page
// table whose two entries on tv's path are free values too (pte1 at level 1, pte0 at level 0,
// under the root page satp). Every other memory word the walker reads is anything at all.
// Then whatever the TLBs answer for tv must be what the spec's walk of that table gives:
//   d_ok, i_ok    a TLB hit on tv: a translation exists (no fault), the physical page is the
//                 spec's, and the permission verdict (d_pf / i_pf) is the spec's for the
//                 current privilege level, SUM, MXR, load or store or fetch, A and D (Svade)
//   d_walk        a data walk for tv reports the spec's outcome: none, page fault, access fault
//   i_walk        a remembered fetch fault for tv (i_wf) is a real fault, of the right kind
//   d_first, w_short, w_down   a data walk is never held up by more than one fetch walk,
//                 and a walk ends (so a data walk is answered within a fixed number of cycles)
//   w_hold        the walker's read request holds still until it is acked
// Since the table entries are free, the solver tries every kind of entry: invalid, W without
// R, leaves at both levels with every permission, misaligned megapages, pointers at level 0,
// entries past 4 GiB. Since the other words are free, a walk that reads the wrong address
// gets garbage, and a TLB that answers for the wrong page or mixes entries is caught.
//
// The flush. The page table (satp, pte1, pte0) is an "epoch": it may change only at a flush,
// and the new one is seen from the next cycle on, exactly like a satp write retiring in EX
// (sfence.vma after page-table stores is the case where the change came earlier, which only
// leaves the TLB more freedom). After a flush, every answer must come from the new table:
// nothing filled from the old one may hit, including from a walk that was already running
// when the flush came, and nothing remembered (i_wf) may survive. rv32i_mmu applies the flush
// a cycle late, from a flop (fl_q), and masks lookups in between; these checks are what say
// that the masking and the walk kill are enough.
//
// The environment follows rv32i_datapath (assumptions):
//   - a data walk request (d_req) is held, with its address and kind, until d_done; no flush
//     comes while one is held (the load or store waits in EX, so nothing behind it retires)
//   - the bus acks a walker read only while it is asked for, and within W_WAIT cycles
//   - fetch-side requests (i_req, i_req_va), the lookup addresses, privilege levels, SUM, MXR
//     and the trap's i_clr are free in every cycle
// Lookups at M level aren't translated (rv32i_datapath ignores the answer), so i_ok and d_ok
// are asserted below M only.
//
// Tasks: see mmu.sby.

module rv32i_mmu_formal import rv32i_pkg::*; #(
    parameter int ITLB   = 8,
    parameter int DTLB   = 8,
    parameter int W_WAIT = 2            // the bus acks a walker read within this many cycles
)(
    input logic        clk,
    input logic [1:0]  priv,
    input logic [1:0]  dpriv,
    input logic        satp_mode,
    input logic        sum,
    input logic        mxr,
    input logic [31:0] i_va,
    input logic        i_req,
    input logic [31:0] i_req_va,
    input logic [31:0] d_va,
    input logic        d_st,
    input logic        d_req,
    input logic        flush,
    input logic        i_clr,
    input logic        w_ack,
    input logic [31:0] w_rdata,
    input logic [21:0] n_satp,          // the next page table, taken at a flush
    input logic [31:0] n_pte1,
    input logic [31:0] n_pte0
);
    // reset for the first two cycles, then never again
    logic [1:0] rcnt = 0;
    always @(posedge clk) if (rcnt != 2'd3) rcnt <= rcnt + 1'b1;
    logic rst_n;
    assign rst_n = rcnt >= 2'd2;

    // ---------------------------------------------------------------- the page and its table
    // tv: the tracked virtual page number, any value, never changing (a flop with no initial
    // value that reloads itself: read_slang has no anyconst)
    logic [19:0] tv;
    always @(posedge clk) tv <= tv;

    // the current epoch's page table: free at the start, new free values at each flush
    logic [21:0] satp;
    logic [31:0] pte1, pte0;
    always @(posedge clk)
        if (flush) begin
            satp <= n_satp;
            pte1 <= n_pte1;
            pte0 <= n_pte0;
        end

    logic [31:0] a1, a0, p0;
    assign a1 = {satp[19:0], tv[19:10], 2'b00};     // the level-1 entry for tv
    assign a0 = {pte1[29:10], tv[9:0], 2'b00};      // the level-0 entry, if pte1 points down
    assign p0 = (a0 == a1) ? pte1 : pte0;           // one word, one value

    // ---------------------------------------------------------------- the spec's walk for tv
    // outcome sf: 0 a translation, 1 page fault, 2 access fault (this core's addresses are 32
    // bits: a PPN past 4 GiB in satp or an entry). The steps, in the spec's order: invalid or
    // W without R faults; R or X makes a leaf, which at level 1 is a megapage and needs PPN[0]
    // = 0; a pointer at level 0 faults; an address past 4 GiB is an access fault
    logic [1:0]  sf;
    logic [19:0] sppn;                  // the physical page of tv
    logic [31:0] sl;                    // the leaf entry
    always_comb begin
        sf   = 2'd0;
        sl   = pte1;
        sppn = '0;
        if (satp[21:20] != 2'b00)                           sf = 2'd2;
        else if (!pte1[0] || (!pte1[1] && pte1[2]))         sf = 2'd1;
        else if (pte1[1] || pte1[3]) begin                  // a megapage
            if (pte1[19:10] != 10'd0)                       sf = 2'd1;
            else if (pte1[31:30] != 2'b00)                  sf = 2'd2;
            else                                            sppn = {pte1[29:20], tv[9:0]};
        end else if (pte1[31:30] != 2'b00)                  sf = 2'd2;
        else begin                                          // level 0
            sl = p0;
            if (!p0[0] || (!p0[1] && p0[2]))                sf = 2'd1;
            else if (!(p0[1] || p0[3]))                     sf = 2'd1;
            else if (p0[31:30] != 2'b00)                    sf = 2'd2;
            else                                            sppn = p0[29:10];
        end
    end

    // may an access at level p use the leaf? (4.3.1 and 4.3.2 step 5; A/D as Svade: an access
    // with A = 0, or a store with D = 0, faults)
    function automatic logic denied(input logic [31:0] e, input logic [1:0] p, input logic fetch,
                                    input logic st);
        logic r, w, x, u, a, d;
        {d, a, u, x, w, r} = {e[7], e[6], e[4], e[3], e[2], e[1]};
        if (!a)                         return 1'b1;
        if (p == PRV_U && !u)           return 1'b1;     // U-mode: U pages only
        if (p == PRV_S && u && fetch)   return 1'b1;     // S-mode never runs U pages
        if (p == PRV_S && u && !sum)    return 1'b1;     // ... and touches them only with SUM
        if (fetch)                      return !x;
        if (st)                         return !(w && d);
        return !(r || (x && mxr));
    endfunction

    // ---------------------------------------------------------------- the environment
    logic        d_hit, d_pf, d_done, i_xl, i_hit, i_pf, i_wf, i_af, w_req;
    logic [1:0]  d_flt;
    logic [31:0] d_pa, w_addr;
    logic [19:0] i_pa;

    // a data request holds, with its address and kind, until d_done; never with a flush
    logic        dq_held;
    logic [31:0] dq_va;
    logic        dq_st;
    always @(posedge clk) begin
        dq_held <= rst_n && d_req && !d_done;
        dq_va   <= d_va;
        dq_st   <= d_st;
    end
    always @(*) if (rst_n) begin
        if (dq_held) assume(d_req && d_va == dq_va && d_st == dq_st);
        assume(!(d_req && flush));
    end

    // the bus: acks only an outstanding read, within W_WAIT cycles; the data is the table's
    // for tv's two entries, anything for every other address
    logic [3:0] wwait;
    always @(posedge clk) wwait <= (!rst_n || !w_req || w_ack) ? 4'd0 : wwait + 1'b1;
    always @(*) if (rst_n) begin
        if (w_ack) assume(w_req);
        if (w_req && wwait >= 4'(W_WAIT)) assume(w_ack);
        if (w_ack && w_addr == a1) assume(w_rdata == pte1);
        if (w_ack && w_addr == a0) assume(w_rdata == p0);
    end

    rv32i_mmu #(.ITLB(ITLB), .DTLB(DTLB)) dut (
        .clk(clk), .rst_n(rst_n),
        .priv(priv), .dpriv(dpriv), .satp_mode(satp_mode), .satp_ppn(satp),
        .sum(sum), .mxr(mxr),
        .i_va(i_va), .i_xl(i_xl), .i_hit(i_hit), .i_pf(i_pf), .i_wf(i_wf), .i_af(i_af),
        .i_pa(i_pa), .i_req(i_req), .i_req_va(i_req_va),
        .d_va(d_va), .d_st(d_st), .d_hit(d_hit), .d_pf(d_pf), .d_pa(d_pa),
        .d_req(d_req), .d_done(d_done), .d_flt(d_flt),
        .flush(flush), .i_clr(i_clr),
        .w_req(w_req), .w_addr(w_addr), .w_ack(w_ack), .w_rdata(w_rdata)
    );

    // ---------------------------------------------------------------- the checks
    logic d_on, i_on;
    assign d_on = d_va[31:12] == tv;
    assign i_on = i_va[31:12] == tv;

    always @(*) if (rst_n) begin
        if (d_hit && d_on && dpriv != PRV_M) begin
            d_ok: assert(sf == 2'd0 && d_pa == {sppn, d_va[11:0]} &&
                         d_pf == denied(sl, dpriv, 1'b0, d_st));
        end
        if (i_hit && i_on && priv != PRV_M) begin
            i_ok: assert(sf == 2'd0 && i_pa == sppn && i_pf == denied(sl, priv, 1'b1, 1'b0));
        end
        if (d_done && d_on) begin
            d_walk: assert(d_flt == sf);
        end
        if (i_wf && i_on) begin
            i_walk: assert(sf != 2'd0 && i_af == (sf == 2'd2));
        end
    end

    // progress: a data request starts a walk as soon as the walker is free (it goes before a
    // fetch's), a walk reads at most twice (level 1, then level 0), and its other states last a
    // cycle. With reads acked within W_WAIT cycles, a data walk therefore ends within two
    // walks' time, 2 * (3 + 2 * (W_WAIT + 1)) cycles (a fetch walk may be running when it is
    // asked for). Checked as these steps, which hold at any depth, rather than as a cycle
    // count, which would need a BMC deeper than the solvers manage (about 20 cycles)
    logic [1:0] ws_q;
    logic       idle_dreq_q, lvl_q;
    always @(posedge clk) begin
        ws_q        <= rst_n ? dut.ws : 2'd0;
        idle_dreq_q <= rst_n && dut.ws == 2'd0 && d_req;
        lvl_q       <= dut.lvl;
    end
    always @(*) if (rst_n) begin
        d_first:  assert(!idle_dreq_q || (dut.ws != 2'd0 && dut.is_d));
        w_short:  assert(!((ws_q == 2'd2 || ws_q == 2'd3) && dut.ws == ws_q));
        w_down:   assert(!(ws_q == 2'd2 && dut.ws == 2'd1 && (!lvl_q || dut.lvl)));
    end

    // ---------------------------------------------------------------- invariants
    // What the TLB entries and the walker hold, stated so that the checks above follow at any
    // depth (mmu_prove: k-induction). Everything is about entries and walks that can reach tv,
    // and is suspended for the one cycle a flush is landing (fl_q), when rv32i_mmu empties the
    // TLBs and marks a running walk killed.
    //   entries   a valid entry that matches tv holds the spec's translation and permissions
    //   ifault    a remembered fetch fault for tv is a real one
    //   walker    a live walk (not killed; a data walk is never stale) that can reach tv has
    //             read, or is about to read, the right words of the current table
    function automatic logic [5:0] perms(input logic [31:0] e);
        return {e[1], e[2], e[3], e[4], e[6], e[7]};          // r w x u a d
    endfunction
    logic smega, live, reg1, page;
    assign smega = sf == 2'd0 && (pte1[1] || pte1[3]);
    assign live  = !dut.fl_q && (dut.is_d || !dut.kill);
    assign reg1  = dut.va[31:22] == tv[19:10];                 // the walk's level-1 entry is a1
    assign page  = dut.va[31:12] == tv;
    for (genvar k = 0; k < DTLB; k++) begin : g_dent
        always @(*)
            if (rst_n && !dut.fl_q && dut.dent[k].v && dut.dent[k].vpn[19:10] == tv[19:10] &&
                (dut.dent[k].mega || dut.dent[k].vpn[9:0] == tv[9:0]))
                inv_dent: assert(sf == 2'd0 && dut.dent[k].mega == smega &&
                                 (dut.dent[k].mega ? {dut.dent[k].ppn[19:10], tv[9:0]}
                                                   : dut.dent[k].ppn) == sppn &&
                                 {dut.dent[k].r, dut.dent[k].w, dut.dent[k].x, dut.dent[k].u,
                                  dut.dent[k].a, dut.dent[k].d} == perms(sl));
    end
    for (genvar k = 0; k < ITLB; k++) begin : g_ient
        always @(*)
            if (rst_n && !dut.fl_q && dut.ient[k].v && dut.ient[k].vpn[19:10] == tv[19:10] &&
                (dut.ient[k].mega || dut.ient[k].vpn[9:0] == tv[9:0]))
                inv_ient: assert(sf == 2'd0 && dut.ient[k].mega == smega &&
                                 (dut.ient[k].mega ? {dut.ient[k].ppn[19:10], tv[9:0]}
                                                   : dut.ient[k].ppn) == sppn &&
                                 {dut.ient[k].r, dut.ient[k].w, dut.ient[k].x, dut.ient[k].u,
                                  dut.ient[k].a, dut.ient[k].d} == perms(sl));
    end
    always @(*) if (rst_n && !dut.fl_q && dut.ifault_v && dut.ifault_vpn == tv)
        inv_ifault: assert(sf != 2'd0 && dut.ifault_af == (sf == 2'd2));
    logic pointer1;                     // pte1 is a good pointer to a level-0 table
    assign pointer1 = satp[21:20] == 2'b00 && pte1[0] && !pte1[1] && !pte1[2] && !pte1[3] &&
                      pte1[31:30] == 2'b00;
    always @(*) if (rst_n && live) begin
        if (dut.ws == 2'd1 && dut.lvl)
            inv_rd1: assert(dut.a == {satp[19:0], dut.va[31:22], 2'b00} && satp[21:20] == 2'b00);
        if (dut.ws == 2'd1 && !dut.lvl && page)
            inv_rd0: assert(dut.a == a0 && pointer1);
        if (dut.ws == 2'd2 && dut.lvl && reg1)
            inv_pte1: assert(dut.pte_q == pte1 && satp[21:20] == 2'b00);
        if (dut.ws == 2'd2 && !dut.lvl && page)
            inv_pte0: assert(dut.pte_q == p0 && pointer1);
        if (dut.ws == 2'd3 && dut.is_d && page)
            inv_flt: assert(dut.flt == sf);
    end
    // a data walk is for the request being held, and no flush lands during one
    always @(*) if (rst_n && dut.ws != 2'd0 && dut.is_d)
        inv_dreq: assert(dq_held && dut.va == d_va && !dut.fl_q);

    // the read request holds its address until acked
    logic        wq_v;
    logic [31:0] wq_a;
    always @(posedge clk) begin
        wq_v <= rst_n && w_req && !w_ack;
        wq_a <= w_addr;
    end
    always @(*) if (rst_n && wq_v) w_hold: assert(w_req && w_addr == wq_a);

    // ---------------------------------------------------------------- covers
    // each kind of answer for tv happens (so the checks above aren't vacuous), including a
    // hit after a flush that killed a walk in flight, and a TLB that has filled every entry
    logic flushed_walk;                 // a flush came while the walker was busy
    logic refilled;                     // ... and tv hit again afterwards
    logic [4:0] dfills;
    always @(posedge clk) begin
        if (!rst_n) begin
            flushed_walk <= 1'b0;
            refilled     <= 1'b0;
            dfills       <= '0;
        end else begin
            if (flush && w_req) flushed_walk <= 1'b1;
            if (flushed_walk && d_hit && d_on) refilled <= 1'b1;
            if (d_done && d_flt == 2'd0 && dfills != 5'd31) dfills <= dfills + 1'b1;
        end
    end
    always @(*) if (rst_n) begin
        c_dmega:   cover(d_hit && d_on && pte1[1] && !d_pf);
        c_d4k:     cover(d_hit && d_on && !pte1[1] && !pte1[3] && !d_pf);
        c_dpf:     cover(d_hit && d_on && d_pf && d_st);
        c_ihit:    cover(i_hit && i_on && !i_pf && priv == PRV_U);
        c_walkpf:  cover(d_done && d_on && d_flt == 2'd1);
        c_walkaf:  cover(d_done && d_on && d_flt == 2'd2);
        c_iwf:     cover(i_wf && i_on);
        c_refill:  cover(refilled);
        c_full:    cover(32'(dfills) > DTLB && d_hit && d_on);
    end
endmodule
