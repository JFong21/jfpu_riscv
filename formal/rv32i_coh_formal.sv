// Formal check of cache coherence for several harts (HARTS > 1, docs/smp.md): two write-through
// data caches (rv32i_dcache, SNOOP = 1) behind rv32i_coh, and a memory behind that.
//
// The idea, as for the MMU proof: pick one word of memory, any word (ta, a free constant), and
// follow only it. The memory model keeps that word's value (mem_a), updated when rv32i_coh takes
// a write for it: that is the moment a write becomes the system's. Every other word of memory is
// anything at all, so a cache that mixes up lines or words is caught. Then:
//
//   coh_c0, coh_c1   a cache that holds ta's line (valid, tag matches) holds ta's value as the
//                    system knows it: mem_a, or this hart's own newer store to ta that hasn't
//                    reached memory yet (in WB, already written into the cache, or in the write
//                    buffer). The one allowed exception is the cycle after another hart's write
//                    to that line was taken: the snoop is on its way (snp_valid, snp_line), and
//                    the line is gone at the end of that cycle. A load that hits always gets
//                    what the cache holds, so this is what each load returns.
//   fill_c0, fill_c1 a load that misses gets ta's value as memory had it when its read was taken
//                    (the read's place in the order of everything memory took)
//   lock             while a hart holds the bus lock, no other hart's write is taken
//   route            read data only ever goes to a hart whose cache is waiting for it
//   snoop            each write taken is snooped by the other hart, the next cycle, with its line
//
// The environment follows rv32i_core (assumptions):
//   - word loads and stores (lw, sw) to the cached memory, any word, any data, at any time.
//     Byte stores and the other access sizes are checked in simulation (fw/smptest.c "bytes")
//   - the pipeline only moves on (adv) when the cache doesn't hold it (wait_o), and while it
//     doesn't move the access in MEM stays as it is (rv32i_dbus)
//   - memory takes a command whenever it likes (m_ready free), answers reads in order after
//     any number of cycles (two at most outstanding: one per hart)
// The bus lock requests are free here (any hart may ask and let go at any time): which writes
// may go is all the caches see of it.
//
// Tasks: see coh.sby.

module rv32i_coh_formal import rv32i_pkg::*; #(
    parameter int SETS  = 2,
    parameter int ABITS = 7             // 128 bytes of memory: 8 lines, 2 sets per cache
)(
    input logic          clk,
    // the two harts' MEM-stage accesses (word index), and when their pipelines may move
    input logic [1:0]    f_req,
    input logic [1:0]    f_we,
    input logic [1:0][ABITS-3:0] f_widx,
    input logic [1:0][31:0] f_wd,
    input logic [1:0]    f_adv,
    input logic [1:0]    lk_req,
    // memory
    input logic          m_ready,
    input logic          m_rvalid,
    input logic [127:0]  m_rfree        // read data for every word but ta
);
    localparam int IDX  = $clog2(SETS);
    // rv32i_dcache's states, by number (hierarchical enum names don't elaborate here)
    localparam logic [3:0] ST_RWAIT = 4'd4, ST_FILL = 4'd5, ST_DONE = 4'd6;

    // reset for the first two cycles, then never again
    logic [1:0] rcnt = 0;
    always @(posedge clk) if (rcnt != 2'd3) rcnt <= rcnt + 1'b1;
    logic rst_n;
    assign rst_n = rcnt >= 2'd2;

    // ---------------------------------------------------------------- the tracked word
    logic [ABITS-3:0] ta;               // word index: a free constant (a self-reloading flop)
    always @(posedge clk) ta <= ta;
    logic [ABITS-5:0] tl;               // its line
    logic [1:0]       tw;               // its word in the line
    assign tl = ta[ABITS-3:2];
    assign tw = ta[1:0];

    // ---------------------------------------------------------------- the caches
    logic [1:0]          adv, wait_o;
    logic [1:0][31:0]    addr;
    logic [1:0]          c_valid, c_ready, c_we, c_rvalid, lk_gnt, snp_valid;
    logic [1:0][27:0]    c_addr, snp_line;
    logic [1:0][127:0]   c_wdata;
    logic [1:0][15:0]    c_wbe;
    logic [1:0][31:0]    rdata;
    logic [127:0]        r_data;
    logic                m_valid, m_we;
    logic [27:0]         m_addr;
    logic [127:0]        m_wdata;
    logic [15:0]         m_wbe;

    for (genvar h = 0; h < 2; h++) begin : g_c
        assign addr[h] = 32'({f_widx[h], 2'b00});
        assign adv[h]  = f_adv[h] && !wait_o[h];
    end

    rv32i_dcache #(.SETS(SETS), .WB(1'b0), .ABITS(ABITS), .SNOOP(1'b1)) u_c0 (
        .clk (clk), .rst_n (rst_n),
        .m_req (f_req[0]), .m_we (f_we[0]), .m_addr (addr[0]), .m_wd (f_wd[0]), .m_be (4'hF),
        .m_f3 (3'b010), .adv (adv[0]), .rdata (rdata[0]), .wait_o (wait_o[0]),
        .sync_req (1'b0), .sync_done (),
        .snp_v (snp_valid[0]), .snp_line (snp_line[0]), .wt_idle (),
        .c_valid (c_valid[0]), .c_ready (c_ready[0]), .c_we (c_we[0]), .c_addr (c_addr[0]),
        .c_wdata (c_wdata[0]), .c_wbe (c_wbe[0]), .r_valid (c_rvalid[0]), .r_data (r_data),
        .ev_ref (), .ev_miss (), .ev_wb ()
    );
    rv32i_dcache #(.SETS(SETS), .WB(1'b0), .ABITS(ABITS), .SNOOP(1'b1)) u_c1 (
        .clk (clk), .rst_n (rst_n),
        .m_req (f_req[1]), .m_we (f_we[1]), .m_addr (addr[1]), .m_wd (f_wd[1]), .m_be (4'hF),
        .m_f3 (3'b010), .adv (adv[1]), .rdata (rdata[1]), .wait_o (wait_o[1]),
        .sync_req (1'b0), .sync_done (),
        .snp_v (snp_valid[1]), .snp_line (snp_line[1]), .wt_idle (),
        .c_valid (c_valid[1]), .c_ready (c_ready[1]), .c_we (c_we[1]), .c_addr (c_addr[1]),
        .c_wdata (c_wdata[1]), .c_wbe (c_wbe[1]), .r_valid (c_rvalid[1]), .r_data (r_data),
        .ev_ref (), .ev_miss (), .ev_wb ()
    );

    rv32i_coh #(.HARTS(2)) u_coh (
        .clk (clk), .rst_n (rst_n),
        .c_valid (c_valid), .c_ready (c_ready), .c_we (c_we), .c_addr (c_addr),
        .c_wdata (c_wdata), .c_wbe (c_wbe), .c_rvalid (c_rvalid),
        .lk_req (lk_req), .lk_gnt (lk_gnt), .snp_valid (snp_valid), .snp_line (snp_line),
        .m_valid (m_valid), .m_ready (m_ready), .m_we (m_we), .m_addr (m_addr),
        .m_wdata (m_wdata), .m_wbe (m_wbe), .m_rvalid (m_rvalid)
    );

    // ---------------------------------------------------------------- memory
    // mem_a: the tracked word. Reads: a queue of up to two answers, each remembering whether it
    // is ta's line and ta's value when the read was taken
    logic [31:0] mem_a;
    logic        take, take_wr_a, take_rd;
    assign take      = m_valid && m_ready;
    assign take_wr_a = take && m_we && m_addr[ABITS-5:0] == tl;
    assign take_rd   = take && !m_we;

    function automatic logic [31:0] merge(input logic [31:0] old, input logic [31:0] d,
                                          input logic [3:0] be);
        for (int i = 0; i < 4; i++) if (be[i]) old[8*i +: 8] = d[8*i +: 8];
        return old;
    endfunction

    logic [1:0]  q_n;
    logic        q_a [2];
    logic [31:0] q_d [2];
    always @(posedge clk) begin
        if (!rst_n) begin
            q_n <= '0;
        end else begin
            if (take_wr_a) mem_a <= merge(mem_a, m_wdata[32*tw +: 32], m_wbe[4*tw +: 4]);
            // pop the head on an answer, push at the tail on a read taken
            if (m_rvalid) begin
                q_a[0] <= q_a[1];
                q_d[0] <= q_d[1];
            end
            if (take_rd) begin
                if (m_rvalid ? q_n == 2'd2 : q_n == 2'd1) begin
                    q_a[1] <= m_addr[ABITS-5:0] == tl;
                    q_d[1] <= mem_a;
                end else begin
                    q_a[0] <= m_addr[ABITS-5:0] == tl;
                    q_d[0] <= mem_a;
                end
            end
            q_n <= q_n + 2'(take_rd) - 2'(m_rvalid);
        end
    end
    always_comb begin
        r_data = m_rfree;
        if (q_a[0]) r_data[32*tw +: 32] = q_d[0];
    end

    // ---------------------------------------------------------------- environment
    // the MEM access stays put while its pipeline doesn't move (the first cycle after reset
    // excepted: anything may be there)
    logic [1:0]          adv_q, req_q, we_q;
    logic [1:0][ABITS-3:0] widx_q;
    logic [1:0][31:0]    wd_q;
    logic                rst_q;
    always @(posedge clk) begin
        rst_q  <= rst_n;
        adv_q  <= adv;
        req_q  <= f_req;
        we_q   <= f_we;
        widx_q <= f_widx;
        wd_q   <= f_wd;
    end
    always @(*) begin
        for (int h = 0; h < 2; h++)
            if (rst_n && rst_q && !adv_q[h])
                assume(f_req[h] == req_q[h] && f_we[h] == we_q[h] && f_widx[h] == widx_q[h] &&
                       f_wd[h] == wd_q[h]);
        if (!rst_n) assume(!f_req[0] && !f_req[1] && !m_rvalid);
        assume(!m_rvalid || q_n != 2'd0);
        assume(q_n <= 2'd2);
    end

    // ---------------------------------------------------------------- what each hart expects
    // A store to ta in WB that has written the cache (hit) and not yet gone to the write buffer
    // (sw), else one in the write buffer (bf), else memory. wbw: the WB store has written
    // the cache at least once (the first write lands at the end of its first cycle in WB)
    `define EXPECT(C, H) \
        logic wbw_``H, own_wb_``H, own_bf_``H; \
        logic [31:0] exp_``H; \
        always @(posedge clk) \
            if (!rst_n || adv[H]) wbw_``H <= 1'b0; \
            else if (C.st_hit_wr && C.wb_addr[ABITS-1:2] == ta) wbw_``H <= 1'b1; \
        assign own_wb_``H = C.wb_v && C.wb_we && C.wb_addr[ABITS-1:2] == ta && C.hit_q && \
                            !C.pushed_q && wbw_``H; \
        assign own_bf_``H = C.wbuf_v && C.wbuf_a == tl && C.wbuf_be[4*tw +: 4] != 4'h0; \
        assign exp_``H = own_wb_``H ? C.wb_wd : \
                         own_bf_``H ? merge(mem_a, C.wbuf_d[32*tw +: 32], C.wbuf_be[4*tw +: 4]) : \
                         mem_a;

    `EXPECT(u_c0, 0)
    `EXPECT(u_c1, 1)

    // does cache C hold ta's line, outside the allowed windows (a snoop on its way for it, a
    // fill overwriting that set)
    `define HOLDS(C, H) \
        (C.valid[tl[IDX-1:0]] && C.tag_ram[tl[IDX-1:0]] == tl[ABITS-5:IDX] && \
         !(snp_valid[H] && snp_line[H][ABITS-5:0] == tl) && \
         !(C.st == ST_FILL && C.w_idx == tl[IDX-1:0]))

    // ---------------------------------------------------------------- checks
    // the value each hart's fill read for ta: remembered as its read answer comes in
    logic [31:0] rd_0, rd_1;
    always @(posedge clk) begin
        if (c_rvalid[0]) rd_0 <= q_d[0];
        if (c_rvalid[1]) rd_1 <= q_d[0];
    end

    always @(*) begin
        if (rst_n) begin
            coh_c0: assert(!`HOLDS(u_c0, 0) || u_c0.data_ram[{tl[IDX-1:0], tw}] == exp_0);
            coh_c1: assert(!`HOLDS(u_c1, 1) || u_c1.data_ram[{tl[IDX-1:0], tw}] == exp_1);
            lock:   assert(!(take && m_we && u_coh.lk_v && u_coh.pick != u_coh.lk_own));
            route:  assert((!c_rvalid[0] || u_c0.st == ST_RWAIT) &&
                           (!c_rvalid[1] || u_c1.st == ST_RWAIT));
        end
    end

    // snoop: each write taken reaches the other hart next cycle, with its line
    logic       wr_q;
    logic       pick_q;
    logic [27:0] wl_q;
    always @(posedge clk) begin
        wr_q   <= rst_n && take && m_we;
        pick_q <= u_coh.pick[0];
        wl_q   <= m_addr;
    end
    always @(*) if (rst_n && rst_q) begin
        snoop: assert(snp_valid[0] == (wr_q && pick_q == 1'b1) &&
                      snp_valid[1] == (wr_q && pick_q == 1'b0) &&
                      (!snp_valid[0] || snp_line[0] == wl_q) &&
                      (!snp_valid[1] || snp_line[1] == wl_q));
    end

    // fill: a load of ta that missed returns, once its line is in (S_DONE), what memory held
    // when its read was taken
    always @(*) if (rst_n) begin
        fill_c0: assert(!(u_c0.st == ST_DONE && u_c0.wb_v && !u_c0.wb_we &&
                          u_c0.wb_addr[ABITS-1:2] == ta) || rdata[0] == rd_0);
        fill_c1: assert(!(u_c1.st == ST_DONE && u_c1.wb_v && !u_c1.wb_we &&
                          u_c1.wb_addr[ABITS-1:2] == ta) || rdata[1] == rd_1);
    end

    // ---------------------------------------------------------------- invariants
    // What the induction needs to rule out states reset never reaches. Each is a fact about
    // the design, checked like the rest:
    //   q_*     the memory model's queue and rv32i_coh's FIFO of whose answer is next agree,
    //           and a hart's cache waits for an answer (S_RWAIT) exactly while one of its reads
    //           is in them; that entry is for ta's line exactly when the cache's miss is
    //   st_*    a write-through cache is only ever idle or filling for a load in WB, with its
    //           write buffer empty once the read has gone; wb_done is S_DONE
    //   rw_*    a read of ta's line not overtaken by a write (no fkill, no snoop on its way)
    //           is answered with ta's current value; a fill of it holds that value in lbuf,
    //           and in the data RAM once its word is written; lbuf also holds what the fill
    //           read (rd_h, what the load returns)
    //   wbw_*   the ghost "the WB store has written the cache" only with a store hit to ta in WB
    logic [1:0] q_has, q_pos;           // hart h has an answer coming; where in the queue
    always_comb
        for (int h = 0; h < 2; h++) begin
            q_has[h] = (u_coh.rq_n >= 2'd1 && u_coh.rq[u_coh.rq_rd] == h[0]) ||
                       (u_coh.rq_n == 2'd2 && u_coh.rq[!u_coh.rq_rd] == h[0]);
            q_pos[h] = !(u_coh.rq_n >= 2'd1 && u_coh.rq[u_coh.rq_rd] == h[0]);
        end

    `define INV(C, H) \
        st_``H: assert((C.st == 4'd0 || C.st == 4'd3 || C.st == ST_RWAIT || C.st == ST_FILL || \
                        C.st == ST_DONE) && \
                       (C.st == 4'd0 || (C.wb_v && !C.wb_we && !C.hit_q)) && \
                       (!(C.st == ST_RWAIT || C.st == ST_FILL || C.st == ST_DONE) || !C.wbuf_v) && \
                       (C.wb_done == (C.st == ST_DONE)) && \
                       (C.st != ST_FILL || C.k <= 3'd3) && \
                       (!C.wb_v || (C.wb_be == 4'hF && C.wb_f3 == 3'b010 && \
                                    C.wb_addr[1:0] == 2'b00 && C.wb_addr[31:ABITS] == '0)) && \
                       (!C.wbuf_v || C.wbuf_be == 16'h000F || C.wbuf_be == 16'h00F0 || \
                        C.wbuf_be == 16'h0F00 || C.wbuf_be == 16'hF000)); \
        q_``H:  assert((C.st == ST_RWAIT) == q_has[H] && \
                       (!q_has[H] || q_a[q_pos[H]] == (C.wb_addr[ABITS-1:4] == tl))); \
        rw_``H: assert(!(C.wb_addr[ABITS-1:4] == tl && !C.fkill && \
                         !(snp_valid[H] && snp_line[H][ABITS-5:0] == tl)) || \
                       ((C.st != ST_RWAIT || q_d[q_pos[H]] == mem_a) && \
                        (C.st != ST_FILL || C.lbuf[32*tw +: 32] == mem_a) && \
                        (C.st != ST_FILL || C.k <= 3'(tw) || \
                         C.data_ram[{tl[IDX-1:0], tw}] == mem_a))); \
        fl_``H: assert(!((C.st == ST_FILL || C.st == ST_DONE) && C.wb_addr[ABITS-1:4] == tl) || \
                       C.lbuf[32*tw +: 32] == rd_``H); \
        mi_``H: assert(!(C.wb_v && !C.hit_q && C.st != ST_DONE) || \
                       !(C.valid[C.w_idx] && C.tag_ram[C.w_idx] == C.w_tag)); \
        g_``H: assert(!wbw_``H || (C.wb_v && C.wb_we && C.hit_q && C.wb_addr[ABITS-1:2] == ta));

    always @(*) if (rst_n && rst_q) begin
        `INV(u_c0, 0)
        `INV(u_c1, 1)
        q_n_eq: assert(u_coh.rq_n == q_n && q_n <= 2'd2 &&
                       u_coh.rq_wr == (u_coh.rq_rd ^ q_n[0]) &&
                       (q_n != 2'd2 || u_coh.rq[0] != u_coh.rq[1]));
    end

    // ---------------------------------------------------------------- reachability
    always @(posedge clk) if (rst_n) begin
        // another hart's write to ta's line takes away a line cache 0 holds
        cover_inval: cover(snp_valid[0] && snp_line[0][ABITS-5:0] == tl &&
                           u_c0.valid[tl[IDX-1:0]] && u_c0.tag_ram[tl[IDX-1:0]] == tl[ABITS-5:IDX]);
        // a fill of ta's line that a write went by (not kept)
        cover_kill:  cover(u_c0.st == ST_FILL && u_c0.wb_addr[ABITS-1:4] == tl && u_c0.fkill);
        // both caches hold ta's line, after both harts wrote ta
        cover_both:  cover(`HOLDS(u_c0, 0) && `HOLDS(u_c1, 1) && mem_a != 32'd0);
        // a write held back by the other hart's lock
        cover_lock:  cover(c_valid[1] && c_we[1] && !c_ready[1] && u_coh.lk_v && u_coh.lk_own == 1'b0);
    end
endmodule
