// data cache (DCACHE_SETS > 0 in rv32i_core, docs/caches.md)
//
// Direct mapped, SETS lines of 16 bytes: one 128-bit word of the memory port, one DDR2 burst on
// the Nexys A7. rv32i_dbus sends it the loads and stores (and the debugger's accesses) to the
// cached region; peripherals, the timer and the data memory never come here.
//
// Timing, the same as every other data access (rv32i_dbus): the request is in MEM, the answer
// in WB. In MEM the line's tag is read (distributed RAM, no clock) and compared, and the data
// word is read from block RAM; both land in flops on the edge the access moves to WB. So in
// WB a hit is known from a flop (hit_q), and wait_o, which holds the whole pipeline
// (mem_stall), comes from flops too. A hit costs nothing; a load hit's data comes out of the
// block RAM in WB, like the data memory's with DMEM_SYNC = 1 (which rv32i_core requires, so the
// hazard unit never forwards it out of WB).
//
// A store hit writes its bytes in WB. A load in MEM in that same cycle reads the block RAM on
// the edge the store writes it, so when both are the same word the store's bytes are kept
// aside (byp) and merged into the load's data in WB.
//
// Write policy, WB:
//   1  write-back, write-allocate: a store hit only marks the line dirty. A miss (load or
//      store) writes the old line back first if it is dirty, then reads the new one; a store's
//      bytes are merged into it as it comes in
//   0  write-through, no write-allocate: every store also goes to memory, through a one-entry
//      write buffer (a store waits only while the buffer is still full). A store miss doesn't
//      fill a line; a load miss waits for the buffer to drain before it reads, so it sees
//      every older store
// A miss holds the pipeline from WB until the line is in. Its four words are written one a
// cycle, the tag and valid bit with the last, and then one more cycle (S_DONE) lets the access
// in MEM look the tag up again before it moves on.
//
// Clean (sync_req, for fence.i and a debugger resuming, from rv32i_core): every dirty line is
// written back, one set a cycle plus five cycles a dirty line; with write-through, it only waits
// for the write buffer. Taken only between accesses: rv32i_core asks while the fence.i sits in
// MEM, and this waits until the access in WB, if any, has finished (S_DONE is finished too: the
// pipeline stays held by the fence.i, so waiting there for it to move would deadlock; found by
// the random tests).
//
// Snooping (SNOOP, rv32i_core HARTS > 1, docs/smp.md): the caches of several harts are kept
// coherent by write-through plus invalidation. rv32i_coh tells every other hart's cache about each
// write it takes for memory (snp_v, snp_line: the line address), one cycle later. If this cache
// holds that line it drops it (a second, snoop-only read of the tag RAM). A line being filled
// while such a write goes by may hold data from before the write, so it is filled, the access
// that missed uses it, but it is not marked valid (fkill). wt_idle says no store of this hart is
// on its way to memory (none waiting in WB, the write buffer empty): fences and atomics wait for
// it. With SNOOP = 0 none of this is built.

module rv32i_dcache import rv32i_pkg::*; #(
    parameter int SETS = 64,            // lines, a power of two, at least 2
    parameter bit WB   = 1'b1,          // 1 write-back + allocate, 0 write-through + no-allocate
    parameter int ABITS = 27,           // address bits that name the memory (rv32i_icache)
    parameter bit SNOOP = 1'b0          // invalidate lines other harts write (needs WB = 0)
)(
    input  logic          clk,
    input  logic          rst_n,

    // the access in MEM (rv32i_dbus has decoded it to the cached region)
    input  logic          m_req,
    input  logic          m_we,
    input  logic [31:0]   m_addr,
    input  logic [31:0]   m_wd,         // already on its lanes
    input  logic [3:0]    m_be,
    input  logic [2:0]    m_f3,
    input  logic          adv,          // the pipeline moves on at this edge (!mem_stall)

    // the access in WB
    output logic [31:0]   rdata,        // a load's data, extended
    output logic          wait_o,       // not finished: hold the pipeline

    input  logic          sync_req,
    output logic          sync_done,

    // snooping (SNOOP): another hart wrote this line; this hart has no store on its way
    input  logic          snp_v,
    input  logic [27:0]   snp_line,
    output logic          wt_idle,

    // memory port
    output logic          c_valid,
    input  logic          c_ready,
    output logic          c_we,
    output logic [27:0]   c_addr,
    output logic [127:0]  c_wdata,
    output logic [15:0]   c_wbe,
    input  logic          r_valid,      // this cache's read data
    input  logic [127:0]  r_data,

    output logic          ev_ref,       // performance counters: an access, a lookup that
    output logic          ev_miss,      // missed, a dirty line written back
    output logic          ev_wb
);
    localparam int IDX  = $clog2(SETS);
    localparam int TAGW = ABITS - 4 - IDX;

    logic [31:0]     data_ram [0:SETS*4-1];
    logic [TAGW-1:0] tag_ram  [0:SETS-1];
    logic [SETS-1:0] valid, dirty;

    typedef enum logic [3:0] {S_IDLE, S_VRD, S_VWR, S_RD, S_RWAIT, S_FILL, S_DONE,
                              S_CSCAN, S_CRD, S_CWR, S_SDONE} st_t;
    st_t st;

    // ---- MEM: look the tag up
    logic [IDX-1:0]  m_idx;
    logic [TAGW-1:0] m_tag;
    logic            hit_m;
    assign m_idx = m_addr[IDX+3:4];
    assign m_tag = m_addr[ABITS-1:IDX+4];
    assign hit_m = valid[m_idx] && tag_ram[m_idx] == m_tag;

    // ---- WB copies of the access
    logic            wb_v, wb_we, hit_q, wb_first;
    logic [31:0]     wb_addr, wb_wd;
    logic [3:0]      wb_be;
    logic [2:0]      wb_f3;
    logic [IDX-1:0]  w_idx;
    logic [TAGW-1:0] w_tag;
    assign w_idx = wb_addr[IDX+3:4];
    assign w_tag = wb_addr[ABITS-1:IDX+4];

    logic st_hit_wr;                    // a store hit writes its bytes this cycle
    assign st_hit_wr = wb_v && wb_we && hit_q;

    // the store-to-load bypass, see the header
    logic        byp_v;
    logic [31:0] byp_d;
    logic [3:0]  byp_be;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wb_v     <= 1'b0;
            wb_first <= 1'b0;
            byp_v    <= 1'b0;
        end else begin
            wb_first <= adv && m_req;
            if (adv) begin
                wb_v  <= m_req;
                byp_v <= m_req && st_hit_wr && wb_addr[31:2] == m_addr[31:2];
            end
        end
    end
    always_ff @(posedge clk) begin
        if (adv) begin
            wb_we   <= m_we;
            wb_addr <= m_addr;
            wb_wd   <= m_wd;
            wb_be   <= m_be;
            wb_f3   <= m_f3;
            hit_q   <= hit_m;
            byp_d   <= wb_wd;
            byp_be  <= wb_be;
        end
    end

    // ---- write buffer (write-through only)
    logic         wbuf_v, pushed_q, push;
    logic [ABITS-5:0] wbuf_a;
    logic [127:0] wbuf_d;
    logic [15:0]  wbuf_be;
    assign push = !WB && wb_v && wb_we && !pushed_q && !wbuf_v;

    // ---- snooping (SNOOP, see the header)
    logic [IDX-1:0]  s_idx;
    logic [TAGW-1:0] s_tag;
    logic            snp_hit, snp_fill, fkill;
    assign s_idx    = snp_line[IDX-1:0];
    assign s_tag    = snp_line[ABITS-5:IDX];
    assign snp_hit  = SNOOP && snp_v && valid[s_idx] && tag_ram[s_idx] == s_tag;
    // the line a fill is fetching was written by another hart while the fill ran
    assign snp_fill = SNOOP && snp_v && snp_line[ABITS-5:0] == wb_addr[ABITS-1:4] &&
                      (st == S_RD || st == S_RWAIT || st == S_FILL);
    generate
        if (SNOOP) begin : g_fkill
            logic fk_q;
            always_ff @(posedge clk or negedge rst_n)
                if (!rst_n)              fk_q <= 1'b0;
                else if (st == S_IDLE)   fk_q <= 1'b0;
                else if (snp_fill)       fk_q <= 1'b1;
            assign fkill = fk_q;
        end else begin : g_no_fkill
            assign fkill = 1'b0;
        end
    endgenerate

    // ---- the fill/clean engine
    logic [2:0]   k;                    // word counter: reads go out at 0..3, land at 1..4
    logic [IDX-1:0] c_idx;              // the set being cleaned
    logic [127:0] lbuf;
    logic         vict;                 // the line in the way is dirty

    logic         need;                 // the WB access has to go to memory before it finishes
    logic         wb_done;              // ... and it has (the pipeline may still be held)
    assign need = wb_v && !hit_q && (WB || !wb_we) && !wb_done;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                          wb_done <= 1'b0;
        else if (adv)                        wb_done <= 1'b0;
        else if (st == S_FILL && k == 3'd3)  wb_done <= 1'b1;

    logic         fsm_rd;
    logic [IDX-1:0] f_idx;              // the set the engine works on
    assign f_idx  = (st == S_CSCAN || st == S_CRD || st == S_CWR) ? c_idx : w_idx;
    // one read of the valid and dirty flops for both: a miss's victim (w_idx) and the clean's
    // scan (c_idx). Each read of SETS flops at a variable index is a SETS:1 mux
    logic         f_dirty;
    assign f_dirty = WB && valid[f_idx] && dirty[f_idx];
    assign vict    = f_dirty;
    assign fsm_rd = (st == S_VRD || st == S_CRD) && k < 3'd4;

    // ---- data RAM: read port (MEM's access, or the engine reading a line out), write port
    logic [IDX+1:0] ra, wa;
    logic           ren, wen;
    logic [3:0]     wbe;
    logic [31:0]    wd, data_q;
    assign ra  = fsm_rd ? {f_idx, k[1:0]} : m_addr[IDX+3:2];
    assign ren = fsm_rd || adv;
    assign wen = (st == S_FILL) || st_hit_wr;
    assign wa  = (st == S_FILL) ? {w_idx, k[1:0]} : wb_addr[IDX+3:2];
    assign wbe = (st == S_FILL) ? 4'hF : wb_be;
    assign wd  = (st == S_FILL) ? lbuf[32*k[1:0] +: 32] : wb_wd;

    always_ff @(posedge clk) begin
        if (ren) data_q <= data_ram[ra];
        for (int i = 0; i < 4; i++)
            if (wen && wbe[i]) data_ram[wa][8*i +: 8] <= wd[8*i +: 8];
        if (st == S_FILL && k == 3'd3) tag_ram[w_idx] <= w_tag;
    end

    // the line read in from memory, with a store's bytes merged in (write-allocate)
    logic [127:0] fill_line;
    always_comb begin
        fill_line = r_data;
        if (WB && wb_we)
            for (int i = 0; i < 4; i++)
                if (wb_be[i]) fill_line[32*wb_addr[3:2] + 8*i +: 8] = wb_wd[8*i +: 8];
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st       <= S_IDLE;
            k        <= '0;
            c_idx    <= '0;
            valid    <= '0;
            dirty    <= '0;
            wbuf_v   <= 1'b0;
            pushed_q <= 1'b0;
        end else begin
            // write-through: the store goes into the buffer once; it leaves when the port takes it
            if (adv)       pushed_q <= 1'b0;
            else if (push) pushed_q <= 1'b1;
            if (push)                                wbuf_v <= 1'b1;
            else if (wbuf_v && c_ready)              wbuf_v <= 1'b0;

            if (WB && st_hit_wr) dirty[w_idx] <= 1'b1;
            // another hart wrote a line held here: drop it (a fill ending this same cycle is
            // decided below, after this, with snp_fill)
            if (SNOOP && snp_hit) valid[s_idx] <= 1'b0;

            case (st)
                S_IDLE: begin
                    k <= '0;
                    if (need)          st <= vict ? S_VRD : S_RD;
                    else if (sync_req) begin
                        c_idx <= '0;
                        st    <= WB ? S_CSCAN : S_SDONE;
                    end
                end
                // a dirty line out of the way: read its four words, then write it back
                S_VRD: begin
                    k <= k + 3'd1;
                    if (k == 3'd4) st <= S_VWR;
                end
                S_VWR: if (c_ready) st <= S_RD;
                S_RD:  if (c_ready && !wbuf_v) st <= S_RWAIT;
                S_RWAIT: if (r_valid) begin
                    k    <= '0;
                    st   <= S_FILL;
                end
                S_FILL: begin
                    k <= k + 3'd1;
                    if (k == 3'd3) begin
                        valid[w_idx] <= !(SNOOP && (fkill || snp_fill));
                        dirty[w_idx] <= WB && wb_we;
                        st <= S_DONE;
                    end
                end
                // a fence.i right behind a miss holds the pipeline, so don't wait for it to
                // move: the access is done (wb_done), and rv32i_dbus already holds a load's data
                S_DONE: if (adv) st <= S_IDLE;
                        else if (sync_req) begin
                            c_idx <= '0;
                            st    <= WB ? S_CSCAN : S_SDONE;
                        end
                // clean: walk the sets, writing back every dirty line
                S_CSCAN: begin
                    k <= '0;
                    if (f_dirty) st <= S_CRD;
                    else if (c_idx == IDX'(SETS - 1)) st <= S_SDONE;
                    else c_idx <= c_idx + 1'b1;
                end
                S_CRD: begin
                    k <= k + 3'd1;
                    if (k == 3'd4) st <= S_CWR;
                end
                S_CWR: if (c_ready) begin
                    dirty[f_idx] <= 1'b0;
                    st <= S_CSCAN;
                end
                S_SDONE: if (!wbuf_v) st <= S_IDLE;
                default: st <= S_IDLE;
            endcase
        end
    end

    // the line buffer: a line read out of the data RAM (victim, clean), or in from memory
    always_ff @(posedge clk) begin
        if ((st == S_VRD || st == S_CRD) && k != '0) lbuf[32*2'(k - 3'd1) +: 32] <= data_q;
        if (st == S_RWAIT && r_valid) lbuf <= fill_line;
    end

    always_ff @(posedge clk) begin
        if (push) begin
            wbuf_a  <= wb_addr[ABITS-1:4];
            wbuf_d  <= {4{wb_wd}};
            wbuf_be <= 16'(wb_be) << (4 * wb_addr[3:2]);
        end
    end

    assign sync_done = st == S_SDONE && !wbuf_v;
    assign wt_idle   = !wbuf_v && !(wb_v && wb_we && !pushed_q);

    // ---- memory port: the write buffer first, then the engine
    always_comb begin
        c_valid = 1'b0;
        c_we    = 1'b0;
        c_addr  = 28'(wb_addr[ABITS-1:4]);
        c_wdata = lbuf;
        c_wbe   = 16'hFFFF;
        if (wbuf_v) begin
            c_valid = 1'b1;
            c_we    = 1'b1;
            c_addr  = 28'(wbuf_a);
            c_wdata = wbuf_d;
            c_wbe   = wbuf_be;
        end else if (st == S_VWR) begin
            c_valid = 1'b1;
            c_we    = 1'b1;
            c_addr  = 28'({tag_ram[f_idx], f_idx});
        end else if (st == S_CWR) begin
            c_valid = 1'b1;
            c_we    = 1'b1;
            c_addr  = 28'({tag_ram[f_idx], f_idx});
        end else if (st == S_RD) begin
            c_valid = 1'b1;
        end
    end

    // ---- WB: done yet, and the data
    assign wait_o = (need && st != S_DONE) || (!WB && wb_v && wb_we && !pushed_q && wbuf_v);

    logic [31:0] word;
    always_comb begin
        word = data_q;
        if (st == S_DONE) word = lbuf[32*wb_addr[3:2] +: 32];
        else if (byp_v)
            for (int i = 0; i < 4; i++)
                if (byp_be[i]) word[8*i +: 8] = byp_d[8*i +: 8];
    end
    assign rdata = load_extend(wb_f3, wb_addr[1:0], word);

    assign ev_ref  = adv && m_req;
    assign ev_miss = wb_first && !hit_q;
    assign ev_wb   = (st == S_VWR || st == S_CWR) && c_ready && !wbuf_v;

endmodule
