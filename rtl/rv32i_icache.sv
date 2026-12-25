// instruction cache (ICACHE_SETS > 0 in rv32i_core, docs/caches.md)
//
// Direct mapped, SETS lines of 16 bytes (four instructions), which is one 128-bit word of the
// memory port: one DDR2 burst on the Nexys A7. Only fetches from the cached region (rv32i_core
// CACHE_BASE/CACHE_MASK) come here; everything else is fetched from the instruction memory.
//
// Lookup, the same timing as the block-RAM instruction memory (IMEM_SYNC = 1): the fetch
// address goes in every cycle, and on the edge where IF/ID takes the pc, this registers the
// instruction (rdata) together with the line's tag and valid bit. hit is worked out from
// those flops in ID, a compare deep, and it only reaches flops: rv32i_datapath turns a missed
// instruction into a bubble and fetches it again (see "instruction cache" there). So nothing
// that steers the PC or the pipeline enables waits on the tag compare.
//
// Miss: ID asks for the line (fill_req, fill_addr), and the line comes in over the memory port
// (one read, at most one in flight, answered in order). Its four words are written in four
// cycles, and the line is marked valid on the last one. The set's old line is marked invalid
// when the fill starts, before its first word is overwritten, so until the end every lookup of
// that set misses and a half-written line is never used (found by the random tests: an
// interrupt sent the fetch to the old line of the set being filled). Asking for a line while a fill runs does nothing: the
// fetch keeps retrying until it hits. For one cycle after a fill the request is ignored, since
// the lookup in ID then still comes from before the line was valid.
//
// Invalidate (fence.i, and a debugger resuming): inv_req clears every valid bit at once (they
// are flops), but only between fills, so a line read before the invalidate can't be written
// after it. inv_done answers in the cycle it happens.
//
// Only the low ABITS address bits take part (the memory's size: 27 for the Nexys A7's 128 MB), so
// two addresses the memory sees as the same word are the same line here too.
//
// Tags and data are only ever written by a fill, so a line is either the memory's contents at
// the time of its fill or invalid. Stores never come here: code that changes code (a loader,
// GDB's software breakpoints) needs fence.i, which rv32i_core turns into a data cache clean
// followed by this invalidate.
//
// Snooping (SNOOP, rv32i_core HARTS > 1, docs/smp.md): a write another hart sends to memory
// (snp_v, snp_line from rv32i_coh) drops the line here too if it is held, so code one hart writes
// (exec, a loader) is never fetched stale by another; the writing hart itself still needs fence.i.
// A fill running while such a write goes by is finished but not marked valid (fkill): its data
// may be from before the write.

module rv32i_icache #(
    parameter int SETS  = 64,           // lines, a power of two, at least 2
    parameter int ABITS = 27,           // address bits that name the memory: the tag is the rest
    parameter bit SNOOP = 1'b0          // drop lines other harts write
)(
    input  logic          clk,
    input  logic          rst_n,

    // lookup: addr in IF, the rest in ID
    input  logic [31:0]   addr,
    // MMU (rv32i_core): the instruction in ID was fetched translated; its tag is checked
    // against this physical address instead (virtually indexed, physically tagged: SETS lines
    // of 16 bytes have to fit in a 4 KiB page, so the index bits are the same either way)
    input  logic          ptag_en,
    input  logic [31:0]   ptag,
    output logic [31:0]   rdata,
    output logic          hit,

    // fill request from ID (the missed instruction's pc)
    input  logic          fill_req,
    input  logic [31:0]   fill_addr,
    output logic          busy,         // a fill is running

    input  logic          inv_req,
    output logic          inv_done,

    input  logic          snp_v,        // SNOOP: another hart wrote this line
    input  logic [27:0]   snp_line,

    // memory port: 128-bit line reads (rv32i_core arbitrates it with the data cache)
    output logic          m_valid,
    input  logic          m_ready,
    output logic [27:0]   m_addr,       // line address, byte address >> 4 (bits ABITS-5:0)
    input  logic          m_rvalid,     // this cache's read data
    input  logic [127:0]  m_rdata,

    output logic          ev_miss       // a fill starts (performance counter)
);
    localparam int IDX  = $clog2(SETS);
    localparam int TAGW = ABITS - 4 - IDX;

    logic [31:0]     data_ram [0:SETS*4-1];
    logic [TAGW-1:0] tag_ram  [0:SETS-1];
    logic [SETS-1:0] valid;

    // ---- lookup
    logic [IDX-1:0]  r_idx;
    logic [TAGW-1:0] r_tag, tag_q, atag_q;
    logic            valid_q;
    assign r_idx = addr[IDX+3:4];
    assign r_tag = addr[ABITS-1:IDX+4];

    always_ff @(posedge clk) begin
        rdata  <= data_ram[addr[IDX+3:2]];
        tag_q  <= tag_ram[r_idx];
        atag_q <= r_tag;
    end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) valid_q <= 1'b0;
        else        valid_q <= valid[r_idx];

    assign hit = valid_q && tag_q == (ptag_en ? ptag[ABITS-1:IDX+4] : atag_q);

    // ---- fill
    typedef enum logic [2:0] {S_IDLE, S_REQ, S_WAIT, S_FILL, S_COOL} st_t;
    st_t            st;
    logic [ABITS-5:0] f_line;

    // ---- snooping (SNOOP, see the header)
    logic [IDX-1:0]  s_idx;
    logic            snp_hit, snp_fill, fkill;
    assign s_idx    = snp_line[IDX-1:0];
    assign snp_hit  = SNOOP && snp_v && valid[s_idx] && tag_ram[s_idx] == snp_line[ABITS-5:IDX];
    assign snp_fill = SNOOP && snp_v && snp_line[ABITS-5:0] == f_line &&
                      (st == S_REQ || st == S_WAIT || st == S_FILL);
    generate
        if (SNOOP) begin : g_fkill
            logic fk_q;
            always_ff @(posedge clk or negedge rst_n)
                if (!rst_n)                          fk_q <= 1'b0;
                else if (st == S_IDLE || st == S_COOL) fk_q <= 1'b0;
                else if (snp_fill)                   fk_q <= 1'b1;
            assign fkill = fk_q;
        end else begin : g_no_fkill
            assign fkill = 1'b0;
        end
    endgenerate
    logic [127:0]   lbuf;
    logic [1:0]     k;
    logic           wr_en;
    logic [IDX+1:0] wr_a;
    logic [31:0]    wr_d;

    assign busy     = st != S_IDLE && st != S_COOL;
    assign inv_done = inv_req && (st == S_IDLE || st == S_COOL);
    assign m_valid  = st == S_REQ;
    assign m_addr   = 28'(f_line);
    assign ev_miss  = st == S_IDLE && fill_req && !inv_req;

    assign wr_en = st == S_FILL;
    assign wr_a  = {f_line[IDX-1:0], k};
    assign wr_d  = lbuf[32*k +: 32];

    always_ff @(posedge clk) begin
        if (wr_en) data_ram[wr_a] <= wr_d;
        if (wr_en && k == 2'd3) tag_ram[f_line[IDX-1:0]] <= f_line[ABITS-5:IDX];
        if (st == S_WAIT && m_rvalid) lbuf <= m_rdata;
        if (st == S_IDLE) f_line <= fill_addr[ABITS-1:4];
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st    <= S_IDLE;
            k     <= 2'd0;
            valid <= '0;
        end else begin
            // a line another hart wrote goes (the cases below come after, and win: an
            // invalidate clears it anyway, and a fill of this very line checks snp_fill)
            if (SNOOP && snp_hit) valid[s_idx] <= 1'b0;
            case (st)
                S_IDLE, S_COOL: begin
                    st <= S_IDLE;
                    if (inv_req)                       valid <= '0;
                    else if (st == S_IDLE && fill_req) begin
                        // the old line in this set goes invalid before any word of it is
                        // overwritten, so a lookup of it during the fill misses too
                        valid[fill_addr[IDX+3:4]] <= 1'b0;
                        st <= S_REQ;
                    end
                end
                S_REQ:  if (m_ready)  st <= S_WAIT;
                S_WAIT: if (m_rvalid) begin st <= S_FILL; k <= 2'd0; end
                S_FILL: begin
                    k <= k + 2'd1;
                    if (k == 2'd3) begin
                        valid[f_line[IDX-1:0]] <= !(SNOOP && (fkill || snp_fill));
                        st <= S_COOL;
                    end
                end
                default: st <= S_IDLE;
            endcase
        end
    end

endmodule
