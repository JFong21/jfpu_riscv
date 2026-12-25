// coherent memory interconnect for several harts (rv32i_core HARTS > 1, docs/smp.md)
//
// Each hart's cache port (rv32i_core m_*: 128-bit line reads, byte-masked line writes, at most
// one read in flight per hart, reads answered in order) comes in here, and one port of the same
// kind goes on to memory (ddr_arb in the SoC). The read data bus is not routed: memory's read
// data goes to every hart, and c_rvalid tells the one it belongs to.
//
// Coherence is write-through plus invalidation. Every hart's data cache sends each store to
// memory (DC_WB = 0), so memory always has every write this port has taken, and caches only
// ever hold copies of memory. When this port takes a write from one hart, it tells every other
// hart, one cycle later (snp_valid, snp_line), and their caches drop the line if they have it
// (rv32i_dcache, rv32i_icache SNOOP), as does an lr reservation on it. A write is "done" for the
// whole system when it is taken here: memory serves reads in the order this port sends them,
// and in the cycle after it is taken no other hart can still hit on an old copy, unless it read
// that copy before. That makes this port the one place all writes are put in order.
//
// Atomics: the bus lock. A hart doing an amo or sc asks for it (lk_req) and keeps asking until
// its store has been taken here. While a hart holds it (lk_gnt), no other hart's write is taken:
// reads still go. So between the lock holder's check of its reservation (or its amo read) and
// its store, nothing can change the memory it works on. rv32i_core waits until it has held the
// lock two cycles before it checks: a write taken in the cycle the lock was given out is snooped
// a cycle later. Lock and port both go round-robin, so no hart waits forever.
//
// Arbitration: one command a cycle, round-robin among the harts that have one that may go (a
// write while another hart holds the lock may not). Read answers come back in the order the
// reads were sent, so a small FIFO of hart numbers says whose each one is.

module rv32i_coh #(
    parameter int HARTS = 2
)(
    input  logic                      clk,
    input  logic                      rst_n,

    // the harts' cache ports (rv32i_core m_*)
    input  logic [HARTS-1:0]          c_valid,
    output logic [HARTS-1:0]          c_ready,
    input  logic [HARTS-1:0]          c_we,
    input  logic [HARTS-1:0][27:0]    c_addr,
    input  logic [HARTS-1:0][127:0]   c_wdata,
    input  logic [HARTS-1:0][15:0]    c_wbe,
    output logic [HARTS-1:0]          c_rvalid,     // memory's read data is for this hart

    // the bus lock
    input  logic [HARTS-1:0]          lk_req,
    output logic [HARTS-1:0]          lk_gnt,

    // snooping: another hart's write was taken last cycle, to this line
    output logic [HARTS-1:0]          snp_valid,
    output logic [HARTS-1:0][27:0]    snp_line,

    // to memory
    output logic                      m_valid,
    input  logic                      m_ready,
    output logic                      m_we,
    output logic [27:0]               m_addr,
    output logic [127:0]              m_wdata,
    output logic [15:0]               m_wbe,
    input  logic                      m_rvalid
);
    localparam int HW = HARTS > 1 ? $clog2(HARTS) : 1;

    initial if (HARTS < 2) $fatal(1, "rv32i_coh: HARTS must be at least 2");

    // ---- the bus lock
    logic          lk_v;
    logic [HW-1:0] lk_own, lk_rr;

    // ---- read answers: whose, in order
    logic [HW-1:0] rq [HARTS];
    logic [HW:0]   rq_n;
    logic [HW-1:0] rq_rd, rq_wr;
    logic          rq_full;
    assign rq_full = rq_n == (HW+1)'(HARTS);

    // ---- arbitration
    logic [HARTS-1:0] elig;
    logic [HW-1:0]    rr, pick;
    logic             take;

    always_comb begin
        for (int h = 0; h < HARTS; h++)
            elig[h] = c_valid[h] && (c_we[h] ? (!lk_v || lk_own == HW'(h)) : !rq_full);
        // round-robin: the first one after the last hart served
        pick = rr;
        for (int i = HARTS; i >= 1; i--) begin
            int h;
            h = (int'(rr) + i) % HARTS;
            if (elig[h]) pick = HW'(h);
        end
    end

    assign m_valid = |elig;
    assign m_we    = c_we[pick];
    assign m_addr  = c_addr[pick];
    assign m_wdata = c_wdata[pick];
    assign m_wbe   = c_wbe[pick];
    assign take    = m_valid && m_ready;
    always_comb
        for (int h = 0; h < HARTS; h++)
            c_ready[h] = elig[h] && pick == HW'(h) && m_ready;

    always_comb
        for (int h = 0; h < HARTS; h++)
            c_rvalid[h] = m_rvalid && rq_n != '0 && rq[rq_rd] == HW'(h);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rr        <= '0;
            rq_n      <= '0;
            rq_rd     <= '0;
            rq_wr     <= '0;
            snp_valid <= '0;
        end else begin
            if (take) rr <= pick;
            for (int h = 0; h < HARTS; h++)
                snp_valid[h] <= take && m_we && pick != HW'(h);
            if (take && !m_we) rq_wr <= rq_wr == HW'(HARTS - 1) ? '0 : rq_wr + 1'b1;
            if (m_rvalid && rq_n != '0) rq_rd <= rq_rd == HW'(HARTS - 1) ? '0 : rq_rd + 1'b1;
            rq_n <= rq_n + (HW+1)'(take && !m_we) - (HW+1)'(m_rvalid && rq_n != '0);
        end
    end
    always_ff @(posedge clk) begin
        if (take && !m_we) rq[rq_wr] <= pick;
        for (int h = 0; h < HARTS; h++)
            if (take && m_we) snp_line[h] <= m_addr;
    end

    // the lock: given to a hart that asks when it is free (round-robin), taken back as soon as
    // its holder stops asking. Not while another hart has a write waiting: a hart spinning on a
    // lock word with amoswap asks again a few cycles after each release, and would otherwise
    // keep out the store of the hart that holds the software lock, the one that would free it
    logic [HARTS-1:0] lk_ok, wr_wait;
    always_comb begin
        for (int h = 0; h < HARTS; h++) wr_wait[h] = c_valid[h] && c_we[h];
        for (int h = 0; h < HARTS; h++) lk_ok[h] = lk_req[h] && (wr_wait & ~(HARTS'(1) << h)) == '0;
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lk_v   <= 1'b0;
            lk_own <= '0;
            lk_rr  <= '0;
        end else if (lk_v) begin
            if (!lk_req[lk_own]) lk_v <= 1'b0;
        end else if (|lk_ok) begin
            lk_v <= 1'b1;
            for (int i = HARTS; i >= 1; i--) begin
                int h;
                h = (int'(lk_rr) + i) % HARTS;
                if (lk_ok[h]) begin
                    lk_own <= HW'(h);
                    lk_rr  <= HW'(h);
                end
            end
        end
    end
    always_comb
        for (int h = 0; h < HARTS; h++)
            lk_gnt[h] = lk_v && lk_own == HW'(h);

endmodule
