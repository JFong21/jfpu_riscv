// The bus lock, from one hart's side (docs/smp.md "Atomics"): rv32i_datapath built as one hart
// of several (COH = 1) with the MMU and the A extension, so its amos and scs take the lock,
// translate (TLB hit, miss and walk, page fault) and retire. lock.sby runs it.
//
// The other harts are the environment: they may hold the lock for a while, so the grant comes
// any time up to G cycles after the request (a flop, like rv32i_coh's lk_v, and gone the cycle
// after the request is), and the rest of the core answers within a few cycles: the walker's
// reads (W), the data cache taking the locked store (lk_wdone), this hart's earlier stores
// draining (wt_idle). Interrupts, snoops, instruction words and every data value are free, so
// the solver picks the program (it can write satp and mstatus.MPRV, then run an amo that walks).
// The debugger may halt at any time and resume whenever it likes, or never.
//
// Checks:
//   lk_live   the lock is never asked for or held more than N cycles in a row. With every
//             answer bounded, a hart that keeps it longer is stuck: this is what the walk bug
//             (an amo back from the walker in L_HOLD waiting for L_REQ, 2026-12) breaks
//   lk_halt   a halted hart neither holds nor asks for the lock (a debugger may keep it halted
//             for ever, and the other harts would wait on the lock for their stores)
//   lk_held   in L_HOLD the lock is granted: going on to the walk and coming back never loses it
//   lk_look   an amo or sc leaves X_LOOK (its reservation and TLB lookup registered) only with
//             the lock granted this cycle and the one before: a write another hart had taken
//             as the lock was given is snooped by then (rv32i_coh)
//   lk_mop    an amo's read or an sc's store decision (X_MOP) happens only with the lock held
//             and seen for two cycles, so nothing another hart writes can come in between
//   lk_store  the locked store goes down the pipe (lk_st) only while the lock is held
//   lk_wait   ... and the lock is kept until the data cache has taken it for memory (lk_wdone)
// Covers: an amo that walks with the lock held and then stores; a trap while the lock is held;
// a debug halt after the lock was used; a run of lk_req 24 cycles long (the longest BMC finds)
//
// Without the M unit, Xjfnn, the branch predictor and the instruction cache (none touch the lock
// FSM), and without bus waits (mem_stall low): BMC depth is the limit, see lock.sby.

module rv32i_lock_formal #(
    parameter int N = 40,   // longest legal run of lk_req, see lock.sby
    parameter int G = 2,    // grant at most G cycles after the request
    parameter int W = 1     // walker read acked at most W cycles after it is asked
)(
    input logic        clk,
    input logic [31:0] imem_rdata,
    input logic [31:0] dmem_rdata,
    input logic [31:0] w_rdata,
    input logic [2:0]  irq_in,
    input logic        gnt_in,      // the environment grants early
    input logic        ack_in,      // ... acks a walker read early
    input logic        wdone_in,    // ... takes the locked store at once
    input logic        idle_in,     // ... this hart's earlier stores are gone
    input logic        snp_in,
    input logic [27:0] snp_line_in,
    input logic        halt_in,
    input logic        resume_in
);
    logic [1:0] rcnt = 0;
    always @(posedge clk) if (rcnt != 2'd3) rcnt <= rcnt + 1'b1;
    logic rst_n;
    assign rst_n = rcnt >= 2'd2;

    logic        lk_req, lk_gnt, lk_st, lk_wdone, wt_idle, w_req, w_ack, halted;
    logic [31:0] w_addr;

    rv32i_datapath #(.M_EXT(1'b0), .NN_EXT(1'b0), .BTB_ENTRIES(0), .DEBUG(1'b1), .MMU(1'b1),
                     .A_EXT(1'b1), .ITLB_ENTRIES(1), .DTLB_ENTRIES(1), .COH(1'b1)) dut (
        .clk(clk), .rst_n(rst_n),
        .imem_addr(), .imem_rdata(imem_rdata),
        .dmem_addr(), .dmem_wdata(), .dmem_re(), .dmem_we(), .dmem_rdata(dmem_rdata),
        .funct3(), .mem_stall(1'b0),
        .irq_soft(irq_in[0]), .irq_timer(irq_in[1]), .irq_ext(irq_in[2]), .mtime(64'd0),
        .dbg_halt_req(halt_in), .dbg_resume_req(resume_in), .dbg_halted(halted), .dbg_resume_ack(),
        .dbg_reg_req(1'b0), .dbg_reg_wr(1'b0), .dbg_reg_addr(16'd0), .dbg_reg_wdata(32'd0),
        .dbg_reg_ack(), .dbg_reg_err(), .dbg_reg_rdata(),
        .if_miss(1'b0), .if_fill_req(), .if_fill_addr(), .if_issue(), .fence_mem(),
        .if_xl(), .if_pa(),
        .w_req(w_req), .w_addr(w_addr), .w_slot(), .w_ack(w_ack), .w_rdata(w_rdata),
        .lk_req(lk_req), .lk_gnt(lk_gnt), .lk_st(lk_st), .lk_wdone(lk_wdone),
        .snp_v(snp_in), .snp_line(snp_line_in), .wt_idle(wt_idle)
    );

    // ---- the environment, every answer bounded
    // the lock: granted 0..G cycles after the request, taken back the cycle after it drops
    logic [3:0] gwait;
    always @(posedge clk) begin
        if (!rst_n || !lk_req) begin
            lk_gnt <= 1'b0;
            gwait  <= '0;
        end else if (!lk_gnt) begin
            if (gnt_in || gwait >= 4'(G)) lk_gnt <= 1'b1;
            gwait <= gwait + 1'b1;
        end
    end
    // the walker's read: acked while asked, within W cycles
    logic [3:0] wwait;
    always @(posedge clk) wwait <= (!rst_n || !w_req || w_ack) ? '0 : wwait + 1'b1;
    assign w_ack = w_req && (ack_in || wwait >= 4'(W));
    // the locked store is taken for memory 1..3 cycles after it goes down the pipe
    logic       wpend;
    logic [1:0] wdwait;
    always @(posedge clk) begin
        if (!rst_n || lk_wdone) begin
            wpend <= 1'b0;
            wdwait <= '0;
        end else if (lk_st) begin
            wpend <= 1'b1;
            wdwait <= '0;
        end else if (wpend) wdwait <= wdwait + 1'b1;
    end
    assign lk_wdone = wpend && (wdone_in || wdwait >= 2'd2);
    // this hart's earlier stores: never more than 2 cycles in a row still on their way
    logic [1:0] busy;
    always @(posedge clk) busy <= (!rst_n || wt_idle) ? '0 : busy + 1'b1;
    assign wt_idle = idle_in || busy >= 2'd2;

    // ---- checks
    logic [7:0] hold;       // cycles lk_req has been high, this one not counted
    always @(posedge clk) hold <= (!rst_n || !lk_req) ? '0 : (hold == 8'hff ? hold : hold + 1'b1);

    logic gheld;            // the lock was granted last cycle too
    always @(posedge clk) gheld <= rst_n && lk_gnt;

    // (numbers: read_slang can't name the datapath's enums from here) lk_s L_REQ 1, L_HOLD 2;
    // xs X_LOOK 1, X_WALK 3, X_MOP 4
    always @(*) if (rst_n) begin
        lk_live:  assert(hold < 8'(N));
        lk_halt:  assert(!(halted && lk_req));
        lk_held:  assert(!(dut.lk_s == 2'd2) || lk_gnt);
        lk_look:  assert(!(dut.x_atom && dut.xs == 3'd1 && !dut.x_hold) || (lk_gnt && gheld));
        lk_mop:   assert(!(dut.x_mop && dut.x_atom) || (dut.lk_s == 2'd2 && lk_gnt && dut.lk_gnt_q));
        lk_store: assert(!lk_st || lk_gnt);
        lk_wait:  assert(!wpend || lk_req);
    end

    // ---- covers
    logic walked, trapped, locked;
    always @(posedge clk) begin
        if (!rst_n) begin
            walked  <= 1'b0;
            trapped <= 1'b0;
            locked  <= 1'b0;
        end else begin
            if (dut.lk_s == 2'd2 && dut.xs == 3'd3) walked <= 1'b1;
            if (dut.lk_s == 2'd2 && dut.trap) trapped <= 1'b1;
            if (lk_gnt) locked <= 1'b1;
        end
    end
    always @(*) if (rst_n) begin
        c_walk_store: cover(walked && lk_st);
        c_trap_held:  cover(trapped && !lk_req);
        c_halt:       cover(locked && halted);
        c_long:       cover(hold == 8'd24);
    end
endmodule
