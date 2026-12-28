// out-of-order rv32i(m) datapath: two instructions a cycle are fetched, renamed and retired, and
// in between they run in whatever order their operands are ready. rv32i_core builds it instead
// of rv32i_datapath with OOO = 1 (docs/out_of_order.md has the walk-through; this header is the
// reference for the RTL).
//
// Pipeline (each line a clock stage):
//   F    pc and pc + 4 go to the instruction RAM's two ports and the branch predictor (as
//        rv32i_dual: the words go into a fetch queue, QDEPTH entries)
//   D    two slots from the queue's head are decoded into the rename register r_q. A jal the
//        predictor missed, a wrong prediction, or a jalr's predicted return (the return stack)
//        redirects fetch from r_q in the next cycle (decode redirect, dr_q)
//   R    rename and dispatch: up to two instructions get reorder-buffer entries (their tags),
//        read their operands (register file, or the producing entry's result, or a wake-up
//        on the way) and go into the issue queue (ALU, branch, M) or the load/store queue
//   S    select: the issue queue picks up to one instruction for each of ALU0 (also branches
//        and jalr), ALU1 and the M unit, among those whose operands are ready
//   X    execute. ALU results are ready at the end of X
//   C    the result bus (CDB, cdb_*): one lane per unit (0 ALU0, 1 ALU1, 2 loads, 3 M unit).
//        It writes the reorder buffer and the operand fields of waiting instructions
//   commit  up to two finished instructions leave the reorder buffer's head in order and write
//        the architectural register file (arf). Traps and interrupts are taken here
//
// Renaming (tags are reorder-buffer indices). The result of an instruction lives in its
// reorder-buffer entry until it commits, then in the arf. The rename table (rat) says for each
// architectural register whether an instruction in flight will write it (busy) and which (tag).
// Commit clears the entry if it still names the committing instruction.
//
// Wake-up. A unit announces a result two cycles before it is on the CDB (wk_*): ALU0/1 when they
// select (X then C), the load unit when a RAM load goes to memory (or an IO load comes back,
// delayed so the rule holds), the M unit when its result is ready (delayed one cycle). A waiting
// operand that sees its tag becomes ready (rdy) and remembers the lane (ln) and how far away its
// value is (dd: 1 = on the CDB next cycle, 0 = now). So an instruction can be selected the cycle
// after its producer and take the value straight off the CDB as it executes (byp), and two
// dependent ALU instructions go back to back, as on the in-order core.
//
// Branches. A branch or jalr takes a checkpoint of the rename table as it dispatches (NCK of
// them; dispatch waits for a free one). ALU0 resolves it. If the prediction was wrong, in the
// next cycle (mp_q, from flops) fetch is redirected, everything younger is killed (an entry is
// younger if it is further from the reorder buffer's head), and the rename table comes back
// from the checkpoint. Entries of the checkpoint that name an instruction that has committed
// since are cleared then (in flight = no further from the head than the branch).
//
// Memory. Loads and stores go into the load/store queue (lsq) in program order. Its address
// unit (one a cycle) adds base + offset as soon as the base (and for a store, the data) is
// there. A store is finished then; it writes memory only after it commits, in order, from the
// queue's head (drain). A load goes to memory once every older store's address is known and
// none of them is to the same word (then it waits for that store to drain), and no older store
// goes to IO. One access a cycle: a drain first, then the oldest ready load.
// IO (the window at IO_BASE, including the timer) has side effects: an IO load waits until it
// is the oldest instruction (the reorder buffer's head) with no older store left, and an IO
// access goes alone on the bus (nothing else in flight). So the bus stall (mem_stall) only
// ever holds an IO access, and the RAM accesses have a fixed timing: request (M), data (W).
//
// Traps stay precise. An exception is recorded in the instruction's entry and taken when it
// reaches the head (mepc = its pc). An interrupt is taken on the head instruction instead of
// committing it, except while that is an IO load already sent. A trap, an mret, and a CSR
// instruction that writes kill everything uncommitted in the next cycle (fl_q) and refetch.
// CSR instructions, mret and the Xjfnn instructions run at the head (serial), reading their
// operands from the arf (everything older has committed).
//
// Not supported (rv32i_core stops with an error): IMEM_SYNC = 0, DEBUG, the caches, MMU, A_EXT,
// F_EXT, V_EXT, HARTS > 1.

module rv32i_ooo import rv32i_pkg::*; #(
    parameter IMEM_SYNC = 1,
    parameter DMEM_SYNC = 1,
    parameter bit M_EXT = 1'b1,
    parameter bit NN_EXT = 1'b1,
    parameter int BTB_ENTRIES = 32,
    parameter int HART_ID = 0,
    parameter int QDEPTH = 8,        // fetch queue entries (a power of two, 4 or more)
    parameter int ROB_N  = 16,       // reorder buffer entries (a power of two, 4 or more)
    parameter int IQ_N   = 8,        // issue queue entries (2 or more)
    parameter int LQ_N   = 8,        // load/store queue entries (a power of two, 2 or more)
    parameter int NCK    = 4,        // rename-table checkpoints: branches in flight (1 or more)
    parameter int RAS_N  = 4,        // return-address stack entries (0 = none)
    parameter logic [31:0] IO_BASE    = 32'h1000_0000,
    parameter logic [31:0] IO_MASK    = 32'hF000_0000,
    // IO addresses that read like memory (no side effect on a read, e.g. an accelerator's
    // buffers): IOMEM_LO <= addr < IOMEM_HI, compared on bits 31:24. Loads there need not wait
    // to be the oldest instruction. Empty (LO = HI) by default
    parameter logic [31:0] IOMEM_LO   = 32'h0,
    parameter logic [31:0] IOMEM_HI   = 32'h0,
    parameter bit          TIMER_EN   = 1'b1,
    parameter logic [31:0] TIMER_BASE = 32'h1F00_0000
)(
    input  logic         clk,
    input  logic         rst_n,

    output logic [31:0]  imem_addr,         // slot 0's fetch
    input  logic [31:0]  imem_rdata,
    output logic [31:0]  imem_addr2,        // slot 1's fetch
    input  logic [31:0]  imem_rdata2,

    output logic [31:0]  dmem_addr,
    output logic [31:0]  dmem_wdata,
    output logic         dmem_re,
    output logic         dmem_we,
    input  logic [31:0]  dmem_rdata,        // the W-stage load's data
    output logic [2:0]   dmem_dec,          // dmem_addr's slave {timer, IO, 0}, from a flop
    output logic [2:0]   funct3,
    input  logic         mem_stall,

    input  logic         irq_soft,
    input  logic         irq_timer,
    input  logic         irq_ext,
    input  logic [63:0]  mtime
);

    localparam logic [31:0] NOP = 32'h0000_0013;
    localparam int RB = $clog2(ROB_N);
    localparam int IB = $clog2(IQ_N);
    localparam int LB = $clog2(LQ_N);
    localparam int CB = NCK > 1 ? $clog2(NCK) : 1;

    if (!IMEM_SYNC) begin : g_imem_bad
        $fatal(1, "rv32i_ooo: needs IMEM_SYNC = 1 (two words a cycle from a block RAM)");
    end
    if (QDEPTH < 4 || (QDEPTH & (QDEPTH - 1)) != 0) begin : g_qdepth_bad
        $fatal(1, "rv32i_ooo: QDEPTH must be a power of two, 4 or more");
    end
    if (ROB_N < 4 || (ROB_N & (ROB_N - 1)) != 0) begin : g_rob_bad
        $fatal(1, "rv32i_ooo: ROB_N must be a power of two, 4 or more");
    end
    if (LQ_N < 2 || (LQ_N & (LQ_N - 1)) != 0) begin : g_lq_bad
        $fatal(1, "rv32i_ooo: LQ_N must be a power of two, 2 or more");
    end
    if (IQ_N < 2 || NCK < 1) begin : g_iq_bad
        $fatal(1, "rv32i_ooo: IQ_N must be 2 or more and NCK 1 or more");
    end

    typedef logic [RB-1:0] tag_t;

    // instruction classes (where it goes at dispatch)
    localparam logic [2:0] C_ALU = 3'd0;   // issue queue, ALU0 or ALU1
    localparam logic [2:0] C_BR  = 3'd1;   // issue queue, ALU0 only: branch, jalr (checkpoint)
    localparam logic [2:0] C_MDU = 3'd2;   // issue queue, M unit
    localparam logic [2:0] C_LD  = 3'd3;   // load/store queue
    localparam logic [2:0] C_ST  = 3'd4;
    localparam logic [2:0] C_SER = 3'd5;   // runs at the head: CSR, mret, Xjfnn
    localparam logic [2:0] C_NOP = 3'd6;   // finished at dispatch: fence, wfi, or an exception

    // an operand in a station (issue queue or load/store queue)
    typedef struct packed {
        logic        rdy;       // its value is here (have) or on its way: may be selected
        logic        have;      // val holds it
        logic        dd;        // rdy && !have: 1 = its CDB is next cycle, 0 = this cycle
        logic [1:0]  ln;        // ... on this CDB lane
        tag_t        tag;       // the producer
        logic [31:0] val;
    } src_t;

    // ------------------------------------------------------------------ flushes
    // fl_q: a trap, an mret, or a CSR write committed last cycle: kill everything uncommitted and
    // fetch from fl_tgt. mp_q: ALU0 found a mispredicted branch last cycle: kill everything
    // younger than mp_tag, fetch from mp_tgt. Both from flops
    logic        fl_q, mp_q;
    logic [31:0] fl_tgt, mp_tgt;
    tag_t        mp_tag;
    logic [CB-1:0] mp_ck;
    tag_t        head, tail;
    logic [RB:0] cnt;

    function automatic tag_t pos(input tag_t t);
        return t - head;
    endfunction
    // killed this cycle (entries of the reorder buffer and everything carrying their tag)
    function automatic logic kmp(input tag_t t);
        return mp_q && (pos(t) > pos(mp_tag));
    endfunction
    function automatic logic kill(input tag_t t);
        return fl_q || kmp(t);
    endfunction

    // ------------------------------------------------------------------ wake-up and result bus
    logic        wk_v [4];          // this cycle: lane k's result is on the CDB in two cycles
    tag_t        wk_tag [4];
    logic        wk1_v [4];         // last cycle's (CDB next cycle)
    tag_t        wk1_tag [4];
    logic        cdb_v [4];         // the CDB, from flops
    tag_t        cdb_tag [4];
    logic [31:0] cdb_val [4];
    logic        cdb_exc [4];       // lane 0 only: a branch or jalr to a misaligned target
    logic [31:0] cdb_tval [4];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int k = 0; k < 4; k++) wk1_v[k] <= 1'b0;
        end else begin
            for (int k = 0; k < 4; k++) wk1_v[k] <= wk_v[k] && !kill(wk_tag[k]);
        end
    end
    always_ff @(posedge clk) for (int k = 0; k < 4; k++) wk1_tag[k] <= wk_tag[k];

    // a serial instruction's result (CSR read, nn.acc, nn.rq) never goes on the CDB: it is
    // written to waiting operands straight from commit, a cycle later (sw_*). By then the
    // rename table names the arf for anything that dispatches
    logic        sw_v;
    tag_t        sw_tag;
    logic [31:0] sw_val;

    // one step of a waiting operand: woken, then its value taken off the CDB
    function automatic src_t src_step(input src_t s, input logic wv [4], input tag_t wt [4],
                                      input logic [31:0] cv [4]);
        src_t r = s;
        if (!s.rdy && sw_v && sw_tag == s.tag) begin
            r.rdy  = 1'b1;
            r.have = 1'b1;
            r.val  = sw_val;
        end else if (!s.rdy) begin
            for (int k = 0; k < 4; k++)
                if (wv[k] && wt[k] == s.tag) begin
                    r.rdy = 1'b1;
                    r.dd  = 1'b1;
                    r.ln  = 2'(k);
                end
        end else if (!s.have) begin
            if (s.dd) r.dd = 1'b0;
            else begin
                r.have = 1'b1;
                r.val  = cv[s.ln];
            end
        end
        return r;
    endfunction

    // the value of an operand this cycle, if it has one (have, or on the CDB now)
    function automatic logic [31:0] src_now(input src_t s, input logic [31:0] cv [4]);
        return s.have ? s.val : cv[s.ln];
    endfunction
    function automatic logic src_avail(input src_t s);
        return s.have || (s.rdy && !s.dd);
    endfunction

    // ------------------------------------------------------------------ IF (as rv32i_dual)
    logic [31:0] pc, pc4, pc8;
    logic        la_hit, la_taken, lb_hit, lb_taken;
    logic [1:0]  la_ctr, lb_ctr;
    logic [18:0] la_off, lb_off;
    logic [31:0] la_target, lb_target;
    logic        bpu_en, bpu_drop;
    logic [31:0] bpu_pc;
    logic [18:0] bpu_off;
    logic [1:0]  bpu_ctr;

    assign pc4 = pc + 32'd4;
    assign pc8 = pc + 32'd8;

    generate
        if (BTB_ENTRIES > 0) begin : g_btb
            rv32i_btb #(.ENTRIES(BTB_ENTRIES), .PORTS(2)) u_btb (
                .clk      (clk      ), .rst_n    (rst_n    ),
                .pc       (pc       ), .hit      (la_hit   ), .taken    (la_taken ),
                .ctr      (la_ctr   ), .off      (la_off   ), .target   (la_target),
                .pc2      (pc4      ), .hit2     (lb_hit   ), .taken2   (lb_taken ),
                .ctr2     (lb_ctr   ), .off2     (lb_off   ), .target2  (lb_target),
                .upd_en   (bpu_en   ), .upd_drop (bpu_drop ), .upd_pc   (bpu_pc   ),
                .upd_off  (bpu_off  ), .upd_ctr  (bpu_ctr  )
            );
        end else begin : g_no_btb
            assign {la_hit, la_taken, la_ctr, la_off, la_target} = '0;
            assign {lb_hit, lb_taken, lb_ctr, lb_off, lb_target} = '0;
        end
    endgenerate

    localparam int QN = QDEPTH;
    localparam int QB = $clog2(QN);
    typedef struct packed {
        logic [31:0] pc, instr;
        logic        bp_hit, bp_taken;
        logic [1:0]  bp_ctr;
        logic [18:0] bp_off;
    } fe_t;
    fe_t           q [QN];
    logic [QB-1:0] qh;
    logic [QB:0]   qc;
    logic          f_v;
    fe_t           fa, fb;
    logic [31:0]   f_pc;
    logic          fa_hit, fa_taken, fb_hit, fb_taken;
    logic [1:0]    fa_ctr, fb_ctr;
    logic [18:0]   fa_off, fb_off;
    logic [QB:0]   arr_n, avail, av_q, arr_nx;
    logic          fetch_en, red, dr_q;
    logic [31:0]   red_tgt, dr_tgt;
    logic [1:0]    n_pop;
    logic          r_acc;           // the rename register takes a new pair this cycle

    // redirects, all from flops: commit (trap, mret, CSR write), a mispredicted branch, decode
    assign red     = fl_q || mp_q || dr_q;
    assign red_tgt = fl_q ? fl_tgt : mp_q ? mp_tgt : dr_tgt;

    assign arr_n    = !f_v ? '0 : fa_taken ? (QB+1)'(1) : (QB+1)'(2);
    assign avail    = av_q;
    assign fetch_en = av_q <= (QB+1)'(QN - 2);
    assign arr_nx   = !(fetch_en && !red) ? '0 : la_taken ? (QB+1)'(1) : (QB+1)'(2);

    logic [31:0] pc_next;
    always_comb begin
        if (red)            pc_next = red_tgt;
        else if (!fetch_en) pc_next = pc;
        else                pc_next = la_taken ? la_target : lb_taken ? lb_target : pc8;
    end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) pc <= 32'd0;
        else        pc <= pc_next;

    assign imem_addr  = pc;
    assign imem_addr2 = pc4;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) f_v <= 1'b0;
        else        f_v <= fetch_en && !red;
    end
    always_ff @(posedge clk) begin
        f_pc <= pc;
        {fa_hit, fa_taken, fa_ctr, fa_off} <= {la_hit, la_taken, la_ctr, la_off};
        {fb_hit, fb_taken, fb_ctr, fb_off} <= {lb_hit, lb_taken, lb_ctr, lb_off};
    end
    assign fa = '{pc: f_pc,         instr: imem_rdata,  bp_hit: fa_hit, bp_taken: fa_taken,
                  bp_ctr: fa_ctr, bp_off: fa_off};
    assign fb = '{pc: f_pc + 32'd4, instr: imem_rdata2, bp_hit: fb_hit, bp_taken: fb_taken,
                  bp_ctr: fb_ctr, bp_off: fb_off};

    fe_t  sl [2];
    logic sl_v [2];
    logic s0_q, s1_q, s1_fa;
    logic [QN-1:0] hs0, hs1;
    fe_t  qr0, qr1;
    always_comb begin
        qr0 = '0;
        qr1 = '0;
        for (int i = 0; i < QN; i++) begin
            qr0 = qr0 | (q[i] & {$bits(fe_t){hs0[i]}});
            qr1 = qr1 | (q[i] & {$bits(fe_t){hs1[i]}});
        end
        sl[0]   = s0_q ? qr0 : fa;
        sl[1]   = s1_q ? qr1 : s1_fa ? fa : fb;
        sl_v[0] = avail >= (QB+1)'(1);
        sl_v[1] = avail >= (QB+1)'(2);
    end

    // the rename register takes whatever the head has, up to two (a decode redirect in slot 0
    // makes slot 1 wrong-path: it is popped and dropped)
    assign n_pop = (red || !r_acc) ? 2'd0 : sl_v[1] ? 2'd2 : sl_v[0] ? 2'd1 : 2'd0;
    logic [QB:0] av_next, av_k0, av_k1, av_k2, av_m1, av_m2;
    assign av_m1   = avail - (QB+1)'(1);
    assign av_m2   = avail - (QB+1)'(2);
    assign av_next = n_pop == 2'd0 ? avail : n_pop == 2'd1 ? av_m1 : av_m2;
    assign av_k0 = avail + arr_nx;
    assign av_k1 = av_m1 + arr_nx;
    assign av_k2 = av_m2 + arr_nx;
    logic [QB-1:0] qt, qt1;
    assign qt  = qh + qc[QB-1:0];
    assign qt1 = qt + 1'b1;
    always_ff @(posedge clk) begin
        if (arr_n != '0)            q[qt]  <= fa;
        if (arr_n == (QB+1)'(2))    q[qt1] <= fb;
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            qh <= '0;
            qc <= '0;
            av_q <= '0;
            hs0 <= QN'(1);
            hs1 <= QN'(2);
            {s0_q, s1_q, s1_fa} <= 3'b000;
        end else if (red) begin
            qc <= '0;
            av_q <= '0;
            {s0_q, s1_q, s1_fa} <= 3'b000;
        end else begin
            qh <= qh + n_pop;
            qc <= av_next;
            av_q <= n_pop == 2'd0 ? av_k0 : n_pop == 2'd1 ? av_k1 : av_k2;
            hs0 <= n_pop == 2'd0 ? hs0 : n_pop == 2'd1 ? {hs0[QN-2:0], hs0[QN-1]} : {hs0[QN-3:0], hs0[QN-1:QN-2]};
            hs1 <= n_pop == 2'd0 ? hs1 : n_pop == 2'd1 ? {hs1[QN-2:0], hs1[QN-1]} : {hs1[QN-3:0], hs1[QN-1:QN-2]};
            s0_q  <= n_pop == 2'd0 ? avail != '0         : n_pop == 2'd1 ? av_m1 != '0         : av_m2 != '0;
            s1_q  <= n_pop == 2'd0 ? avail >= (QB+1)'(2) : n_pop == 2'd1 ? av_m1 >= (QB+1)'(2) : av_m2 >= (QB+1)'(2);
            s1_fa <= n_pop == 2'd0 ? avail == (QB+1)'(1) : n_pop == 2'd1 ? av_m1 == (QB+1)'(1) : av_m2 == (QB+1)'(1);
        end
    end

    // ------------------------------------------------------------------ D: decode into r_q
    typedef struct packed {
        logic        v;
        logic [31:0] pc, instr, imm, pnext, tval;
        logic [4:0]  rd, rs1, rs2;
        logic        ur1, ur2, wr;
        logic [2:0]  cls;
        logic [3:0]  ALUOp;
        logic        ALUSrcA, ALUSrcB;
        logic [1:0]  WBSel;
        logic [2:0]  f3;
        logic        Branch, Jump, JumpSrc;
        logic        ptk;                // a branch predicted taken
        logic        exc;
        logic [3:0]  cause;
        logic        bp_hit, bp_ok;
        logic [1:0]  bp_ctr;
        logic        jupd;               // a jal the predictor doesn't have: put it in
        logic [1:0]  sk;                 // serial kind: 0 CSR, 1 mret, 2 Xjfnn
        logic        rpush, rpop;        // return stack: a call, a return
    } r_t;

    r_t   d [2];
    logic dred [2];
    logic [31:0] dtgt [2];
    logic [1:0]  priv;
    logic [2:0]  cnt_en;

    // the return stack (RAS_N entries): a call (jal/jalr with rd = x1 or x5) pushes pc + 4, a
    // return (jalr x0, 0(x1 or x5)) is predicted to go to its top, at decode. It is only a
    // guess: ALU0 checks every jalr's target. A redirect puts the pointer back where it was
    // when the redirecting instruction decoded (kept with its checkpoint / in the entry)
    logic [31:0] ras [RAS_N > 0 ? RAS_N : 1];
    logic [$clog2(RAS_N > 1 ? RAS_N : 2)-1:0] ras_sp;   // next free entry
    logic [31:0] ras_top;
    assign ras_top = RAS_N > 0 ? ras[ras_sp - 1'b1] : 32'd0;

    for (genvar k = 0; k < 2; k++) begin : g_dec
        logic [31:0] ins;
        logic [3:0]  ALUOp;
        logic [2:0]  imm_fmt;
        logic [1:0]  WBSel;
        logic        ALUSrcA, ALUSrcB, RegWrite, MemRead, MemWrite, Branch, Jump, JumpSrc;
        logic        uses_rs1, uses_rs2, Mdu, Nn, Csr, Mret, Ecall, Ebreak, Illegal;
        logic        Sret_u, Sfence_u, CsrFl_u, Amo_u, Fpu_u, FpWr_u, FpLd_u, FpSt_u, FpAny_u, FpDyn_u;
        logic [4:0]  FpOp_u;
        logic [31:0] imm;
        assign ins = sl[k].instr;      // (not gated by sl_v: that is queue arithmetic, and
                                        // everything decode makes is used only when valid)
        rv32i_control_unit #(.M_EXT(M_EXT), .NN_EXT(NN_EXT), .FENCEI(1'b0), .MMU(1'b0),
                             .A_EXT(1'b0), .F_EXT(1'b0)) u_ctrl (
            .opcode   (ins[6:0]), .funct3 (ins[14:12]), .funct7 (ins[31:25]),
            .instr    (ins), .priv (priv), .tvm (1'b0), .tw (1'b0), .tsr (1'b0),
            .cnt_en   (cnt_en),
            .Sret     (Sret_u), .Sfence (Sfence_u), .CsrFl (CsrFl_u), .Amo (Amo_u),
            .ALUOp    (ALUOp), .ALUSrcA (ALUSrcA), .ALUSrcB (ALUSrcB), .imm_fmt (imm_fmt),
            .RegWrite (RegWrite), .MemRead (MemRead), .MemWrite (MemWrite), .WBSel (WBSel),
            .Branch   (Branch), .Jump (Jump), .JumpSrc (JumpSrc),
            .uses_rs1 (uses_rs1), .uses_rs2 (uses_rs2),
            .Mdu      (Mdu), .Nn (Nn), .Csr (Csr), .Mret (Mret),
            .Ecall    (Ecall), .Ebreak (Ebreak),
            .Fpu      (Fpu_u), .FpOp (FpOp_u), .FpWr (FpWr_u), .FpLd (FpLd_u), .FpSt (FpSt_u),
            .FpAny    (FpAny_u), .FpDyn (FpDyn_u),
            .Vec      (), .VecMem (), .VecAny (),
            .Illegal  (Illegal)
        );
        rv32i_imm_gen u_imm (.instr (ins), .imm_format (imm_fmt), .imm_out (imm));

        logic        isb, isj, isjr, bp_ok, jmis, call, ret, mexc;
        logic [20:1] bimm, jimm;
        logic [31:0] p4, jt;
        assign isb  = Branch;
        assign isj  = Jump && !JumpSrc;
        assign isjr = Jump && JumpSrc;
        assign bimm = {{9{ins[31]}}, ins[7], ins[30:25], ins[11:8]};
        assign jimm = {ins[31], ins[19:12], ins[20], ins[30:21]};
        assign bp_ok = (ins[6:0] == OP_BRANCH && ins[14:13] != 2'b01 && bimm[20:2] == sl[k].bp_off && !bimm[1]) ||
                       (ins[6:0] == OP_JAL && jimm[20:2] == sl[k].bp_off && !jimm[1]);
        assign p4   = sl[k].pc + 32'd4;
        assign jt   = sl[k].pc + {{11{jimm[20]}}, jimm, 1'b0};
        assign jmis = isj && jimm[1];
        // calls and returns (the spec's hints: rd / rs1 = x1 or x5)
        assign call = Jump && (ins[11:7] == 5'd1 || ins[11:7] == 5'd5);
        assign ret  = isjr && ins[11:7] == 5'd0 && (ins[19:15] == 5'd1 || ins[19:15] == 5'd5) &&
                      ins[31:20] == 12'd0;
        assign mexc = Illegal || Ecall || Ebreak || jmis;

        // what fetch went on with after this word, and what it should have: a redirect when
        // they differ
        always_comb begin
            dred[k] = 1'b0;
            dtgt[k] = p4;
            if (mexc) begin
                dred[k] = 1'b0;                      // traps at commit, which refetches
            end else if (isj) begin
                dred[k] = !(sl[k].bp_taken && bp_ok);
                dtgt[k] = jt;
            end else if (isjr) begin
                // a return goes where the stack says, anything else to pc + 4 (ALU0 checks)
                dred[k] = (RAS_N > 0 && ret) || sl[k].bp_taken;
                dtgt[k] = (RAS_N > 0 && ret) ? ras_top : p4;
            end else if (isb) begin
                dred[k] = sl[k].bp_taken && !bp_ok;
            end else begin
                dred[k] = sl[k].bp_taken;
            end
        end

        always_comb begin
            d[k]         = '0;
            d[k].v       = sl_v[k];
            d[k].pc      = sl[k].pc;
            d[k].instr   = ins;
            d[k].imm     = imm;
            d[k].rd      = ins[11:7];
            d[k].rs1     = ins[19:15];
            d[k].rs2     = ins[24:20];
            d[k].ur1     = uses_rs1 && ins[19:15] != 5'd0;
            d[k].ur2     = uses_rs2 && ins[24:20] != 5'd0;
            d[k].wr      = RegWrite && ins[11:7] != 5'd0 && !mexc;
            d[k].ALUOp   = ALUOp;
            d[k].ALUSrcA = ALUSrcA;
            d[k].ALUSrcB = ALUSrcB;
            d[k].WBSel   = WBSel;
            d[k].f3      = ins[14:12];
            d[k].Branch  = Branch;
            d[k].Jump    = Jump;
            d[k].JumpSrc = JumpSrc;
            d[k].ptk     = isb && sl[k].bp_taken && bp_ok;
            d[k].pnext   = isjr ? dtgt[k] : p4;
            d[k].bp_hit  = sl[k].bp_hit;
            d[k].bp_ok   = bp_ok;
            d[k].bp_ctr  = sl[k].bp_ctr;
            d[k].jupd    = isj && !jmis && !(sl[k].bp_hit && bp_ok);
            d[k].sk      = Mret ? 2'd1 : Nn ? 2'd2 : 2'd0;
            d[k].rpush   = RAS_N > 0 && call;
            d[k].rpop    = RAS_N > 0 && ret;
            d[k].exc     = mexc;
            d[k].cause   = Illegal ? EXC_ILLEGAL : Ebreak ? EXC_EBREAK : Ecall ? EXC_ECALL : EXC_IMISALIGN;
            d[k].tval    = Illegal ? (ins[1:0] == 2'b11 ? ins : {16'd0, ins[15:0]}) :
                           Ebreak  ? sl[k].pc : Ecall ? 32'd0 : jt;
            if (mexc || ins[6:0] == OP_FENCE || (ins[6:0] == OP_SYSTEM && !Csr && !Mret))
                d[k].cls = C_NOP;
            else if (Csr || Mret || Nn) d[k].cls = C_SER;
            else if (MemRead)           d[k].cls = C_LD;
            else if (MemWrite)          d[k].cls = C_ST;
            else if (Mdu)               d[k].cls = C_MDU;
            else if (Branch || isjr)    d[k].cls = C_BR;
            else                        d[k].cls = C_ALU;
        end
    end

    // ------------------------------------------------------------------ R: rename and dispatch
    r_t   r_q [2];
    logic dsp0, dsp1;               // slot 0 / both dispatch this cycle
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r_q[0].v <= 1'b0;
            r_q[1].v <= 1'b0;
            dr_q     <= 1'b0;
        end else begin
            dr_q <= 1'b0;
            if (fl_q || mp_q) begin
                r_q[0].v <= 1'b0;
                r_q[1].v <= 1'b0;
            end else if (r_acc) begin
                if (!red && sl_v[0]) begin
                    r_q[0]   <= d[0];
                    r_q[1]   <= d[1];
                    r_q[1].v <= sl_v[1] && !dred[0];
                    dr_q     <= dred[0] || (sl_v[1] && dred[1]);
                end else begin
                    r_q[0].v <= 1'b0;
                    r_q[1].v <= 1'b0;
                end
            end else if (dsp0) begin
                // slot 1 waits alone: it moves up
                r_q[0]   <= r_q[1];
                r_q[1].v <= 1'b0;
            end
        end
    end
    always_ff @(posedge clk) if (r_acc && !red && sl_v[0]) dr_tgt <= dred[0] ? dtgt[0] : dtgt[1];

    // return stack, kept at decode (speculative; a redirect restores the pointer). Decode's
    // pushes and pops are registered and done a cycle later, which keeps decode (and its
    // redirect) off the stack's write enables; a return right behind its call would miss
    // the push, but a call redirects fetch, so the two never decode a cycle apart
    logic [$clog2(RAS_N > 1 ? RAS_N : 2)-1:0] ras_sp_fix;     // where a redirect puts it
    logic [$clog2(RAS_N > 1 ? RAS_N : 2)-1:0] ras_spn;        // ras_sp with the pending ops
    generate
        if (RAS_N > 0) begin : g_ras
            logic do0, do1;
            logic pp0, pu0, pp1, pu1;           // pending: pop / push from slot 0, slot 1
            logic [31:0] pa0, pa1;              // what the pushes write
            logic [$bits(ras_sp)-1:0] sa0, sa1; // where they write
            assign do0 = r_acc && !red && sl_v[0] && !(fl_q || mp_q);
            assign do1 = do0 && sl_v[1] && !dred[0];
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) {pp0, pu0, pp1, pu1} <= '0;
                else if (fl_q || mp_q) {pp0, pu0, pp1, pu1} <= '0;
                else {pp0, pu0, pp1, pu1} <= {do0 && d[0].rpop, do0 && d[0].rpush,
                                              do1 && d[1].rpop, do1 && d[1].rpush};
            end
            always_ff @(posedge clk) begin
                pa0 <= d[0].pc + 32'd4;
                pa1 <= d[1].pc + 32'd4;
            end
            // slot 0 then slot 1; a return pops, a call pushes (a jalr that is both: pop then push)
            always_comb begin
                automatic logic [$bits(ras_sp)-1:0] sp = ras_sp;
                if (pp0) sp = sp - 1'b1;
                sa0 = sp;
                if (pu0) sp = sp + 1'b1;
                if (pp1) sp = sp - 1'b1;
                sa1 = sp;
                if (pu1) sp = sp + 1'b1;
                ras_spn = sp;
            end
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) ras_sp <= '0;
                else if (fl_q || mp_q) ras_sp <= ras_sp_fix;
                else ras_sp <= ras_spn;
            end
            always_ff @(posedge clk) begin
                if (!(fl_q || mp_q) && pu0) ras[sa0] <= pa0;
                if (!(fl_q || mp_q) && pu1) ras[sa1] <= pa1;
            end
        end else begin : g_no_ras
            assign ras_sp = '0;
            assign ras_spn = '0;
            always_comb ras[0] = '0;
        end
    endgenerate

    // ---- architectural register file: written at commit, read by rename (4) and the head (2)
    logic [31:0] arf [1:31] /* verilator public */;
    logic        aw_e [2];
    logic [4:0]  aw_rd [2];
    logic [31:0] aw_d [2];
    logic [4:0]  ar [6];
    logic [31:0] av [6];
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            for (int i = 1; i < 32; i++) arf[i] <= '0;
        end else begin
            if (aw_e[0] && aw_rd[0] != 5'd0) arf[aw_rd[0]] <= aw_d[0];
            if (aw_e[1] && aw_rd[1] != 5'd0) arf[aw_rd[1]] <= aw_d[1];
        end
    end
    always_comb for (int p = 0; p < 6; p++) av[p] = ar[p] == 5'd0 ? '0 : arf[ar[p]];

    // ---- rename table and its checkpoints
    logic        rat_b [32];
    tag_t        rat_t [32];
    logic        ck_v [NCK];
    tag_t        ck_own [NCK];
    logic [$bits(ras_sp)-1:0] ck_sp [NCK];
    logic [$clog2(LQ_N)+1:0]  ck_lt [NCK];     // the load/store queue tail behind the branch
    logic        ck_b [NCK][32];
    tag_t        ck_t [NCK][32];

    // ---- reorder buffer
    logic [31:0] rob_pc [ROB_N], rob_ins [ROB_N], rob_val [ROB_N];
    logic        rob_done [ROB_N], rob_exc [ROB_N], rob_wr [ROB_N], rob_st [ROB_N], rob_mem [ROB_N], rob_ser [ROB_N];
    logic [3:0]  rob_cause [ROB_N];
    logic [4:0]  rob_rd [ROB_N];
    logic [LB-1:0] rob_lq [ROB_N];
    logic [1:0]  rob_sk [ROB_N];

    // ---- issue queue
    typedef struct packed {
        logic        v;
        tag_t        tag;
        logic        br, mdu, wr;
        logic [3:0]  ALUOp;
        logic        ALUSrcA, ALUSrcB;
        logic [1:0]  WBSel;
        logic [2:0]  f3;
        logic        Branch, Jump, JumpSrc, ptk;
        logic [31:0] pc, imm, pnext;
        logic [CB-1:0] ck;
        logic        bp_hit, bp_ok;
        logic [1:0]  bp_ctr;
        src_t        s1, s2;
    } iq_t;
    iq_t iq [IQ_N];

    // ---- load/store queue
    typedef struct packed {
        logic        v;
        logic        st;
        logic [2:0]  f3;
        tag_t        tag;
        logic [11:0] imm;
        src_t        b;             // base (rs1)
        src_t        dt;            // store data (rs2)
        logic        av;            // address known
        logic [31:0] addr;
        logic        io, tm, mis;
        logic        sp;            // IO that reads like memory (IOMEM_LO/HI)
        logic        iss;           // a load sent to memory (or misaligned: never will be)
        logic        cm;            // committed (a load still here has gone to memory already)
    } lq_t;
    lq_t lq [LQ_N];
    logic [LB-1:0] lh, lt;
    logic [LB:0]   lc;
    logic [LB+1:0] lhw, ltw;        // head and tail with wrap bits: lh/lt are their low bits
    assign lh = lhw[LB-1:0];
    assign lt = ltw[LB-1:0];
    logic [1:0]    lq_pop;          // entries leaving at the head this cycle
    logic [LB+1:0] lq_hn, lq_mk;    // the head after this cycle's pops; checkpoint tail - lq_hn

    // ---- rename: operands of the two slots
    tag_t tg [2];
    assign tg[0] = tail;
    assign tg[1] = tail + 1'b1;
    assign ar[0] = r_q[0].rs1;
    assign ar[1] = r_q[0].rs2;
    assign ar[2] = r_q[1].rs1;
    assign ar[3] = r_q[1].rs2;

    function automatic src_t src_init(input logic use_r, input logic dep, input tag_t dtag,
                                      input logic busy, input tag_t t, input logic [31:0] arfv);
        src_t s = '0;
        s.tag = dep ? dtag : t;
        if (!use_r) begin
            s.rdy = 1'b1; s.have = 1'b1; s.val = '0;
        end else if (dep) begin
            s.rdy = 1'b0;
        end else if (!busy) begin
            s.rdy = 1'b1; s.have = 1'b1; s.val = arfv;
        end else if (rob_done[t]) begin
            s.rdy = 1'b1; s.have = 1'b1; s.val = rob_val[t];
        end else begin
            for (int k = 0; k < 4; k++) begin
                if (wk_v[k] && wk_tag[k] == t) begin
                    s.rdy = 1'b1; s.dd = 1'b1; s.ln = 2'(k);
                end
                if (wk1_v[k] && wk1_tag[k] == t) begin
                    s.rdy = 1'b1; s.dd = 1'b0; s.ln = 2'(k);
                end
                if (cdb_v[k] && cdb_tag[k] == t) begin
                    s.rdy = 1'b1; s.have = 1'b1; s.val = cdb_val[k];
                end
            end
        end
        return s;
    endfunction

    src_t ns [4];                   // slot 0 rs1, rs2, slot 1 rs1, rs2
    logic dep10, dep11;
    assign dep10 = r_q[0].wr && r_q[1].ur1 && r_q[1].rs1 == r_q[0].rd;
    assign dep11 = r_q[0].wr && r_q[1].ur2 && r_q[1].rs2 == r_q[0].rd;
    assign ns[0] = src_init(r_q[0].ur1, 1'b0,  tg[0], rat_b[r_q[0].rs1], rat_t[r_q[0].rs1], av[0]);
    assign ns[1] = src_init(r_q[0].ur2, 1'b0,  tg[0], rat_b[r_q[0].rs2], rat_t[r_q[0].rs2], av[1]);
    assign ns[2] = src_init(r_q[1].ur1, dep10, tg[0], rat_b[r_q[1].rs1], rat_t[r_q[1].rs1], av[2]);
    assign ns[3] = src_init(r_q[1].ur2, dep11, tg[0], rat_b[r_q[1].rs2], rat_t[r_q[1].rs2], av[3]);

    // ---- dispatch: resources, all counted from flops
    logic        iqn0, iqn1, lqn0, lqn1, brn0, brn1;
    logic        iq_f1, iq_f2;      // at least one / two issue-queue entries free
    logic [IB-1:0] if0, if1;        // the lowest and the highest free issue-queue entry
    logic        ck_any;
    logic [CB-1:0] ck_f;
    assign iqn0 = r_q[0].cls == C_ALU || r_q[0].cls == C_BR || r_q[0].cls == C_MDU;
    assign iqn1 = r_q[1].cls == C_ALU || r_q[1].cls == C_BR || r_q[1].cls == C_MDU;
    assign lqn0 = r_q[0].cls == C_LD || r_q[0].cls == C_ST;
    assign lqn1 = r_q[1].cls == C_LD || r_q[1].cls == C_ST;
    assign brn0 = r_q[0].cls == C_BR;
    assign brn1 = r_q[1].cls == C_BR;
    always_comb begin
        if0 = '0;
        if1 = '0;
        iq_f1 = 1'b0;
        for (int i = IQ_N - 1; i >= 0; i--) if (!iq[i].v) if0 = IB'(i);
        for (int i = 0; i < IQ_N; i++)      if (!iq[i].v) if1 = IB'(i);
        for (int i = 0; i < IQ_N; i++)      iq_f1 = iq_f1 || !iq[i].v;
        iq_f2 = iq_f1 && if0 != if1;
        ck_any = 1'b0;
        ck_f   = '0;
        for (int c = NCK - 1; c >= 0; c--) if (!ck_v[c]) begin ck_any = 1'b1; ck_f = CB'(c); end
    end
    logic [RB:0] rob_free;
    logic [LB:0] lq_free;
    assign rob_free = (RB+1)'(ROB_N) - cnt;
    assign lq_free  = (LB+1)'(LQ_N) - lc;

    logic stop;                     // nothing dispatches: a flush or a redirect from ALU0
    assign stop = fl_q || mp_q;
    assign dsp0 = r_q[0].v && !stop && rob_free >= (RB+1)'(1) &&
                  (!iqn0 || iq_f1) && (!lqn0 || lq_free >= (LB+1)'(1)) &&
                  (!brn0 || ck_any);
    assign dsp1 = dsp0 && r_q[1].v && rob_free >= (RB+1)'(2) &&
                  (iqn0 && iqn1 ? iq_f2 : !(iqn0 || iqn1) || iq_f1) &&
                  lq_free >= (LB+1)'(lqn0) + (LB+1)'(lqn1) &&
                  !(brn1 && (brn0 || !ck_any));
    assign r_acc = !stop && (!r_q[0].v || (dsp0 && (!r_q[1].v || dsp1)));

    logic [IB-1:0] iqi0, iqi1;      // where each slot goes in the issue queue
    logic [LB-1:0] lqi0, lqi1;
    assign iqi0 = if0;
    assign iqi1 = iqn0 ? if1 : if0;
    assign lqi0 = lt;
    assign lqi1 = lt + LB'(lqn0);

    // ------------------------------------------------------------------ S: select
    logic [IQ_N-1:0] rdy_alu, rdy_a1, rdy_md;
    logic            p0_v, p1_v, pm_v;
    logic [IB-1:0]   p0, p1, pm;
    logic            mdu_free;
    always_comb begin
        for (int i = 0; i < IQ_N; i++) begin
            logic r;
            r = iq[i].v && iq[i].s1.rdy && iq[i].s2.rdy;
            rdy_alu[i] = r && !iq[i].mdu;
            rdy_a1[i]  = r && !iq[i].mdu && !iq[i].br;
            rdy_md[i]  = r && iq[i].mdu;
        end
        p0_v = 1'b0; p0 = '0;
        for (int i = IQ_N - 1; i >= 0; i--) if (rdy_alu[i]) begin p0_v = 1'b1; p0 = IB'(i); end
        p1_v = 1'b0; p1 = '0;
        for (int i = 0; i < IQ_N; i++) if (rdy_a1[i]) begin p1_v = 1'b1; p1 = IB'(i); end
        if (p1_v && p0_v && p1 == p0) p1_v = 1'b0;
        pm_v = 1'b0; pm = '0;
        for (int i = IQ_N - 1; i >= 0; i--) if (rdy_md[i]) begin pm_v = 1'b1; pm = IB'(i); end
        if (!mdu_free) pm_v = 1'b0;
    end

    // the issue registers: an instruction with its operands, or where they come from in X
    typedef struct packed {
        logic        v;
        tag_t        tag;
        logic        br;
        logic [3:0]  ALUOp;
        logic        ALUSrcA, ALUSrcB;
        logic [1:0]  WBSel;
        logic [2:0]  f3;
        logic        Branch, Jump, JumpSrc, ptk;
        logic [31:0] pc, imm, pnext;
        logic [CB-1:0] ck;
        logic        bp_hit, bp_ok;
        logic [1:0]  bp_ctr;
        logic        ab, bb;        // operand a / b comes off the CDB in X (lane al / bl)
        logic [1:0]  al, bl;
        logic [31:0] a, b;
    } ir_t;
    ir_t ir [3];                    // ALU0, ALU1, M unit

    function automatic ir_t mk_ir(input iq_t e, input logic [31:0] cv [4]);
        ir_t r = '0;
        r.v = e.v; r.tag = e.tag; r.br = e.br;
        r.ALUOp = e.ALUOp; r.ALUSrcA = e.ALUSrcA; r.ALUSrcB = e.ALUSrcB; r.WBSel = e.WBSel;
        r.f3 = e.f3; r.Branch = e.Branch; r.Jump = e.Jump; r.JumpSrc = e.JumpSrc; r.ptk = e.ptk;
        r.pc = e.pc; r.imm = e.imm; r.pnext = e.pnext; r.ck = e.ck;
        r.bp_hit = e.bp_hit; r.bp_ok = e.bp_ok; r.bp_ctr = e.bp_ctr;
        r.ab = !e.s1.have && e.s1.dd;  r.al = e.s1.ln;  r.a = src_now(e.s1, cv);
        r.bb = !e.s2.have && e.s2.dd;  r.bl = e.s2.ln;  r.b = src_now(e.s2, cv);
        return r;
    endfunction

    logic s0_go, s1_go, sm_go;
    assign s0_go = p0_v && !kill(iq[p0].tag);
    assign s1_go = p1_v && !kill(iq[p1].tag);
    assign sm_go = pm_v && !kill(iq[pm].tag);

    // ALU0/ALU1 wake their consumers as they select (result on the CDB two cycles on)
    // (a killed producer may wake its consumers: they are younger, so killed in the same cycle.
    // This keeps the kill compare off the select -> wakeup -> capture path)
    assign wk_v[0]   = p0_v && iq[p0].wr;
    assign wk_tag[0] = iq[p0].tag;
    assign wk_v[1]   = p1_v && iq[p1].wr;
    assign wk_tag[1] = iq[p1].tag;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ir[0].v <= 1'b0;
            ir[1].v <= 1'b0;
        end else begin
            ir[0]   <= mk_ir(iq[p0], cdb_val);
            ir[0].v <= s0_go;
            ir[1]   <= mk_ir(iq[p1], cdb_val);
            ir[1].v <= s1_go;
        end
    end

    // ------------------------------------------------------------------ X: ALU0, ALU1
    logic [31:0] xa [2], xb [2], alu_y [2], xres [2];
    logic        xgo [2];
    for (genvar k = 0; k < 2; k++) begin : g_alu
        assign xa[k] = ir[k].ab ? cdb_val[ir[k].al] : ir[k].a;
        assign xb[k] = ir[k].bb ? cdb_val[ir[k].bl] : ir[k].b;
        rv32i_alu u_alu (
            .a      (ir[k].ALUSrcA ? ir[k].pc  : xa[k]),
            .b      (ir[k].ALUSrcB ? ir[k].imm : xb[k]),
            .alu_op (ir[k].ALUOp),
            .result (alu_y[k])
        );
        assign xres[k] = !ir[k].WBSel[1] ? alu_y[k] : ir[k].WBSel[0] ? ir[k].imm : ir[k].pc + 32'd4;
        assign xgo[k]  = ir[k].v && !kill(ir[k].tag);
    end

    // branch resolution, ALU0
    logic [31:0] x_tgt, x_next;
    logic        x_tk, x_mis, x_bad, x_br;
    rv32i_target_adder u_tgt (
        .pc (ir[0].pc), .rs1 (xa[0]), .imm (ir[0].imm), .jumpsrc (ir[0].JumpSrc), .target (x_tgt)
    );
    rv32i_branch_unit u_bru (
        .a (xa[0]), .b (xb[0]), .funct3 (ir[0].f3), .Branch (ir[0].Branch), .Jump (1'b0),
        .redirect_taken (x_tk)
    );
    assign x_br   = xgo[0] && ir[0].br;
    // a taken branch or a jalr to a misaligned target traps at commit instead
    assign x_mis  = (ir[0].Branch ? x_tk : 1'b1) && x_tgt[1];
    assign x_next = (ir[0].Branch && !x_tk) ? ir[0].pc + 32'd4 : x_tgt;
    assign x_bad  = !x_mis && (ir[0].Branch ? x_tk != ir[0].ptk : x_tgt != ir[0].pnext);

    // ------------------------------------------------------------------ M unit
    logic        mdu_busy, md_done;
    logic [31:0] mdu_result, mx_a, mx_b;
    logic        md1_v;             // the result, a cycle on its way to the CDB
    tag_t        md1_tag;
    logic [31:0] md1_val;
    assign mx_a     = ir[2].ab ? cdb_val[ir[2].al] : ir[2].a;
    assign mx_b     = ir[2].bb ? cdb_val[ir[2].bl] : ir[2].b;
    assign md_done  = ir[2].v && !mdu_busy && !kill(ir[2].tag);
    assign mdu_free = !ir[2].v || md_done;
    assign wk_v[3]   = md_done;
    assign wk_tag[3] = ir[2].tag;
    generate
        if (M_EXT) begin : g_mdu
            rv32i_mdu u_mdu (
                .clk     (clk),
                .rst_n   (rst_n),
                .req     (ir[2].v),
                .hold    (1'b0),
                .advance (!ir[2].v || md_done || kill(ir[2].tag)),
                .op      (ir[2].f3),
                .a       (mx_a),
                .b       (mx_b),
                .busy    (mdu_busy),
                .result  (mdu_result)
            );
        end else begin : g_no_mdu
            assign mdu_busy   = 1'b0;
            assign mdu_result = '0;
        end
    endgenerate
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ir[2].v <= 1'b0;
            md1_v   <= 1'b0;
        end else begin
            md1_v <= md_done;
            if (sm_go) begin
                ir[2]   <= mk_ir(iq[pm], cdb_val);
                ir[2].v <= 1'b1;
            end else if (!ir[2].v || md_done || kill(ir[2].tag)) begin
                ir[2].v <= 1'b0;
            end else begin
                // waiting for the unit: an operand that was to come off the CDB has been
                // latched by the unit as it started (its first cycle), so nothing to keep
            end
        end
    end
    always_ff @(posedge clk) begin
        md1_tag <= ir[2].tag;
        md1_val <= mdu_result;
    end

    // ------------------------------------------------------------------ load/store queue
    // Age in the queue without rotating it by the head (an adder and a mux on every pick):
    // an entry at or above the head is older than one below it, else the lower index is older
    logic [LQ_N-1:0] lq_up;         // entry i is at or above the head
    always_comb for (int i = 0; i < LQ_N; i++) lq_up[i] = LB'(i) >= lh;
    function automatic logic lq_older(input int j, input int i);    // j is older than i
        return lq_up[j] == lq_up[i] ? j < i : lq_up[j];
    endfunction
    // the oldest of a set of entries: the lowest at or above the head, else the lowest
    function automatic logic [LB-1:0] lq_first(input logic [LQ_N-1:0] c, input logic [LQ_N-1:0] up,
                                               output logic any);
        automatic logic [LB-1:0] lo = '0, hi = '0;
        automatic logic          alo = 1'b0, ahi = 1'b0;
        for (int i = LQ_N - 1; i >= 0; i--) begin
            if (c[i])          begin alo = 1'b1; lo = LB'(i); end
            if (c[i] && up[i]) begin ahi = 1'b1; hi = LB'(i); end
        end
        any = alo;
        return ahi ? hi : lo;
    endfunction

    // each entry's kill, worked out beside the picks (not on the picked entry's tag after them)
    logic [LQ_N-1:0] lq_kill;
    always_comb for (int i = 0; i < LQ_N; i++) lq_kill[i] = kill(lq[i].tag);

    // the address unit: an entry without an address whose operands are here, the lowest-numbered
    // (not the oldest: the order addresses are worked out in doesn't matter, and age would put
    // the head pointer in front of the address adder)
    logic [LQ_N-1:0] ag_c;
    logic            ag_v;
    logic [LB-1:0]   ag_i;
    always_comb begin
        for (int i = 0; i < LQ_N; i++)
            ag_c[i] = lq[i].v && !lq[i].av && src_avail(lq[i].b) && (!lq[i].st || src_avail(lq[i].dt));
        ag_i = lq_first(ag_c, '0, ag_v);
    end
    logic [31:0] ag_base, ag_addr, ag_data;
    logic        ag_mis, ag_io, ag_tm, ag_sp, ag_go;
    assign ag_base = src_now(lq[ag_i].b, cdb_val);
    assign ag_data = src_now(lq[ag_i].dt, cdb_val);
    assign ag_addr = ag_base + {{20{lq[ag_i].imm[11]}}, lq[ag_i].imm};
    assign ag_mis  = lq[ag_i].f3[1:0] == 2'b01 ? ag_addr[0] : lq[ag_i].f3[1:0] == 2'b10 ? |ag_addr[1:0] : 1'b0;
    assign ag_io   = (ag_addr & IO_MASK) == IO_BASE;
    assign ag_tm   = TIMER_EN && ag_addr[31:16] == TIMER_BASE[31:16];
    assign ag_sp   = ag_io && ag_addr[31:24] >= IOMEM_LO[31:24] && ag_addr[31:24] < IOMEM_HI[31:24];
    assign ag_go   = ag_v && !kill(lq[ag_i].tag);     // (for the report to the reorder buffer only)
    // to the reorder buffer: a store is finished (or misaligned); a misaligned load traps
    // (registered: the reorder buffer hears it a cycle later, which keeps the address adder
    // off its write enables)
    logic        ar_q, ar_v, ar_exc;
    tag_t        ar_tag;
    logic [3:0]  ar_cause;
    logic [31:0] ar_addr;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) ar_q <= 1'b0;
        else        ar_q <= ag_go && (lq[ag_i].st || ag_mis);
    end
    always_ff @(posedge clk) begin
        ar_exc   <= ag_mis;
        ar_tag   <= lq[ag_i].tag;
        ar_cause <= lq[ag_i].st ? EXC_SMISALIGN : EXC_LMISALIGN;
        ar_addr  <= ag_addr;
    end
    assign ar_v = ar_q && !kill(ar_tag);

    // memory: M (request on the bus) and W (its data). An IO access goes alone
    logic        m_v, m_ld, m_io, m_tm, w_v, w_ld, w_io;
    logic [31:0] m_addr, m_wd;
    logic [2:0]  m_f3;
    tag_t        m_tag, w_tag;
    // IO and RAM accesses never overlap on the bus: a slow IO access holds M and W (mem_stall),
    // and the RAM accesses' fixed timing (their wake-up is sent from M) must not be held. IO
    // accesses may follow each other back to back (rv32i_dbus keeps the W data across a stall)
    logic        io_busy, ram_busy;
    assign io_busy  = (m_v && m_io) || (w_v && w_io);
    assign ram_busy = (m_v && !m_io) || (w_v && !w_io);

    // which loads may go: every older store's address known, none to the same word, none to IO.
    // "Same word" compares address bits 11:2 only: memories smaller than the address space
    // repeat (a 4 KB RAM answers 0x0c44 and 0x4b43ec44 alike), so two addresses that differ
    // higher up can still be one word. A false match only makes the load wait for the drain.
    // An IO load also waits for an interrupt that is due to be taken first (taking it is
    // decided in the same cycle, and the access can't be called back once on the bus).
    // A load from memory-like IO (sp: IOMEM_LO/HI) goes like a RAM load, but never past an older
    // IO load with side effects that hasn't gone yet (a status poll), and the bus is in order:
    // so a load that commits read the device after every older poll did. A load on a wrong
    // path may still read it early (past a poll loop's exit, say, while the accelerator runs):
    // the window must not mind a read at any time. An older store there only blocks it if it
    // is to the same word
    logic [LQ_N-1:0] ld_ok;
    logic            ld_v, dr_v;
    logic [LB-1:0]   ld_i;
    logic            io_pend;       // an IO load has been sent and hasn't committed
    logic            irq_pending;
    always_comb begin
        for (int i = 0; i < LQ_N; i++) begin
            automatic logic blk = 1'b0;
            automatic logic anyst = 1'b0;
            for (int j = 0; j < LQ_N; j++)
                if (lq[j].v && lq_older(j, i)) begin
                    if (lq[j].st) begin
                        anyst = 1'b1;
                        if (!lq[j].av || (lq[j].io && !lq[j].sp) || lq[j].addr[11:2] == lq[i].addr[11:2])
                            blk = 1'b1;
                    end else if (lq[i].sp && (!lq[j].av || (lq[j].io && !lq[j].sp)) && !lq[j].iss) begin
                        // a memory-like IO load doesn't pass an older IO load with side effects
                        // (a status poll: what it reads may say the buffer is ready)
                        blk = 1'b1;
                    end
                end
            ld_ok[i] = lq[i].v && !lq[i].st && lq[i].av && !lq[i].mis && !lq[i].iss && !blk && !lq_kill[i] &&
                       (!lq[i].io ? !io_busy :
                        lq[i].sp  ? !ram_busy :
                                    !anyst && lq[i].tag == head && cnt != '0 && !m_v && !w_v && !irq_pending);
        end
        ld_i = lq_first(ld_ok, lq_up, ld_v);
    end
    // a committed store at the head drains first
    assign dr_v = lc != '0 && lq[lh].st && lq[lh].cm && (lq[lh].io ? !ram_busy : !io_busy);
    // nothing enters M while the bus holds it (M's flops keep still on mem_stall). With IO back to
    // back, an IO access may be ready while the one before it waits, so the queue's pop and
    // "issued" marks take mem_stall too, as a last gate on their enables (not on the pick)
    logic mem_go, mem_dr, mem_ld;
    assign mem_go = dr_v || ld_v;
    assign mem_dr = dr_v;
    assign mem_ld = !dr_v && ld_v;

    // A load killed while the bus holds M and W (only memory-like IO loads can be: everything
    // else there is committed or the head) stays put until the bus lets go, and by then the
    // kill (a one-cycle pulse) is over and its tag may belong to a new instruction. m_k / w_k
    // remember the kill so the load finishes on the bus but never reaches the CDB
    logic        m_k, w_k;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            m_k <= 1'b0;
            w_k <= 1'b0;
        end else if (!mem_stall) begin
            m_k <= 1'b0;
            w_k <= 1'b0;
        end else begin
            m_k <= m_k || (m_v && m_ld && kill(m_tag));
            w_k <= w_k || (w_v && w_ld && kill(w_tag));
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            m_v <= 1'b0; m_ld <= 1'b0; m_io <= 1'b0;
            w_v <= 1'b0; w_ld <= 1'b0; w_io <= 1'b0;
        end else if (!mem_stall) begin
            w_v  <= m_v && !(m_ld && (m_k || kill(m_tag)));
            w_ld <= m_ld;
            w_io <= m_io;
            m_v  <= mem_go;
            m_ld <= mem_ld;
            m_io <= mem_dr ? lq[lh].io || lq[lh].tm : lq[ld_i].io || lq[ld_i].tm;
        end
    end
    always_ff @(posedge clk) begin
        if (!mem_stall) begin
            w_tag  <= m_tag;
            m_tag  <= mem_dr ? lq[lh].tag  : lq[ld_i].tag;
            m_addr <= mem_dr ? lq[lh].addr : lq[ld_i].addr;
            m_f3   <= mem_dr ? lq[lh].f3   : lq[ld_i].f3;
            m_wd   <= lq[lh].dt.val;
            m_tm   <= mem_dr ? lq[lh].tm   : lq[ld_i].tm;
        end
    end
    assign dmem_addr  = m_addr;
    assign dmem_wdata = m_wd;
    assign dmem_re    = m_v && m_ld;
    assign dmem_we    = m_v && !m_ld;
    assign funct3     = m_f3;
    assign dmem_dec   = {m_tm, m_io, 1'b0};

    // a RAM load wakes its consumers from M; an IO load when its data is in (and goes to the CDB
    // a cycle later than a RAM load's would, io1, to keep the two-cycle rule)
    logic io1_v;
    tag_t io1_tag;
    logic [31:0] io1_val;
    logic ld_cdb_v;
    assign wk_v[2]   = (m_v && m_ld && !m_io && !kill(m_tag)) ||
                       (w_v && w_ld && w_io && !w_k && !mem_stall);
    assign wk_tag[2] = (m_v && m_ld && !m_io) ? m_tag : w_tag;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) io1_v <= 1'b0;
        else        io1_v <= w_v && w_ld && w_io && !w_k && !mem_stall && !kill(w_tag);
    end
    always_ff @(posedge clk) begin
        io1_tag <= w_tag;
        io1_val <= dmem_rdata;
    end

    // ------------------------------------------------------------------ the CDB
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int k = 0; k < 4; k++) cdb_v[k] <= 1'b0;
        end else begin
            cdb_v[0] <= xgo[0];
            cdb_v[1] <= xgo[1];
            cdb_v[2] <= (w_v && w_ld && !w_io && !kill(w_tag)) || (io1_v && !kill(io1_tag));
            cdb_v[3] <= md1_v && !kill(md1_tag);
        end
    end
    always_ff @(posedge clk) begin
        cdb_tag[0] <= ir[0].tag;  cdb_val[0] <= xres[0];
        cdb_exc[0] <= x_br && x_mis;  cdb_tval[0] <= x_tgt;
        cdb_tag[1] <= ir[1].tag;  cdb_val[1] <= xres[1];
        cdb_exc[1] <= 1'b0;       cdb_tval[1] <= '0;
        cdb_tag[2] <= io1_v ? io1_tag : w_tag;
        cdb_val[2] <= io1_v ? io1_val : dmem_rdata;
        cdb_exc[2] <= 1'b0;       cdb_tval[2] <= '0;
        cdb_tag[3] <= md1_tag;    cdb_val[3] <= md1_val;
        cdb_exc[3] <= 1'b0;       cdb_tval[3] <= '0;
    end

`ifndef SYNTHESIS
    // simulation check: every result on the CDB belongs to an instruction in flight that hasn't
    // finished. A stale tag here (a killed load finishing an instruction that reused its
    // reorder-buffer entry) would otherwise show only as a wrong value, if anything
    always_ff @(posedge clk) if (rst_n) begin
        for (int k = 0; k < 4; k++)
            if (cdb_v[k] && !kill(cdb_tag[k]) &&
                ({1'b0, pos(cdb_tag[k])} >= cnt || rob_done[cdb_tag[k]]))
                $error("rv32i_ooo: CDB lane %0d has a result for tag %0d, which isn't in flight or is done already",
                       k, cdb_tag[k]);
    end
`endif

    // mispredict: registered, acted on next cycle
    logic        bu_v, bu_free;
    logic [CB-1:0] bu_ck;
    logic [31:0] bu_pc;
    logic [18:0] bu_off;
    logic [1:0]  bu_ctr;
    logic        bu_drop;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mp_q    <= 1'b0;
            bu_v    <= 1'b0;
            bu_free <= 1'b0;
        end else begin
            mp_q    <= x_br && x_bad;
            bu_free <= x_br && !x_bad;
            // the predictor learns from branches (jal at dispatch, jalr never)
            bu_v    <= x_br && ir[0].Branch && ((ir[0].bp_hit && ir[0].bp_ok) || x_tk || ir[0].bp_hit);
        end
    end
    always_ff @(posedge clk) begin
        mp_tag  <= ir[0].tag;
        mp_tgt  <= x_next;
        mp_ck   <= ir[0].ck;
        bu_ck   <= ir[0].ck;
        bu_pc   <= ir[0].pc;
        bu_off  <= ir[0].imm[20:2];
        bu_drop <= !((ir[0].bp_hit && ir[0].bp_ok) || x_tk);
        bu_ctr  <= !(ir[0].bp_hit && ir[0].bp_ok) ? 2'b10 :
                   x_tk ? (ir[0].bp_ctr == 2'b11 ? 2'b11 : ir[0].bp_ctr + 2'b01) :
                          (ir[0].bp_ctr == 2'b00 ? 2'b00 : ir[0].bp_ctr - 2'b01);
    end
    // predictor writes: a resolved branch first, else a jal being dispatched that it lacks
    logic jw0, jw1;
    assign jw0 = dsp0 && r_q[0].jupd;
    assign jw1 = dsp1 && r_q[1].jupd;
    assign bpu_en   = bu_v || jw0 || jw1;
    assign bpu_drop = bu_v ? bu_drop : 1'b0;
    assign bpu_pc   = bu_v ? bu_pc : jw0 ? r_q[0].pc : r_q[1].pc;
    assign bpu_off  = bu_v ? bu_off : jw0 ? r_q[0].imm[20:2] : r_q[1].imm[20:2];
    assign bpu_ctr  = bu_v ? bu_ctr : 2'b10;

    // ------------------------------------------------------------------ commit
    tag_t h0, h1;
    assign h0 = head;
    assign h1 = head + 1'b1;
    logic irq_take, exc_take, c0, c1, ser_c, ser_fl, trap;
    logic [3:0]  irq_code;
    logic [31:0] trap_vector, mepc, csr_rdata, nnu_result;
    logic        nnu_busy, ser_go, ser_nn, ser_rd;
    logic [31:0] ser_ins;
    logic        any0, any1;
    assign any0 = cnt != '0 && !fl_q;
    assign any1 = cnt > (RB+1)'(1) && !fl_q;
    assign ser_ins = rob_ins[h0];
    assign ar[4]   = ser_ins[19:15];
    assign ar[5]   = ser_ins[24:20];

    assign irq_take = any0 && irq_pending && !io_pend;
    assign exc_take = any0 && !irq_take && rob_done[h0] && rob_exc[h0];
    // A serial instruction also waits for committed stores to reach the bus: an interrupt
    // handler's acknowledging store must be done before its mret enables interrupts again (as
    // on the in-order cores, where the store is done before the mret leaves EX). CSR, mret and
    // Xjfnn instructions are rare, so the wait costs little
    logic st_pend;
    always_comb begin
        st_pend = (m_v && !m_ld) || (w_v && !w_ld);
        for (int i = 0; i < LQ_N; i++) st_pend = st_pend || (lq[i].v && lq[i].st && lq[i].cm);
    end
    assign ser_go   = any0 && !irq_take && rob_ser[h0] && !st_pend;
    assign ser_nn   = ser_go && rob_sk[h0] == 2'd2;
    // a serial instruction commits as it runs, except nn.acc / nn.rq, which wait for the unit
    assign ser_c    = ser_go && (!ser_nn || !nnu_busy);
    // it refetches after: an mret, a CSR instruction that writes (csrrw/i, or csrrs/c/i with
    // rs1 != 0)
    assign ser_rd   = rob_sk[h0] == 2'd0 && ser_ins[13] && ser_ins[19:15] == 5'd0;
    assign ser_fl   = ser_c && rob_sk[h0] != 2'd2 && !ser_rd;
    assign c0 = (any0 && !irq_take && rob_done[h0] && !rob_exc[h0] && !rob_ser[h0]) || ser_c;
    // (an interrupt that waited for an IO load at the head is taken on the next instruction:
    // that one doesn't commit alongside the load)
    assign c1 = c0 && !rob_ser[h0] && !irq_pending && any1 && rob_done[h1] && !rob_exc[h1] && !rob_ser[h1];
    assign trap = irq_take || exc_take;

    assign aw_e[0]  = c0 && rob_wr[h0];
    assign aw_rd[0] = rob_rd[h0];
    assign aw_d[0]  = !rob_ser[h0] ? rob_val[h0] : rob_sk[h0] == 2'd2 ? nnu_result : csr_rdata;
    assign aw_e[1]  = c1 && rob_wr[h1];
    assign aw_rd[1] = rob_rd[h1];
    assign aw_d[1]  = rob_val[h1];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) io_pend <= 1'b0;
        else if (mem_ld && !mem_stall && (lq[ld_i].io || lq[ld_i].tm) && !lq[ld_i].sp) io_pend <= 1'b1;
        else if (c0) io_pend <= 1'b0;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fl_q <= 1'b0;
            sw_v <= 1'b0;
        end else begin
            fl_q <= trap || ser_fl;
            sw_v <= ser_c && rob_wr[h0];
        end
    end
    always_ff @(posedge clk) begin
        sw_tag <= h0;
        sw_val <= aw_d[0];
    end
    always_ff @(posedge clk)
        fl_tgt <= trap ? trap_vector : rob_sk[h0] == 2'd1 ? mepc : rob_pc[h0] + 32'd4;

    // ------------------------------------------------------------------ state updates
    // reorder buffer
    tag_t        mp_tail;
    logic [RB:0] ncom, ndsp;
    assign ncom    = (RB+1)'(c0) + (RB+1)'(c1);
    assign ndsp    = (RB+1)'(dsp0) + (RB+1)'(dsp1);
    assign mp_tail = mp_tag + 1'b1;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            head <= '0;
            tail <= '0;
            cnt  <= '0;
        end else begin
            head <= head + RB'(ncom);
            if (fl_q) begin
                tail <= head;
                cnt  <= '0;
            end else if (mp_q) begin
                tail <= mp_tail;
                cnt  <= {1'b0, pos(mp_tag)} + (RB+1)'(1) - ncom;
            end else begin
                tail <= tail + RB'(ndsp);
                cnt  <= cnt + ndsp - ncom;
            end
        end
    end

    function automatic logic cdb_hit(input tag_t t, output int lane);
        lane = 0;
        for (int k = 0; k < 4; k++) if (cdb_v[k] && cdb_tag[k] == t) begin lane = k; return 1'b1; end
        return 1'b0;
    endfunction

    always_ff @(posedge clk) begin
        for (int e = 0; e < ROB_N; e++) begin
            automatic int ln;
            if (cdb_hit(tag_t'(e), ln)) begin
                rob_done[e] <= 1'b1;
                rob_exc[e]  <= cdb_exc[ln];
                rob_cause[e] <= EXC_IMISALIGN;
                rob_val[e]  <= cdb_exc[ln] ? cdb_tval[ln] : cdb_val[ln];
            end
            if (ar_v && ar_tag == tag_t'(e)) begin
                rob_done[e]  <= 1'b1;
                rob_exc[e]   <= ar_exc;
                rob_cause[e] <= ar_cause;
                rob_val[e]   <= ar_addr;
            end
        end
        if (dsp0) begin
            rob_pc[tg[0]]   <= r_q[0].pc;
            rob_ins[tg[0]]  <= r_q[0].instr;
            rob_done[tg[0]] <= r_q[0].cls == C_NOP;
            rob_exc[tg[0]]  <= r_q[0].exc;
            rob_cause[tg[0]] <= r_q[0].cause;
            rob_val[tg[0]]  <= r_q[0].tval;
            rob_rd[tg[0]]   <= r_q[0].rd;
            rob_wr[tg[0]]   <= r_q[0].wr;
            rob_st[tg[0]]   <= r_q[0].cls == C_ST;
            rob_mem[tg[0]]  <= lqn0;
            rob_ser[tg[0]]  <= r_q[0].cls == C_SER;
            rob_sk[tg[0]]   <= r_q[0].sk;
            rob_lq[tg[0]]   <= lqi0;
        end
        if (dsp1) begin
            rob_pc[tg[1]]   <= r_q[1].pc;
            rob_ins[tg[1]]  <= r_q[1].instr;
            rob_done[tg[1]] <= r_q[1].cls == C_NOP;
            rob_exc[tg[1]]  <= r_q[1].exc;
            rob_cause[tg[1]] <= r_q[1].cause;
            rob_val[tg[1]]  <= r_q[1].tval;
            rob_rd[tg[1]]   <= r_q[1].rd;
            rob_wr[tg[1]]   <= r_q[1].wr;
            rob_st[tg[1]]   <= r_q[1].cls == C_ST;
            rob_mem[tg[1]]  <= lqn1;
            rob_ser[tg[1]]  <= r_q[1].cls == C_SER;
            rob_sk[tg[1]]   <= r_q[1].sk;
            rob_lq[tg[1]]   <= lqi1;
        end
    end

    // where the return stack's pointer goes back to on a redirect: after a trap/refetch, empty
    // is as good as anything; after a mispredict, where it was at the branch's dispatch
    // (approximate: the pointer as rename saw it, which can be ahead of decode's by r_q)
    assign ras_sp_fix = fl_q ? '0 : ck_sp[mp_ck];

    // rename table
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int i = 0; i < 32; i++) begin
                rat_b[i] <= 1'b0;
                rat_t[i] <= '0;
            end
        end else begin
            for (int i = 0; i < 32; i++) begin
                automatic logic b = rat_b[i];
                automatic tag_t t = rat_t[i];
                if (fl_q) b = 1'b0;
                else if (mp_q) begin
                    b = ck_b[mp_ck][i] && pos(ck_t[mp_ck][i]) <= pos(mp_tag);
                    t = ck_t[mp_ck][i];
                end
                // commit: the register's value is in the arf now
                if (c0 && rob_wr[h0] && rob_rd[h0] == 5'(i) && t == h0) b = 1'b0;
                if (c1 && rob_wr[h1] && rob_rd[h1] == 5'(i) && t == h1) b = 1'b0;
                if (dsp0 && r_q[0].wr && r_q[0].rd == 5'(i)) begin b = 1'b1; t = tg[0]; end
                if (dsp1 && r_q[1].wr && r_q[1].rd == 5'(i)) begin b = 1'b1; t = tg[1]; end
                rat_b[i] <= b;
                rat_t[i] <= t;
            end
        end
    end

    // checkpoints
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int c = 0; c < NCK; c++) ck_v[c] <= 1'b0;
        end else begin
            for (int c = 0; c < NCK; c++) begin
                if (fl_q) ck_v[c] <= 1'b0;
                else if (mp_q && (c == int'(mp_ck) || pos(ck_own[c]) > pos(mp_tag))) ck_v[c] <= 1'b0;
                else if (bu_free && c == int'(bu_ck)) ck_v[c] <= 1'b0;
            end
            if ((dsp0 && brn0) || (dsp1 && brn1)) ck_v[ck_f] <= 1'b1;
        end
    end
    always_ff @(posedge clk) begin
        // a checkpoint's queue tail never falls behind the head: once loads younger than the
        // branch have left past it (they go as soon as they issue), it moves along with the
        // head. Left behind, it would fall further back with every younger load that leaves
        // while the branch waits (wrong-path loads come and go as younger branches mispredict),
        // and past 2*LQ_N its wrap bits no longer tell behind from ahead: a mispredict on the
        // branch then restored a tail ahead of the head and a count larger than the queue
        // (found by the k-induction in formal/ooo.sby; tests/asm/ooo_ckwrap.S)
        for (int c = 0; c < NCK; c++)
            if ((LB+2)'(ck_lt[c] - lhw) < (LB+2)'(lq_pop)) ck_lt[c] <= lq_hn;
        if ((dsp0 && brn0) || (dsp1 && brn1)) begin
            ck_own[ck_f] <= (dsp0 && brn0) ? tg[0] : tg[1];
            ck_sp[ck_f]  <= ras_spn;
            // the load/store queue's tail behind the branch (slot 0 can be a load or store when
            // slot 1 is the branch; when slot 0 is the branch, slot 1 is younger)
            ck_lt[ck_f]  <= ltw + (LB+2)'(dsp0 && lqn0) + (LB+2)'(dsp1 && lqn1 && !brn0);
            for (int i = 0; i < 32; i++) begin
                automatic logic b = rat_b[i];
                automatic tag_t t = rat_t[i];
                if (r_q[0].wr && r_q[0].rd == 5'(i)) begin b = 1'b1; t = tg[0]; end
                if (!(dsp0 && brn0) && r_q[1].wr && r_q[1].rd == 5'(i)) begin b = 1'b1; t = tg[1]; end
                ck_b[ck_f][i] <= b;
                ck_t[ck_f][i] <= t;
            end
        end
    end
`ifndef SYNTHESIS
    // simulation check (formal/ooo.sby's ind_ck_lt, at every size): a live checkpoint's saved
    // queue tail is never behind the head and never past the tail
    always_ff @(posedge clk) if (rst_n) begin
        for (int c = 0; c < NCK; c++)
            if (ck_v[c] && (LB+2)'(ck_lt[c] - lhw) > (LB+2)'(lc))
                $error("rv32i_ooo: checkpoint %0d's queue tail is %0d past the head, the queue holds %0d",
                       c, (LB+2)'(ck_lt[c] - lhw), lc);
    end
`endif

    // issue queue
    function automatic iq_t mk_iq(input r_t r, input tag_t t, input src_t a, input src_t b,
                                  input logic [CB-1:0] ck);
        iq_t e = '0;
        e.v = 1'b1; e.tag = t;
        e.br = r.cls == C_BR; e.mdu = r.cls == C_MDU; e.wr = r.wr;
        e.ALUOp = r.ALUOp; e.ALUSrcA = r.ALUSrcA; e.ALUSrcB = r.ALUSrcB; e.WBSel = r.WBSel;
        e.f3 = r.f3; e.Branch = r.Branch; e.Jump = r.Jump; e.JumpSrc = r.JumpSrc; e.ptk = r.ptk;
        e.pc = r.pc; e.imm = r.imm; e.pnext = r.pnext; e.ck = ck;
        e.bp_hit = r.bp_hit; e.bp_ok = r.bp_ok; e.bp_ctr = r.bp_ctr;
        e.s1 = a; e.s2 = b;
        return e;
    endfunction
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int i = 0; i < IQ_N; i++) iq[i].v <= 1'b0;
        end else begin
            for (int i = 0; i < IQ_N; i++) begin
                if (!iq[i].v) ;
                else if (kill(iq[i].tag) || (p0_v && p0 == IB'(i)) || (p1_v && p1 == IB'(i)) ||
                         (pm_v && pm == IB'(i)))
                    iq[i].v <= 1'b0;
                else begin
                    iq[i].s1 <= src_step(iq[i].s1, wk_v, wk_tag, cdb_val);
                    iq[i].s2 <= src_step(iq[i].s2, wk_v, wk_tag, cdb_val);
                end
            end
            if (dsp0 && iqn0) iq[iqi0] <= mk_iq(r_q[0], tg[0], ns[0], ns[1], ck_f);
            if (dsp1 && iqn1) iq[iqi1] <= mk_iq(r_q[1], tg[1], ns[2], ns[3], ck_f);
        end
    end

    // load/store queue
    // (a committed entry stays whatever happens: a store still to drain, or a load that went to
    // memory and waits to leave at the head. Its tag is stale once it has left the reorder
    // buffer, so it is never compared)
    function automatic logic lq_dead(input lq_t e);
        return !e.cm && kill(e.tag);
    endfunction
    // What stays after a flush or a mispredict is always a run from the head, so the new tail
    // is found without counting survivors: after a flush, the committed entries at the head
    // (commit is in order); after a mispredict, the tail the branch's checkpoint kept, or the
    // head if the queue has already moved past it (a younger load issued and left)
    logic [LB:0]   lq_keep;         // after a flush: committed entries at the head
    always_comb begin
        // (committed entries are always a run from the head, so counting them is enough)
        lq_keep = '0;
        for (int i = 0; i < LQ_N; i++) lq_keep = lq_keep + (LB+1)'(lq[i].v && lq[i].cm);
        // the head leaves once a load has gone to memory (or never will) or a store drained.
        // After a flush only committed entries stay, so only those leave (the new tail drops
        // the rest). After a mispredict a killed load may still leave: then everything left
        // was younger than the branch, and the new tail is the new head (lq_mk < 0). That
        // keeps the kill compare out of here
        lq_pop = 2'd0;
        if (lc != '0 && (lq[lh].st ? mem_dr && !mem_stall : lq[lh].iss) && (lq[lh].cm || !fl_q)) begin
            lq_pop = 2'd1;
            if (lc > (LB+1)'(1) && !lq[LB'(lh + 1'b1)].st && lq[LB'(lh + 1'b1)].iss &&
                (lq[LB'(lh + 1'b1)].cm || !fl_q)) lq_pop = 2'd2;
        end
        // (each sum for every pop count, from flops, then picked)
        lq_hn = lq_pop == 2'd0 ? lhw : lq_pop == 2'd1 ? lhw + (LB+2)'(1) : lhw + (LB+2)'(2);
        lq_mk = lq_pop == 2'd0 ? ck_lt[mp_ck] - lhw : lq_pop == 2'd1 ? ck_lt[mp_ck] - lhw - (LB+2)'(1) :
                                 ck_lt[mp_ck] - lhw - (LB+2)'(2);
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lhw <= '0;
            ltw <= '0;
            lc  <= '0;
            for (int i = 0; i < LQ_N; i++) lq[i].v <= 1'b0;
        end else begin
            for (int i = 0; i < LQ_N; i++) begin
                if (!lq[i].v) ;
                else if (lq_dead(lq[i])) lq[i].v <= 1'b0;
                else begin
                    lq[i].b  <= src_step(lq[i].b,  wk_v, wk_tag, cdb_val);
                    lq[i].dt <= src_step(lq[i].dt, wk_v, wk_tag, cdb_val);
                    if (ag_v && ag_i == LB'(i)) begin     // (a dead entry takes no update anyway)
                        lq[i].av   <= 1'b1;
                        lq[i].addr <= ag_addr;
                        lq[i].mis  <= ag_mis;
                        lq[i].io   <= ag_io;
                        lq[i].tm   <= ag_tm;
                        lq[i].sp   <= ag_sp && !ag_tm;
                        lq[i].iss  <= !lq[i].st && ag_mis;
                        if (lq[i].st) begin
                            lq[i].dt.have <= 1'b1;
                            lq[i].dt.val  <= ag_data;
                        end
                    end
                    if (mem_ld && !mem_stall && ld_i == LB'(i)) lq[i].iss <= 1'b1;
                    // (a load may have left already, and its entry gone to a younger one: the tag tells)
                    if (c0 && rob_mem[h0] && rob_lq[h0] == LB'(i) && lq[i].tag == h0) lq[i].cm <= 1'b1;
                    if (c1 && rob_mem[h1] && rob_lq[h1] == LB'(i) && lq[i].tag == h1) lq[i].cm <= 1'b1;
                end
            end
            // leaving at the head
            if (lq_pop != 2'd0) lq[lh].v <= 1'b0;
            if (lq_pop == 2'd2) lq[LB'(lh + 1'b1)].v <= 1'b0;
            lhw <= lq_hn;
            // arriving at the tail
            if (dsp0 && lqn0) begin
                lq[lqi0]     <= '0;
                lq[lqi0].v   <= 1'b1;
                lq[lqi0].st  <= r_q[0].cls == C_ST;
                lq[lqi0].f3  <= r_q[0].f3;
                lq[lqi0].tag <= tg[0];
                lq[lqi0].imm <= r_q[0].imm[11:0];
                lq[lqi0].b   <= ns[0];
                lq[lqi0].dt  <= ns[1];
            end
            if (dsp1 && lqn1) begin
                lq[lqi1]     <= '0;
                lq[lqi1].v   <= 1'b1;
                lq[lqi1].st  <= r_q[1].cls == C_ST;
                lq[lqi1].f3  <= r_q[1].f3;
                lq[lqi1].tag <= tg[1];
                lq[lqi1].imm <= r_q[1].imm[11:0];
                lq[lqi1].b   <= ns[2];
                lq[lqi1].dt  <= ns[3];
            end
            if (fl_q) begin
                ltw <= lhw + (LB+2)'(lq_keep);
                lc  <= lq_keep - (LB+1)'(lq_pop);
            end else if (mp_q) begin
                // (pops never take a surviving entry past the checkpoint's tail, so a negative
                // difference means none of the queue survives)
                ltw <= lq_mk[LB+1] ? lq_hn : ck_lt[mp_ck];
                lc  <= lq_mk[LB+1] ? '0 : lq_mk[LB:0];
            end else begin
                ltw <= ltw + (LB+2)'(dsp0 && lqn0) + (LB+2)'(dsp1 && lqn1);
                lc  <= lc + (LB+1)'(dsp0 && lqn0) + (LB+1)'(dsp1 && lqn1) - (LB+1)'(lq_pop);
            end
        end
    end

    // ------------------------------------------------------------------ CSRs, traps, Xjfnn
    rv32i_csr #(.M_EXT(M_EXT), .NN_EXT(NN_EXT), .DEBUG(1'b0), .MMU(1'b0), .A_EXT(1'b0),
                .F_EXT(1'b0), .HART_ID(HART_ID)) u_csr (
        .clk         (clk),
        .rst_n       (rst_n),
        .csr_en      (ser_go && rob_sk[h0] == 2'd0),
        .csr_op      (ser_ins[14:12]),
        .csr_addr    (ser_ins[31:20]),
        .csr_zimm    (ser_ins[19:15]),
        .csr_src     (av[4]),
        .csr_rdata   (csr_rdata),
        .trap        (trap),
        .trap_irq    (irq_take),
        .trap_code   (irq_take ? irq_code : rob_cause[h0]),
        .trap_pc     (rob_pc[h0]),
        .trap_tval   (irq_take ? 32'd0 : rob_val[h0]),
        .exc_code    (rob_cause[h0]),
        .mret        (ser_go && rob_sk[h0] == 2'd1),
        .sret        (1'b0),
        .retire      (c0),
        .retire2     (c1),
        .irq_soft    (irq_soft),
        .irq_timer   (irq_timer),
        .irq_ext     (irq_ext),
        .mtime       (mtime),
        .irq_pending (irq_pending),
        .irq_code    (irq_code),
        .trap_vector (trap_vector),
        .mepc_o      (mepc),
        .sepc_o      (),
        .priv        (priv),
        .dpriv       (),
        .satp_mode   (),
        .satp_ppn    (),
        .st_sum      (),
        .st_mxr      (),
        .st_tvm      (),
        .st_tw       (),
        .st_tsr      (),
        .cnt_en      (cnt_en),
        .dbg_resume  (1'b0),
        .fp_flags    (5'd0),
        .fp_dirty    (1'b0),
        .fs_off      (),
        .frm         (),
        .v_retire    (1'b0),
        .v_kill      (1'b0),
        .v_vk        (7'd0),
        .v_wrote     (1'b0),
        .v_setvl     (1'b0),
        .v_nvl       (8'd0),
        .v_nvtype    (8'd0),
        .v_nvill     (1'b0),
        .v_sat       (1'b0),
        .vs_off      (),
        .vl          (),
        .vtype       (),
        .vill        (),
        .vstart      (),
        .vxrm        (),
        .dbg_mode    (1'b0),
        .dbg_enter   (1'b0),
        .dbg_cause   (3'd0),
        .dbg_hit     ('0),
        .dbg_csr_go  (1'b0),
        .dbg_csr_wr  (1'b0),
        .dbg_csr_addr(12'd0),
        .dbg_csr_wdata(32'd0),
        .dbg_csr_rdata(),
        .dbg_csr_err (),
        .dcsr_step   (),
        .dcsr_ebreakm(),
        .trig_x      (),
        .trig_st     (),
        .trig_ld     (),
        .trig_addr   ()
    );

    generate
        if (NN_EXT) begin : g_nnu
            rv32i_nnu u_nnu (
                .clk     (clk),
                .rst_n   (rst_n),
                .req     (ser_nn),
                .op      (ser_ins[14:12]),
                .idx     (ser_ins[26:25]),
                .hold    (1'b0),
                .advance (!ser_nn || ser_c),
                .commit  (ser_nn && ser_c),
                .a       (av[4]),
                .b       (av[5]),
                .busy    (nnu_busy),
                .result  (nnu_result)
            );
        end else begin : g_no_nnu
            assign nnu_busy   = 1'b0;
            assign nnu_result = '0;
        end
    endgenerate

`ifdef OOO_STATS
    // simulation only: where the cycles go, printed at the end (docs/out_of_order.md)
    longint st_cyc, st_ret, st_c2, st_c1, st_c0, st_mp, st_fl, st_dr, st_disp2, st_disp1, st_rob_full,
            st_iq_full, st_lq_full, st_ck_full, st_r_empty, st_alu2, st_head_ld, st_head_mdu,
            st_head_alu, st_head_st, st_head_ser, st_ld_blk;
    initial begin
        st_cyc = 0; st_ret = 0; st_c2 = 0; st_c1 = 0; st_c0 = 0; st_mp = 0; st_fl = 0; st_dr = 0;
        st_disp2 = 0; st_disp1 = 0; st_rob_full = 0; st_iq_full = 0; st_lq_full = 0; st_ck_full = 0;
        st_r_empty = 0; st_alu2 = 0; st_head_ld = 0; st_head_mdu = 0; st_head_alu = 0; st_head_st = 0;
        st_head_ser = 0; st_ld_blk = 0;
    end
    always_ff @(posedge clk) if (rst_n) begin
        st_cyc <= st_cyc + 1;
        st_ret <= st_ret + longint'(c0) + longint'(c1);
        if (c1) st_c2 <= st_c2 + 1; else if (c0) st_c1 <= st_c1 + 1; else begin
            st_c0 <= st_c0 + 1;
            if (cnt != '0 && !rob_done[h0]) begin
                if (rob_ser[h0]) st_head_ser <= st_head_ser + 1;
                else if (rob_st[h0]) st_head_st <= st_head_st + 1;
                else if (rob_ins[h0][6:0] == OP_LOAD) st_head_ld <= st_head_ld + 1;
                else if (rob_ins[h0][6:0] == OP_RTYPE && rob_ins[h0][25]) st_head_mdu <= st_head_mdu + 1;
                else st_head_alu <= st_head_alu + 1;
            end
        end
        if (mp_q) st_mp <= st_mp + 1;
        if (fl_q) st_fl <= st_fl + 1;
        if (dr_q) st_dr <= st_dr + 1;
        if (dsp1) st_disp2 <= st_disp2 + 1; else if (dsp0) st_disp1 <= st_disp1 + 1;
        else if (!r_q[0].v) st_r_empty <= st_r_empty + 1;
        else if (!stop) begin
            if (rob_free == '0) st_rob_full <= st_rob_full + 1;
            else if (iqn0 && !iq_f1) st_iq_full <= st_iq_full + 1;
            else if (lqn0 && lq_free == '0) st_lq_full <= st_lq_full + 1;
            else if (brn0 && !ck_any) st_ck_full <= st_ck_full + 1;
        end
        if (s0_go && s1_go) st_alu2 <= st_alu2 + 1;
    end
    final begin
        $display("OOO_STATS cycles %0d retired %0d (IPC %0.3f)", st_cyc, st_ret, real'(st_ret) / real'(st_cyc));
        $display("OOO_STATS commit: 2 %0d, 1 %0d, 0 %0d (head waiting on: load %0d, M %0d, ALU/branch %0d, store %0d, serial %0d)",
                 st_c2, st_c1, st_c0, st_head_ld, st_head_mdu, st_head_alu, st_head_st, st_head_ser);
        $display("OOO_STATS dispatch: 2 %0d, 1 %0d, nothing to dispatch %0d; full: ROB %0d, IQ %0d, LSQ %0d, checkpoints %0d",
                 st_disp2, st_disp1, st_r_empty, st_rob_full, st_iq_full, st_lq_full, st_ck_full);
        $display("OOO_STATS redirects: mispredict %0d, flush %0d, decode %0d; both ALUs busy %0d",
                 st_mp, st_fl, st_dr, st_alu2);
    end
`endif

`ifdef OOO_DEBUG
    always_ff @(posedge clk) if (rst_n) begin
        if (dsp0) $display("%0t D t%0d %08h %08h cls%0d s1 r%0d h%0d t%0d s2 r%0d h%0d t%0d", $time, tg[0], r_q[0].pc, r_q[0].instr, r_q[0].cls,
                           ns[0].rdy, ns[0].have, ns[0].tag, ns[1].rdy, ns[1].have, ns[1].tag);
        if (dsp1) $display("%0t D t%0d %08h %08h cls%0d s1 r%0d h%0d t%0d s2 r%0d h%0d t%0d", $time, tg[1], r_q[1].pc, r_q[1].instr, r_q[1].cls,
                           ns[2].rdy, ns[2].have, ns[2].tag, ns[3].rdy, ns[3].have, ns[3].tag);
        for (int k = 0; k < 4; k++) if (cdb_v[k]) $display("%0t C%0d t%0d %08h", $time, k, cdb_tag[k], cdb_val[k]);
        if (m_v && !mem_stall) $display("%0t M %s t%0d %08h %08h", $time, m_ld ? "ld" : "st", m_tag, m_addr, m_wd);
        if (ag_go) $display("%0t A t%0d %08h", $time, lq[ag_i].tag, ag_addr);
        if (mp_q) $display("%0t MP t%0d -> %08h", $time, mp_tag, mp_tgt);
        if (fl_q) $display("%0t FL -> %08h", $time, fl_tgt);
        if (dr_q) $display("%0t DR -> %08h", $time, dr_tgt);
        if (s0_go) $display("%0t S0 t%0d", $time, iq[p0].tag);
        $write("   LQ h%0d t%0d c%0d:", lh, lt, lc);
        for (int i = 0; i < LQ_N; i++) $write(" %0d:%s%s t%0d%s%s", i, lq[i].v ? "v" : "-", lq[i].st ? "S" : "L", lq[i].tag, lq[i].av ? "a" : "", lq[i].cm ? "c" : "");
        $write("  ROB h%0d t%0d n%0d\n", head, tail, cnt);
        if (s1_go) $display("%0t S1 t%0d", $time, iq[p1].tag);
    end
`endif

`ifdef RV_TRACE
    // simulation only: every instruction that commits (in program order), every trap
    bit rv_trace;
    initial rv_trace = $test$plusargs("rvtrace");
    always_ff @(posedge clk) if (rst_n && rv_trace) begin
        if (c0) $display("R %08h %08h p%0d", rob_pc[h0], rob_ins[h0], priv);
        if (c1) $display("R %08h %08h p%0d", rob_pc[h1], rob_ins[h1], priv);
        if (trap)
            $display("T %08h cause %0d%s tval %08h -> %08h", rob_pc[h0],
                     irq_take ? irq_code : rob_cause[h0], irq_take ? " irq" : "",
                     irq_take ? 32'd0 : rob_val[h0], trap_vector);
    end
`endif

endmodule
