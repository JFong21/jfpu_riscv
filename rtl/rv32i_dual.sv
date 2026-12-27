// dual-issue in-order rv32i(m) datapath: up to two instructions leave ID, go through EX, MEM and
// WB, and retire each cycle. rv32i_core builds it instead of rv32i_datapath with ISSUE = 2
// (docs/dual_issue.md). Same five stages, same rules for traps, interrupts, load-use, the M
// unit, the branch predictor and the bus; this header only says what is different.
//
// Two slots, two lanes. ID takes a pair of instructions from the fetch queue, slot 0 the older. ID decides how
// many leave this cycle (n, 0 to 2): slot 0 goes to lane 0, and slot 1 to lane 1 if the pair may
// issue together. Each lane has its own ALU, branch compare and jump-target adder, forwarding
// muxes and pipeline registers (lane0_*/lane1_* in ID/EX, EX/MEM, MEM/WB). The things there is
// one of are shared, and the instruction that uses them can be in either lane: the data bus
// (one load or store a pair), the M unit (one M instruction), and the redirect (one branch or
// jump). Which lane has each is a flop decided in ID (ml_q, md_q, ct_q), so it only ever steers
// muxes from a flop.
//
// A pair issues together when (pair_ok):
//   - neither is "solo": SYSTEM (CSR access, ecall, ebreak, mret, wfi), FENCE, custom-0 (Xjfnn),
//     or illegal. Those always go alone, in lane 0, as on the single-issue core
//   - at most one load/store, one M instruction, one branch/jump between them
//   - slot 1 does not read slot 0's rd (RAW), and they don't write the same rd (WAW)
//   - if slot 1 is a load or store, slot 0 is not a branch or jump: so whenever lane 1 can trap,
//     lane 0 is not something that redirects, and the redirect select stays early (see "traps")
//   - slot 1's branch prediction is usable (no replay in lane 1)
// The queue holds the predicted path, so a branch predicted taken can pair with the instruction
// at its target.
//
// Fetch: the instruction memory has two read ports (rv32i_instr_mem RD2). IF reads pc and
// pc + 4, and the branch predictor looks both up (rv32i_btb PORTS = 2). The words go into a
// QDEPTH-entry fetch queue, and ID takes its slots from the queue's head (or straight from the block
// RAM when the queue is short). So the fetch address depends only on flops and on EX's
// redirect, never on how many instructions ID issues: that decision comes late in the cycle,
// from decoding two raw instruction words, and steering fetch with it was the dual core's
// longest path (guide 48).
//
// Traps stay precise. An interrupt goes on the pair as a whole (both killed, mepc = lane 0's pc),
// like the single-issue core takes it on the instruction in EX. An exception in lane 0 kills
// both. An exception in lane 1 (a misaligned load/store, jump or taken-branch target: nothing
// else can be paired) lets lane 0 retire and traps with mepc = lane 1's pc. A branch or jump in
// lane 0 that redirects kills lane 1. Lane 1 only exists in EX when lane 0 does.
//
// Not supported (rv32i_core stops with an error): IMEM_SYNC = 0, DEBUG, the caches, MMU, A_EXT,
// F_EXT, HARTS > 1. Everything else the single-issue core has works the same.

module rv32i_dual import rv32i_pkg::*; #(
    parameter IMEM_SYNC = 1,
    parameter DMEM_SYNC = 0,
    parameter bit M_EXT = 1'b1,
    parameter bit NN_EXT = 1'b1,
    parameter int BTB_ENTRIES = 32,
    parameter int HART_ID = 0,
    parameter int QDEPTH = 8,        // fetch queue entries (a power of two, 4 or more; 8: guide 48)
    parameter logic [31:0] IO_BASE    = 32'h1000_0000,
    parameter logic [31:0] IO_MASK    = 32'hF000_0000,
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
    input  logic [31:0]  dmem_rdata,        // the WB-stage load's data
    output logic [2:0]   dmem_dec,          // dmem_addr's slave {timer, IO, 0}, from a flop
    output logic [2:0]   funct3,
    input  logic         mem_stall,

    input  logic         irq_soft,
    input  logic         irq_timer,
    input  logic         irq_ext,
    input  logic [63:0]  mtime
);

    localparam logic [31:0] NOP = 32'h0000_0013;

    // what this datapath can't do, refused at elaboration (rv32i_core checks its own options).
    // The queue's pointers wrap by overflowing and its one-hot heads rotate by two, so QDEPTH
    // must be a power of two, 4 or more
    if (!IMEM_SYNC) begin : g_imem_bad
        $fatal(1, "rv32i_dual: needs IMEM_SYNC = 1 (two words a cycle from a block RAM)");
    end
    if (QDEPTH < 4 || (QDEPTH & (QDEPTH - 1)) != 0) begin : g_qdepth_bad
        $fatal(1, "rv32i_dual: QDEPTH must be a power of two, 4 or more");
    end

    // ------------------------------------------------------------------ pipeline records

    typedef struct packed {
        logic        v;
        logic [31:0] pc, pc_plus_4, rs1_val, rs2_val, imm, instr;
        logic [4:0]  rs1, rs2, rd;
        logic [2:0]  funct3;
        logic [3:0]  ALUOp;
        logic        ALUSrcA, ALUSrcB, RegWrite, MemRead, MemWrite, Branch, Jump, JumpSrc;
        logic [1:0]  WBSel;
        logic        uses_rs1, uses_rs2;
        logic        Mdu, Nn, Csr, Mret, Trap;
        logic [3:0]  TrapCause;
        logic        bp_hit, bp_pt, bp_rp, bp_ok;
        logic [1:0]  bp_ctr;
    } lane_t;                       // ID/EX, one lane

    typedef struct packed {
        logic        v, RegWrite, ld;
        logic [4:0]  rd;
        logic [1:0]  WBSel;
        logic [31:0] res;
    } wl_t;                         // EX/MEM and MEM/WB, one lane (ld: a load, data in WB)

    lane_t       x_q [2], x_d [2];
    wl_t         m_q [2], m_d [2], w_q [2];
    logic        ml_q, md_q, ct_q;  // which lane holds the load/store, M op, branch/jump
    // EX/MEM's memory access (the load/store lane's)
    logic        mm_re, mm_we;
    logic [31:0] mm_addr, mm_wdata;
    logic [2:0]  mm_f3, mm_dec;
    logic [31:0] mm_a;              // the load/store lane's address, in EX

    // ------------------------------------------------------------------ control signals
    logic        hold, load_use, ex_busy, mdu_busy, nnu_busy, redirect_any;
    logic [31:0] redirect_any_target;
    logic        pair_ok;
    logic [31:0] wb_data [2];

    // ------------------------------------------------------------------ IF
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

    // Fetch runs ahead of ID through a small queue (QN entries), so the address fetch sends to
    // the block RAM never waits on ID's pairing decision: that decision only moves the queue's
    // head. Each cycle fetch reads pc and pc + 4 if the queue is sure to have room for both
    // (counting the pair arriving from last cycle's fetch, and assuming ID takes nothing), and
    // goes on at the predicted next pc. A word predicted taken ends its fetch: the one after it
    // is dropped and the next fetch is at the target, so the queue holds the predicted path
    // and a taken branch can pair with the instruction at its target.
    // ID takes its two slots from the head of the queue, or straight from the arriving pair
    // when the queue has fewer than two (so a redirect still costs two cycles, as before).
    localparam int QN = QDEPTH;
    localparam int QB = $clog2(QN);
    typedef struct packed {
        logic [31:0] pc, instr;
        logic        bp_hit, bp_taken;
        logic [1:0]  bp_ctr;
        logic [18:0] bp_off;
    } fe_t;
    fe_t         q [QN];
    logic [QB-1:0] qh;              // head
    logic [QB:0] qc;                // entries held
    logic        f_v;               // a fetch from last cycle arrives now
    fe_t         fa, fb;            // the arriving pair (fb only when fa wasn't predicted taken)
    logic [31:0] f_pc;
    logic        fa_hit, fa_taken, fb_hit, fb_taken;
    logic [1:0]  fa_ctr, fb_ctr;
    logic [18:0] fa_off, fb_off;
    logic [QB:0] arr_n, avail;
    logic        fetch_en, red;
    logic [1:0]  n_pop;

    assign red      = redirect_any && !hold;              // a held EX redirects nothing
    assign arr_n    = !f_v ? '0 : fa_taken ? (QB+1)'(1) : (QB+1)'(2);
    // avail = qc + arr_n, what ID can take this cycle, kept as a flop of its own (av_q) so the
    // slot valids and fetch_en come straight from it
    logic [QB:0] av_q, arr_nx;
    assign avail    = av_q;
    assign fetch_en = av_q <= (QB+1)'(QN - 2);
    assign arr_nx   = !(fetch_en && !red) ? '0 : la_taken ? (QB+1)'(1) : (QB+1)'(2);   // next arr_n

    logic [31:0] pc_next;
    always_comb begin
        if (red)            pc_next = redirect_any_target;
        else if (!fetch_en) pc_next = pc;
        else                pc_next = la_taken ? la_target : lb_taken ? lb_target : pc8;
    end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) pc <= 32'd0;
        else        pc <= pc_next;

    assign imem_addr  = pc;
    assign imem_addr2 = pc4;

    // what fetch looked up, a cycle later with its words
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

    // ID's two slots: the queue's head, then the arriving pair
    fe_t  sl [2];
    logic sl_v [2];
    // (the selects are flops of their own, set with qc, so the instruction words reach decode
    // through the fewest levels)
    logic s0_q, s1_q, s1_fa;        // slot 0 from the queue; slot 1 from the queue / from fa
    // the head and the entry after it, one-hot (hs0, hs1): an AND-OR read straight from flops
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

    // the queue: the arriving pair is written at the tail (fetch made sure it fits), and ID's
    // slots leave from the head. A redirect empties it
    assign n_pop = (hold || red || !sl_v[0]) ? 2'd0 : pair_ok ? 2'd2 : 2'd1;
    // the new count, picked among precomputed ones (n_pop comes late, from pair_ok and hold)
    logic [QB:0] av_next, av_k0, av_k1, av_k2;
    logic [QB:0] av_m1, av_m2;
    assign av_m1   = avail - (QB+1)'(1);
    assign av_m2   = avail - (QB+1)'(2);
    assign av_next = n_pop == 2'd0 ? avail : n_pop == 2'd1 ? av_m1 : av_m2;
    // next cycle's avail for each pop count, ready before pair_ok and hold pick one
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
            // (each picked among the three pop counts' answers, so pair_ok only drives the pick)
            s0_q  <= n_pop == 2'd0 ? avail != '0         : n_pop == 2'd1 ? av_m1 != '0         : av_m2 != '0;
            s1_q  <= n_pop == 2'd0 ? avail >= (QB+1)'(2) : n_pop == 2'd1 ? av_m1 >= (QB+1)'(2) : av_m2 >= (QB+1)'(2);
            s1_fa <= n_pop == 2'd0 ? avail == (QB+1)'(1) : n_pop == 2'd1 ? av_m1 == (QB+1)'(1) : av_m2 == (QB+1)'(1);
        end
    end

    // ------------------------------------------------------------------ ID
    logic [31:0] id_instr [2], id_raw [2], imm [2], rv [4];
    logic [4:0]  ra [4];
    logic [3:0]  ALUOp [2];
    logic [2:0]  imm_fmt [2];
    logic [1:0]  WBSel [2];
    logic        ALUSrcA [2], ALUSrcB [2], RegWrite [2], MemRead [2], MemWrite [2];
    logic        Branch [2], Jump [2], JumpSrc [2], uses_rs1 [2], uses_rs2 [2];
    logic        Mdu [2], Nn [2], Csr [2], Mret [2], Ecall [2], Ebreak [2], Illegal [2];
    logic        bp_ok [2], solo [2], is_mem [2], is_ct [2];
    logic [1:0]  priv;
    logic [2:0]  cnt_en;

    assign id_raw[0]   = sl[0].instr;
    assign id_raw[1]   = sl[1].instr;
    assign id_instr[0] = sl_v[0] ? sl[0].instr : NOP;
    assign id_instr[1] = sl_v[1] ? sl[1].instr : NOP;

    for (genvar k = 0; k < 2; k++) begin : g_dec
        logic Sret_u, Sfence_u, CsrFl_u, Amo_u, Fpu_u, FpWr_u, FpLd_u, FpSt_u, FpAny_u, FpDyn_u;
        logic [4:0] FpOp_u;
        rv32i_control_unit #(.M_EXT(M_EXT), .NN_EXT(NN_EXT), .FENCEI(1'b0), .MMU(1'b0),
                             .A_EXT(1'b0), .F_EXT(1'b0)) u_ctrl (
            .opcode   (id_instr[k][6:0]), .funct3 (id_instr[k][14:12]), .funct7 (id_instr[k][31:25]),
            .instr    (id_instr[k]), .priv (priv), .tvm (1'b0), .tw (1'b0), .tsr (1'b0),
            .cnt_en   (cnt_en),
            .Sret     (Sret_u), .Sfence (Sfence_u), .CsrFl (CsrFl_u), .Amo (Amo_u),
            .ALUOp    (ALUOp[k]), .ALUSrcA (ALUSrcA[k]), .ALUSrcB (ALUSrcB[k]), .imm_fmt (imm_fmt[k]),
            .RegWrite (RegWrite[k]), .MemRead (MemRead[k]), .MemWrite (MemWrite[k]), .WBSel (WBSel[k]),
            .Branch   (Branch[k]), .Jump (Jump[k]), .JumpSrc (JumpSrc[k]),
            .uses_rs1 (uses_rs1[k]), .uses_rs2 (uses_rs2[k]),
            .Mdu      (Mdu[k]), .Nn (Nn[k]), .Csr (Csr[k]), .Mret (Mret[k]),
            .Ecall    (Ecall[k]), .Ebreak (Ebreak[k]),
            .Fpu      (Fpu_u), .FpOp (FpOp_u), .FpWr (FpWr_u), .FpLd (FpLd_u), .FpSt (FpSt_u),
            .FpAny    (FpAny_u), .FpDyn (FpDyn_u),
            .Vec      (), .VecMem (), .VecAny (),
            .Illegal  (Illegal[k])
        );
        rv32i_imm_gen u_imm (.instr (id_instr[k]), .imm_format (imm_fmt[k]), .imm_out (imm[k]));

        // the prediction is usable only for a branch or jal with the offset it was made with
        // (rv32i_datapath has the reasoning; straight off the instruction bits here too)
        logic        isb, isj;
        logic [20:1] bimm, jimm;
        assign isb  = id_instr[k][6:0] == OP_BRANCH && id_instr[k][14:13] != 2'b01;
        assign isj  = id_instr[k][6:0] == OP_JAL;
        assign bimm = {{9{id_instr[k][31]}}, id_instr[k][7], id_instr[k][30:25], id_instr[k][11:8]};
        assign jimm = {id_instr[k][31], id_instr[k][19:12], id_instr[k][20], id_instr[k][30:21]};
        assign bp_ok[k] = (isb && bimm[20:2] == sl[k].bp_off && !bimm[1]) ||
                          (isj && jimm[20:2] == sl[k].bp_off && !jimm[1]);

        assign solo[k]   = id_instr[k][6:0] == OP_SYSTEM || id_instr[k][6:0] == OP_FENCE ||
                           id_instr[k][6:0] == OP_CUSTOM0 || Illegal[k];
        assign is_mem[k] = MemRead[k] || MemWrite[k];
        assign is_ct[k]  = Branch[k] || Jump[k];

        assign ra[2*k]   = id_raw[k][19:15];
        assign ra[2*k+1] = id_raw[k][24:20];

        // what this slot puts into its ID/EX lane
        assign x_d[k] = '{
            v:         sl_v[k],
            pc:        sl[k].pc,
            pc_plus_4: sl[k].pc + 32'd4,
            rs1_val:   rv[2*k],
            rs2_val:   rv[2*k+1],
            imm:       imm[k],
            instr:     id_instr[k],
            rs1:       id_raw[k][19:15],
            rs2:       id_raw[k][24:20],
            rd:        id_instr[k][11:7],
            funct3:    id_instr[k][14:12],
            ALUOp:     ALUOp[k],
            ALUSrcA:   ALUSrcA[k],
            ALUSrcB:   ALUSrcB[k],
            RegWrite:  RegWrite[k],
            MemRead:   MemRead[k],
            MemWrite:  MemWrite[k],
            Branch:    Branch[k],
            Jump:      Jump[k],
            JumpSrc:   JumpSrc[k],
            WBSel:     WBSel[k],
            uses_rs1:  uses_rs1[k],
            uses_rs2:  uses_rs2[k],
            Mdu:       Mdu[k],
            // the solo kinds never reach lane 1 (pair_ok), so they are built for lane 0 only
            Nn:        k == 0 && Nn[k],
            Csr:       k == 0 && Csr[k],
            Mret:      k == 0 && Mret[k],
            Trap:      k == 0 && (Illegal[k] || Ecall[k] || Ebreak[k]),
            TrapCause: Illegal[k] ? EXC_ILLEGAL : Ebreak[k] ? EXC_EBREAK : EXC_ECALL,
            bp_hit:    sl[k].bp_hit,
            bp_pt:     sl[k].bp_taken &&  bp_ok[k],
            bp_rp:     k == 0 && sl[k].bp_taken && !bp_ok[k],
            bp_ok:     bp_ok[k],
            bp_ctr:    sl[k].bp_ctr
        };
    end

    // can the pair go together? (see the header)
    logic raw, waw;
    assign raw = RegWrite[0] && id_instr[0][11:7] != 5'd0 &&
                 ((uses_rs1[1] && id_raw[1][19:15] == id_instr[0][11:7]) ||
                  (uses_rs2[1] && id_raw[1][24:20] == id_instr[0][11:7]));
    assign waw = RegWrite[0] && RegWrite[1] && id_instr[0][11:7] != 5'd0 &&
                 id_instr[0][11:7] == id_instr[1][11:7];
    assign pair_ok = sl_v[1] && !solo[0] && !solo[1] &&
                     !(is_mem[0] && is_mem[1]) && !(Mdu[0] && Mdu[1]) && !(is_ct[0] && is_ct[1]) &&
                     !(is_mem[1] && is_ct[0]) && !raw && !waw &&
                     !(sl[1].bp_taken && !bp_ok[1]);

    rv32i_regfile2 u_regfile (
        .clk (clk), .rst_n (rst_n),
        .we0 (w_q[0].RegWrite && !mem_stall), .rd0 (w_q[0].rd), .wd0 (wb_data[0]),
        .we1 (w_q[1].RegWrite && !mem_stall), .rd1 (w_q[1].rd), .wd1 (wb_data[1]),
        .ra  (ra), .rv (rv)
    );

    // ID/EX: lane 0 takes slot 0, lane 1 slot 1 if the pair goes together. A bubble clears the
    // lane. While EX holds, both lanes take what WB writes to their sources (operand refresh,
    // as rv32i_datapath does for a load; here for every hold, since the other instruction of a
    // pair may sit in EX while an M instruction works and the forwarding paths drain meanwhile)
    logic id_ex_en, id_ex_bub, go0, go1;
    assign id_ex_en  = !hold;
    assign id_ex_bub = redirect_any;
    assign go0       = !id_ex_bub;
    assign go1       = !id_ex_bub && pair_ok;

    function automatic lane_t refresh(input lane_t l, input wl_t w0, input logic [31:0] d0,
                                      input wl_t w1, input logic [31:0] d1);
        lane_t r = l;
        if (w0.RegWrite && w0.rd != 5'd0 && w0.rd == l.rs1) r.rs1_val = d0;
        if (w0.RegWrite && w0.rd != 5'd0 && w0.rd == l.rs2) r.rs2_val = d0;
        if (w1.RegWrite && w1.rd != 5'd0 && w1.rd == l.rs1) r.rs1_val = d1;
        if (w1.RegWrite && w1.rd != 5'd0 && w1.rd == l.rs2) r.rs2_val = d1;
        return r;
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            x_q[0] <= '0;
            x_q[1] <= '0;
            ml_q   <= 1'b0;
            md_q   <= 1'b0;
            ct_q   <= 1'b0;
        end else if (id_ex_en) begin
            // each lane takes its slot's fields whatever happens; only the bits that make it do
            // something are cleared for a bubble (a redirect) or a lane 1 that doesn't issue.
            // Both come late (the branch compare, pair_ok), so they drive a narrow mux
            x_q[0]           <= x_d[0];
            x_q[0].v         <= go0 && x_d[0].v;
            x_q[0].RegWrite  <= go0 && x_d[0].RegWrite;
            x_q[0].MemRead   <= go0 && x_d[0].MemRead;
            x_q[0].MemWrite  <= go0 && x_d[0].MemWrite;
            x_q[0].Branch    <= go0 && x_d[0].Branch;
            x_q[0].Jump      <= go0 && x_d[0].Jump;
            x_q[0].Mdu       <= go0 && x_d[0].Mdu;
            x_q[0].Nn        <= go0 && x_d[0].Nn;
            x_q[0].Csr       <= go0 && x_d[0].Csr;
            x_q[0].Mret      <= go0 && x_d[0].Mret;
            x_q[0].Trap      <= go0 && x_d[0].Trap;
            x_q[0].bp_pt     <= go0 && x_d[0].bp_pt;
            x_q[0].bp_rp     <= go0 && x_d[0].bp_rp;
            x_q[1]           <= x_d[1];
            x_q[1].v         <= go1;
            x_q[1].RegWrite  <= go1 && x_d[1].RegWrite;
            x_q[1].MemRead   <= go1 && x_d[1].MemRead;
            x_q[1].MemWrite  <= go1 && x_d[1].MemWrite;
            x_q[1].Branch    <= go1 && x_d[1].Branch;
            x_q[1].Jump      <= go1 && x_d[1].Jump;
            x_q[1].Mdu       <= go1 && x_d[1].Mdu;
            x_q[1].bp_pt     <= go1 && x_d[1].bp_pt;
            ml_q             <= go1 && is_mem[1];
            md_q             <= go1 && Mdu[1];
            ct_q             <= go1 && is_ct[1];
        end else if (!mem_stall) begin
            x_q[0] <= refresh(x_q[0], w_q[0], wb_data[0], w_q[1], wb_data[1]);
            x_q[1] <= refresh(x_q[1], w_q[0], wb_data[0], w_q[1], wb_data[1]);
        end
    end

    // ------------------------------------------------------------------ EX
    // forwarding: EX/MEM before MEM/WB before the register value. Within a stage the two lanes
    // never write the same register, so their order doesn't matter. With DMEM_SYNC nothing
    // forwards a load out of WB (load_use waits instead), so WB forwards ex_result, keeping the
    // block RAM's read off the EX paths (rv32i_datapath has the reasoning)
    logic [31:0] wbf [2];
    assign wbf[0] = DMEM_SYNC ? w_q[0].res : wb_data[0];
    assign wbf[1] = DMEM_SYNC ? w_q[1].res : wb_data[1];

    function automatic logic hits(input wl_t w, input logic [4:0] r);
        return w.RegWrite && w.rd != 5'd0 && w.rd == r;
    endfunction
    function automatic logic [31:0] fwd(input logic [4:0] r, input logic [31:0] dflt);
        if      (hits(m_q[0], r)) return m_q[0].res;
        else if (hits(m_q[1], r)) return m_q[1].res;
        else if (hits(w_q[0], r)) return wbf[0];
        else if (hits(w_q[1], r)) return wbf[1];
        else                      return dflt;
    endfunction
    // load-use: a lane reads a load's rd while the load is in MEM (or in WB, DMEM_SYNC)
    function automatic logic ld_hit(input lane_t l, input wl_t w);
        return w.ld && w.rd != 5'd0 &&
               ((l.uses_rs1 && w.rd == l.rs1) || (l.uses_rs2 && w.rd == l.rs2));
    endfunction

    logic [31:0] op_a [2], op_b [2], alu_y [2], tgt [2], ex_res [2];
    logic        bred [2], rtaken [2], ls_mis [2], jmp_mis [2], br_mis [2];
    logic [1:0]  ea [2];
    logic [31:0] csr_rdata, mdu_result, nnu_result;

    for (genvar k = 0; k < 2; k++) begin : g_ex
        assign op_a[k] = fwd(x_q[k].rs1, x_q[k].rs1_val);
        assign op_b[k] = fwd(x_q[k].rs2, x_q[k].rs2_val);

        rv32i_alu u_alu (
            .a      (x_q[k].ALUSrcA ? x_q[k].pc  : op_a[k]),
            .b      (x_q[k].ALUSrcB ? x_q[k].imm : op_b[k]),
            .alu_op (x_q[k].ALUOp),
            .result (alu_y[k])
        );
        rv32i_target_adder u_tgt (
            .pc (x_q[k].pc), .rs1 (op_a[k]), .imm (x_q[k].imm), .jumpsrc (x_q[k].JumpSrc),
            .target (tgt[k])
        );
        // the prediction folded into the compare, as in rv32i_datapath: bred is "this lane has
        // to redirect for its branch or jump"
        rv32i_branch_unit u_br (
            .a              (op_a[k]),
            .b              (op_b[k]),
            .funct3         (x_q[k].funct3 ^ {2'b00, x_q[k].bp_pt}),
            .Branch         (x_q[k].Branch),
            .Jump           (x_q[k].Jump && !x_q[k].bp_pt),
            .redirect_taken (bred[k])
        );
        assign rtaken[k]  = x_q[k].bp_pt ? !bred[k] : bred[k];
        assign ea[k]      = op_a[k][1:0] + x_q[k].imm[1:0];
        assign ls_mis[k]  = (x_q[k].MemRead || x_q[k].MemWrite) &&
                            (x_q[k].funct3[1:0] == 2'b01 ? ea[k][0] :
                             x_q[k].funct3[1:0] == 2'b10 ? |ea[k]   : 1'b0);
        assign jmp_mis[k] = x_q[k].Jump   && tgt[k][1];
        assign br_mis[k]  = x_q[k].Branch && tgt[k][1];

        // the result, everything but the ALU's chosen ahead of it (all flops)
        logic        ex_alu;
        logic [31:0] ex_side;
        assign ex_alu = !x_q[k].Csr && !(M_EXT && x_q[k].Mdu) && !(NN_EXT && x_q[k].Nn) &&
                        !x_q[k].WBSel[1];
        always_comb begin
            if (x_q[k].Csr)                 ex_side = csr_rdata;
            else if (M_EXT && x_q[k].Mdu)   ex_side = mdu_result;
            else if (NN_EXT && x_q[k].Nn)   ex_side = nnu_result;
            else if (x_q[k].WBSel[0])       ex_side = x_q[k].imm;
            else                            ex_side = x_q[k].pc_plus_4;
        end
        assign ex_res[k] = ex_alu ? alu_y[k] : ex_side;
    end

    assign load_use = (x_q[0].v && (ld_hit(x_q[0], m_q[0]) || ld_hit(x_q[0], m_q[1]) ||
                                    (DMEM_SYNC && (ld_hit(x_q[0], w_q[0]) || ld_hit(x_q[0], w_q[1]))))) ||
                      (x_q[1].v && (ld_hit(x_q[1], m_q[0]) || ld_hit(x_q[1], m_q[1]) ||
                                    (DMEM_SYNC && (ld_hit(x_q[1], w_q[0]) || ld_hit(x_q[1], w_q[1])))));
    assign ex_busy  = mdu_busy || nnu_busy;
    assign hold     = mem_stall || ex_busy || load_use;

    // ---- traps (rv32i_datapath "traps" has the single-lane story; the pair adds lane 1)
    //   l0_ok   lane 0 neither takes an interrupt, traps early, nor replays (all early)
    //   lane 1 can trap only on a misaligned access, jump or taken-branch target, and only when
    //   lane 0 isn't a branch or jump (pair_ok), so its trap never meets a lane-0 redirect
    logic ex_go, irq_pending, irq_take, early0, early1, l0_ok, alive1;
    logic early_take0, br_mis_take0, early_take1, br_mis_take1, replay0, mret_take, trap;
    logic retire0, retire1, t1;
    logic [3:0]  irq_code, exc_code0, exc_code1, exc_code, trap_code;
    logic [31:0] trap_vector, mepc, exc_tval0, trap_tval;

    assign ex_go        = x_q[0].v && !mem_stall && !ex_busy && !load_use;
    assign early0       = x_q[0].Trap || ls_mis[0] || jmp_mis[0];
    assign early1       = ls_mis[1] || jmp_mis[1];
    assign l0_ok        = !irq_pending && !x_q[0].bp_rp && !early0;
    assign alive1       = x_q[1].v && ex_go && l0_ok;

    assign irq_take     = ex_go && irq_pending;
    assign early_take0  = ex_go && !irq_pending && !x_q[0].bp_rp && early0;
    assign br_mis_take0 = ex_go && !irq_pending && !x_q[0].bp_rp && br_mis[0] && bred[0];
    assign replay0      = ex_go && !irq_pending && x_q[0].bp_rp;
    assign mret_take    = ex_go && !irq_pending && !x_q[0].bp_rp && x_q[0].Mret;
    assign early_take1  = alive1 && early1;
    assign br_mis_take1 = alive1 && br_mis[1] && bred[1];
    assign trap         = irq_take || early_take0 || br_mis_take0 || early_take1 || br_mis_take1;

    assign retire0 = ex_go && l0_ok && !(br_mis[0] && bred[0]);
    assign retire1 = alive1 && !early1 && !(br_mis[1] && bred[1]) && !bred[0];

    // the trap's pc, cause and tval: lane 1's when lane 0 goes through (early signals only)
    assign t1        = l0_ok && x_q[1].v && (early1 || br_mis[1]);
    assign exc_code0 = x_q[0].Trap                   ? x_q[0].TrapCause :
                       (jmp_mis[0] || br_mis[0])     ? EXC_IMISALIGN    :
                       x_q[0].MemWrite               ? EXC_SMISALIGN    : EXC_LMISALIGN;
    assign exc_code1 = (jmp_mis[1] || br_mis[1])     ? EXC_IMISALIGN    :
                       x_q[1].MemWrite               ? EXC_SMISALIGN    : EXC_LMISALIGN;
    assign exc_code  = t1 ? exc_code1 : exc_code0;
    assign trap_code = irq_take ? irq_code : exc_code;
    assign exc_tval0 = x_q[0].Trap ?
                           (x_q[0].TrapCause == EXC_ILLEGAL ? (x_q[0].instr[1:0] == 2'b11 ? x_q[0].instr
                                                              : {16'd0, x_q[0].instr[15:0]}) :
                            x_q[0].TrapCause == EXC_EBREAK ? x_q[0].pc : 32'd0) :
                       (jmp_mis[0] || br_mis[0]) ? tgt[0] : alu_y[0];
    assign trap_tval = irq_take ? 32'd0 :
                       t1 ? ((jmp_mis[1] || br_mis[1]) ? tgt[1] : alu_y[1]) : exc_tval0;

    // the redirect. Its selects are all early or flops: lane 1's trap and lane 0's redirect never
    // happen together, and ct_q (a flop) says whose branch or jump target it is
    // They are built from EX's contents alone, without ex_go: a held EX redirects nothing
    // (red = redirect_any && !hold in IF), so the bus wait, the busy units and load-use come in
    // once, at the end, instead of through every trap term (they were the dual core's longest
    // path: bus address -> stall -> ex_go -> trap -> redirect -> pc). Without a hold, each _e term
    // is the _take one
    logic sys_redirect, irq_e, early0_e, mret_e, replay_e, early1_e, l0_ok_e;
    assign l0_ok_e  = x_q[0].v && !irq_pending && !x_q[0].bp_rp;
    assign irq_e    = x_q[0].v && irq_pending;
    assign early0_e = l0_ok_e && early0;
    assign mret_e   = l0_ok_e && x_q[0].Mret;
    assign replay_e = x_q[0].v && !irq_pending && x_q[0].bp_rp;
    assign early1_e = l0_ok_e && !early0 && x_q[1].v && early1;
    assign sys_redirect = irq_e || early0_e || mret_e || replay_e || early1_e;
    assign redirect_any = sys_redirect || bred[0] || bred[1];
    assign redirect_any_target =
        (irq_e || early0_e || mret_e || early1_e) ? (mret_e ? mepc : trap_vector) :
        x_q[0].bp_rp                                          ? x_q[0].pc :
        (ct_q ? br_mis[1] : br_mis[0])                        ? trap_vector :
        (ct_q ? x_q[1].bp_pt : x_q[0].bp_pt)                  ? (ct_q ? x_q[1].pc_plus_4 : x_q[0].pc_plus_4) :
                                                                (ct_q ? tgt[1] : tgt[0]);

    // ---- branch predictor update: the lane with the branch or jump (one per pair), else lane 0
    // (a stale entry hitting a non-branch is dropped from lane 0 only: never happens with a
    // fixed program, and costs only cycles)
    logic u_ret, u_bj, u_match, u_taken;
    lane_t u_l;
    assign u_l     = ct_q ? x_q[1] : x_q[0];
    assign u_ret   = ct_q ? retire1 : retire0;
    assign u_taken = ct_q ? rtaken[1] : rtaken[0];
    assign u_bj    = u_l.Branch || (u_l.Jump && !u_l.JumpSrc);
    assign u_match = u_l.bp_hit && u_l.bp_ok;
    assign bpu_en   = (u_ret && (u_match || (u_bj && u_taken) || u_l.bp_hit)) || replay0;
    assign bpu_drop = replay0 || !(u_match || (u_bj && u_taken));
    assign bpu_pc   = u_l.pc;
    assign bpu_off  = u_l.imm[20:2];
    assign bpu_ctr  = !u_match ? 2'b10 :
                      u_taken  ? (u_l.bp_ctr == 2'b11 ? 2'b11 : u_l.bp_ctr + 2'b01) :
                                 (u_l.bp_ctr == 2'b00 ? 2'b00 : u_l.bp_ctr - 2'b01);

    rv32i_csr #(.M_EXT(M_EXT), .NN_EXT(NN_EXT), .DEBUG(1'b0), .MMU(1'b0), .A_EXT(1'b0),
                .F_EXT(1'b0), .HART_ID(HART_ID)) u_csr (
        .clk         (clk),
        .rst_n       (rst_n),
        .csr_en      (ex_go && x_q[0].Csr && !irq_pending && !x_q[0].bp_rp),
        .csr_op      (x_q[0].funct3),
        .csr_addr    (x_q[0].imm[11:0]),
        .csr_zimm    (x_q[0].rs1),
        .csr_src     (op_a[0]),
        .csr_rdata   (csr_rdata),
        .trap        (trap),
        .trap_irq    (irq_take),
        .trap_code   (trap_code),
        .trap_pc     (t1 && !irq_take ? x_q[1].pc : x_q[0].pc),
        .trap_tval   (trap_tval),
        .exc_code    (exc_code),
        .mret        (mret_take),
        .sret        (1'b0),
        .retire      (retire0),
        .retire2     (retire1),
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

    // ---- M extension: one M instruction a pair, in the lane md_q names
    generate
        if (M_EXT) begin : g_mdu
            rv32i_mdu u_mdu (
                .clk     (clk),
                .rst_n   (rst_n),
                .req     (md_q ? x_q[1].v && x_q[1].Mdu : x_q[0].v && x_q[0].Mdu),
                .hold    (mem_stall || load_use),
                .advance (id_ex_en),
                .op      (md_q ? x_q[1].funct3 : x_q[0].funct3),
                .a       (md_q ? op_a[1] : op_a[0]),
                .b       (md_q ? op_b[1] : op_b[0]),
                .busy    (mdu_busy),
                .result  (mdu_result)
            );
        end else begin : g_no_mdu
            assign mdu_busy   = 1'b0;
            assign mdu_result = '0;
        end
    endgenerate

    // ---- Xjfnn: solo, so always lane 0
    generate
        if (NN_EXT) begin : g_nnu
            rv32i_nnu u_nnu (
                .clk     (clk),
                .rst_n   (rst_n),
                .req     (x_q[0].v && x_q[0].Nn),
                .op      (x_q[0].funct3),
                .idx     (x_q[0].instr[26:25]),
                .hold    (mem_stall || load_use),
                .advance (id_ex_en),
                .commit  (retire0 && x_q[0].Nn),
                .a       (op_a[0]),
                .b       (op_b[0]),
                .busy    (nnu_busy),
                .result  (nnu_result)
            );
        end else begin : g_no_nnu
            assign nnu_busy   = 1'b0;
            assign nnu_result = '0;
        end
    endgenerate

    // ---- EX/MEM. Nothing goes down from a lane that doesn't retire (a trap, an interrupt, a
    // hold, a replay, or lane 0's redirect for lane 1)
    logic ret [2];
    assign ret[0] = retire0;
    assign ret[1] = retire1;
    for (genvar k = 0; k < 2; k++) begin : g_em
        assign m_d[k] = '{
            v:        ret[k],
            RegWrite: x_q[k].RegWrite && ret[k],
            ld:       x_q[k].MemRead && ret[k],
            rd:       x_q[k].rd,
            WBSel:    x_q[k].WBSel,
            res:      ex_res[k]
        };
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            m_q[0] <= '0;
            m_q[1] <= '0;
            mm_re  <= 1'b0;
            mm_we  <= 1'b0;
        end else if (!mem_stall) begin
            m_q[0] <= m_d[0];
            m_q[1] <= m_d[1];
            mm_re  <= ml_q ? x_q[1].MemRead  && retire1 : x_q[0].MemRead  && retire0;
            mm_we  <= ml_q ? x_q[1].MemWrite && retire1 : x_q[0].MemWrite && retire0;
        end
    end
    assign mm_a = ml_q ? alu_y[1] : alu_y[0];
    always_ff @(posedge clk) begin
        if (!mem_stall) begin
            mm_addr  <= mm_a;
            mm_wdata <= ml_q ? op_b[1]        : op_b[0];
            mm_f3    <= ml_q ? x_q[1].funct3  : x_q[0].funct3;
            mm_dec   <= {TIMER_EN && mm_a[31:16] == TIMER_BASE[31:16], (mm_a & IO_MASK) == IO_BASE, 1'b0};
        end
    end

    assign dmem_addr  = mm_addr;
    assign dmem_dec   = mm_dec;
    assign dmem_wdata = mm_wdata;
    assign dmem_re    = mm_re;
    assign dmem_we    = mm_we;
    assign funct3     = mm_f3;

    // ---- MEM/WB
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w_q[0] <= '0;
            w_q[1] <= '0;
        end else if (!mem_stall) begin
            w_q[0] <= m_q[0];
            w_q[1] <= m_q[1];
        end
    end
    assign wb_data[0] = w_q[0].WBSel == 2'b01 ? dmem_rdata : w_q[0].res;
    assign wb_data[1] = w_q[1].WBSel == 2'b01 ? dmem_rdata : w_q[1].res;

`ifdef DUAL_STATS
    // simulation only: where the issue slots go, printed at the end (docs/dual_issue.md). Each
    // cycle ID either holds (and why), issues 0 (empty), 1 (and why not 2) or 2
    longint st_cyc, st_n2, st_n1, st_n0, st_hold_lu, st_hold_busy, st_hold_stall, st_red, st_ret;
    longint st_solo, st_mem2, st_md2, st_ct2, st_memct, st_raw, st_waw, st_rp, st_nos1, st_empty;
    initial begin
        st_cyc = 0; st_n2 = 0; st_n1 = 0; st_n0 = 0; st_hold_lu = 0; st_hold_busy = 0; st_ret = 0;
        st_hold_stall = 0; st_red = 0; st_solo = 0; st_mem2 = 0; st_md2 = 0; st_ct2 = 0;
        st_memct = 0; st_raw = 0; st_waw = 0; st_rp = 0; st_nos1 = 0; st_empty = 0;
    end
    always_ff @(posedge clk) if (rst_n) begin
        st_cyc <= st_cyc + 1;
        st_ret <= st_ret + longint'(retire0) + longint'(retire1);
        if (mem_stall)                 st_hold_stall <= st_hold_stall + 1;
        else if (ex_busy)              st_hold_busy  <= st_hold_busy + 1;
        else if (load_use)             st_hold_lu    <= st_hold_lu + 1;
        else if (redirect_any)         st_red        <= st_red + 1;
        else if (!sl_v[0])             st_empty      <= st_empty + 1;
        else if (pair_ok)              st_n2         <= st_n2 + 1;
        else begin
            st_n1 <= st_n1 + 1;
            if (!sl_v[1])                               st_nos1  <= st_nos1 + 1;
            else if (solo[0] || solo[1])                st_solo  <= st_solo + 1;
            else if (raw)                               st_raw   <= st_raw + 1;
            else if (is_mem[0] && is_mem[1])            st_mem2  <= st_mem2 + 1;
            else if (is_ct[0] && is_ct[1])              st_ct2   <= st_ct2 + 1;
            else if (is_mem[1] && is_ct[0])             st_memct <= st_memct + 1;
            else if (Mdu[0] && Mdu[1])                  st_md2   <= st_md2 + 1;
            else if (waw)                               st_waw   <= st_waw + 1;
            else                                        st_rp    <= st_rp + 1;
        end
    end
    final begin
        $display("DUAL_STATS cycles %0d retired %0d (IPC %0.3f)", st_cyc, st_ret, real'(st_ret) / real'(st_cyc));
        $display("DUAL_STATS ID: issued 2 %0d, issued 1 %0d, empty %0d, redirect %0d, held: load-use %0d, busy %0d, bus %0d",
                 st_n2, st_n1, st_empty, st_red, st_hold_lu, st_hold_busy, st_hold_stall);
        $display("DUAL_STATS issued 1 because: no slot 1 %0d, solo %0d, RAW %0d, two mem %0d, two branch %0d, branch+mem %0d, two M %0d, WAW %0d, replay %0d",
                 st_nos1, st_solo, st_raw, st_mem2, st_ct2, st_memct, st_md2, st_waw, st_rp);
    end
`endif

`ifdef RV_TRACE
    // simulation only: every instruction that retires (lane 0 first: program order), every trap
    bit rv_trace;
    initial rv_trace = $test$plusargs("rvtrace");
    always_ff @(posedge clk) if (rst_n && rv_trace) begin
        if (retire0) $display("R %08h %08h p%0d", x_q[0].pc, x_q[0].instr, priv);
        if (retire1) $display("R %08h %08h p%0d", x_q[1].pc, x_q[1].instr, priv);
        if (trap)
            $display("T %08h cause %0d%s tval %08h -> %08h", t1 && !irq_take ? x_q[1].pc : x_q[0].pc,
                     trap_code, irq_take ? " irq" : "", trap_tval, redirect_any_target);
    end
`endif

endmodule
