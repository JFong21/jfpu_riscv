// dual-issue in-order rv32i(m) datapath: up to two instructions leave ID, go through EX, MEM and
// WB, and retire each cycle. rv32i_core builds it instead of rv32i_datapath with ISSUE = 2
// (docs/dual_issue.md). Same five stages, same rules for traps, interrupts, load-use, the M
// unit, the branch predictor and the bus; this header only says what is different.
//
// Two slots, two lanes. IF/ID holds a pair of instructions, slot 0 the older. ID decides how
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
// and a predicted-taken slot 0 has no slot 1 at all: what follows it in fetch order isn't next.
//
// Fetch: the instruction memory has two read ports (rv32i_instr_mem RD2). IF reads pc and
// pc + 4, and the branch predictor looks both up (rv32i_btb PORTS = 2). When only slot 0 issues,
// slot 1 has to become the next slot 0: the ports then read slot 1's pc and pc (the address
// after the pair) instead ("re-steer"), so the next pair is the old slot 1 and the one after it.
// With a block-RAM instruction memory the read register is IF/ID's instruction field, as on the
// single-issue core, and a hold re-reads the pair's own pcs.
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
    parameter int HART_ID = 0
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
    output logic [2:0]   funct3,
    input  logic         mem_stall,

    input  logic         irq_soft,
    input  logic         irq_timer,
    input  logic         irq_ext,
    input  logic [63:0]  mtime
);

    localparam logic [31:0] NOP = 32'h0000_0013;

    // ------------------------------------------------------------------ pipeline records
    typedef struct packed {
        logic        v;
        logic [31:0] pc;
        logic        bp_hit, bp_taken;
        logic [1:0]  bp_ctr;
        logic [18:0] bp_off;
    } slot_t;                       // IF/ID, one slot (the instruction is the BRAM's register)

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

    slot_t       s_q [2], s_d [2];
    lane_t       x_q [2], x_d [2];
    wl_t         m_q [2], m_d [2], w_q [2], w_d [2];
    logic        ml_q, md_q, ct_q;  // which lane holds the load/store, M op, branch/jump
    // EX/MEM's memory access (the load/store lane's)
    logic        mm_re, mm_we;
    logic [31:0] mm_addr, mm_wdata;
    logic [2:0]  mm_f3;

    // ------------------------------------------------------------------ control signals
    logic        hold, load_use, ex_busy, mdu_busy, nnu_busy, redirect_any;
    logic [31:0] redirect_any_target;
    logic        pair_ok, resteer;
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

    // the next pc and the IF/ID slots, by what ID does this cycle:
    //   hold      nothing moves: re-read the pair (the BRAM's register is the instruction)
    //   redirect  EX sends fetch elsewhere; IF/ID empties
    //   resteer   only slot 0 issues and slot 1 is valid: slot 1 becomes slot 0, and the word at
    //             pc (what follows it) slot 1, unless slot 1 was predicted taken (then pc already
    //             holds its target, and slot 1 stays empty this time)
    //   otherwise the pair at pc, pc + 4, as predicted
    logic [31:0] pc_next;
    always_comb begin
        if (hold)               pc_next = pc;
        else if (redirect_any)  pc_next = redirect_any_target;
        else if (resteer)       pc_next = s_q[1].bp_taken ? pc : la_taken ? la_target : pc4;
        else                    pc_next = la_taken ? la_target : lb_taken ? lb_target : pc8;
    end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) pc <= 32'd0;
        else        pc <= pc_next;

    // the read addresses don't care about a redirect (IF/ID is flushed then)
    assign imem_addr  = hold ? s_q[0].pc : resteer ? s_q[1].pc : pc;
    assign imem_addr2 = hold ? s_q[1].pc : resteer ? pc        : pc4;

    always_comb begin
        s_d = s_q;
        if (hold) begin
            s_d = s_q;
        end else if (redirect_any) begin
            s_d[0].v = 1'b0;
            s_d[1].v = 1'b0;
        end else if (resteer) begin
            s_d[0]   = s_q[1];
            s_d[1]   = '{v: !s_q[1].bp_taken, pc: pc, bp_hit: la_hit, bp_taken: la_taken,
                         bp_ctr: la_ctr, bp_off: la_off};
        end else begin
            s_d[0]   = '{v: 1'b1, pc: pc, bp_hit: la_hit, bp_taken: la_taken,
                         bp_ctr: la_ctr, bp_off: la_off};
            s_d[1]   = '{v: !la_taken, pc: pc4, bp_hit: lb_hit, bp_taken: lb_taken,
                         bp_ctr: lb_ctr, bp_off: lb_off};
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s_q[0] <= '0;
            s_q[1] <= '0;
        end else begin
            s_q[0] <= s_d[0];
            s_q[1] <= s_d[1];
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

    assign id_raw[0]   = imem_rdata;
    assign id_raw[1]   = imem_rdata2;
    assign id_instr[0] = s_q[0].v ? imem_rdata  : NOP;
    assign id_instr[1] = s_q[1].v ? imem_rdata2 : NOP;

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
        assign bp_ok[k] = (isb && bimm[20:2] == s_q[k].bp_off && !bimm[1]) ||
                          (isj && jimm[20:2] == s_q[k].bp_off && !jimm[1]);

        assign solo[k]   = id_instr[k][6:0] == OP_SYSTEM || id_instr[k][6:0] == OP_FENCE ||
                           id_instr[k][6:0] == OP_CUSTOM0 || Illegal[k];
        assign is_mem[k] = MemRead[k] || MemWrite[k];
        assign is_ct[k]  = Branch[k] || Jump[k];

        assign ra[2*k]   = id_raw[k][19:15];
        assign ra[2*k+1] = id_raw[k][24:20];

        // what this slot puts into its ID/EX lane
        assign x_d[k] = '{
            v:         s_q[k].v,
            pc:        s_q[k].pc,
            pc_plus_4: s_q[k].pc + 32'd4,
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
            bp_hit:    s_q[k].bp_hit,
            bp_pt:     s_q[k].bp_taken &&  bp_ok[k],
            bp_rp:     k == 0 && s_q[k].bp_taken && !bp_ok[k],
            bp_ok:     bp_ok[k],
            bp_ctr:    s_q[k].bp_ctr
        };
    end

    // can the pair go together? (see the header)
    logic raw, waw;
    assign raw = RegWrite[0] && id_instr[0][11:7] != 5'd0 &&
                 ((uses_rs1[1] && id_raw[1][19:15] == id_instr[0][11:7]) ||
                  (uses_rs2[1] && id_raw[1][24:20] == id_instr[0][11:7]));
    assign waw = RegWrite[0] && RegWrite[1] && id_instr[0][11:7] != 5'd0 &&
                 id_instr[0][11:7] == id_instr[1][11:7];
    assign pair_ok = s_q[1].v && !solo[0] && !solo[1] &&
                     !(is_mem[0] && is_mem[1]) && !(Mdu[0] && Mdu[1]) && !(is_ct[0] && is_ct[1]) &&
                     !(is_mem[1] && is_ct[0]) && !raw && !waw &&
                     !(s_q[1].bp_taken && !bp_ok[1]);
    // slot 1 waits for the next cycle, as slot 0
    assign resteer = s_q[1].v && !pair_ok;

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
    logic id_ex_en, id_ex_bub;
    assign id_ex_en  = !hold;
    assign id_ex_bub = redirect_any;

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
            if (id_ex_bub) begin
                x_q[0] <= '0;
                x_q[1] <= '0;
                ml_q   <= 1'b0;
                md_q   <= 1'b0;
                ct_q   <= 1'b0;
            end else begin
                x_q[0] <= x_d[0];
                x_q[1] <= pair_ok ? x_d[1] : '0;
                ml_q   <= pair_ok && is_mem[1];
                md_q   <= pair_ok && Mdu[1];
                ct_q   <= pair_ok && is_ct[1];
            end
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

    logic [31:0] op_a [2], op_b [2], alu_y [2], tgt [2], ex_res [2], ea_sum [2];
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
    logic sys_redirect;
    assign sys_redirect = irq_take || early_take0 || mret_take || replay0 || early_take1;
    assign redirect_any = sys_redirect || bred[0] || bred[1];
    assign redirect_any_target =
        (irq_take || early_take0 || mret_take || early_take1) ? (mret_take ? mepc : trap_vector) :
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
    always_ff @(posedge clk) begin
        if (!mem_stall) begin
            mm_addr  <= ml_q ? alu_y[1]       : alu_y[0];
            mm_wdata <= ml_q ? op_b[1]        : op_b[0];
            mm_f3    <= ml_q ? x_q[1].funct3  : x_q[0].funct3;
        end
    end

    assign dmem_addr  = mm_addr;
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
