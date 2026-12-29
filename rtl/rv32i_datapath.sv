// 5-stage in-order rv32i rv32i_datapath
// IMEM_SYNC has to match rv32i_instr_mem's SYNCHRONOUS - rv32i_core passes the same value to both
// data reads always come back in WB, see rv32i_dbus
//
// traps and interrupts are taken in EX, see rv32i_csr for why that is the commit point. A trap
// kills the instruction in EX (nothing it does reaches EX/MEM) and everything younger, and
// redirects fetch the same way a taken branch does. Misaligned loads, stores and jump/branch
// targets are exceptions too, found in EX from the address and target it computes
//
// M_EXT adds the M extension: rv32i_mdu computes it over several cycles while the M instruction
// waits in EX. mdu_busy holds IF/ID/EX (MEM and WB drain, EX/MEM gets bubbles), see rv32i_mdu
//
// NN_EXT adds Xjfnn, packed int8 multiply-accumulate (rv32i_nnu, docs/nn_extension.md).
// nn.mac hands its operands to the unit as it retires and never waits; nn.acc and nn.rq read
// an accumulator, so they wait in EX like an M instruction (ex_busy = mdu_busy | nnu_busy)
//
// a load's consumer waits in EX (rv32i_hazard_unit load_use), the same way an M instruction
// does: IF/ID/EX hold, MEM and WB drain, EX/MEM gets bubbles and EX commits nothing. While it
// waits, ID/EX takes whatever WB writes to its source registers (operand refresh), since the
// forwarding paths it was counting on drain away
//
// branch prediction (BTB_ENTRIES > 0): rv32i_btb looks the PC up in IF, and a predicted-taken
// branch or jal sends fetch to its target on the next cycle. EX checks every prediction and
// redirects only when it was wrong, so a correctly predicted taken branch costs nothing and a
// wrong one costs the two bubbles every taken branch used to. See docs/branch_prediction.md
//
// mem_stall (rv32i_dbus) freezes the whole pipeline for a cycle: every pipeline register
// holds, EX commits nothing (no trap, CSR write, mret or retire), and WB doesn't write the
// register file. Only the bus access that caused it moves on. See docs/interrupts.md
//
// debug (DEBUG, docs/debug.md): halting is taken in EX like an interrupt, but it neither traps
// nor redirects: the instruction in EX is killed, its pc goes to dpc, and from then on EX runs
// nothing (ex_v is low) while the older instructions in MEM and WB drain; then dbg_halted.
// Fetch just carries on meanwhile and everything it brings in is dropped in EX. Resuming is a
// redirect to dpc (trap_vector, while dbg_mode), the same as an mret. So the halt logic only
// adds early (flop) terms to the commit decisions, and nothing to the redirect select. While
// halted the debug module reads the register file through the rs2 port, writes it through
// MEM/WB (which is empty), and reaches the CSRs through rv32i_csr's dbg_csr port
//
// instruction cache (ICACHE, docs/caches.md): rv32i_core fetches from rv32i_icache, which says
// in ID whether the instruction there is really there (if_miss). A missed instruction becomes a
// bubble on its way into EX, and ID asks for its line (if_fill_req). Then fetch goes back for it:
// refetch_q, a flop, steers the next PC to the missed pc the way a predicted branch does, and
// kills whatever fetch brought into ID meanwhile. It keeps missing, and being fetched again every
// three cycles, until the line is in. So a miss only ever reaches flops in the cycle it is seen
// (ID/EX's control bits, refetch_q), and nothing that steers the PC waits on the tag compare.
// A redirect from EX is older, and wins: it drops the refetch.
//
// MMU (docs/mmu.md): S and U modes and Sv32 translation (rv32i_mmu). A translated fetch looks
// the pc up in the instruction TLB in IF; ID sees the result from flops: a miss is a refetch
// (the walker is asked for the page, like an instruction cache line), a page that may not be
// executed, or one the walk found nothing for, turns the instruction into a trap (instruction
// page fault, or access fault), and a hit gives the physical address the instruction cache
// checks its tag against. A translated load or store, and every lr/sc/amo (A_EXT), takes the
// multi-cycle path in EX ("translated loads and stores, atomics" there): it latches its
// address, looks it up in the data TLB, waits for the walker if it has to, and only then
// commits with the physical address, or traps; an amo also reads memory before it commits.
// Untranslated loads and stores (M-mode, or satp off) go through EX as before, cycle for cycle.
// sret, sfence.vma (a jump to pc + 4 that empties the TLBs) and CSR writes to satp (a refetch of
// pc + 4) round it out; rv32i_csr keeps the privilege level and decides where traps go.
//
// fence.i (FENCEI): decoded as a jump to pc + 4 (rv32i_control_unit), so everything fetched behind
// it is dropped and fetched again; it never goes in the branch predictor. Fence marks it in
// EX/MEM, where rv32i_core holds the pipeline (mem_stall) while it cleans the data cache and
// invalidates the instruction cache, before the jump's target is fetched
//
// F extension (F_EXT, docs/f_extension.md): 32 floating-point registers (fregs, flops) and
// rv32i_fpu. An F instruction that computes waits in EX while the unit works (ex_busy, like an M
// instruction); the unit reads its operands from fregs in EX, and the result goes into fregs
// (or, through the normal integer path, into rd) as the instruction retires, together with its
// flags into fflags, so the next instruction to reach EX already sees it: no forwarding, and an
// interrupt or trap taken on a waiting F instruction leaves no trace. flw is a load whose data
// WB writes into fregs (FpW down the pipe); fsw a store whose data comes from fregs in EX. The
// one hazard left is an flw still in MEM or WB whose register an F instruction in EX reads or
// writes (fp_pend): the instruction waits in EX until the flw has written it. While it waits,
// ID/EX takes what WB writes to its integer sources (operand refresh, as for a load), so an
// integer operand (fmv.w.x, fcvt.s.w, fsw's address) is still right when it goes. Two illegal
// cases are decided in EX, where their CSRs are written: any F instruction or fcsr access while
// mstatus.FS is Off, and the dynamic rounding mode while frm holds 5-7 (fp_ill)
//
// several harts (COH, rv32i_core HARTS > 1, docs/smp.md): the data caches are write-through and
// rv32i_coh invalidates lines other harts write, so plain loads and stores need nothing more.
// An amo or sc first takes the bus lock (lk_req/lk_gnt: while one hart holds it no other hart's
// write reaches memory), and waits in X_LOOK until it has held it two cycles (so every write
// taken before the lock has been snooped) and none of its own stores is still on the way
// (wt_idle, and none in MEM). Only then does X_LOOK check the reservation, and an amo read and
// write, or an sc's store, happen with nobody else writing; the lock is let go once that store is
// taken for memory (rv32i_core, lk_st) or the instruction leaves EX without storing. lr waits for
// its own stores the same way, without the lock. fence waits in EX for its stores too (a
// load hit could otherwise pass a store still in the write buffer). A write by another hart to
// the reserved line (snp_v, snp_line) drops the reservation.

module rv32i_datapath import rv32i_pkg::*; #(
    parameter IMEM_SYNC = 0,
    parameter DMEM_SYNC = 0,    // only changes the hazard rules, see rv32i_hazard_unit LATE_LOAD
    parameter bit M_EXT = 1'b1,
    parameter bit NN_EXT = 1'b1,    // Xjfnn: nn.mac, nn.acc, nn.rq (rv32i_nnu)
    parameter int BTB_ENTRIES = 32, // branch target buffer size; 0 builds no predictor
    parameter bit DEBUG = 1'b0,     // halt/resume/step, register access, triggers (rv32i_dm)
    parameter bit ICACHE = 1'b0,    // fetch can miss (if_miss): rv32i_icache
    parameter bit FENCEI = 1'b0,    // fence.i is legal, and marked for MEM (Fence)
    parameter bit MMU = 1'b0,       // S and U modes, Sv32 (rv32i_mmu)
    parameter bit A_EXT = 1'b0,     // lr/sc/amo
    parameter int ITLB_ENTRIES = 8,
    parameter int DTLB_ENTRIES = 8,
    // the address map, for the MMU's checks: a translated fetch must come from the cached
    // region, and lr/sc/amo must not go to the IO window
    parameter logic [31:0] IO_BASE    = 32'h1000_0000,
    parameter logic [31:0] IO_MASK    = 32'hF000_0000,
    parameter logic [31:0] CACHE_BASE = 32'h8000_0000,
    parameter logic [31:0] CACHE_MASK = 32'hF800_0000,
    parameter int HART_ID   = 0,    // mhartid
    parameter bit COH       = 1'b0, // several harts: bus lock for atomics, snooped reservation
    parameter int SNP_ABITS = 27,   // COH: address bits of a snooped line (rv32i_core CACHE_ABITS)
    parameter bit F_EXT     = 1'b0, // F extension: single-precision floating point (rv32i_fpu)
    parameter bit V_EXT     = 1'b0, // vectors, Zve32x (rv32i_vec)
    parameter int VLANES    = 4,    // V_EXT: elements a cycle
    parameter bit RF_RESET  = 1'b1  // clear the registers at reset (0: distributed RAM, rv32i_core)
)(
    input  logic         clk,
    input  logic         rst_n,

    // Instruction memory interface
    output logic [31:0]  imem_addr,
    input  logic [31:0]  imem_rdata,

    // Data memory interface
    output logic [31:0]  dmem_addr,
    output logic [31:0]  dmem_wdata,
    output logic         dmem_re,
    output logic         dmem_we,
    input  logic [31:0]  dmem_rdata,        // the WB-stage load's data, not the MEM one's
    output logic [2:0]   funct3,
    input  logic         mem_stall,         // the bus needs another cycle: hold every stage

    // interrupt lines, each straight from a flop in clk's domain - see rv32i_csr
    input  logic         irq_soft,
    input  logic         irq_timer,
    input  logic         irq_ext,
    input  logic [63:0]  mtime,

    // debug (DEBUG), from rv32i_dm. Everything here comes from its flops
    input  logic         dbg_halt_req,      // level: halt at the next instruction to reach EX
    input  logic         dbg_resume_req,    // pulse, while halted: resume at dpc (stepping if dcsr.step)
    output logic         dbg_halted,        // halted, and everything older has finished
    output logic         dbg_resume_ack,    // pulse: resumed
    input  logic         dbg_reg_req,       // abstract register access, while halted; held until ack
    input  logic         dbg_reg_wr,
    input  logic [15:0]  dbg_reg_addr,      // regno: 0x0000-0x0fff CSRs, 0x1000-0x101f x0-x31,
                                            // 0x1020-0x103f f0-f31 (F_EXT)
    input  logic [31:0]  dbg_reg_wdata,
    output logic         dbg_reg_ack,       // pulse: done (a write lands in the register file next edge)
    output logic         dbg_reg_err,       // with ack: no such register, or read-only
    output logic [31:0]  dbg_reg_rdata,     // with ack, for a read

    // instruction cache (ICACHE): the instruction in ID wasn't in the cache (from flops and a
    // compare), and the fill request for it
    input  logic         if_miss,
    output logic         if_fill_req,
    output logic [31:0]  if_fill_addr,
    output logic         if_issue,          // the instruction in ID moves on to EX (not a miss)
    // fence.i (FENCEI): it is in MEM; rv32i_core holds mem_stall until the caches are in step
    output logic         fence_mem,

    // MMU: the instruction in ID was fetched translated (if_xl), from physical address if_pa
    // (rv32i_core checks the instruction cache tag against it); flops
    output logic         if_xl,
    output logic [31:0]  if_pa,
    // the walker's page-table reads, which rv32i_core puts on the data bus
    output logic         w_req,
    output logic [31:0]  w_addr,
    output logic         w_slot,        // the EX/MEM register takes no access or fence.i next cycle
    input  logic         w_ack,
    input  logic [31:0]  w_rdata,

    // several harts (COH): the bus lock, the snooped writes, this hart's stores all gone
    output logic         lk_req,
    input  logic         lk_gnt,
    output logic         lk_st,         // pulse: the locked amo's or sc's store goes to MEM
    input  logic         lk_wdone,      // the data cache's write is taken for memory
    input  logic         snp_v,
    input  logic [27:0]  snp_line,
    input  logic         wt_idle
);

    if_id_t  if_id_d,  if_id_q;
    id_ex_t  id_ex_d,  id_ex_q;
    ex_mem_t ex_mem_d, ex_mem_q;
    mem_wb_t mem_wb_d, mem_wb_q;

    logic        pc_en, if_id_en, if_id_flush, id_ex_en, id_ex_flush, load_use;
    logic        redirect_taken;            // the branch or jump in EX is taken
    logic        bp_redirect;               // ... and EX has to redirect for it (it wasn't predicted right)
    logic        bp_pt, bp_rp, replay_take; // see "branch prediction" in EX
    logic [31:0] redirect_target;
    logic        sys_redirect;              // a trap or mret in EX
    logic [31:0] sys_target;
    logic        redirect_any;              // either: what the PC and the flushes act on
    logic        mdu_busy;                  // the M instruction in EX has no result yet
    logic        nnu_busy;                  // the nn.acc/nn.rq in EX has no result yet
    logic        ex_busy;                   // either
    logic [31:0] redirect_any_target;
    logic [31:0] wb_data;

    // F extension state and signals (see "F extension" in EX)
    logic        fs_off, fp_pend, fp_pend_ref, fp_ill, fpu_busy, fsw_busy, fp_dirty;
    // F's decode bits beside ID/EX (rv32i_pkg id_ex_f_t), and "WB writes f[rd]" beside EX/MEM and
    // MEM/WB: flops of their own, built only with F_EXT (constant 0 without)
    id_ex_f_t    idf_d, idf_q;
    logic        emf_d, emf_q, mwf_d, mwf_q;
    logic [2:0]  frm;
    logic [4:0]  fp_flags_set;
    logic [31:0] fpu_result, frs1, frs2, frs3, st_b;

    // vector unit state and signals (see "vector unit" in EX). The V decode bits beside ID/EX
    // (idv_q: Vec, VecMem, VecAny) are flops of their own, built only with V_EXT
    logic [2:0]  idv_q;
    logic        vs_off, v_busy, v_lock, v_ill, v_exc, v_stop, v_rep, v_xill, v_quiet, v_pend;
    logic        v_mo_re, v_mo_we, v_setvl, v_nvill, v_sat, v_d_req, v_d_st, v_mo, v_bg, v_csr_wait;
    logic [3:0]  v_exc_code;
    logic [31:0] v_exc_tval, v_result, v_mo_addr, v_mo_wdata, v_d_va;
    logic [2:0]  v_mo_f3;
    logic [6:0]  v_vk, vstart;
    logic        v_wrote;
    logic [7:0]  vl, vtype, v_nvl, v_nvtype;
    logic        vill;
    logic [1:0]  vxrm;

    // debug state (see the header and "debug" in EX)
    logic        dbg_mode_q;                // from the halting instruction until the resume redirect
    logic        dbg_halted_q;
    logic        dbg_hold_rs2;              // the register file's rs2 port is the debugger's
    logic        dcsr_step, dcsr_ebreakm;
    logic [NTRIG-1:0]       trig_x, trig_st, trig_ld;
    logic [NTRIG-1:0][31:0] trig_addr;
    logic        ex_v;                      // EX holds an instruction that may run
    logic        dbg_mq;                    // in debug mode (halting or halted): EX is blocked
    logic             dbg_early, dbg_dtrig, dbg_take, ebreak_dbg, resume_take;
    logic             resume_go_q, step_armed_q, step_done_q;
    logic [NTRIG-1:0] dtrig_hit, dbg_hit;
    logic              lc_need, lc_hold, lc_q, lc_br_q;   // late checks (see there)
    logic [NTRIG-1:0]  lc_dt_q;
    logic [2:0]       dbg_cause;

    // MMU state from rv32i_csr (all flops), and the instruction TLB's lookup in IF
    logic [1:0]  priv, dpriv;
    logic        satp_mode, st_sum, st_mxr, st_tvm, st_tw, st_tsr;
    logic [21:0] satp_ppn;
    logic [2:0]  cnt_en;
    logic        i_xl, i_hit, i_pf, i_wf, i_af;
    logic [19:0] i_pa;

    // IF stage
    logic [31:0] pc, pc_next, pc_plus_4;

    rv32i_pc_reg  u_pc_reg (
        .clk       (clk       ),
        .rst_n     (rst_n     ),
        .en        (pc_en     ),
        .pc_next   (pc_next   ),
        .pc        (pc        )
    );

    // ---- branch prediction, lookup
    logic        bp_hit, bp_taken;
    logic [1:0]  bp_ctr;
    logic [18:0] bp_off;
    logic [31:0] bp_target;
    logic        bpu_en, bpu_drop;      // EX's update, see "branch prediction" in EX
    logic [1:0]  bpu_ctr;

    generate
        if (BTB_ENTRIES > 0) begin : g_btb
            rv32i_btb #(.ENTRIES(BTB_ENTRIES)) u_btb (
                .clk      (clk                    ),
                .rst_n    (rst_n                  ),
                .pc       (pc                     ),
                .hit      (bp_hit                 ),
                .taken    (bp_taken               ),
                .ctr      (bp_ctr                 ),
                .off      (bp_off                 ),
                .target   (bp_target              ),
                .pc2      ('0                     ),
                .hit2     (                       ),
                .taken2   (                       ),
                .ctr2     (                       ),
                .off2     (                       ),
                .target2  (                       ),
                .upd_en   (bpu_en                 ),
                .upd_drop (bpu_drop               ),
                .upd_pc   (id_ex_q.pc             ),
                .upd_off  (id_ex_q.imm[20:2]      ),
                .upd_ctr  (bpu_ctr                )
            );
        end else begin : g_no_btb
            assign bp_hit    = 1'b0;
            assign bp_taken  = 1'b0;
            assign bp_ctr    = 2'b00;
            assign bp_off    = '0;
            assign bp_target = '0;
        end
    endgenerate

    // instruction cache refetch (see the header): a flop, so it goes in where the prediction does
    logic        refetch_q, id_miss, id_kill;
    logic [31:0] refetch_pc;

    rv32i_pc_mux  u_pc_mux (
        .pc_plus_4        (pc_plus_4          ),
        .pred_target      (refetch_q ? refetch_pc : bp_target),
        .pred_taken       (refetch_q || bp_taken  ),
        .redirect_target  (redirect_any_target),
        .redirect_taken   (redirect_any       ),
        .pc_next          (pc_next        )
    );

    assign pc_plus_4 = pc + 32'h4;

    logic [31:0] id_instr;
    logic [31:0] id_raw;        // the same before the valid gate: see the register numbers in ID

    // ---- MMU, fetch (see the header). From IF/ID's flops:
    //   id_tmiss  the instruction TLB didn't have the page: refetch, and ask the walker
    //   id_ipf    instruction page fault: not executable at this level, or the walk found nothing
    //   id_iaf    instruction access fault: the walk hit an access fault, or the page is
    //             outside the cached region (only that is fetched translated)
    // A faulting instruction decodes as a nop and goes to EX as a trap
    logic id_xl, id_tmiss, id_ipf, id_iaf, id_ifault;
    logic [31:0] id_pa;
    assign id_xl     = MMU && if_id_q.xl;
    assign id_pa     = {if_id_q.it_pa, if_id_q.pc[11:0]};
    assign id_tmiss  = id_xl && !if_id_q.it_hit && !if_id_q.it_wf;
    assign id_ipf    = id_xl && (if_id_q.it_hit ? if_id_q.it_pf : (if_id_q.it_wf && !if_id_q.it_pf));
    assign id_iaf    = id_xl && (if_id_q.it_hit ? (!if_id_q.it_pf && (id_pa & CACHE_MASK) != CACHE_BASE)
                                                : (if_id_q.it_wf && if_id_q.it_pf));
    assign id_ifault = id_ipf || id_iaf;
    assign if_xl     = id_xl;
    assign if_pa     = id_pa;

    generate
        if (IMEM_SYNC) begin : g_imem_sync
            // the BRAM's read register is IF/ID's instruction field - it clocks mem[pc] on the
            // same edge IF/ID takes pc, so the two land together
            // a stall has to hold it too, so re-read the instruction already sitting in ID
            // steered off the holds, not if_id_en: that one carries redirect_taken, and a
            // redirect flushes whatever comes out anyway. load_use (EX waits on a load) and
            // mdu_busy are flops a LUT or two deep; mem_stall comes from the bus ack
            assign imem_addr = (load_use || mem_stall || ex_busy) ? if_id_q.pc : pc;

            // a flushed or reset IF/ID has valid=0, and the BRAM output under it is stale
            assign id_instr = (if_id_q.valid && !id_ifault) ? imem_rdata : 32'h00000013;
            assign id_raw   = imem_rdata;
        end else begin : g_imem_async
            assign imem_addr = pc;

            // same valid gate as the sync side: the flush leaves instr alone, so this
            // is what makes a killed instruction inert here
            assign id_instr  = (if_id_q.valid && !id_ifault) ? if_id_q.instr : 32'h00000013;
            assign id_raw    = if_id_q.instr;
        end
    endgenerate

    assign if_id_d = '{
        xl:        MMU && i_xl,
        it_hit:    i_hit,
        it_pf:     i_hit ? i_pf : i_af,       // with it_wf: the walk's fault was an access fault
        it_wf:     i_wf,
        it_pa:     i_pa,
        bp_hit:    bp_hit,
        bp_taken:  bp_taken,
        bp_ctr:    bp_ctr,
        bp_off:    bp_off,
        pc:        pc,
        pc_plus_4: pc_plus_4,
        instr:     IMEM_SYNC ? 32'h0 : imem_rdata,   // unused with a sync imem, trims away
        valid:     1'b1
    };

    rv32i_pipe_if_id  u_pipe_if_id (
        .clk    (clk        ),
        .rst_n  (rst_n      ),
        .en     (if_id_en   ),
        .flush  (if_id_flush),
        .d      (if_id_d    ),
        .q      (if_id_q    )
    );


    // ID stage
    logic [6:0]  opcode, funct7;
    logic [2:0]  id_funct3;
    logic [4:0]  id_rs1, id_rs2, id_rd;
    logic [31:0] rd1, rd2, imm;

    logic [2:0] imm_fmt;
    logic [3:0] ALUOp;
    logic       ALUSrcA, ALUSrcB, RegWrite, MemRead, MemWrite, Branch, Jump, JumpSrc;
    logic [1:0] WBSel;
    logic       uses_rs1, uses_rs2;
    logic       Mdu, Nn, Csr, Mret, Ecall, Ebreak, Illegal;
    logic       Sret, Sfence, CsrFl, Amo;
    logic       Fpu, FpWr, FpLd, FpSt, FpAny, FpDyn;
    logic       Vec, VecMem, VecAny;
    logic [4:0] FpOp;

    assign opcode    = id_instr[6:0];
    assign id_funct3 = id_instr[14:12];
    assign funct7    = id_instr[31:25];
    // the source register numbers skip the valid gate: they address the register file and
    // ride to EX for the forwarding and load-use compares, and none of that does anything for a
    // bubble (no RegWrite, no uses_rs1/2, valid low). With a block-RAM instruction memory this
    // keeps the gate's LUT and a 130-load net off the path from the BRAM into ID/EX
    assign id_rs1    = id_raw[19:15];
    assign id_rs2    = id_raw[24:20];
    assign id_rd     = id_instr[11:7];

    rv32i_control_unit #(.M_EXT(M_EXT), .NN_EXT(NN_EXT), .FENCEI(FENCEI), .MMU(MMU),
                         .A_EXT(A_EXT), .F_EXT(F_EXT), .V_EXT(V_EXT)) u_control_unit (
        .opcode      (opcode   ),
        .funct3      (id_funct3),
        .funct7      (funct7   ),
        .instr       (id_instr ),
        .priv        (priv     ),
        .tvm         (st_tvm   ),
        .tw          (st_tw    ),
        .tsr         (st_tsr   ),
        .cnt_en      (cnt_en   ),
        .Sret        (Sret     ),
        .Sfence      (Sfence   ),
        .CsrFl       (CsrFl    ),
        .Amo         (Amo      ),

        .ALUOp       (ALUOp    ),
        .ALUSrcA     (ALUSrcA  ),
        .ALUSrcB     (ALUSrcB  ),
        .imm_fmt     (imm_fmt  ),
        .RegWrite    (RegWrite ),
        .MemRead     (MemRead  ),
        .MemWrite    (MemWrite ),
        .WBSel       (WBSel    ),
        .Branch      (Branch   ),
        .Jump        (Jump     ),
        .JumpSrc     (JumpSrc  ),
        .uses_rs1    (uses_rs1 ),
        .uses_rs2    (uses_rs2 ),
        .Mdu         (Mdu      ),
        .Nn          (Nn       ),
        .Csr         (Csr      ),
        .Mret        (Mret     ),
        .Ecall       (Ecall    ),
        .Ebreak      (Ebreak   ),
        .Fpu         (Fpu      ),
        .FpOp        (FpOp     ),
        .FpWr        (FpWr     ),
        .FpLd        (FpLd     ),
        .FpSt        (FpSt     ),
        .FpAny       (FpAny    ),
        .FpDyn       (FpDyn    ),
        .Vec         (Vec      ),
        .VecMem      (VecMem   ),
        .VecAny      (VecAny   ),
        .Illegal     (Illegal  )
    );

    rv32i_regfile #(.RESET(RF_RESET)) u_regfile (
        .clk    (clk              ),
        .rst_n  (rst_n            ),
        .we     (mem_wb_q.RegWrite && !mem_stall),   // once, as WB leaves
        .rs1    (id_rs1           ),
        .rs2    (dbg_hold_rs2 ? dbg_reg_addr[4:0] : id_rs2),
        .rd     (mem_wb_q.rd      ),
        .wd     (wb_data          ),
        .rd1    (rd1              ),
        .rd2    (rd2              )
    );

    rv32i_imm_gen  u_imm_gen (
        .instr       (id_instr     ),
        .imm_format  (imm_fmt      ),
        .imm_out     (imm          )
    );

    // the prediction is only usable if this is a branch or jal with the offset it was made with
    // (always so for a hit, since the tag is the whole pc and the instruction memory is read
    // only; checked anyway, so a wrong table can only cost cycles). imm[1] set would be a
    // misaligned target: never predicted, the table never holds one.
    // Straight off the instruction bits, not the control unit and imm_gen: with a block-RAM
    // instruction memory those put the check at ~9.7 ns (est) from the BRAM. The opcode and
    // funct3 tests are the control unit's for a legal branch (OP_BRANCH, funct3 not 01x) and
    // jal; the offsets are imm_gen's IMM_B and IMM_J bits 20:1
    logic        bp_ok, bp_isb, bp_isj;
    logic [20:1] bp_bimm, bp_jimm;
    assign bp_isb  = id_instr[6:0] == OP_BRANCH && id_instr[14:13] != 2'b01;
    assign bp_isj  = id_instr[6:0] == OP_JAL;
    assign bp_bimm = {{9{id_instr[31]}}, id_instr[7], id_instr[30:25], id_instr[11:8]};
    assign bp_jimm = {id_instr[31], id_instr[19:12], id_instr[20], id_instr[30:21]};
    assign bp_ok   = (bp_isb && bp_bimm[20:2] == if_id_q.bp_off && !bp_bimm[1]) ||
                     (bp_isj && bp_jimm[20:2] == if_id_q.bp_off && !bp_jimm[1]);

    // debug triggers (DEBUG): an execute trigger fires on its pc, before the instruction runs.
    // A load/store trigger fires before the access, on its address rs1 + imm: tdata2 - imm is
    // worked out here, so EX only has to compare it with rs1 (see "debug" in EX)
    // Only loads and stores read dbg_base (EX gates the compare by MemRead/MemWrite), and their
    // immediate is the I-type one (loads, flw), the S-type one (stores, fsw) or zero (lr/sc/amo,
    // IMM_Z). So each candidate is subtracted straight from the instruction's bits and the opcode
    // picks one afterwards: the adders start at the instruction memory's output instead of after
    // the control unit and imm_gen, which was the longest path in the DEBUG builds (about 11.4 ns
    // estimated). opcode[5] splits loads (0) from stores and amos (1); opcode[3] is set only for
    // the amo. id_raw skips the valid gate: a bubble has neither MemRead nor MemWrite
    logic [NTRIG-1:0]       id_xhit;
    logic [NTRIG-1:0][31:0] id_base;
    logic [31:0]            imm_ld, imm_st;
    assign imm_ld = {{20{id_raw[31]}}, id_raw[31:20]};
    assign imm_st = {{20{id_raw[31]}}, id_raw[31:25], id_raw[11:7]};
    always_comb begin
        for (int i = 0; i < NTRIG; i++) begin
            id_xhit[i] = DEBUG && trig_x[i] && if_id_q.pc == trig_addr[i];
            id_base[i] = !DEBUG     ? 32'd0 :
                         !id_raw[5] ? trig_addr[i] - imm_ld :
                         id_raw[3]  ? trig_addr[i] : trig_addr[i] - imm_st;
        end
    end

    // "loads and stores are translated", from a flop: satp.MODE, the mode and MPRV/MPP only
    // change at a trap, an xRET or a debug resume (all redirect) or a CSR write that refetches
    // (CsrFl), so nothing reaches EX before the flop has caught up. Keeps the mode's logic off
    // ex_busy (hold). Nothing reaches ID before it has caught up either, so ID uses it to mark
    // the multi-cycle loads and stores (xm_q, see "translated loads and stores") as they go
    // into ID/EX
    logic xl_d_q;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) xl_d_q <= 1'b0;
        else        xl_d_q <= MMU && satp_mode && dpriv != PRV_M;

    assign idf_d = '{Fpu: Fpu, FpOp: FpOp, FpWr: FpWr, FpLd: FpLd, FpSt: FpSt, FpAny: FpAny, FpDyn: FpDyn};
    assign id_ex_d = '{
        bp_hit:    if_id_q.bp_hit,
        // a flushed IF/ID decodes as a nop: bp_ok low, so at most bp_rp, and that is gated by valid
        bp_pt:     if_id_q.bp_taken &&  bp_ok,
        bp_rp:     if_id_q.bp_taken && !bp_ok,
        bp_ok:     bp_ok,
        bp_ctr:    if_id_q.bp_ctr,
        dbg_xhit:  id_xhit,
        dbg_base:  id_base,
        uses_rs1:  uses_rs1,
        uses_rs2:  uses_rs2,
        Amo:       Amo,
        Sret:      Sret,
        Sfence:    Sfence,
        CsrFl:     CsrFl,
        pc:        if_id_q.pc,
        pc_plus_4: if_id_q.pc_plus_4,
        rs1_val:   rd1,
        rs2_val:   rd2,
        imm:       imm,
        rs1:       id_rs1,
        rs2:       id_rs2,
        rd:        id_rd,
        funct3:    id_funct3,
        ALUOp:     ALUOp,
        ALUSrcA:   ALUSrcA,
        ALUSrcB:   ALUSrcB,
        RegWrite:  RegWrite,
        MemRead:   MemRead,
        MemWrite:  MemWrite,
        Branch:    Branch,
        Jump:      Jump,
        JumpSrc:   JumpSrc,
        WBSel:     WBSel,
        Mdu:       Mdu,
        Nn:        Nn,
        Csr:       Csr,
        Mret:      Mret,
        // ecall's cause is 8 + the privilege level: 11 from M, 9 from S, 8 from U
        Trap:      Illegal || Ecall || Ebreak || id_ifault,
        TrapCause: id_ifault ? (id_ipf ? EXC_IPAGE : EXC_IACCESS) :
                   Illegal ? EXC_ILLEGAL : Ebreak ? EXC_EBREAK : {2'b10, priv},
        instr:     id_instr,
        valid:     if_id_q.valid
    };

    // ---- load-use flags (rv32i_hazard_unit): does the instruction in EX read the register of
    // a load in MEM (hit_mem) or in WB (hit_wb)? Kept in flops, computed a cycle ahead from
    // where the instructions are now:
    //   - frozen (mem_stall): nothing moves, keep them
    //   - EX moves on (id_ex_en): next cycle EX holds what is in ID now, MEM what is in EX
    //     now, WB what is in MEM now. So compare ID against EX and against MEM. A redirect
    //     flushes ID/EX's valid instead, and load_use is gated by valid
    //   - EX held (load_use or mdu_busy): EX keeps its instruction, MEM gets a bubble, WB gets
    //     what is in MEM now. So hit_mem clears and hit_wb is this cycle's MEM compare
    function automatic logic reads(input logic u1, input logic u2, input logic [4:0] rs1,
                                   input logic [4:0] rs2, input logic ld, input logic [4:0] rd);
        return ld && (rd != 5'd0) && ((u1 && rd == rs1) || (u2 && rd == rs2));
    endfunction
    logic hit_mem_q, hit_wb_q, ex_reads_mem, ex_reads_wb, load_use_ref;
    // an amo's read goes down the pipe as a micro-op (valid low) while the amo itself waits in
    // EX, and has delivered its data by the time anything younger reaches ID/EX (see
    // "translated loads and stores, atomics"): so neither the micro-op nor the amo counts as a
    // load here. Every real load in EX/MEM or MEM/WB has valid high
    logic id_ex_ld;
    // (F: an flw's data goes to the floating-point registers, so it is no load here either)
    assign id_ex_ld     = id_ex_q.MemRead && !(id_ex_q.Amo && id_ex_q.MemWrite) &&
                          !(F_EXT && idf_q.FpLd);
    assign ex_reads_mem = reads(id_ex_q.uses_rs1, id_ex_q.uses_rs2, id_ex_q.rs1, id_ex_q.rs2,
                                ex_mem_q.MemRead && ex_mem_q.valid && !(F_EXT && emf_q), ex_mem_q.rd);
    assign ex_reads_wb  = reads(id_ex_q.uses_rs1, id_ex_q.uses_rs2, id_ex_q.rs1, id_ex_q.rs2,
                                mem_wb_q.RegWrite && mem_wb_q.WBSel == 2'b01 && mem_wb_q.valid,
                                mem_wb_q.rd);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hit_mem_q <= 1'b0;
            hit_wb_q  <= 1'b0;
        end else if (!mem_stall) begin
            if (id_ex_en) begin
                hit_mem_q <= reads(uses_rs1, uses_rs2, id_rs1, id_rs2, id_ex_ld, id_ex_q.rd);
                hit_wb_q  <= reads(uses_rs1, uses_rs2, id_rs1, id_rs2,
                                   ex_mem_q.MemRead && ex_mem_q.valid && !(F_EXT && emf_q),
                                   ex_mem_q.rd);
            end else begin
                hit_mem_q <= 1'b0;
                hit_wb_q  <= ex_reads_mem;
            end
        end
    end
    // the direct compare, for checking only (nothing reads it, so synthesis drops it). The
    // cocotb testbench (dv/tb/rv32i_tb_top.sv) stops on any cycle it disagrees with load_use,
    // and formal asserts they are equal (rv32i_isa_formal ld_flags)
    assign load_use_ref = ex_v && (ex_reads_mem || (DMEM_SYNC && ex_reads_wb));

    rv32i_hazard_unit #(.LATE_LOAD(DMEM_SYNC)) u_hazard_unit (
        .ex_valid        (ex_v            ),
        .refetch         (refetch_q       ),
        .hit_mem         (hit_mem_q       ),
        .hit_wb          (hit_wb_q        ),
        .redirect_taken  (redirect_any    ),
        .mem_stall       (mem_stall       ),
        .ex_busy         (ex_busy         ),
        .pc_en           (pc_en           ),
        .if_id_en        (if_id_en        ),
        .if_id_flush     (if_id_flush     ),
        .id_ex_en        (id_ex_en        ),
        .id_ex_flush     (id_ex_flush     ),
        .load_use        (load_use        )
    );

    // ---- instruction cache (ICACHE, see the header)
    //   id_miss  the instruction in ID wasn't in the cache: it goes into EX as a bubble, and its
    //            line is asked for (the cache ignores the ask while a fill runs)
    //   refetch_q  set as ID moves on past a miss (pc_en), unless EX redirects then: the next
    //            PC is the missed one, and whatever is in ID meanwhile is dropped too
    // While IF/ID holds (pc_en low) the missed instruction just stays in ID, read again every
    // cycle (IMEM_SYNC re-reads if_id_q.pc), and goes on once it hits
    // MMU: a TLB miss is a miss too, but its request goes to the walker; a fetch fault isn't
    // one (it goes on to EX as a trap)
    logic i_req;
    assign id_miss      = ICACHE && if_id_q.valid && !id_ifault && (id_tmiss || if_miss);
    assign id_kill      = ICACHE && (id_miss || refetch_q);
    assign if_fill_req  = id_miss && !refetch_q && !id_tmiss;
    assign i_req        = id_miss && !refetch_q &&  id_tmiss;
    assign if_fill_addr = id_xl ? id_pa : if_id_q.pc;
    assign if_issue     = if_id_q.valid && !id_kill && id_ex_en;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            refetch_q <= 1'b0;
        else if (ICACHE && pc_en) begin
            if (redirect_any || refetch_q) refetch_q <= 1'b0;
            else if (id_miss)              refetch_q <= 1'b1;
        end
    end
    always_ff @(posedge clk)
        if (pc_en && !refetch_q) refetch_pc <= if_id_q.pc;

    // operand refresh (rv32i_pipe_id_ex): EX held on a load takes what WB writes to its
    // sources. Gated by !mem_stall, the one edge the register file takes it on too
    // F: also while an F instruction waits for an flw (fp_hold, see the header)
    logic wb_wr, upd1, upd2, fp_hold;
    assign wb_wr = mem_wb_q.RegWrite && !mem_stall && (mem_wb_q.rd != 5'd0);
    assign upd1  = (load_use || fp_hold || lc_hold) && wb_wr && (mem_wb_q.rd == id_ex_q.rs1);
    assign upd2  = (load_use || fp_hold || lc_hold) && wb_wr && (mem_wb_q.rd == id_ex_q.rs2);

    // while halted: bubbles, so EX stays quiet. A missed fetch goes in as a bubble too
    logic id_ex_bub;
    assign id_ex_bub = id_ex_flush || dbg_mq || (id_kill && id_ex_en);

    rv32i_pipe_id_ex  u_pipe_id_ex (
        .clk     (clk        ),
        .rst_n   (rst_n      ),
        .en      (id_ex_en   ),
        .flush   (id_ex_bub  ),
        .d       (id_ex_d    ),
        .upd1    (upd1       ),
        .upd2    (upd2       ),
        .upd_val (wb_data    ),
        .q       (id_ex_q    )
    );


    // EX stage
    logic [1:0]  fwd_a, fwd_b;
    logic [31:0] op_a, op_b;
    logic [31:0] alu_op_a, alu_op_b, alu_result, ex_result;

    // forwarding selects from flops. The register-number compares (EX's rs1/rs2 against MEM's
    // and WB's rd, and rd != 0) are made a cycle ahead, on the values those pipeline registers
    // are about to take, the same way as the load-use flags, and since guide 68 the RegWrite
    // bits are folded in as well (below), so nothing is left for this cycle: op_a/op_b's select
    // is flops. That select sat at the start of every failing path in the Vivado 100 MHz board
    // builds (guides 64, 65). fwd_a_ref and
    // fwd_b_ref are the direct compare (rv32i_forwarding_unit), for checking only: the
    // testbenches and formal check the two agree every cycle
    logic [1:0] fwd_a_ref, fwd_b_ref;
    rv32i_forwarding_unit  u_forwarding_unit (
        .ex_rs1        (id_ex_q.rs1      ),
        .ex_rs2        (id_ex_q.rs2      ),
        .mem_rd        (ex_mem_q.rd      ),
        .mem_RegWrite  (ex_mem_q.RegWrite),
        .wb_rd         (mem_wb_q.rd      ),
        .wb_RegWrite   (mem_wb_q.RegWrite),
        .fwd_a         (fwd_a_ref        ),
        .fwd_b         (fwd_b_ref        )
    );

    // what ID/EX, EX/MEM and MEM/WB hold next cycle. While the bus freezes the pipe (mem_stall)
    // none of them moves, so the flags just keep their value (mem_stall only reaches their four
    // enables: it is late, and its fanout is on every commit path). Otherwise ID/EX loads when EX
    // isn't held (id_ex_en; a flush clears its control bits but still loads rs1/rs2), EX/MEM's rd
    // is ID/EX's, and MEM/WB's is EX/MEM's. (Or a debugger's register write, which the flags
    // leave out: it only happens while halted, when EX runs nothing, and WB has written it long
    // before the resume refills EX. So the flags equal the direct compare whenever EX is valid,
    // ex_v, which is all the checkers ask)
    // Both cases are compared, and whether ID/EX loads (fw_ld: EX isn't held) only picks
    // between the results, so the late hold reaches four flops and not ten muxes
    logic [4:0] fw_mrd_n, fw_wrd_n;
    logic       fm1_q, fm2_q, fw1_q, fw2_q;     // EX's rs1/rs2 is MEM's (m) / WB's (w) rd, not x0
    logic       am1_q, am2_q, aw1_q, aw2_q;     // the same for the ALU's inputs (below)
    logic       fw_ld;                          // ID/EX loads, if the pipe isn't frozen
    logic [1:0] fmd, fwd_d, fmq, fwq;           // the compares for rs1/rs2 from ID (d) or kept (q)
    assign fw_ld    = !(ex_busy || load_use);
    assign fw_mrd_n = ex_mem_d.rd;
    assign fw_wrd_n = ex_mem_q.rd;
    assign fmd   = {fw_mrd_n != 5'd0 && fw_mrd_n == id_ex_d.rs2, fw_mrd_n != 5'd0 && fw_mrd_n == id_ex_d.rs1};
    assign fwd_d = {fw_wrd_n != 5'd0 && fw_wrd_n == id_ex_d.rs2, fw_wrd_n != 5'd0 && fw_wrd_n == id_ex_d.rs1};
    assign fmq   = {fw_mrd_n != 5'd0 && fw_mrd_n == id_ex_q.rs2, fw_mrd_n != 5'd0 && fw_mrd_n == id_ex_q.rs1};
    assign fwq   = {fw_wrd_n != 5'd0 && fw_wrd_n == id_ex_q.rs2, fw_wrd_n != 5'd0 && fw_wrd_n == id_ex_q.rs1};
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fm1_q <= 1'b0;
            fm2_q <= 1'b0;
            fw1_q <= 1'b0;
            fw2_q <= 1'b0;
            am1_q <= 1'b0;
            am2_q <= 1'b0;
            aw1_q <= 1'b0;
            aw2_q <= 1'b0;
        end else if (!mem_stall) begin
            fm1_q <= ex_mem_d.RegWrite && (fw_ld ? fmd[0]  : fmq[0]);
            fm2_q <= ex_mem_d.RegWrite && (fw_ld ? fmd[1]  : fmq[1]);
            fw1_q <= ex_mem_q.RegWrite && (fw_ld ? fwd_d[0] : fwq[0]);
            fw2_q <= ex_mem_q.RegWrite && (fw_ld ? fwd_d[1] : fwq[1]);
            am1_q <= ex_mem_d.RegWrite && (fw_ld ? fmd[0]  && !id_ex_d.ALUSrcA : fmq[0] && !id_ex_q.ALUSrcA);
            am2_q <= ex_mem_d.RegWrite && (fw_ld ? fmd[1]  && !id_ex_d.ALUSrcB : fmq[1] && !id_ex_q.ALUSrcB);
            aw1_q <= ex_mem_q.RegWrite && (fw_ld ? fwd_d[0] && !id_ex_d.ALUSrcA : fwq[0] && !id_ex_q.ALUSrcA);
            aw2_q <= ex_mem_q.RegWrite && (fw_ld ? fwd_d[1] && !id_ex_d.ALUSrcB : fwq[1] && !id_ex_q.ALUSrcB);
        end
    end
    // the RegWrite bits are in the flags too (guide 68): EX/MEM's next one (ex_mem_d.RegWrite,
    // late: it waits for the trap decision, but it only adds four flop inputs to the many it
    // already has) and MEM/WB's next one, which is EX/MEM's (the debugger's write is left out
    // as above). So the selects are flops and op_a/op_b is one LUT from its three sources. In
    // Vivado ex_mem RegWrite -> select (fanout 33) -> op_a began every failing path
    assign fwd_a = fm1_q ? 2'b01 : fw1_q ? 2'b10 : 2'b00;
    assign fwd_b = fm2_q ? 2'b01 : fw2_q ? 2'b10 : 2'b00;

    // what WB forwards. With DMEM_SYNC the hazard unit never lets a load's consumer
    // into EX while that load sits in WB, so WB only ever forwards a non-load. Its value
    // is ex_result, and taking that rather than wb_data keeps the block RAM's read off
    // the EX paths altogether
    logic [31:0] wb_fwd;
    assign wb_fwd = DMEM_SYNC ? mem_wb_q.ex_result : wb_data;

    always_comb begin
        case (fwd_a)
            2'b01:   op_a = ex_mem_q.ex_result;
            2'b10:   op_a = wb_fwd;
            default: op_a = id_ex_q.rs1_val;
        endcase
        case (fwd_b)
            2'b01:   op_b = ex_mem_q.ex_result;
            2'b10:   op_b = wb_fwd;
            default: op_b = id_ex_q.rs2_val;
        endcase
    end

    // the ALU's inputs have their own copy of the selects (am*/aw*, guide 68), with the ALUSrc
    // muxes folded in: a forward is only selected when the ALU takes the register (ALUSrc low),
    // and the third source is pc/imm or the register, picked from flops. So alu_op_a/b is one LUT
    // from its sources, not the forwarding LUT and then the ALUSrc LUT, and the op_a selects
    // lose half their fanout (Vivado, drone build: fm1_q fanout 66 -> op_a -> alu_op_a -> adder
    // -> ex_result missed by 0.38 ns). alu_a_ref/alu_b_ref, the old form, for formal
    logic [31:0] alu_a_ref, alu_b_ref, alu_a_reg, alu_b_reg;
    assign alu_a_reg = id_ex_q.ALUSrcA ? id_ex_q.pc  : id_ex_q.rs1_val;
    assign alu_b_reg = id_ex_q.ALUSrcB ? id_ex_q.imm : id_ex_q.rs2_val;
    assign alu_op_a  = am1_q ? ex_mem_q.ex_result : aw1_q ? wb_fwd : alu_a_reg;
    assign alu_op_b  = am2_q ? ex_mem_q.ex_result : aw2_q ? wb_fwd : alu_b_reg;
    assign alu_a_ref = id_ex_q.ALUSrcA ? id_ex_q.pc  : op_a;
    assign alu_b_ref = id_ex_q.ALUSrcB ? id_ex_q.imm : op_b;

    rv32i_alu  u_alu (
        .a          (alu_op_a  ),
        .b          (alu_op_b  ),
        .alu_op     (id_ex_q.ALUOp),
        .result     (alu_result)
    );

    rv32i_target_adder  u_target_adder (
        .pc       (id_ex_q.pc     ),
        .rs1      (op_a           ),
        .imm      (id_ex_q.imm    ),
        .jumpsrc  (id_ex_q.JumpSrc),
        .target   (redirect_target)
    );

    // op_a/op_b, not alu_op_a/b - branches never take the ALUSrc muxes, so skip their delay
    // with the prediction folded in (see "branch prediction" below), what comes out is whether
    // EX has to redirect, and the logic after the compare is the same as without a predictor
    rv32i_branch_unit  u_branch_unit (
        .a               (op_a                                ),
        .b               (op_b                                ),
        .funct3          (id_ex_q.funct3 ^ {2'b00, id_ex_q.bp_pt}),
        .Branch          (id_ex_q.Branch                      ),
        .Jump            (id_ex_q.Jump && !id_ex_q.bp_pt      ),
        .redirect_taken  (bp_redirect                         )
    );

    // ---- traps
    // an interrupt goes on the next valid instruction to reach EX; it beats that instruction's
    // own exception, which comes back after mret re-runs it. irq_pending is all flops, so the
    // trap decision is early; only bp_redirect is late, and it just gets OR'd in after.
    //
    // Exceptions, at most one per instruction (an illegal one decodes as a bubble, so it
    // never also loads, stores or jumps):
    //   - ecall, ebreak, illegal: decided in ID (Trap/TrapCause)
    //   - load/store misaligned: the low two address bits, op_a[1:0] + imm[1:0], against the
    //     size. A two-bit add after the forwarding mux, so still well ahead of the branch compare
    //   - jal/jalr to a target with bit 1 set (the target adder's bit 1, same depth)
    //   - a branch to a target with bit 1 set, but only if it is taken. That one waits for the
    //     branch compare, the latest signal in EX. It is kept out of sys_redirect: a taken
    //     branch already redirects, and br_mis (early) only switches that redirect's target
    //     to the trap vector. So the redirect itself gets no later; the late part only reaches
    //     the trap's CSR writes and the EX/MEM valid bit
    logic        irq_pending, ex_go, irq_take, exc_take, trap, mret_take, retire;
    logic        sret_take, fl_take;
    logic [31:0] sepc;
    logic        ls_mis, jmp_mis, br_mis, exc_early, early_take, br_mis_take;
    logic [1:0]  ea;
    logic [3:0]  irq_code, exc_code, trap_code;
    logic [31:0] trap_vector, mepc, trap_tval, exc_tval, csr_rdata;

    // after a halt EX runs nothing until the resume redirect has refilled it
    assign dbg_mq = DEBUG && dbg_mode_q;
    assign ex_v   = id_ex_q.valid && !dbg_mq;
    // nothing in EX commits while the pipeline is frozen, while an M instruction waits, or
    // while EX waits on a load (its operands aren't in yet)
    assign ex_go = ex_v && !mem_stall && !ex_busy && !load_use;

    // ---- translated loads and stores, atomics (MMU / A_EXT, docs/mmu.md)
    // A load or store that is translated (xl_d: S or U mode, or M with MPRV, and satp on), and
    // every lr/sc/amo, waits in EX over several cycles (xm_busy, like an M instruction):
    //   X_ADDR  its operands are in: latch the address (va_q) and the store data or rs2 (sd_q)
    //   X_LOOK  look va_q up in the data TLB and register what X_CHK needs: hit, fault, the
    //           physical address (untranslated: va_q itself), is it in the IO window, does it
    //           match the lr reservation
    //   X_CHK   decide, from those flops: misaligned, page fault or access fault traps (EX isn't
    //           busy then, so it is taken like any exception); a TLB miss goes to X_WALK; an
    //           amo, or an sc that will store, to X_MOP; anything else commits right here, with
    //           the physical address
    //   X_WALK  the walker fills the TLB (back to X_LOOK) or reports a fault (X_CHK traps)
    //   X_MOP   a micro-op goes into EX/MEM with valid low: an amo's read, which writes rd with
    //           the old value the way a load does; an sc's rd = 0
    //   X_AMEM, X_AWB   the amo's read goes through MEM and WB, and its data is kept (amo_old_q)
    //   X_FIN   commit: the store (amo: old <op> rs2; sc: rs2), and nothing else
    // From X_MOP on it can't be stopped (amo_lock): rd is already written, so an interrupt or a
    // debug halt waits until it retires. Nothing can fault by then. A missed access goes to the
    // walker, whose page-table reads use the data bus while MEM is empty (EX sends it bubbles).
    // Untranslated plain loads and stores never come here, and run exactly as they always did
    typedef enum logic [2:0] {X_ADDR, X_LOOK, X_CHK, X_WALK, X_MOP, X_AMEM, X_AWB, X_FIN} xs_t;
    xs_t         xs;
    logic        xl_d, xmem, xm_busy, amo_lock, x_rmw, x_sc, x_lr, x_mop, x_adv;
    logic [31:0] va_q, sd_q, xk_pa_q, amo_old_q, x_sd, x_res;
    logic        xk_hit_q, xk_pf_q, xk_io_q, xk_sc_q;
    logic [1:0]  dflt_q;
    logic        x_mis, x_miss, x_pf, x_af, x_exc, x_goon, chk_busy, xm_exc;
    logic [3:0]  xm_code;
    logic        res_v;                     // the lr reservation
    logic [29:0] res_a;
    logic        d_hit, d_pf, d_done, d_req;
    logic [31:0] d_pa;
    logic [1:0]  d_flt;

    assign xl_d   = xl_d_q;
    assign x_rmw  = id_ex_q.Amo &&  id_ex_q.MemRead &&  id_ex_q.MemWrite;
    assign x_sc   = id_ex_q.Amo && !id_ex_q.MemRead;
    assign x_lr   = id_ex_q.Amo && !id_ex_q.MemWrite;

    // several harts (COH, see the header): an amo or sc holds in X_LOOK (its address and rs2
    // already latched, so its operands no longer matter) until it has had the bus
    // lock for two cycles and this hart's stores are all gone; an lr only for the stores
    // The lock, from this hart's side (lk_s):
    //   L_IDLE  not asking. An amo or sc in EX asks from the next cycle on
    //   L_REQ   asking; X_LOOK goes on once lk_gnt has been seen two cycles in a row (and the
    //           stores are gone). Back to idle if the instruction is dropped first
    //   L_HOLD  it went on with the lock: until its store goes down the pipe (lk_st), or it
    //           leaves EX without one (an sc that fails, an exception, a store to the on-chip
    //           memory)
    //   L_PEND  its store is on its way: until the data cache's write of it is taken (lk_wdone)
    // and then always one cycle idle: the lock goes back to rv32i_coh after every atomic, so a
    // hart spinning on amoswap can't keep it, and a new grant is seen fresh
    typedef enum logic [1:0] {L_IDLE, L_REQ, L_HOLD, L_PEND} lk_t;
    lk_t  lk_s;
    logic x_hold, dr_ok, lk_gnt_q, x_atom;
    assign x_atom = xmem && (x_rmw || x_sc);
    generate
        if (COH) begin : g_lk
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    lk_gnt_q <= 1'b0;
                    lk_s     <= L_IDLE;
                end else begin
                    lk_gnt_q <= lk_gnt;
                    case (lk_s)
                        L_IDLE: if (x_atom) lk_s <= L_REQ;
                        L_REQ:  if (x_adv || !x_atom)                        lk_s <= L_IDLE;
                                else if (xs == X_LOOK && !x_hold && !mem_stall) lk_s <= L_HOLD;
                        L_HOLD: if (lk_st)                                   lk_s <= L_PEND;
                                else if (x_adv || !x_atom)                   lk_s <= L_IDLE;
                        L_PEND: if (lk_wdone)                                lk_s <= L_IDLE;
                        default: lk_s <= L_IDLE;
                    endcase
                end
            end
            assign dr_ok  = wt_idle && !ex_mem_q.MemWrite;
            // L_HOLD in X_LOOK: the lookup missed in the TLB after the lock was taken, and the
            // walker filled it (X_WALK went back to X_LOOK). The lock is still held (lk_req never
            // dropped) and nothing of this hart's went down the pipe since, so it goes on at once.
            // (Waiting for L_REQ here, as before, held the lock forever: an S-mode amo on a
            // page not in the TLB froze both harts. tests: make sys-coh-test in the core)
            assign x_hold = ((x_rmw || x_sc) &&
                             !(((lk_s == L_REQ && lk_gnt && lk_gnt_q) || lk_s == L_HOLD) && dr_ok)) ||
                            (x_lr && !dr_ok);
            assign lk_req = lk_s != L_IDLE;
        end else begin : g_no_lk
            assign lk_s     = L_IDLE;
            assign lk_gnt_q = 1'b0;
            assign dr_ok    = 1'b1;
            assign x_hold   = 1'b0;
            assign lk_req   = 1'b0;
        end
    endgenerate
    // a replay (bp_rp) is killed before it does anything: it never starts. xm_q is
    // (MemRead || MemWrite) && (xl_d || Amo) for the instruction in ID/EX, worked out in ID and
    // loaded, held and flushed with ID/EX (its MemRead/MemWrite clear on a flush), so EX's busy
    // and commit logic start from a flop (xmem_ref: the direct form, for the testbench)
    logic xm_q, xmem_ref;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) xm_q <= 1'b0;
        else begin
            if (id_ex_en)  xm_q <= (MMU || A_EXT) && (MemRead || MemWrite) && (xl_d_q || Amo);
            if (id_ex_bub) xm_q <= 1'b0;
        end
    end
    assign xmem   = (MMU || A_EXT) && ex_v && xm_q && !bp_rp;
    assign xmem_ref = (MMU || A_EXT) && ex_v && (id_ex_q.MemRead || id_ex_q.MemWrite) &&
                      (xl_d || id_ex_q.Amo) && !bp_rp;

    // X_CHK, all from flops. The order is the spec's: misaligned, then page fault, then access
    // fault (a missing translation is looked for first: it may turn into either)
    assign x_mis  = id_ex_q.funct3[1:0] == 2'b10 ? |va_q[1:0] :
                    id_ex_q.funct3[1:0] == 2'b01 ?  va_q[0]   : 1'b0;
    // X_CHK's verdict is registered as X_CHK is entered (vd_*, below), so hold doesn't wait
    // for this logic; x_miss/x_pf/x_af only pick the cause
    assign x_miss = xl_d && !xk_hit_q && dflt_q == 2'd0;
    assign x_pf   = xl_d && (dflt_q == 2'd1 || (xk_hit_q && xk_pf_q && dflt_q == 2'd0));
    assign x_af   = (xl_d && dflt_q == 2'd2) || (id_ex_q.Amo && xk_io_q);
    logic vd_miss, vd_exc, vd_goon;
    assign x_exc  = vd_exc;
    assign x_goon = vd_goon;
    assign chk_busy = vd_miss || vd_goon;
    assign xm_exc = xmem && xs == X_CHK && x_exc;
    assign xm_code = x_mis ? (id_ex_q.MemWrite ? EXC_SMISALIGN : EXC_LMISALIGN) :
                     x_pf  ? (id_ex_q.MemWrite ? EXC_SPAGE     : EXC_LPAGE)     :
                             (id_ex_q.MemWrite ? EXC_SACCESS   : EXC_LACCESS);

    // busy is a flop too (xb_q, below): xs is X_CHK with chk_busy, or not X_FIN. It feeds
    // ex_busy, and from there every commit decision and pipeline enable (xm_busy_ref: the
    // direct form, for the testbench)
    logic xb_q, xm_busy_ref;
    assign xm_busy  = xmem && xb_q;
    assign xm_busy_ref = xmem && (xs == X_CHK ? chk_busy : xs != X_FIN);
    assign amo_lock = xmem && (xs == X_MOP || xs == X_AMEM || xs == X_AWB || xs == X_FIN);
    assign x_mop    = xmem && xs == X_MOP;
    assign d_req    = xmem && xs == X_WALK;
    assign x_adv    = id_ex_en || id_ex_flush;  // EX takes something new

    // what chk_busy will be once X_CHK is entered: the vd_* values about to be registered
    logic vd_busy_n;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xs     <= X_ADDR;
            xb_q   <= 1'b1;
            dflt_q <= 2'd0;
        end else if (x_adv || !xmem) begin
            xs     <= X_ADDR;
            xb_q   <= 1'b1;
            dflt_q <= 2'd0;
        end else if (xs == X_WALK) begin
            // d_done is a one-cycle pulse: taken even while the bus holds the pipeline
            if (d_done) begin
                dflt_q <= d_flt;
                xs     <= d_flt == 2'd0 ? X_LOOK : X_CHK;
                xb_q   <= d_flt == 2'd0 ? 1'b1   : vd_busy_n;
            end
        end else if (!mem_stall) begin
            case (xs)
                X_ADDR:  if (!load_use && !fp_hold) xs <= X_LOOK;
                X_LOOK:  if (!x_hold) begin xs <= X_CHK; xb_q <= vd_busy_n; end
                X_CHK:   if (vd_miss)          xs <= X_WALK;
                         else if (x_goon)      xs <= X_MOP;
                X_MOP:   begin xs <= x_rmw ? X_AMEM : X_FIN; xb_q <= x_rmw; end
                X_AMEM:  xs <= X_AWB;
                X_AWB:   begin xs <= X_FIN; xb_q <= 1'b0; end
                default: ;
            endcase
        end
    end

    always_ff @(posedge clk) begin
        if (xmem && xs == X_ADDR && !load_use && !fp_hold && !mem_stall) begin
            va_q <= alu_result;
            sd_q <= st_b;
        end
        if (xmem && xs == X_LOOK && !x_hold && !mem_stall) begin
            xk_hit_q <= !xl_d || d_hit;
            xk_pf_q  <= xl_d && d_pf;
            xk_pa_q  <= xl_d ? d_pa : va_q;
            xk_io_q  <= ((xl_d ? d_pa : va_q) & IO_MASK) == IO_BASE;
            xk_sc_q  <= res_v && res_a == (xl_d ? d_pa[31:2] : va_q[31:2]);
        end
        if (xmem && xs == X_AWB && !mem_stall) amo_old_q <= dmem_rdata;
    end

    // the verdict X_CHK acts on, from what X_LOOK looked up (or the walk's fault): the same
    // rules as x_miss/x_pf/x_af above, on the values those flops are about to take. The order
    // is the spec's: misaligned, then page fault, then access fault (a missing translation is
    // looked for first: it may turn into either)
    logic       n_hit, n_pf, n_io, n_sc, n_miss, n_pfa, n_afa, n_exc;
    logic [1:0] n_flt;
    always_comb begin
        if (xs == X_WALK) begin                 // d_done with a fault: no miss, keep the lookup's flags
            n_flt = d_flt;
            n_hit = xk_hit_q; n_pf = xk_pf_q; n_io = xk_io_q; n_sc = xk_sc_q;
        end else begin                          // X_LOOK
            n_flt = 2'd0;
            n_hit = !xl_d || d_hit;
            n_pf  = xl_d && d_pf;
            n_io  = ((xl_d ? d_pa : va_q) & IO_MASK) == IO_BASE;
            n_sc  = res_v && res_a == (xl_d ? d_pa[31:2] : va_q[31:2]);
        end
        n_miss = xl_d && !n_hit && n_flt == 2'd0;
        n_pfa  = xl_d && (n_flt == 2'd1 || (n_hit && n_pf && n_flt == 2'd0));
        n_afa  = (xl_d && n_flt == 2'd2) || (id_ex_q.Amo && n_io);
        n_exc  = x_mis || (!n_miss && (n_pfa || n_afa));
    end
    assign vd_busy_n = (n_miss && !x_mis) || (!n_exc && !n_miss && (x_rmw || (x_sc && n_sc)));
    always_ff @(posedge clk) begin
        if (xmem && ((xs == X_LOOK && !x_hold && !mem_stall) || (xs == X_WALK && d_done && d_flt != 2'd0))) begin
            vd_miss <= n_miss && !x_mis;
            vd_exc  <= n_exc;
            vd_goon <= !n_exc && !n_miss && (x_rmw || (x_sc && n_sc));
        end
    end

    function automatic logic [31:0] amo_op(input logic [4:0] f, input logic [31:0] m,
                                           input logic [31:0] r);
        case (f)
            5'b00001: return r;                                            // amoswap
            5'b00000: return m + r;                                        // amoadd
            5'b00100: return m ^ r;                                        // amoxor
            5'b01100: return m & r;                                        // amoand
            5'b01000: return m | r;                                        // amoor
            5'b10000: return ($signed(m) < $signed(r)) ? m : r;            // amomin
            5'b10100: return ($signed(m) < $signed(r)) ? r : m;            // amomax
            5'b11000: return (m < r) ? m : r;                              // amominu
            default:  return (m < r) ? r : m;                              // amomaxu
        endcase
    endfunction

    // what goes down the pipe: the micro-op, or the instruction itself as it commits
    assign x_sd  = (xs == X_FIN && x_rmw) ? amo_op(id_ex_q.instr[31:27], amo_old_q, sd_q) : sd_q;
    assign x_res = x_mop ? (x_sc ? 32'd0 : xk_pa_q) :
                   (x_sc && xs == X_CHK) ? 32'd1 : xk_pa_q;    // an sc that fails: rd = 1

    // ---- branch prediction, check (and see the lookup in IF)
    // fetch already went on after this instruction to:
    //   bp_pt  (predicted taken, bp_ok): its real target. Wrong only if it is a branch that
    //          falls through: redirect to pc + 4
    //   bp_rp  (predicted taken, not bp_ok): some address that may be wrong. Never happens with
    //          a fixed program (see bp_ok); if it does, the instruction is replayed: killed
    //          like a trap but without one, refetched, and its entry dropped
    //   neither: pc + 4, as without a predictor. Redirect if it is taken
    // A predicted branch redirects when its condition is false, and the opposite condition is
    // the same funct3 with bit 0 flipped (beq/bne, blt/bge, bltu/bgeu). So rv32i_branch_unit
    // gets funct3 ^ bp_pt, and Jump && !bp_pt, and its output is bp_redirect: the prediction
    // only reaches the compare's select inputs, which are flops, and nothing is added after the
    // compare (the latest signal in EX). Every redirect target select is a flop too.
    // redirect_taken (the branch or jump really is taken) is only for the table update and the
    // misaligned-branch trap, which never meets a prediction (bp_ok needs imm[1] = 0)
    assign bp_pt          = id_ex_q.bp_pt;
    assign bp_rp          = id_ex_q.bp_rp;
    assign redirect_taken = bp_pt ? !bp_redirect : bp_redirect;
    assign replay_take    = ex_go && bp_rp && !irq_pending && !dbg_early;

    assign ea      = op_a[1:0] + id_ex_q.imm[1:0];
    assign ls_mis  = !xmem && (id_ex_q.MemRead || id_ex_q.MemWrite) &&
                     (id_ex_q.funct3[1:0] == 2'b01 ? ea[0] :        // lh, lhu, sh
                      id_ex_q.funct3[1:0] == 2'b10 ? |ea   : 1'b0); // lw, sw
    // jmp_mis: not the target adder's bit 1 (Vivado built that out of the adder's carry chain,
    // on the path from the forwarding select to the trap and every commit enable, guide 68), but
    // the same bit from the two low bits alone. jal's target is pc + imm, so bit 1 is
    // pc[1] ^ imm[1], all flops: worked out in ID (jmj_q). jalr's is rs1 + imm, bit 1 is
    // rs1[1] ^ imm[1] ^ (rs1[0] & imm[0]): one LUT from op_a's two low bits (jmr_q says it is a
    // jalr). jmp_ref is the old form, for formal (equal whenever EX is valid)
    logic jmj_q, jmr_q, jmp_ref;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            jmj_q <= 1'b0;
            jmr_q <= 1'b0;
        end else begin
            if (id_ex_en) begin
                jmj_q <= id_ex_d.Jump && !id_ex_d.JumpSrc && (id_ex_d.pc[1] ^ id_ex_d.imm[1]);
                jmr_q <= id_ex_d.Jump &&  id_ex_d.JumpSrc;
            end
            if (id_ex_bub) begin
                jmj_q <= 1'b0;
                jmr_q <= 1'b0;
            end
        end
    end
    assign jmp_mis = jmj_q || (jmr_q && (op_a[1] ^ id_ex_q.imm[1] ^ (op_a[0] & id_ex_q.imm[0])));
    assign jmp_ref = id_ex_q.Jump && redirect_target[1];
    assign br_mis  = id_ex_q.Branch && redirect_target[1];
    assign exc_early = id_ex_q.Trap || fp_ill || ls_mis || jmp_mis || xm_exc || v_xill || v_exc;

    assign irq_take    = ex_go && irq_pending && !dbg_early && !amo_lock && !v_lock;
    assign early_take  = ex_go && !irq_pending && !dbg_early && !bp_rp && exc_early;
    assign br_mis_take = ex_go && !irq_pending && !dbg_early && !bp_rp && lc_q && lc_br_q;
    assign exc_take    = early_take || br_mis_take;
    assign trap        = irq_take || exc_take;
    assign mret_take   = ex_go && id_ex_q.Mret && !irq_pending && !dbg_early && !bp_rp;
    assign sret_take   = ex_go && id_ex_q.Sret && !irq_pending && !dbg_early && !bp_rp;
    // a CSR instruction on satp refetches pc + 4 (what's behind it was fetched with the old one)
    assign fl_take     = ex_go && id_ex_q.CsrFl && !irq_pending && !dbg_early && !bp_rp;

    assign exc_code  = id_ex_q.Trap             ? id_ex_q.TrapCause :
                       fp_ill                   ? EXC_ILLEGAL       :
                       (jmp_mis || br_mis)      ? EXC_IMISALIGN     :
                       xm_exc                   ? xm_code           :
                       v_xill                   ? EXC_ILLEGAL       :
                       v_exc                    ? v_exc_code        :
                       id_ex_q.MemWrite         ? EXC_SMISALIGN     : EXC_LMISALIGN;
    assign trap_code = irq_take ? irq_code : exc_code;
    // mtval: the instruction bits for an illegal one (only the low 16 for a 16-bit-length
    // encoding, bits 1:0 != 11), the pc for ebreak, the target for a misaligned jump or
    // branch, the address for a misaligned load or store (the ALU adds it), 0 otherwise
    assign exc_tval  = id_ex_q.Trap ?
                           (id_ex_q.TrapCause == EXC_ILLEGAL ? (id_ex_q.instr[1:0] == 2'b11 ? id_ex_q.instr
                                                               : {16'd0, id_ex_q.instr[15:0]}) :
                            (id_ex_q.TrapCause == EXC_EBREAK || id_ex_q.TrapCause == EXC_IPAGE ||
                             id_ex_q.TrapCause == EXC_IACCESS) ? id_ex_q.pc : 32'd0) :
                       (fp_ill || v_xill)  ? id_ex_q.instr   :
                       v_exc               ? v_exc_tval      :
                       (jmp_mis || br_mis) ? redirect_target :
                       xm_exc              ? va_q            : alu_result;
    assign trap_tval = irq_take ? 32'd0 : exc_tval;

    // a trap that isn't a misaligned branch, an mret, or a replay: known early, and it
    // redirects. A misaligned branch redirects through redirect_taken, to the trap vector
    // (never predicted, see bp_ok, so bp_pt is low for one and bp_redirect is redirect_taken)
    // resume_take (debug): back to dpc, which is trap_vector while dbg_mode
    // fl_take (MMU, a satp write) refetches pc + 4: a CSR instruction is never a branch, so
    // bp_pt is low for it and br_mis too, and CsrFl, a flop, joins bp_pt's select
    assign sys_redirect        = irq_take || early_take || mret_take || sret_take || replay_take ||
                                 resume_take || fl_take || v_rep;
    assign sys_target          = (mret_take || sret_take) ? (id_ex_q.Sret ? sepc : mepc) : trap_vector;
    assign redirect_any        = sys_redirect || bp_redirect;
    assign redirect_any_target = (irq_take || early_take || mret_take || sret_take || resume_take) ?
                                                                         sys_target :
                                 (bp_rp || v_rep)                      ? id_ex_q.pc       :
                                 br_mis                                ? sys_target       :
                                 (bp_pt || id_ex_q.CsrFl)              ? id_ex_q.pc_plus_4 :
                                                                         redirect_target;
    assign retire              = ex_go && !trap && !replay_take && !dbg_take && !v_rep;

    // ---- late checks: one more cycle in EX for the two 32-bit compares behind the forwarding mux
    // that used to reach the commit enables (retire, trap: minstret, mepc/mcause/mtval, the NNU
    // accumulators, the BTB update, the EX/MEM valid bit). In Vivado (100 MHz board builds) every
    // failing path ran ex_mem RegWrite -> forward select -> op_a/op_b -> one of them -> trap ->
    // those enables. The two compares:
    //   - a branch to a target with bit 1 set: it traps only if taken, so the trap waited for the
    //     branch compare. Whether the target is misaligned is known from flops (pc[1] ^ imm[1];
    //     without C the pc is 4-aligned and the target adder's bit 1 is just that)
    //   - a load or store while a debug load/store trigger is armed (DEBUG): rs1 == tdata2 - imm
    // Such an instruction holds EX for one cycle first (lc_hold, part of ex_busy, so IF/ID/EX
    // hold and EX/MEM gets a bubble, as for an M instruction). That cycle registers the compare
    // (lc_br_q: the branch is taken, lc_dt_q: which triggers hit) once its operands are in (not
    // load_use, not fp_hold); the next cycle commits from those flops. Meanwhile the operands are
    // kept fresh the load-use way (upd1/upd2), so the branch compare in the second cycle, which
    // still steers the redirect, gives the same answer as the flop.
    // br_mis_take is then just lc_q && lc_br_q: lc_br_q is the redirect, which only a branch
    // (or jump) gives, and the only branch that gets lc_q is a misaligned one. So neither the
    // compare nor the target adder reaches the trap.
    // Cost: one cycle for a branch whose offset has bit 1 set (no compiler emits one: a branch
    // always goes to a 4-aligned instruction without C), and one per load/store only while the
    // debugger has a load/store trigger set. Every other instruction is unchanged
    // lcn_q: worked out in ID and loaded, held and flushed with ID/EX like xm_q, so the hold is
    // one LUT from flops (it feeds ex_busy, and from there every enable). The triggers only
    // change while the core is halted, and a resume refetches everything after
    logic lcn_q, lcn_d, lcn_ref;
    assign lcn_d = (id_ex_d.Branch && (id_ex_d.pc[1] ^ id_ex_d.imm[1])) ||
                   (DEBUG && !((MMU || A_EXT) && (id_ex_d.MemRead || id_ex_d.MemWrite) && (xl_d_q || Amo)) &&
                    ((id_ex_d.MemRead && |trig_ld) || (id_ex_d.MemWrite && |trig_st)));
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) lcn_q <= 1'b0;
        else begin
            if (id_ex_en)  lcn_q <= lcn_d;
            if (id_ex_bub) lcn_q <= 1'b0;
        end
    end
    // the direct form, for the testbenches and formal (equal whenever EX is valid)
    assign lcn_ref = (id_ex_q.Branch && (id_ex_q.pc[1] ^ id_ex_q.imm[1])) ||
                     (DEBUG && !xm_q && ((id_ex_q.MemRead  && |trig_ld) ||
                                         (id_ex_q.MemWrite && |trig_st)));
    assign lc_need = ex_v && !bp_rp && lcn_q;
    assign lc_hold = lc_need && !lc_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)                                        lc_q <= 1'b0;
        else if (id_ex_en || id_ex_flush)                  lc_q <= 1'b0;    // EX takes something new
        else if (lc_hold && !load_use && !fp_hold && !mem_stall) lc_q <= 1'b1;
    end
    always_ff @(posedge clk)
        if (lc_hold && !load_use && !fp_hold && !mem_stall) begin
            lc_br_q <= bp_redirect;
            for (int i = 0; i < NTRIG; i++) lc_dt_q[i] <= op_a == id_ex_q.dbg_base[i];
        end

    // ---- debug (DEBUG, docs/debug.md)
    // Debug entry kills the instruction in EX like a trap, but it neither traps nor redirects:
    // dpc = its pc, and EX runs nothing more (ex_v) until resume. Priority (dcsr.cause): a
    // trigger, then ebreak (with dcsr.ebreakm), then haltreq, then the end of a step. It beats
    // an interrupt and every exception, so dbg_early, like irq_pending, is all flops.
    //   - haltreq: the debug module's flop, held until the core is halted
    //   - step: dcsr.step at resume arms it; the first instruction to retire or trap after
    //     that sets step_done, and the next one to reach EX halts (dpc = where it would go)
    //   - execute trigger: the pc compare is done in ID (id_xhit)
    //   - load/store trigger (dtrig): rs1 == tdata2 - imm. The one late term: a 32-bit compare
    //     right after the forwarding mux, about as deep as the branch compare. It is kept out
    //     of the redirect (debug entry doesn't redirect) and only reaches what the branch
    //     compare already reaches: the EX/MEM control bits, retire and the CSR writes. An
    //     interrupt or a misaligned access wins over it; it fires again when that comes back

    assign ebreak_dbg = id_ex_q.Trap && id_ex_q.TrapCause == EXC_EBREAK && dcsr_ebreakm;
    assign dbg_early  = DEBUG && (dbg_halt_req || step_done_q || (|id_ex_q.dbg_xhit) || ebreak_dbg);
    always_comb
        for (int i = 0; i < NTRIG; i++)
            dtrig_hit[i] = ((id_ex_q.MemRead && trig_ld[i]) || (id_ex_q.MemWrite && trig_st[i])) &&
                           // the multi-cycle path compares the address it latched
                           (xmem ? va_q == trig_addr[i] : lc_dt_q[i]);
    assign dbg_dtrig  = DEBUG && (|dtrig_hit) && !ls_mis && !xm_exc && !irq_pending && !bp_rp;
    assign dbg_take   = ex_go && (dbg_early || dbg_dtrig) && !amo_lock && !v_lock;
    // a load/store trigger that matches outranks ebreak, haltreq and step too, even when one
    // of those is what halts (cause and tdata1.hit are only written with the halt, so this
    // late term reaches the CSR write data and nothing else)
    assign dbg_cause  = ((|id_ex_q.dbg_xhit) || (|dtrig_hit)) ? DBG_TRIGGER :
                        ebreak_dbg          ? DBG_EBREAK  :
                        dbg_halt_req        ? DBG_HALTREQ :
                        step_done_q         ? DBG_STEP    : DBG_TRIGGER;
    assign dbg_hit    = id_ex_q.dbg_xhit | dtrig_hit;

    // while halted nothing in EX holds (ex_v is low), so only a debug bus access can stall
    assign resume_take = DEBUG && resume_go_q && !mem_stall;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dbg_mode_q   <= 1'b0;
            dbg_halted_q <= 1'b0;
            resume_go_q  <= 1'b0;
            step_armed_q <= 1'b0;
            step_done_q  <= 1'b0;
        end else if (DEBUG) begin
            if (dbg_take) begin
                dbg_mode_q   <= 1'b1;
                step_armed_q <= 1'b0;
                step_done_q  <= 1'b0;
            end
            // halted once the older instructions are out of MEM and WB (a store's bus access
            // included): from then on the register file and the CSRs are the debugger's
            if (dbg_mode_q && !resume_go_q && !ex_mem_q.valid && !mem_wb_q.valid && !mem_stall &&
                !v_pend && !v_bg)
                dbg_halted_q <= 1'b1;
            if (dbg_resume_req && dbg_halted_q)
                resume_go_q  <= 1'b1;
            if (resume_take) begin
                resume_go_q  <= 1'b0;
                dbg_mode_q   <= 1'b0;
                dbg_halted_q <= 1'b0;
                step_armed_q <= dcsr_step;
            end
            if (step_armed_q && (retire || trap)) begin
                step_armed_q <= 1'b0;
                step_done_q  <= 1'b1;
            end
        end
    end

    assign dbg_halted     = dbg_halted_q;
    assign dbg_resume_ack = resume_take;
    assign dbg_hold_rs2   = DEBUG && dbg_halted_q;

    // abstract register access, only while halted (the debug module checks too)
    logic dbg_go, dbg_is_gpr, dbg_is_fpr, dbg_is_csr, dbg_csr_err;
    logic [31:0] dbg_csr_rdata, dbg_fpr_rdata;
    assign dbg_is_gpr    = dbg_reg_addr[15:5] == 11'h080;        // 0x1000-0x101f
    assign dbg_is_fpr    = F_EXT && dbg_reg_addr[15:5] == 11'h081; // 0x1020-0x103f
    assign dbg_is_csr    = dbg_reg_addr[15:12] == 4'h0;
    // granted no earlier than the cycle after the request first shows: rv32i_csr answers "no
    // such CSR" (dbg_csr_err) from a flop, a cycle after the address (see there). dbg_seen_q:
    // the request was up last cycle and wasn't granted then. One more cycle per abstract
    // register access, which only the debugger notices
    // The answer (ack, err, read data) goes back to rv32i_dm from flops, the cycle after the
    // access (dbg_go): rd2 is the register file's read, whose write-first bypass carries WB's
    // data, and in the 100 MHz board builds a peripheral RAM read ran through it into the debug
    // module's data0 (guide 64). The debug module holds the request until the ack, and a second
    // dbg_go can't follow the first: dbg_seen_q is low the cycle after a grant
    logic dbg_seen_q, dbg_ack_q, dbg_err_q;
    logic [31:0] dbg_rdata_q;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) dbg_seen_q <= 1'b0;
        else        dbg_seen_q <= DEBUG && dbg_reg_req && !dbg_go && !dbg_ack_q;
    assign dbg_go        = DEBUG && dbg_reg_req && dbg_seen_q && dbg_halted_q && !mem_stall;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) dbg_ack_q <= 1'b0;
        else        dbg_ack_q <= dbg_go;
    // loaded every cycle (an enable would hang 33 more loads on dbg_go, which is late): the
    // cycle dbg_ack_q is up they hold what was read with dbg_go
    always_ff @(posedge clk) begin
        dbg_err_q   <= !(dbg_is_gpr || dbg_is_fpr || (dbg_is_csr && !dbg_csr_err));
        dbg_rdata_q <= dbg_is_gpr ? rd2 : dbg_is_fpr ? dbg_fpr_rdata : dbg_csr_rdata;
    end
    assign dbg_reg_ack   = dbg_ack_q;
    assign dbg_reg_err   = dbg_err_q;
    assign dbg_reg_rdata = dbg_rdata_q;

    // the table update (rv32i_btb registers it): at retire, a branch or jal that hit with the
    // offset it was made with moves its counter; any other taken branch or jal is put in,
    // weakly taken; anything else that hit (a stale entry) is dropped, as is a replay's
    logic bp_bj, bp_match, ex_fencei;
    // fence.i is a jump to pc + 4 here, but not a jal: bp_ok would never accept it
    assign ex_fencei = FENCEI && id_ex_q.Jump && id_ex_q.instr[6:0] == OP_FENCE;

    // the walker's bus slot (rv32i_core, used only with MMU; driven here for every build, once):
    // from flops only, so its grant can be a flop too and
    // the data bus's address mux needs no logic in front of it. EX sends nothing to MEM when it
    // holds no memory instruction or fence.i, or while its multi-cycle path is still working
    // (X_ADDR, X_LOOK, X_WALK: MemRead/MemWrite are gated by xm_busy, no micro-op). Conservative:
    // a bubble ahead of a held instruction doesn't count
    assign w_slot = (!(id_ex_q.MemRead || id_ex_q.MemWrite || ex_fencei) ||
                     (xmem && (xs == X_ADDR || xs == X_LOOK || xs == X_WALK))) &&
                    !(V_EXT && idv_q[1] && !v_quiet);

    // sfence.vma (MMU) is a jump to pc + 4 like fence.i
    assign bp_bj    = id_ex_q.Branch || (id_ex_q.Jump && !id_ex_q.JumpSrc && !ex_fencei &&
                                         !(MMU && id_ex_q.Sfence));
    assign bp_match = id_ex_q.bp_hit && id_ex_q.bp_ok;
    assign bpu_en   = (retire && (bp_match || (bp_bj && redirect_taken) || id_ex_q.bp_hit)) ||
                      replay_take;
    assign bpu_drop = replay_take || !(bp_match || (bp_bj && redirect_taken));
    assign bpu_ctr  = !bp_match       ? 2'b10 :
                      redirect_taken  ? (id_ex_q.bp_ctr == 2'b11 ? 2'b11 : id_ex_q.bp_ctr + 2'b01) :
                                        (id_ex_q.bp_ctr == 2'b00 ? 2'b00 : id_ex_q.bp_ctr - 2'b01);

    rv32i_csr #(.M_EXT(M_EXT), .NN_EXT(NN_EXT), .DEBUG(DEBUG), .MMU(MMU), .A_EXT(A_EXT),
                .F_EXT(F_EXT), .V_EXT(V_EXT), .HART_ID(HART_ID)) u_csr (
        .clk         (clk                       ),
        .rst_n       (rst_n                     ),
        .csr_en      (ex_go && id_ex_q.Csr && !irq_pending && !dbg_early && !bp_rp && !fp_ill &&
                      !v_xill),
        .csr_op      (id_ex_q.funct3            ),
        .csr_addr    (id_ex_q.imm[11:0]         ),
        .csr_zimm    (id_ex_q.rs1               ),
        .csr_src     (op_a                      ),
        .csr_rdata   (csr_rdata                 ),
        .trap        (trap                      ),
        .trap_irq    (irq_take                  ),
        .trap_code   (trap_code                 ),
        .trap_pc     (id_ex_q.pc                ),
        .trap_tval   (trap_tval                 ),
        .exc_code    (exc_code                  ),
        .mret        (mret_take                 ),
        .sret        (sret_take                 ),
        .retire      (retire                    ),
        .retire2     (1'b0                      ),
        .irq_soft    (irq_soft                  ),
        .irq_timer   (irq_timer                 ),
        .irq_ext     (irq_ext                   ),
        .mtime       (mtime                     ),
        .irq_pending (irq_pending               ),
        .irq_code    (irq_code                  ),
        .trap_vector (trap_vector               ),
        .mepc_o      (mepc                      ),
        .sepc_o      (sepc                      ),
        .priv        (priv                      ),
        .dpriv       (dpriv                     ),
        .satp_mode   (satp_mode                 ),
        .satp_ppn    (satp_ppn                  ),
        .st_sum      (st_sum                    ),
        .st_mxr      (st_mxr                    ),
        .st_tvm      (st_tvm                    ),
        .st_tw       (st_tw                     ),
        .st_tsr      (st_tsr                    ),
        .cnt_en      (cnt_en                    ),
        .dbg_resume  (resume_take               ),
        .fp_flags    (fp_flags_set              ),
        .fp_dirty    (fp_dirty                  ),
        .fs_off      (fs_off                    ),
        .frm         (frm                       ),
        .v_retire    (retire && idv_q[0]        ),
        .v_kill      ((trap || dbg_take || v_rep) && idv_q[0]),
        .v_vk        (v_vk                      ),
        .v_wrote     (v_wrote                   ),
        .v_setvl     (v_setvl                   ),
        .v_nvl       (v_nvl                     ),
        .v_nvtype    (v_nvtype                  ),
        .v_nvill     (v_nvill                   ),
        .v_sat       (v_sat                     ),
        .vs_off      (vs_off                    ),
        .vl          (vl                        ),
        .vtype       (vtype                     ),
        .vill        (vill                      ),
        .vstart      (vstart                    ),
        .vxrm        (vxrm                      ),
        .dbg_mode    (dbg_mode_q                ),
        .dbg_enter   (dbg_take                  ),
        .dbg_cause   (dbg_cause                 ),
        .dbg_hit     (dbg_hit                   ),
        .dbg_csr_go  (dbg_go && dbg_is_csr      ),
        .dbg_csr_wr  (dbg_reg_wr                ),
        .dbg_csr_addr(dbg_reg_addr[11:0]        ),
        .dbg_csr_wdata(dbg_reg_wdata            ),
        .dbg_csr_rdata(dbg_csr_rdata            ),
        .dbg_csr_err (dbg_csr_err               ),
        .dcsr_step   (dcsr_step                 ),
        .dcsr_ebreakm(dcsr_ebreakm              ),
        .trig_x      (trig_x                    ),
        .trig_st     (trig_st                   ),
        .trig_ld     (trig_ld                   ),
        .trig_addr   (trig_addr                 )
    );

    // ---- M extension
    // started once the M instruction is in EX with its operands forwarded, and finished
    // before it moves on. advance: ID/EX takes something new, so the result is used up
    logic [31:0] mdu_result;
    generate
        if (M_EXT) begin : g_mdu
            rv32i_mdu  u_mdu (
                .clk      (clk                          ),
                .rst_n    (rst_n                        ),
                .req      (ex_v && id_ex_q.Mdu          ),
                .hold     (mem_stall || load_use        ),   // operands not in yet
                .advance  (id_ex_en || id_ex_flush      ),
                .op       (id_ex_q.funct3               ),
                .a        (op_a                         ),
                .b        (op_b                         ),
                .busy     (mdu_busy                     ),
                .result   (mdu_result                   )
            );
        end else begin : g_no_mdu
            assign mdu_busy   = 1'b0;
            assign mdu_result = '0;
        end
    endgenerate

    // ---- Xjfnn (rv32i_nnu). commit: an nn instruction retires (a trap, interrupt, debug halt
    // or replay in EX leaves the accumulators alone)
    logic [31:0] nnu_result;
    generate
        if (NN_EXT) begin : g_nnu
            rv32i_nnu  u_nnu (
                .clk      (clk                          ),
                .rst_n    (rst_n                        ),
                .req      (ex_v && id_ex_q.Nn           ),
                .op       (id_ex_q.funct3               ),
                .idx      (id_ex_q.instr[26:25]         ),
                .hold     (mem_stall || load_use        ),
                .advance  (id_ex_en || id_ex_flush      ),
                .commit   (retire && id_ex_q.Nn         ),
                .a        (op_a                         ),
                .b        (op_b                         ),
                .busy     (nnu_busy                     ),
                .result   (nnu_result                   )
            );
        end else begin : g_no_nnu
            assign nnu_busy   = 1'b0;
            assign nnu_result = '0;
        end
    endgenerate
    // ---- F extension (see the header)
    //   fregs      the 32 floating-point registers. Written as an F instruction retires (its
    //              result), by WB (an flw's data, or the debugger's write, which comes down
    //              MEM/WB like a GPR write), never both to one register (fp_pend)
    //   fp_pend    an flw in MEM or WB writes a register the F instruction in EX names (as rs1,
    //              rs2, rs3 or rd, whether it uses them or not: only from flops)
    //   fp_ill     an F instruction (or fcsr access) while FS is Off, or rm = dyn with frm 5-7
    generate
        if (F_EXT) begin : g_fpu
            logic [31:0] fregs [32];
            logic [4:0]  fpu_flags;
            logic [4:0]  rs3;
            logic        fpu_req;
            // beside ID/EX, EX/MEM and MEM/WB, with the same enables (a flush leaves the payload
            // alone there too: every use is gated by valid, MemRead or retire)
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    idf_q <= '0;
                    emf_q <= 1'b0;
                    mwf_q <= 1'b0;
                end else begin
                    if (id_ex_en)   idf_q <= idf_d;
                    if (!mem_stall) emf_q <= emf_d;
                    if (!mem_stall) mwf_q <= mwf_d;
                end
            end
            // an F result goes into fregs the cycle after it retires (fw_*), so the 32-way write
            // decode isn't behind retire, which is behind every hold in EX. Until then the reads
            // take it from fw_d
            logic        fw_v;
            logic [4:0]  fw_rd;
            logic [31:0] fw_d;
            always_ff @(posedge clk or negedge rst_n)
                if (!rst_n) fw_v <= 1'b0;
                else        fw_v <= retire && idf_q.Fpu && idf_q.FpWr;
            always_ff @(posedge clk) begin
                fw_rd <= id_ex_q.rd;
                fw_d  <= fpu_result;
            end
            function automatic logic [31:0] fread(input logic [4:0] r);
                return (fw_v && fw_rd == r) ? fw_d : fregs[r];
            endfunction
            assign rs3  = id_ex_q.instr[31:27];
            assign frs1 = fread(id_ex_q.rs1);
            assign frs2 = fread(id_ex_q.rs2);
            assign frs3 = fread(rs3);
            assign dbg_fpr_rdata = fread(dbg_reg_addr[4:0]);

            function automatic logic names(input logic [4:0] r);
                return r == id_ex_q.rs1 || r == id_ex_q.rs2 || r == rs3 || r == id_ex_q.rd;
            endfunction
            function automatic logic id_names(input logic [4:0] r);     // the same, for ID
                return r == id_rs1 || r == id_rs2 || r == id_raw[31:27] || r == id_rd;
            endfunction
            // fp_pend from flops, worked out a cycle ahead as the instructions move (like
            // hit_mem_q/hit_wb_q): it gates ex_busy, so a compare in EX would sit in front of
            // every pipeline enable. pend_mem: the flw is in EX/MEM; pend_wb: in MEM/WB. An flw
            // in EX counts whether or not it then goes down (a killed one flushes ID anyway)
            logic pend_mem_q, pend_wb_q;
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    pend_mem_q <= 1'b0;
                    pend_wb_q  <= 1'b0;
                end else if (!mem_stall) begin
                    if (id_ex_en) begin
                        pend_mem_q <= idf_q.FpLd && id_ex_q.valid && id_names(id_ex_q.rd);
                        pend_wb_q  <= emf_q && id_names(ex_mem_q.rd);
                    end else begin                      // EX holds: EX/MEM takes a bubble
                        pend_mem_q <= 1'b0;
                        pend_wb_q  <= emf_q && names(ex_mem_q.rd);
                    end
                end
            end
            assign fp_pend = pend_mem_q || pend_wb_q;
            // the direct compare it must equal while EX holds an F instruction or fsw (checked
            // by formal, rv32i_isa_formal fp_pend_ok)
            assign fp_pend_ref = (emf_q && names(ex_mem_q.rd)) ||
                                 (mwf_q && names(mem_wb_q.rd));
            assign fp_hold = ex_v && (idf_q.Fpu || idf_q.FpSt) && fp_pend;
            assign fp_ill  = idf_q.FpAny && (fs_off || (idf_q.FpDyn && frm > 3'd4));

            // the dynamic mode is frm (fp_ill has made sure it is 0-4 by the time this starts)
            assign fpu_req = ex_v && idf_q.Fpu && !fp_ill;
            rv32i_fpu u_fpu (
                .clk      (clk                                          ),
                .rst_n    (rst_n                                        ),
                .req      (fpu_req                                      ),
                .hold     (mem_stall || load_use || fp_pend             ),
                .advance  (id_ex_en || id_ex_flush                      ),
                .op       (idf_q.FpOp                                 ),
                .rm       (id_ex_q.funct3 == 3'b111 ? frm : id_ex_q.funct3),
                .a        (frs1                                         ),
                .b        (frs2                                         ),
                .c        (frs3                                         ),
                .ia       (op_a                                         ),
                .busy     (fpu_busy                                     ),
                .result   (fpu_result                                   ),
                .flags    (fpu_flags                                    )
            );
            assign fsw_busy     = fp_hold && idf_q.FpSt;
            assign fp_flags_set = (retire && idf_q.Fpu) ? fpu_flags : 5'd0;
            // FS goes Dirty with anything that writes an F register or raises a flag (fsw,
            // fmv.x.w, fclass and quiet compares change nothing)
            assign fp_dirty     = retire && (idf_q.FpLd ||
                                             (idf_q.Fpu && (idf_q.FpWr || fpu_flags != 5'd0)));
            assign st_b         = idf_q.FpSt ? frs2 : op_b;

            // fw (younger than anything in WB) is written last, so it wins a clash
            always_ff @(posedge clk) begin
                if (mwf_q && !mem_stall) fregs[mem_wb_q.rd] <= wb_data;
                if (fw_v)                fregs[fw_rd]       <= fw_d;
            end
        end else begin : g_no_fpu
            assign idf_q         = '0;
            assign emf_q         = 1'b0;
            assign mwf_q         = 1'b0;
            assign frs1          = '0;
            assign frs2          = '0;
            assign frs3          = '0;
            assign dbg_fpr_rdata = '0;
            assign fp_pend       = 1'b0;
            assign fp_pend_ref   = 1'b0;
            assign fp_hold       = 1'b0;
            assign fp_ill        = 1'b0;
            assign fpu_busy      = 1'b0;
            assign fsw_busy      = 1'b0;
            assign fpu_result    = '0;
            assign fp_flags_set  = '0;
            assign fp_dirty      = 1'b0;
            assign st_b          = op_b;
        end
    endgenerate

    // ---- vector unit (V_EXT, rv32i_vec, docs/vector.md)
    // A vector instruction waits in EX while the unit works (v_busy), like an M or F one. What
    // is different:
    //   - loads and stores send micro-ops down EX/MEM (v_mo_re/we, valid low, RegWrite low):
    //     the address, store data and size come from the unit, and a load's data come back in
    //     WB into the vector registers. vme_q/vmw_q, beside EX/MEM and MEM/WB, carry "this is
    //     a vector load" and its tag
    //   - arithmetic can't trap once it has started (from ST_GO): it retires then and the unit
    //     finishes it in the background (v_bg) while the scalar instructions behind it go on.
    //     The next vector instruction waits for it in EX, and so does a vector CSR access
    //     (v_csr_wait: vxsat is set as it finishes). From its start to its retirement nothing
    //     may kill it (v_lock): an interrupt or a debug halt waits a cycle
    //   - a load or store stops between elements for an interrupt (v_stop). It is then killed
    //     with vstart = how far it got: by the interrupt itself, or, if that went away
    //     meanwhile, by a replay (v_rep: back to its own pc, which runs it again from vstart)
    //   - illegal encodings, and any vector instruction or vector CSR access while mstatus.VS
    //     is Off (v_xill), and a load/store exception (v_exc, vstart = the element) trap
    // The data TLB's port is the unit's while a vector load or store is in EX (idv_q[1]).
    generate
        if (V_EXT) begin : g_vec
            logic        v_req, v_vsx;
            logic [18:0] vme_q, vmw_q;          // {load, tag}
            // the load's write into the vector registers goes a cycle after WB, from flops
            // (vwq_*): mem_stall, a late signal, then only decides whether vwq_v is set
            logic        vwq_v;
            logic [17:0] vwq_tag;
            logic [31:0] vwq_data;
            logic [17:0] v_mo_tag;
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    idv_q <= '0;
                    vme_q <= '0;
                    vmw_q <= '0;
                    vwq_v <= 1'b0;
                end else begin
                    if (id_ex_en)   idv_q <= {VecAny, VecMem, Vec};
                    if (!mem_stall) vme_q <= {v_mo_re, v_mo_tag};
                    // (a debugger's register write comes down MEM/WB only while halted: no load)
                    if (!mem_stall) vmw_q <= vme_q;
                    vwq_v <= vmw_q[18] && !mem_stall;
                end
            end
            always_ff @(posedge clk) begin
                vwq_tag  <= vmw_q[17:0];
                vwq_data <= dmem_rdata;
            end
            assign v_vsx  = ex_v && vs_off && (idv_q[0] || idv_q[2]);
            assign v_req  = ex_v && idv_q[0] && !bp_rp && !vs_off;
            assign v_mo   = v_mo_re || v_mo_we;
            assign v_pend = vme_q[18] || vmw_q[18] || vwq_v;
            rv32i_vec #(.LANES(VLANES), .IO_BASE(IO_BASE), .IO_MASK(IO_MASK)) u_vec (
                .clk       (clk                          ),
                .rst_n     (rst_n                        ),
                .req       (v_req                        ),
                .hold      (mem_stall || load_use        ),
                .stall     (mem_stall                    ),
                .advance   (id_ex_en || id_ex_flush      ),
                .instr     (id_ex_q.instr                ),
                .rs1v      (op_a                         ),
                .rs2v      (op_b                         ),
                .irq_pend  (irq_pending || dbg_early     ),
                .vs_off    (vs_off                       ),
                .vl        (vl                           ),
                .vtype     (vtype                        ),
                .vill      (vill                         ),
                .vstart    (vstart                       ),
                .vxrm      (vxrm                         ),
                .busy      (v_busy                       ),
                .lock      (v_lock                       ),
                .result    (v_result                     ),
                .ill       (v_ill                        ),
                .exc       (v_exc                        ),
                .exc_code  (v_exc_code                   ),
                .exc_tval  (v_exc_tval                   ),
                .stop      (v_stop                       ),
                .vk        (v_vk                         ),
                .wrote     (v_wrote                      ),
                .set_vl    (v_setvl                      ),
                .new_vl    (v_nvl                        ),
                .new_vtype (v_nvtype                     ),
                .new_vill  (v_nvill                      ),
                .sat       (v_sat                        ),
                .bg        (v_bg                         ),
                .mo_re     (v_mo_re                      ),
                .mo_we     (v_mo_we                      ),
                .mo_addr   (v_mo_addr                    ),
                .mo_wdata  (v_mo_wdata                   ),
                .mo_f3     (v_mo_f3                      ),
                .mo_tag    (v_mo_tag                     ),
                .wb_we     (vwq_v                        ),
                .wb_tag    (vwq_tag                      ),
                .wb_data   (vwq_data                     ),
                .pend      (v_pend                       ),
                .xl        (xl_d                         ),
                .d_va      (v_d_va                       ),
                .d_st      (v_d_st                       ),
                .d_req     (v_d_req                      ),
                .d_hit     (d_hit                        ),
                .d_pf      (d_pf                         ),
                .d_pa      (d_pa                         ),
                .d_done    (d_done                       ),
                .d_flt     (d_flt                        ),
                .quiet     (v_quiet                      )
            );
            assign v_xill = v_vsx || (ex_v && idv_q[0] && v_ill);
            // a vector CSR access waits for the background engine (vxsat, vxrm)
            assign v_csr_wait = ex_v && idv_q[2] && v_bg;
            assign v_rep  = ex_go && idv_q[0] && v_stop && !irq_pending && !dbg_early;
        end else begin : g_no_vec
            assign idv_q      = '0;
            assign v_busy     = 1'b0;
            assign v_lock     = 1'b0;
            assign v_ill      = 1'b0;
            assign v_exc      = 1'b0;
            assign v_stop     = 1'b0;
            assign v_rep      = 1'b0;
            assign v_xill     = 1'b0;
            assign v_quiet    = 1'b1;
            assign v_pend     = 1'b0;
            assign v_mo       = 1'b0;
            assign v_mo_re    = 1'b0;
            assign v_mo_we    = 1'b0;
            assign v_mo_addr  = '0;
            assign v_mo_wdata = '0;
            assign v_mo_f3    = '0;
            assign v_result   = '0;
            assign v_exc_code = '0;
            assign v_exc_tval = '0;
            assign v_vk       = '0;
            assign v_wrote    = 1'b0;
            assign v_setvl    = 1'b0;
            assign v_nvl      = '0;
            assign v_nvtype   = '0;
            assign v_nvill    = 1'b0;
            assign v_sat      = 1'b0;
            assign v_bg       = 1'b0;
            assign v_csr_wait = 1'b0;
            assign v_d_req    = 1'b0;
            assign v_d_st     = 1'b0;
            assign v_d_va     = '0;
        end
    endgenerate

    // COH: fence waits in EX until this hart's stores have gone to memory
    logic fn_busy;
    assign fn_busy = COH && ex_v && id_ex_q.instr[6:0] == OP_FENCE && id_ex_q.funct3 == 3'b000 &&
                     !dr_ok;
    assign ex_busy = mdu_busy || nnu_busy || xm_busy || fn_busy || fpu_busy || fsw_busy || v_busy ||
                     v_csr_wait || lc_hold;
    // (only a store to the cached region goes through the data cache: one to the on-chip memory
    // lets the lock go as it retires)
    assign lk_st   = COH && retire && xmem && xs == X_FIN &&
                     (xk_pa_q & CACHE_MASK) == CACHE_BASE && (xk_pa_q & IO_MASK) != IO_BASE;

    // ---- MMU (rv32i_mmu): the TLBs and the walker. sfence.vma and satp writes empty the TLBs
    // as they retire; a trap forgets a remembered fetch fault. The lr reservation goes with any
    // trap or xret too, and an sc always uses it up
    generate
        if (MMU) begin : g_mmu
            rv32i_mmu #(.ITLB(ITLB_ENTRIES), .DTLB(DTLB_ENTRIES)) u_mmu (
                .clk       (clk                ),
                .rst_n     (rst_n              ),
                .priv      (priv               ),
                .dpriv     (dpriv              ),
                .satp_mode (satp_mode          ),
                .satp_ppn  (satp_ppn           ),
                .sum       (st_sum             ),
                .mxr       (st_mxr             ),
                .i_va      (pc                 ),
                .i_xl      (i_xl               ),
                .i_hit     (i_hit              ),
                .i_pf      (i_pf               ),
                .i_wf      (i_wf               ),
                .i_af      (i_af               ),
                .i_pa      (i_pa               ),
                .i_req     (i_req              ),
                .i_req_va  (if_id_q.pc         ),
                .d_va      ((V_EXT && idv_q[1]) ? v_d_va : va_q),
                .d_st      ((V_EXT && idv_q[1]) ? v_d_st : id_ex_q.MemWrite),
                .d_hit     (d_hit              ),
                .d_pf      (d_pf               ),
                .d_pa      (d_pa               ),
                .d_req     (d_req || v_d_req   ),
                .d_done    (d_done             ),
                .d_flt     (d_flt              ),
                // a debugger writing satp while the hart is halted flushes too: the hart
                // resumes on the new page table (the walker, if still busy with a fetch, has
                // its walk thrown away by the flush like any other)
                .flush     ((retire && (id_ex_q.Sfence ||
                                            (id_ex_q.CsrFl && id_ex_q.instr[31:20] == CSR_SATP))) ||
                            (DEBUG && dbg_go && dbg_reg_wr && dbg_is_csr && !dbg_csr_err &&
                             dbg_reg_addr[11:0] == CSR_SATP)),
                .i_clr     (trap               ),
                .w_req     (w_req              ),
                .w_addr    (w_addr             ),
                .w_ack     (w_ack              ),
                .w_rdata   (w_rdata            )
            );
        end else begin : g_no_mmu
            assign i_xl   = 1'b0;
            assign i_hit  = 1'b0;
            assign i_pf   = 1'b0;
            assign i_wf   = 1'b0;
            assign i_af   = 1'b0;
            assign i_pa   = '0;
            assign d_hit  = 1'b0;
            assign d_pf   = 1'b0;
            assign d_pa   = '0;
            assign d_done = 1'b0;
            assign d_flt  = 2'd0;
            assign w_req  = 1'b0;
            assign w_addr = '0;
        end
    endgenerate

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)                                 res_v <= 1'b0;
        else if (trap || mret_take || sret_take)    res_v <= 1'b0;
        // COH: another hart wrote the reserved line (this wins over an lr retiring now: its load
        // is still to come, and a write to a line it then hits was already snooped)
        else if (COH && snp_v && snp_line[SNP_ABITS-5:0] == res_a[SNP_ABITS-3:2]) res_v <= 1'b0;
        else if (retire && xmem && x_lr)            res_v <= 1'b1;
        else if (retire && xmem && x_sc)            res_v <= 1'b0;
    end
    always_ff @(posedge clk) if (retire && xmem && x_lr) res_a <= xk_pa_q[31:2];

    // lui/jal/jalr writeback values are already known at EX, so fold them in here
    // otherwise forwarding ex_result hands the consumer raw ALU garbage. a CSR read and an
    // M result too
    // The ALU result is the late one (forwarding -> ALU), so it gets the last 2:1 mux alone and
    // everything else, all from flops, is chosen ahead of it
    logic        ex_alu;
    logic [31:0] ex_side;
    assign ex_alu = !id_ex_q.Csr && !(M_EXT && id_ex_q.Mdu) && !(NN_EXT && id_ex_q.Nn) && !id_ex_q.WBSel[1] &&
                    !xmem && !(F_EXT && idf_q.Fpu) && !(V_EXT && idv_q[0]);
    always_comb begin
        if (xmem)                      ex_side = x_res;     // the physical address, or sc's rd
        else if (id_ex_q.Csr)          ex_side = csr_rdata;
        else if (M_EXT && id_ex_q.Mdu) ex_side = mdu_result;
        else if (NN_EXT && id_ex_q.Nn) ex_side = nnu_result;
        else if (F_EXT && idf_q.Fpu) ex_side = fpu_result;
        else if (V_EXT && idv_q[0])  ex_side = v_mo ? v_mo_addr : v_result;
        else if (id_ex_q.WBSel[0])     ex_side = id_ex_q.imm;
        else                           ex_side = id_ex_q.pc_plus_4;
    end
    assign ex_result = ex_alu ? alu_result : ex_side;

    // store_data taps op_b, upstream of the ALUSrcB mux
    // a store sets ALUSrcB, so the ALU never sees rs2 at all
    // a trap kills the instruction here: none of its effects go on to MEM. So does debug: the
    // halting instruction (dbg_take), and while halted (dbg_mq) whatever fetch brought in behind
    // it, which reaches EX valid but never runs (ex_v). Neither does an
    // M instruction still waiting for its result, or one waiting on a load: EX/MEM gets a
    // bubble each cycle until then
    logic mr_out;   // the load goes down to MEM
    assign emf_d  = idf_q.FpLd && mr_out;   // F: an flw going down to MEM
    assign mr_out = (x_mop && x_rmw) || v_mo_re ||
                    (id_ex_q.MemRead  && !trap && !load_use && !lc_hold && !bp_rp && !dbg_take && !dbg_mq &&
                     !xm_busy && !(xmem && xs == X_FIN));
    assign ex_mem_d = '{
        ex_result:  ex_result,
        store_data: (V_EXT && idv_q[0]) ? v_mo_wdata : xmem ? x_sd : st_b,
        rd:         id_ex_q.rd,
        funct3:     (V_EXT && idv_q[0]) ? v_mo_f3 : id_ex_q.funct3,
        // the multi-cycle path (xmem): nothing goes down while it is busy but its micro-op
        // (x_mop); as an amo or a storing sc commits (X_FIN) it is a store and nothing else,
        // and an sc that fails (committing in X_CHK) only writes rd
        WBSel:      x_mop ? (x_rmw ? 2'b01 : 2'b00) : id_ex_q.WBSel,
        RegWrite:   x_mop ||
                    (id_ex_q.RegWrite && !trap && !ex_busy && !load_use && !bp_rp && !dbg_take && !dbg_mq &&
                     !(xmem && xs == X_FIN)),
        MemRead:    mr_out,
        MemWrite:   (id_ex_q.MemWrite && !trap && !load_use && !lc_hold && !bp_rp && !dbg_take && !dbg_mq &&
                    (!xm_busy && !(xmem && x_sc && xs == X_CHK) && !fsw_busy)) || v_mo_we,
        Fence:      ex_fencei && retire,
        valid:      retire
    };

    rv32i_pipe_ex_mem  u_pipe_ex_mem (
        .clk    (clk     ),
        .rst_n  (rst_n   ),
        .en     (!mem_stall),
        .d      (ex_mem_d),
        .q      (ex_mem_q)
    );


    assign dmem_addr  = ex_mem_q.ex_result;
    assign dmem_wdata = ex_mem_q.store_data;
    assign dmem_re    = ex_mem_q.MemRead;
    assign dmem_we    = ex_mem_q.MemWrite;
    assign funct3     = ex_mem_q.funct3;   // sizes the access, so it's MEM's funct3 and not IF's
    assign fence_mem  = FENCEI && ex_mem_q.Fence;

    // a debugger's register write goes in here while halted (MEM is empty then), and WB
    // writes it like any other result. Off every EX path: MEM/WB's inputs are all flops
    // (F: the debugger's FPR write goes the same way, with FpW instead of RegWrite)
    logic dbg_gpr_w;
    assign dbg_gpr_w = dbg_go && (dbg_is_gpr || dbg_is_fpr) && dbg_reg_wr;
    assign mwf_d    = dbg_gpr_w ? dbg_is_fpr : emf_q;
    assign mem_wb_d = dbg_gpr_w ? '{
        ex_result: dbg_reg_wdata,
        rd:        dbg_reg_addr[4:0],
        WBSel:     2'b00,
        RegWrite:  dbg_is_gpr,
        valid:     1'b0
    } : '{
        ex_result: ex_mem_q.ex_result,
        rd:        ex_mem_q.rd,
        WBSel:     ex_mem_q.WBSel,
        RegWrite:  ex_mem_q.RegWrite,
        valid:     ex_mem_q.valid
    };

    rv32i_pipe_mem_wb  u_pipe_mem_wb (
        .clk    (clk     ),
        .rst_n  (rst_n   ),
        .en     (!mem_stall),
        .d      (mem_wb_d),
        .q      (mem_wb_q)
    );


    // dmem_rdata is the load's data in WB, a cycle after the request - rv32i_dbus makes it so for
    // RAM of either style and for MMIO
    // load-use still costs one bubble: the consumer reaches EX right as the load hits WB
    rv32i_wb_mux  u_wb_mux (
        .ex_result   (mem_wb_q.ex_result),
        .mem_data    (dmem_rdata        ),
        .WBSel       (mem_wb_q.WBSel    ),
        .wb_data     (wb_data           )
    );

`ifdef RV_TRACE
    // simulation only (tb_sys with +rvtrace): every instruction that retires, every trap
    bit rv_trace;
    initial rv_trace = $test$plusargs("rvtrace");
    always_ff @(posedge clk) if (rst_n && rv_trace) begin
        if (retire)
            $display("R %08h %08h p%0d", id_ex_q.pc, id_ex_q.instr, priv);
        if (trap)
            $display("T %08h cause %0d%s tval %08h -> %08h", id_ex_q.pc, trap_code,
                     irq_take ? " irq" : "", trap_tval, redirect_any_target);
    end
`endif

`ifdef BP_TRACE
    // simulation only: one line per retired branch or jump, for sizing the predictor offline
    // (docs/branch_prediction.md): pc, kind (B branch, J jal, R jalr), taken, target, rd, rs1,
    // predicted taken, redirected. The last line is END <cycles> <retired>
    integer bp_fd;
    longint bp_cyc, bp_ret;
    initial begin
        bp_fd  = $fopen("bp_trace.txt", "w");
        bp_cyc = 0;
        bp_ret = 0;
    end
    always_ff @(posedge clk) if (rst_n) begin
        bp_cyc <= bp_cyc + 1;
        if (retire) bp_ret <= bp_ret + 1;
        if (retire && (id_ex_q.Branch || id_ex_q.Jump))
            $fwrite(bp_fd, "%h %s %0d %h %0d %0d %0d %0d\n", id_ex_q.pc,
                    id_ex_q.Branch ? "B" : (id_ex_q.JumpSrc ? "R" : "J"), redirect_taken,
                    redirect_target, id_ex_q.rd, id_ex_q.rs1, bp_pt, bp_redirect);
    end
    final begin
        $fwrite(bp_fd, "END %0d %0d\n", bp_cyc, bp_ret);
        $fclose(bp_fd);
    end
`endif

endmodule
