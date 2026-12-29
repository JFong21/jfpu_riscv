// machine-mode CSRs, trap entry/return and the interrupt request
//
// Everything here happens in EX. Once an instruction leaves EX nothing can kill it any more
// (MEM and WB never flush, and a load or store faults only on a misaligned address, which EX
// already sees), so EX is where instructions commit: a CSR instruction reads and writes its
// CSR there, and a trap takes effect there, with mepc = the pc of the instruction in EX, which
// the trap kills. While a bus wait freezes the pipeline (mem_stall) EX commits nothing: the
// datapath holds csr_en, trap, mret and retire low until the access in MEM is acked.
//
// The interrupt request is built from flops only (mstatus.MIE, mie, and the three mip lines,
// which must themselves come straight from flops in clk's domain), so it is early in the cycle
// and stays off the branch-redirect path, which is the core's critical path.
//
// What exists (anything else is an illegal instruction, see rv32i_pkg csr_exists):
//   mstatus   MIE (3), MPIE (7); MPP (12:11) reads 11, there is only M-mode
//   misa      RV32I, plus M with M_EXT and X (non-standard extensions: Xjfnn) with NN_EXT, read-only (writes ignored, which WARL allows)
//   mie/mip   MSIE/MSIP (3), MTIE/MTIP (7), MEIE/MEIP (11). mip is read-only: each pending
//             bit follows its source, and the source is cleared at the device
//   mtvec     BASE (31:2), MODE bit 0: 0 direct, 1 vectored (interrupts go to BASE + 4*cause)
//   mscratch, mepc (bits 1:0 read 0), mcause (bit 31 + a 4-bit code), mtval
//   mcycle/minstret (+h), and the read-only cycle/time/instret (+h) user shadows
//   mvendorid, marchid, mimpid, mconfigptr, mstatush read 0; mhartid reads HART_ID
//
// MMU adds S and U modes and Sv32 (docs/mmu.md). The privilege level (priv) is a flop here;
// a trap goes to M unless it comes from below M and medeleg/mideleg hand it to S. Added:
//   mstatus   SIE (1), SPIE (5), SPP (8), MPP (12:11) is 11, 01 or 00 (10 written keeps the old
//             value), MPRV (17), SUM (18), MXR (19), TVM (20), TW (21), TSR (22)
//   sstatus   S-mode's view: SIE, SPIE, SPP, SUM, MXR
//   medeleg   exceptions 0-9, 12, 13, 15 delegable (11, ecall from M, never is)
//   mideleg   SSI (1), STI (5), SEI (9)
//   mie/mip   SSIE/SSIP (1), STIE/STIP (5), SEIE/SEIP (9). M-mode writes SSIP, STIP, SEIP
//             (software makes those; there is no supervisor interrupt line), S-mode SSIP
//   sie/sip   mie/mip through mideleg
//   stvec, sscratch, sepc, scause, stval   like their M twins
//   satp      MODE (31) and PPN (21:0); ASID reads 0 (none)
//   mcounteren, scounteren   CY, TM, IR (bits 0-2): may S, U read cycle, time, instret
//   pmpcfg0-15, pmpaddr0-63  exist and read 0: no PMP entries (the spec's way of having none)
// Interrupts: an M-level one (not delegated) is taken below M, or in M with MIE; a delegated
// one below S, or in S with SIE, never in M. M-level ones first, then each level in the
// spec's order: external, software, timer.
// With MMU = 0 none of it is built: priv is M for good, and everything reads as before.
//
// F_EXT adds the F extension's state (docs/f_extension.md):
//   fflags (0x001), frm (0x002), fcsr (0x003 = frm << 5 | fflags). An F instruction that
//             retires ORs its flags into fflags (fp_flags)
//   mstatus   FS (14:13): Off at reset; Initial, Clean or Dirty as written. Any F instruction
//             that retires and may change F state (fp_dirty), and any write to fflags/frm/fcsr,
//             makes it Dirty. SD (31) reads 1 while FS is Dirty. sstatus shows FS and SD too.
//             While FS is Off every F instruction is illegal (rv32i_datapath, from fs_off)
//   misa      F (bit 5)
//
// V_EXT adds the vector state (Zve32x, docs/vector.md): vstart (0x008), vxsat (0x009), vxrm
// (0x00A), vcsr (0x00F), vl (0xC20), vtype (0xC21), vlenb (0xC22 = 16), and mstatus/sstatus.VS
// (10:9), which works like FS. misa is unchanged (Zve32x is not V)
//
// DEBUG adds what the debugger needs (docs/debug.md), reached only through the dbg_csr_* port
// (the debug module's abstract commands, while the core is halted):
//   dcsr      ebreakm (15), cause (8:6), step (2); prv reads 3, xdebugver 4. stepie, stopcount
//             and stoptime are 0: no interrupts while stepping, counters and the timer run
//   dpc       the pc of the instruction the core halted on (and where it resumes)
//   tselect, tdata1, tdata2, tinfo   NTRIG mcontrol triggers, debugger only (dmode reads 1),
//             action 1 (enter Debug Mode), match 0 (equal), timing 0 (before the instruction),
//             execute/store/load, m. Fields that can't change read as the only value they have
// While halted (dbg_mode) trap_vector is dpc: resuming is a redirect there, like mret.

module rv32i_csr import rv32i_pkg::*; #(
    parameter bit M_EXT = 1'b1,
    parameter bit NN_EXT = 1'b1,
    parameter bit DEBUG = 1'b0,
    parameter bit MMU = 1'b0,
    parameter bit A_EXT = 1'b0,
    parameter bit F_EXT = 1'b0,
    parameter bit V_EXT = 1'b0,
    parameter int HART_ID = 0       // mhartid (rv32i_core HARTS > 1)
)(
    input  logic        clk,
    input  logic        rst_n,

    // the CSR instruction in EX. csr_en is already gated by valid and by a trap taken this cycle
    input  logic        csr_en,
    input  logic [2:0]  csr_op,        // funct3
    input  logic [11:0] csr_addr,
    input  logic [4:0]  csr_zimm,      // the rs1 field: uimm for the i forms, and the "writes" test
    input  logic [31:0] csr_src,       // rs1 after forwarding
    output logic [31:0] csr_rdata,     // the old value, what rd gets

    // trap entry and return, from rv32i_datapath. at most one of trap/mret is high
    input  logic        trap,
    input  logic        trap_irq,      // 1: interrupt, 0: exception
    input  logic [3:0]  trap_code,
    input  logic [31:0] trap_pc,
    input  logic [31:0] trap_tval,
    input  logic [3:0]  exc_code,      // the exception EX would take, for trap_vector (MMU)
    input  logic        mret,
    input  logic        sret,          // MMU
    input  logic        retire,        // an instruction leaves EX for MEM: minstret counts it
    input  logic        retire2,       // ... and a second one with it (ISSUE = 2; only with retire)

    input  logic        irq_soft,
    input  logic        irq_timer,
    input  logic        irq_ext,
    input  logic [63:0] mtime,         // for the time/timeh CSRs

    output logic        irq_pending,   // trap the next valid instruction in EX
    output logic [3:0]  irq_code,
    output logic [31:0] trap_vector,   // where a trap taken this cycle goes
    output logic [31:0] mepc_o,        // where mret goes
    output logic [31:0] sepc_o,        // where sret goes (MMU)

    // MMU: the state the rest of the core translates and decodes with. All flops
    output logic [1:0]  priv,          // the current privilege level
    output logic [1:0]  dpriv,         // the level loads and stores run at (mstatus.MPRV)
    output logic        satp_mode,     // Sv32 on
    output logic [21:0] satp_ppn,
    output logic        st_sum,
    output logic        st_mxr,
    output logic        st_tvm,
    output logic        st_tw,
    output logic        st_tsr,
    output logic [2:0]  cnt_en,        // cycle, time, instret readable at this level
    input  logic        dbg_resume,    // the debugger resumes: priv goes back to dcsr.prv

    // F_EXT: what an F instruction retiring this cycle does to the F state, and that state
    input  logic [4:0]  fp_flags,      // OR into fflags (already gated by its retire)
    input  logic        fp_dirty,      // FS becomes Dirty
    output logic        fs_off,        // mstatus.FS is Off (flop)
    output logic [2:0]  frm,           // the dynamic rounding mode (flop)

    // V_EXT: what a vector instruction leaving EX does to the vector state, and that state
    input  logic        v_retire,      // a vector instruction retires: vstart = 0, VS Dirty
    input  logic        v_kill,        // a vector instruction is killed (trap, debug, replay): vstart = v_vk
    input  logic [6:0]  v_vk,
    input  logic        v_wrote,       // ... after one of its load micro-ops went down
    input  logic        v_setvl,       // with v_retire: vl, vtype, vill take these
    input  logic [7:0]  v_nvl,
    input  logic [7:0]  v_nvtype,
    input  logic        v_nvill,
    input  logic        v_sat,         // vxsat = 1 (the vector engine, as it finishes)
    output logic        vs_off,        // mstatus.VS is Off (flop)
    output logic [7:0]  vl,
    output logic [7:0]  vtype,
    output logic        vill,
    output logic [6:0]  vstart,
    output logic [1:0]  vxrm,

    // debug (DEBUG). dbg_enter: the instruction in EX (trap_pc) is halted instead of run
    input  logic        dbg_mode,      // halted, or on the way there: trap_vector is dpc
    input  logic        dbg_enter,
    input  logic [2:0]  dbg_cause,
    input  logic [NTRIG-1:0] dbg_hit,  // the triggers that fired, with cause DBG_TRIGGER
    input  logic        dbg_csr_go,    // the debugger's access, this cycle (halted)
    input  logic        dbg_csr_wr,    // ... is a write (ignored if dbg_csr_err)
    input  logic [11:0] dbg_csr_addr,
    input  logic [31:0] dbg_csr_wdata,
    output logic [31:0] dbg_csr_rdata,
    output logic        dbg_csr_err,   // no such CSR, or a write to a read-only one
    output logic        dcsr_step,
    output logic        dcsr_ebreakm,
    output logic [NTRIG-1:0]       trig_x,     // armed execute / store / load triggers
    output logic [NTRIG-1:0]       trig_st,
    output logic [NTRIG-1:0]       trig_ld,
    output logic [NTRIG-1:0][31:0] trig_addr   // their tdata2
);

    // MXL=1 (32-bit), I, M with M_EXT, X (a non-standard extension, Xjfnn) with NN_EXT
    localparam logic [31:0] MISA = 32'h4000_0100 | (M_EXT ? 32'h0000_1000 : 32'h0) |
                                   (NN_EXT ? 32'h0080_0000 : 32'h0) |
                                   (MMU ? 32'h0014_0000 : 32'h0) |       // S, U
                                   (A_EXT ? 32'h0000_0001 : 32'h0) |
                                   (F_EXT ? 32'h0000_0020 : 32'h0);
    localparam logic [15:0] MEDELEG_W = 16'hB3FF;     // the exceptions S-mode may be handed
    localparam logic [11:0] MIDELEG_W = 12'h222;      // SSI, STI, SEI

    logic        mstatus_mie, mstatus_mpie;
    logic        mie_msie, mie_mtie, mie_meie;
    logic [29:0] mtvec_base;
    logic        mtvec_vec;
    logic [31:0] mscratch, mtval;
    logic [29:0] mepc;
    logic        mcause_irq;
    logic [3:0]  mcause_code;
    logic [63:0] mcycle, minstret;
    logic [63:0] minstret_p1, minstret_p2, minstret_a;   // minstret counts a cycle late, see below
    logic        ret_q, ret2_q;

    // MMU state (tied off without it, so the reads and the interrupt logic below come out as
    // they were for an M-only core)
    logic [1:0]  priv_r, mpp_r;
    logic        st_sie, st_spie, st_spp, st_mprv;
    logic        mie_ssie, mie_stie, mie_seie, ssip_r, stip_r, seip_r;
    logic [15:0] medeleg;
    logic [11:0] mideleg;
    logic [29:0] stvec_base, sepc;
    logic        stvec_vec, scause_irq;
    logic [3:0]  scause_code;
    logic [31:0] sscratch, stval;
    logic [2:0]  mcen, scen;
    logic [1:0]  dbg_prv;           // dcsr.prv (DEBUG): the level the core halted in

    // F state (F_EXT; tied off without it)
    logic [1:0]  fs_r;
    logic [2:0]  frm_r;
    logic [4:0]  fflags_r;
    logic        sd;
    // V state (V_EXT; tied off without it)
    logic [1:0]  vs_r;
    logic [6:0] vstart_r;
    logic       vxsat_r, vill_r;
    logic [1:0] vxrm_r;
    logic [7:0] vl_r, vtype_r;
    assign sd = fs_r == 2'b11 || vs_r == 2'b11;

    logic [31:0] mstatus_r, mie_r, mip_r, sstatus_r;
    assign mstatus_r = {sd, 8'd0, st_tsr, st_tw, st_tvm, st_mxr, st_sum, st_mprv, 2'd0, fs_r, mpp_r,
                        vs_r, st_spp, mstatus_mpie, 1'b0, st_spie, 1'b0, mstatus_mie, 1'b0, st_sie,
                        1'b0};
    assign sstatus_r = {sd, 11'd0, st_mxr, st_sum, 3'd0, fs_r, 2'd0, vs_r, st_spp, 2'd0, st_spie, 3'd0,
                        st_sie, 1'b0};
    assign mie_r     = {20'd0, mie_meie, 1'b0, mie_seie, 1'b0, mie_mtie, 1'b0, mie_stie, 1'b0,
                        mie_msie, 1'b0, mie_ssie, 1'b0};
    assign mip_r     = {20'd0, irq_ext,  1'b0, seip_r, 1'b0, irq_timer, 1'b0, stip_r, 1'b0,
                        irq_soft, 1'b0, ssip_r, 1'b0};

    assign priv      = priv_r;
    assign dpriv     = (st_mprv && priv_r == PRV_M) ? mpp_r : priv_r;
    assign cnt_en    = priv_r == PRV_M ? 3'b111 : priv_r == PRV_S ? mcen : (mcen & scen);

    // ---------------------------------------------------------------- interrupts
    // fixed priority, the spec's order: external, software, timer; M-level ones before
    // delegated ones (see the header). Without MMU only the M bits exist and m_en is MIE
    logic [11:0] pend, m_pend, s_pend;
    logic        m_en, s_en, m_any;
    logic [3:0]  m_code, s_code;
    assign pend   = mie_r[11:0] & mip_r[11:0];
    assign m_en   = priv_r != PRV_M || mstatus_mie;
    assign s_en   = priv_r == PRV_U || (priv_r == PRV_S && st_sie);
    assign m_pend = pend & ~mideleg & {12{m_en}};
    assign s_pend = pend &  mideleg & {12{s_en}};
    assign m_any  = |m_pend;

    function automatic logic [3:0] pick(input logic [11:0] p);
        return p[IRQ_MEI] ? IRQ_MEI : p[IRQ_MSI] ? IRQ_MSI : p[IRQ_MTI] ? IRQ_MTI :
               p[IRQ_SEI] ? IRQ_SEI : p[IRQ_SSI] ? IRQ_SSI : IRQ_STI;
    endfunction
    assign m_code = pick(m_pend);
    assign s_code = pick(s_pend);

    // dcsr.step (stepie = 0): no interrupts while the debugger single-steps
    logic step_r;
    assign irq_pending = (m_any || |s_pend) && !(DEBUG && step_r);
    assign irq_code    = m_any ? m_code : s_code;

    // where a trap goes: S-mode if it comes from below M and is delegated. irq_pending decides
    // which kind a trap is (rv32i_datapath gives an interrupt priority), so the vector needs no
    // trap input; for an exception it does need the code
    logic        irq_to_s, exc_to_s, to_s, t_s;
    assign irq_to_s = MMU && !m_any;
    assign exc_to_s = MMU && priv_r != PRV_M && medeleg[exc_code];
    assign to_s     = irq_pending ? irq_to_s : exc_to_s;
    assign t_s      = trap_irq ? irq_to_s : (MMU && priv_r != PRV_M && medeleg[trap_code]);

    // an exception, or an interrupt in direct mode, goes to BASE
    logic [29:0] dpc_r;
    // MMU: the vectored-interrupt offset is added to both bases ahead of the S-or-M choice.
    // to_s depends on the exception's cause (medeleg), which comes late in EX (a misaligned
    // jump target), and this keeps the adder's carry chain out of that path. Without MMU
    // there is only mtvec
    logic [29:0] v_off, m_vec, s_vec;
    assign v_off       = irq_pending ? {26'd0, irq_code} : 30'd0;
    assign m_vec       = mtvec_base + ((irq_pending && mtvec_vec) ? {26'd0, irq_code} : 30'd0);
    assign s_vec       = stvec_base + (stvec_vec ? v_off : 30'd0);
    assign trap_vector = (DEBUG && dbg_mode) ? {dpc_r, 2'b00} :
                         {(MMU && to_s) ? s_vec : m_vec, 2'b00};
    assign mepc_o      = {mepc, 2'b00};
    assign sepc_o      = {sepc, 2'b00};

    // the CSRs MMU adds (the PMP ones read 0)
    function automatic logic [31:0] mmu_rdata(input logic [11:0] a);
        case (a)
            CSR_SSTATUS:    return sstatus_r;
            CSR_SIE:        return mie_r & {20'd0, mideleg};
            CSR_STVEC:      return {stvec_base, 1'b0, stvec_vec};
            CSR_SCOUNTEREN: return {29'd0, scen};
            CSR_SSCRATCH:   return sscratch;
            CSR_SEPC:       return {sepc, 2'b00};
            CSR_SCAUSE:     return {scause_irq, 27'd0, scause_code};
            CSR_STVAL:      return stval;
            CSR_SIP:        return mip_r & {20'd0, mideleg};
            CSR_SATP:       return {satp_mode, 9'd0, satp_ppn};
            CSR_MEDELEG:    return {16'd0, medeleg};
            CSR_MIDELEG:    return {20'd0, mideleg};
            CSR_MCOUNTEREN: return {29'd0, mcen};
            default:        return 32'd0;
        endcase
    endfunction

    // ---------------------------------------------------------------- read
    always_comb begin
        case (csr_addr)
            CSR_MSTATUS:   csr_rdata = mstatus_r;
            CSR_MISA:      csr_rdata = MISA;
            CSR_MIE:       csr_rdata = mie_r;
            CSR_MTVEC:     csr_rdata = {mtvec_base, 1'b0, mtvec_vec};
            CSR_MSCRATCH:  csr_rdata = mscratch;
            CSR_MEPC:      csr_rdata = {mepc, 2'b00};
            CSR_MCAUSE:    csr_rdata = {mcause_irq, 27'd0, mcause_code};
            CSR_MTVAL:     csr_rdata = mtval;
            CSR_MIP:       csr_rdata = mip_r;
            CSR_MCYCLE,   CSR_CYCLE:    csr_rdata = mcycle[31:0];
            CSR_MCYCLEH,  CSR_CYCLEH:   csr_rdata = mcycle[63:32];
            CSR_MINSTRET, CSR_INSTRET:  csr_rdata = minstret_a[31:0];
            CSR_MINSTRETH, CSR_INSTRETH: csr_rdata = minstret_a[63:32];
            CSR_TIME:      csr_rdata = mtime[31:0];
            CSR_TIMEH:     csr_rdata = mtime[63:32];
            CSR_MHARTID:   csr_rdata = 32'(HART_ID);
            CSR_FFLAGS:    csr_rdata = {27'd0, fflags_r};
            CSR_FRM:       csr_rdata = {29'd0, frm_r};
            CSR_FCSR:      csr_rdata = {24'd0, frm_r, fflags_r};
            // (the vector CSRs in the default arm: without V_EXT, it is the old default arm)
            default:       csr_rdata = (V_EXT && csr_exists_v(csr_addr)) ? v_rdata(csr_addr) :
                                       MMU ? mmu_rdata(csr_addr) : 32'd0;  // the read-zero ones
        endcase
    end


    // ---------------------------------------------------------------- write
    // csrrs/csrrc with x0 (or uimm 0) only read; csrrw always writes
    logic        wr;
    logic [31:0] src, wdata;
    assign src = csr_op[2] ? {27'd0, csr_zimm} : csr_src;
    assign wr  = csr_en && ((csr_op[1:0] == 2'b01) || (csr_zimm != 5'd0));
    always_comb begin
        case (csr_op[1:0])
            2'b01:   wdata = src;                    // rw
            2'b10:   wdata = csr_rdata | src;        // rs
            default: wdata = csr_rdata & ~src;       // rc (00 never gets here: illegal)
        endcase
    end

    // the debugger's writes come in through the same decode. They only happen while the core
    // is halted, so never in the same cycle as an instruction's
    logic        dw, wr_a;
    logic [11:0] wa;
    logic [31:0] wd;
    assign dw   = DEBUG && dbg_csr_go && dbg_csr_wr && !dbg_csr_err;
    assign wr_a = wr || dw;
    assign wa   = dw ? dbg_csr_addr  : csr_addr;
    assign wd   = dw ? dbg_csr_wdata : wdata;

    logic w_mstatus, w_mie, w_mtvec, w_mscratch, w_mepc, w_mcause, w_mtval;
    logic w_mcycle, w_mcycleh, w_minstret, w_minstreth;
    assign w_mstatus   = wr_a && wa == CSR_MSTATUS;
    assign w_mie       = wr_a && wa == CSR_MIE;
    assign w_mtvec     = wr_a && wa == CSR_MTVEC;
    assign w_mscratch  = wr_a && wa == CSR_MSCRATCH;
    assign w_mepc      = wr_a && wa == CSR_MEPC;
    assign w_mcause    = wr_a && wa == CSR_MCAUSE;
    assign w_mtval     = wr_a && wa == CSR_MTVAL;
    assign w_mcycle    = wr_a && wa == CSR_MCYCLE;
    assign w_mcycleh   = wr_a && wa == CSR_MCYCLEH;
    assign w_minstret  = wr_a && wa == CSR_MINSTRET;
    assign w_minstreth = wr_a && wa == CSR_MINSTRETH;
    logic w_sstatus, w_sie, w_stvec, w_scen, w_sscratch, w_sepc, w_scause, w_stval, w_sip;
    logic w_satp, w_medeleg, w_mideleg, w_mcen, w_mip;
    assign w_sstatus   = MMU && wr_a && wa == CSR_SSTATUS;
    assign w_sie       = MMU && wr_a && wa == CSR_SIE;
    assign w_stvec     = MMU && wr_a && wa == CSR_STVEC;
    assign w_scen      = MMU && wr_a && wa == CSR_SCOUNTEREN;
    assign w_sscratch  = MMU && wr_a && wa == CSR_SSCRATCH;
    assign w_sepc      = MMU && wr_a && wa == CSR_SEPC;
    assign w_scause    = MMU && wr_a && wa == CSR_SCAUSE;
    assign w_stval     = MMU && wr_a && wa == CSR_STVAL;
    assign w_sip       = MMU && wr_a && wa == CSR_SIP;
    assign w_satp      = MMU && wr_a && wa == CSR_SATP;
    assign w_medeleg   = MMU && wr_a && wa == CSR_MEDELEG;
    assign w_mideleg   = MMU && wr_a && wa == CSR_MIDELEG;
    assign w_mcen      = MMU && wr_a && wa == CSR_MCOUNTEREN;
    assign w_mip       = MMU && wr_a && wa == CSR_MIP;      // M-mode's SSIP, STIP, SEIP

    // minstret counts a cycle late. retire comes from the trap decision, the last thing EX
    // knows, and it used to drive the 64 clock enables of minstret directly: in the Vivado
    // 100 MHz builds that was the end of every failing path (guide 68). Now retire only loads
    // ret_q, and minstret adds what ret_q holds the next cycle. Software never sees the delay:
    // what it reads (minstret_a) is minstret plus the pending count, a mux whose select is a
    // flop, with both increments ready from the flop (ISSUE = 2: retire2 and ret2_q; tied low
    // in the single-issue core, so this is + 1). minstret_a is always exactly what the old
    // counter (count in the cycle of retire) held, which formal checks (rv32i_isa_formal
    // instret_ref). A write replaces the writing instruction's own count (as before, the spec's
    // "the write is done instead of the increment"), but not a pending one from an earlier
    // instruction: the half that isn't written keeps minstret_a's
    assign minstret_p1 = minstret + 64'd1;
    assign minstret_p2 = minstret + 64'd2;
    assign minstret_a  = !ret_q ? minstret : ret2_q ? minstret_p2 : minstret_p1;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mstatus_mie  <= 1'b0;
            mstatus_mpie <= 1'b0;
            mie_msie     <= 1'b0;
            mie_mtie     <= 1'b0;
            mie_meie     <= 1'b0;
            mtvec_base   <= '0;
            mtvec_vec    <= 1'b0;
            mscratch     <= '0;
            mepc         <= '0;
            mcause_irq   <= 1'b0;
            mcause_code  <= '0;
            mtval        <= '0;
            mcycle       <= '0;
            minstret     <= '0;
            ret_q        <= 1'b0;
            ret2_q       <= 1'b0;
        end else begin
            // a trap and a CSR write never land together: the trap kills the CSR instruction
            if (trap && !t_s) begin
                mstatus_mpie <= mstatus_mie;
                mstatus_mie  <= 1'b0;
                mepc         <= trap_pc[31:2];
                mcause_irq   <= trap_irq;
                mcause_code  <= trap_code;
                mtval        <= trap_tval;
            end else if (mret) begin
                mstatus_mie  <= mstatus_mpie;
                mstatus_mpie <= 1'b1;
            end

            if (w_mstatus) begin
                mstatus_mie  <= wd[3];
                mstatus_mpie <= wd[7];
            end
            if (w_mie) begin
                mie_msie <= wd[3];
                mie_mtie <= wd[7];
                mie_meie <= wd[11];
            end
            if (w_mtvec) begin
                mtvec_base <= wd[31:2];
                mtvec_vec  <= wd[0];      // modes 2/3 are reserved: keep only bit 0 (WARL)
            end
            if (w_mscratch) mscratch <= wd;
            if (w_mepc)     mepc     <= wd[31:2];
            if (w_mcause) begin
                mcause_irq  <= wd[31];
                mcause_code <= wd[3:0];
            end
            if (w_mtval)    mtval    <= wd;

            // a write beats the count for that cycle, so the value written is what's read next
            if (w_mcycle)       mcycle[31:0]  <= wd;
            else if (w_mcycleh) mcycle[63:32] <= wd;
            else                mcycle        <= mcycle + 64'd1;

            if (w_minstret)       minstret <= {minstret_a[63:32], wd};
            else if (w_minstreth) minstret <= {wd, minstret_a[31:0]};
            else                  minstret <= minstret_a;
            ret_q  <= retire  && !w_minstret && !w_minstreth;
            ret2_q <= retire2 && !w_minstret && !w_minstreth;
        end
    end

    // ---------------------------------------------------------------- MMU state
    // trap and xret effects on the M fields are in the block above; these are the rest
    generate
        if (MMU) begin : g_smode
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    priv_r      <= PRV_M;
                    mpp_r       <= PRV_M;
                    st_sie      <= 1'b0;
                    st_spie     <= 1'b0;
                    st_spp      <= 1'b0;
                    st_mprv     <= 1'b0;
                    st_sum      <= 1'b0;
                    st_mxr      <= 1'b0;
                    st_tvm      <= 1'b0;
                    st_tw       <= 1'b0;
                    st_tsr      <= 1'b0;
                    mie_ssie    <= 1'b0;
                    mie_stie    <= 1'b0;
                    mie_seie    <= 1'b0;
                    ssip_r      <= 1'b0;
                    stip_r      <= 1'b0;
                    seip_r      <= 1'b0;
                    medeleg     <= '0;
                    mideleg     <= '0;
                    stvec_base  <= '0;
                    stvec_vec   <= 1'b0;
                    sscratch    <= '0;
                    sepc        <= '0;
                    scause_irq  <= 1'b0;
                    scause_code <= '0;
                    stval       <= '0;
                    satp_mode   <= 1'b0;
                    satp_ppn    <= '0;
                    mcen        <= '0;
                    scen        <= '0;
                end else begin
                    if (trap && t_s) begin
                        st_spie     <= st_sie;
                        st_sie      <= 1'b0;
                        st_spp      <= priv_r[0];
                        priv_r      <= PRV_S;
                        sepc        <= trap_pc[31:2];
                        scause_irq  <= trap_irq;
                        scause_code <= trap_code;
                        stval       <= trap_tval;
                    end else if (trap) begin
                        mpp_r       <= priv_r;
                        priv_r      <= PRV_M;
                    end else if (mret) begin
                        priv_r      <= mpp_r;
                        mpp_r       <= PRV_U;
                        if (mpp_r != PRV_M) st_mprv <= 1'b0;
                    end else if (sret) begin
                        priv_r      <= {1'b0, st_spp};
                        st_sie      <= st_spie;
                        st_spie     <= 1'b1;
                        st_spp      <= 1'b0;
                        st_mprv     <= 1'b0;
                    end else if (DEBUG && dbg_resume) begin
                        priv_r      <= dbg_prv;
                    end

                    if (w_mstatus) begin
                        st_sie  <= wd[1];
                        st_spie <= wd[5];
                        st_spp  <= wd[8];
                        if (wd[12:11] != 2'b10) mpp_r <= wd[12:11];
                        st_mprv <= wd[17];
                        st_sum  <= wd[18];
                        st_mxr  <= wd[19];
                        st_tvm  <= wd[20];
                        st_tw   <= wd[21];
                        st_tsr  <= wd[22];
                    end
                    if (w_sstatus) begin
                        st_sie  <= wd[1];
                        st_spie <= wd[5];
                        st_spp  <= wd[8];
                        st_sum  <= wd[18];
                        st_mxr  <= wd[19];
                    end
                    if (w_mie) begin
                        mie_ssie <= wd[1];
                        mie_stie <= wd[5];
                        mie_seie <= wd[9];
                    end
                    if (w_sie) begin
                        if (mideleg[1]) mie_ssie <= wd[1];
                        if (mideleg[5]) mie_stie <= wd[5];
                        if (mideleg[9]) mie_seie <= wd[9];
                    end
                    if (w_mip) begin
                        ssip_r <= wd[1];
                        stip_r <= wd[5];
                        seip_r <= wd[9];
                    end
                    if (w_sip && mideleg[1]) ssip_r <= wd[1];
                    if (w_medeleg) medeleg <= wd[15:0] & MEDELEG_W;
                    if (w_mideleg) mideleg <= wd[11:0] & MIDELEG_W;
                    if (w_stvec) begin
                        stvec_base <= wd[31:2];
                        stvec_vec  <= wd[0];
                    end
                    if (w_sscratch) sscratch <= wd;
                    if (w_sepc)     sepc     <= wd[31:2];
                    if (w_scause) begin
                        scause_irq  <= wd[31];
                        scause_code <= wd[3:0];
                    end
                    if (w_stval)    stval    <= wd;
                    if (w_satp) begin
                        satp_mode <= wd[31];
                        satp_ppn  <= wd[21:0];
                    end
                    if (w_mcen)     mcen     <= wd[2:0];
                    if (w_scen)     scen     <= wd[2:0];
                end
            end
        end else begin : g_no_smode
            assign priv_r      = PRV_M;
            assign mpp_r       = PRV_M;
            assign st_sie      = 1'b0;
            assign st_spie     = 1'b0;
            assign st_spp      = 1'b0;
            assign st_mprv     = 1'b0;
            assign st_sum      = 1'b0;
            assign st_mxr      = 1'b0;
            assign st_tvm      = 1'b0;
            assign st_tw       = 1'b0;
            assign st_tsr      = 1'b0;
            assign mie_ssie    = 1'b0;
            assign mie_stie    = 1'b0;
            assign mie_seie    = 1'b0;
            assign ssip_r      = 1'b0;
            assign stip_r      = 1'b0;
            assign seip_r      = 1'b0;
            assign medeleg     = '0;
            assign mideleg     = '0;
            assign stvec_base  = '0;
            assign stvec_vec   = 1'b0;
            assign sscratch    = '0;
            assign sepc        = '0;
            assign scause_irq  = 1'b0;
            assign scause_code = '0;
            assign stval       = '0;
            assign satp_mode   = 1'b0;
            assign satp_ppn    = '0;
            assign mcen        = '0;
            assign scen        = '0;
        end
    endgenerate

    // ---------------------------------------------------------------- F state
    generate
        if (F_EXT) begin : g_fstate
            logic w_fflags, w_frm, w_fcsr;
            assign w_fflags = wr_a && wa == CSR_FFLAGS;
            assign w_frm    = wr_a && wa == CSR_FRM;
            assign w_fcsr   = wr_a && wa == CSR_FCSR;
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
`ifdef RV32I_FORMAL_FS_INIT
                    fs_r     <= 2'b01;      // formal only: F usable without a CSR write first
`else
                    fs_r     <= 2'b00;
`endif
                    frm_r    <= 3'd0;
                    fflags_r <= 5'd0;
                end else begin
                    // an F instruction and a CSR instruction never retire together
                    fflags_r <= fflags_r | fp_flags;
                    if (fp_dirty) fs_r <= 2'b11;
                    if (w_fflags) fflags_r <= wd[4:0];
                    if (w_frm)    frm_r    <= wd[2:0];
                    if (w_fcsr) begin
                        fflags_r <= wd[4:0];
                        frm_r    <= wd[7:5];
                    end
                    if (w_fflags || w_frm || w_fcsr) fs_r <= 2'b11;
                    if (w_mstatus || (MMU && w_sstatus)) fs_r <= wd[14:13];
                end
            end
        end else begin : g_no_fstate
            assign fs_r     = 2'b00;
            assign frm_r    = 3'd0;
            assign fflags_r = 5'd0;
        end
    endgenerate
    assign fs_off = fs_r == 2'b00;
    assign frm    = frm_r;

    // ---------------------------------------------------------------- V state
    // vstart, vxsat, vxrm (vcsr = vxrm << 1 | vxsat) are read-write; vl, vtype, vlenb read-only
    // (only vset* writes vl and vtype). vstart keeps 7 bits (VLMAX - 1 = 127 at most), as Spike
    // masks it to VLEN - 1. mstatus.VS (10:9) works like FS: Off at reset, and while Off every
    // vector instruction and vector CSR access is illegal (rv32i_datapath, from vs_off). Any
    // vector instruction that retires, and any write to vstart/vxsat/vxrm/vcsr, makes it Dirty
    generate
        if (V_EXT) begin : g_vstate
            logic w_vstart, w_vxsat, w_vxrm, w_vcsr;
            assign w_vstart = wr_a && wa == CSR_VSTART;
            assign w_vxsat  = wr_a && wa == CSR_VXSAT;
            assign w_vxrm   = wr_a && wa == CSR_VXRM;
            assign w_vcsr   = wr_a && wa == CSR_VCSR;
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
`ifdef RV32I_FORMAL_FS_INIT
                    vs_r     <= 2'b01;
`else
                    vs_r     <= 2'b00;
`endif
                    vstart_r <= '0;
                    vxsat_r  <= 1'b0;
                    vxrm_r   <= 2'd0;
                    vl_r     <= '0;
                    vtype_r  <= '0;
                    vill_r   <= 1'b1;
                end else begin
                    // a vector instruction and a CSR instruction never leave EX together
                    if (v_retire) begin
                        vstart_r <= '0;
                        vs_r     <= 2'b11;
                        if (v_setvl) begin
                            vl_r    <= v_nvl;
                            vtype_r <= v_nvtype;
                            vill_r  <= v_nvill;
                        end
                    end
                    // a load or store killed part way (trap, interrupt, debug halt) has
                    // written the elements before v_vk, and a load maybe some fields of
                    // element v_vk (a segment load whose field 1 faults): the state changed,
                    // so VS is Dirty (otherwise an OS that skips saving Clean state would
                    // lose them)
                    if (v_kill) begin
                        vstart_r <= v_vk;
                        if (v_vk != vstart_r || v_wrote) vs_r <= 2'b11;
                    end
                    if (v_sat)  vxsat_r  <= 1'b1;     // (CSR accesses wait for the engine)
                    if (w_vstart) vstart_r <= wd[6:0];
                    if (w_vxsat)  vxsat_r  <= wd[0];
                    if (w_vxrm)   vxrm_r   <= wd[1:0];
                    if (w_vcsr) begin
                        vxsat_r <= wd[0];
                        vxrm_r  <= wd[2:1];
                    end
                    if (w_vstart || w_vxsat || w_vxrm || w_vcsr) vs_r <= 2'b11;
                    if (w_mstatus || (MMU && w_sstatus)) vs_r <= wd[10:9];
                end
            end
        end else begin : g_no_vstate
            assign vs_r     = 2'b00;
            assign vstart_r = '0;
            assign vxsat_r  = 1'b0;
            assign vxrm_r   = 2'd0;
            assign vl_r     = '0;
            assign vtype_r  = '0;
            assign vill_r   = 1'b1;
        end
    endgenerate
    // a vector CSR's value (for csr_rdata and the debugger; only with V_EXT)
    function automatic logic [31:0] v_rdata(input logic [11:0] a);
        case (a)
            CSR_VSTART: v_rdata = {25'd0, vstart_r};
            CSR_VXSAT:  v_rdata = {31'd0, vxsat_r};
            CSR_VXRM:   v_rdata = {30'd0, vxrm_r};
            CSR_VCSR:   v_rdata = {29'd0, vxrm_r, vxsat_r};
            CSR_VL:     v_rdata = {24'd0, vl_r};
            CSR_VTYPE:  v_rdata = {vill_r, 23'd0, vtype_r};
            default:    v_rdata = 32'd16;      // vlenb
        endcase
    endfunction
    assign vs_off = vs_r == 2'b00;
    assign vl     = vl_r;
    assign vtype  = vtype_r;
    assign vill   = vill_r;
    assign vstart = vstart_r;
    assign vxrm   = vxrm_r;

    // ---------------------------------------------------------------- debug
    generate
        if (DEBUG) begin : g_dbg
            logic                   ebreakm_r;
            logic [2:0]             cause_r;
            logic                   tsel;
            logic [NTRIG-1:0]       t_hit, t_m, t_x, t_st, t_ld;
            logic [NTRIG-1:0][31:0] t_addr;
            logic [1:0]             prv_r;     // dcsr.prv: always M without MMU
            assign dbg_prv = prv_r;

            // what a debugger can read: everything an instruction can, and the debug CSRs.
            // dbg_csr_err leaves as a flop (err_c a cycle late): the "no such CSR" decode of the
            // address is a deep tree, and with it in front of dw it reached every CSR's write
            // enable (about 11 ns estimated). The debugger's address and write flag hold still
            // from its request to its ack, and rv32i_datapath grants the access (dbg_csr_go) no
            // earlier than the cycle after the request first shows, so the flop holds this
            // request's answer by then
            logic err_c;
            always_ff @(posedge clk) dbg_csr_err <= err_c;
            always_comb begin
                err_c = 1'b0;
                case (dbg_csr_addr)
                    CSR_MSTATUS:   dbg_csr_rdata = mstatus_r;
                    CSR_MISA:      dbg_csr_rdata = MISA;
                    CSR_MIE:       dbg_csr_rdata = mie_r;
                    CSR_MTVEC:     dbg_csr_rdata = {mtvec_base, 1'b0, mtvec_vec};
                    CSR_MSCRATCH:  dbg_csr_rdata = mscratch;
                    CSR_MEPC:      dbg_csr_rdata = {mepc, 2'b00};
                    CSR_MCAUSE:    dbg_csr_rdata = {mcause_irq, 27'd0, mcause_code};
                    CSR_MTVAL:     dbg_csr_rdata = mtval;
                    CSR_MIP:       dbg_csr_rdata = mip_r;
                    CSR_MCYCLE,   CSR_CYCLE:    dbg_csr_rdata = mcycle[31:0];
                    CSR_MCYCLEH,  CSR_CYCLEH:   dbg_csr_rdata = mcycle[63:32];
                    CSR_MINSTRET, CSR_INSTRET:  dbg_csr_rdata = minstret_a[31:0];
                    CSR_MINSTRETH, CSR_INSTRETH: dbg_csr_rdata = minstret_a[63:32];
                    CSR_TIME:      dbg_csr_rdata = mtime[31:0];
                    CSR_TIMEH:     dbg_csr_rdata = mtime[63:32];
                    CSR_MHARTID:   dbg_csr_rdata = 32'(HART_ID);
                    CSR_FFLAGS:    begin dbg_csr_rdata = {27'd0, fflags_r};       err_c = !F_EXT; end
                    CSR_FRM:       begin dbg_csr_rdata = {29'd0, frm_r};          err_c = !F_EXT; end
                    CSR_FCSR:      begin dbg_csr_rdata = {24'd0, frm_r, fflags_r}; err_c = !F_EXT; end
                    CSR_DCSR:      dbg_csr_rdata = {4'd4, 12'd0, ebreakm_r, 6'd0, cause_r, 3'd0,
                                                    step_r, prv_r};
                    CSR_DPC:       dbg_csr_rdata = {dpc_r, 2'b00};
                    CSR_TSELECT:   dbg_csr_rdata = {31'd0, tsel};
                    CSR_TDATA1:    dbg_csr_rdata = {4'd2, 1'b1, 6'd0, t_hit[tsel], 4'd0, 4'd1, 5'd0,
                                                    t_m[tsel], 3'd0, t_x[tsel], t_st[tsel], t_ld[tsel]};
                    CSR_TDATA2:    dbg_csr_rdata = t_addr[tsel];
                    CSR_TINFO:     dbg_csr_rdata = 32'h0000_0004;     // type 2 (mcontrol) only
                    default: if (V_EXT && csr_exists_v(dbg_csr_addr)) begin
                        dbg_csr_rdata = v_rdata(dbg_csr_addr);
                    end else begin
                        dbg_csr_rdata = MMU ? mmu_rdata(dbg_csr_addr) : 32'd0;
                        // the read-zero ones are fine
                        err_c         = !csr_exists(dbg_csr_addr) &&
                                        !(MMU && csr_exists_mmu(dbg_csr_addr));
                    end
                endcase
                // read-only (address bits 11:10 = 11): only reads
                if (dbg_csr_addr[11:10] == 2'b11 && dbg_csr_wr) err_c = 1'b1;
            end

            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    ebreakm_r <= 1'b0;
                    step_r    <= 1'b0;
                    prv_r     <= PRV_M;
                    cause_r   <= 3'd0;
                    dpc_r     <= '0;
                    tsel      <= 1'b0;
                    t_hit     <= '0;
                    t_m       <= '0;
                    t_x       <= '0;
                    t_st      <= '0;
                    t_ld      <= '0;
                    t_addr    <= '0;
                end else begin
                    if (dbg_enter) begin
                        if (MMU) prv_r <= priv_r;
                        dpc_r   <= trap_pc[31:2];
                        cause_r <= dbg_cause;
                        if (dbg_cause == DBG_TRIGGER) t_hit <= t_hit | dbg_hit;
                    end
                    if (dw) begin
                        case (dbg_csr_addr)
                            CSR_DCSR: begin
                                ebreakm_r <= dbg_csr_wdata[15];
                                step_r    <= dbg_csr_wdata[2];
                                if (MMU && dbg_csr_wdata[1:0] != 2'b10) prv_r <= dbg_csr_wdata[1:0];
                            end
                            CSR_DPC:     dpc_r <= dbg_csr_wdata[31:2];
                            CSR_TSELECT: tsel  <= dbg_csr_wdata[0];
                            CSR_TDATA1: begin
                                t_hit[tsel] <= dbg_csr_wdata[20];
                                t_m[tsel]   <= dbg_csr_wdata[6];
                                t_x[tsel]   <= dbg_csr_wdata[2];
                                t_st[tsel]  <= dbg_csr_wdata[1];
                                t_ld[tsel]  <= dbg_csr_wdata[0];
                            end
                            CSR_TDATA2:  t_addr[tsel] <= dbg_csr_wdata;
                            default: ;
                        endcase
                    end
                end
            end

            assign dcsr_step    = step_r;
            assign dcsr_ebreakm = ebreakm_r;
            assign trig_x       = t_m & t_x;
            assign trig_st      = t_m & t_st;
            assign trig_ld      = t_m & t_ld;
            assign trig_addr    = t_addr;
        end else begin : g_no_dbg
            assign dbg_prv       = PRV_M;
            assign step_r        = 1'b0;
            assign dpc_r         = '0;
            assign dbg_csr_rdata = '0;
            assign dbg_csr_err   = 1'b1;
            assign dcsr_step     = 1'b0;
            assign dcsr_ebreakm  = 1'b0;
            assign trig_x        = '0;
            assign trig_st       = '0;
            assign trig_ld       = '0;
            assign trig_addr     = '0;
        end
    endgenerate

endmodule
