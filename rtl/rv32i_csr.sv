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
//   mvendorid, marchid, mimpid, mhartid, mconfigptr, mstatush read 0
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
    parameter bit DEBUG = 1'b0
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
    input  logic        mret,
    input  logic        retire,        // an instruction leaves EX for MEM: minstret counts it

    input  logic        irq_soft,
    input  logic        irq_timer,
    input  logic        irq_ext,
    input  logic [63:0] mtime,         // for the time/timeh CSRs

    output logic        irq_pending,   // trap the next valid instruction in EX
    output logic [3:0]  irq_code,
    output logic [31:0] trap_vector,   // where a trap taken this cycle goes
    output logic [31:0] mepc_o,        // where mret goes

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
                                   (NN_EXT ? 32'h0080_0000 : 32'h0);

    logic        mstatus_mie, mstatus_mpie;
    logic        mie_msie, mie_mtie, mie_meie;
    logic [29:0] mtvec_base;
    logic        mtvec_vec;
    logic [31:0] mscratch, mtval;
    logic [29:0] mepc;
    logic        mcause_irq;
    logic [3:0]  mcause_code;
    logic [63:0] mcycle, minstret;

    logic [31:0] mstatus_r, mie_r, mip_r;
    assign mstatus_r = {19'd0, 2'b11, 3'd0, mstatus_mpie, 3'd0, mstatus_mie, 3'd0};
    assign mie_r     = {20'd0, mie_meie, 3'd0, mie_mtie, 3'd0, mie_msie, 3'd0};
    assign mip_r     = {20'd0, irq_ext,  3'd0, irq_timer, 3'd0, irq_soft, 3'd0};

    // ---------------------------------------------------------------- interrupts
    // fixed priority, the spec's order: external, software, timer
    logic msi, mti, mei;
    assign msi = irq_soft  && mie_msie;
    assign mti = irq_timer && mie_mtie;
    assign mei = irq_ext   && mie_meie;

    // dcsr.step (stepie = 0): no interrupts while the debugger single-steps
    logic step_r;
    assign irq_pending = mstatus_mie && (msi || mti || mei) && !(DEBUG && step_r);
    assign irq_code    = mei ? IRQ_MEI : msi ? IRQ_MSI : IRQ_MTI;

    // an exception, or an interrupt in direct mode, goes to BASE. irq_pending decides which
    // kind a trap is (rv32i_datapath gives an interrupt priority), so this needs no trap input
    logic [29:0] dpc_r;
    assign trap_vector = (DEBUG && dbg_mode) ? {dpc_r, 2'b00} :
                         {mtvec_base + ((irq_pending && mtvec_vec) ? {26'd0, irq_code} : 30'd0),
                          2'b00};
    assign mepc_o      = {mepc, 2'b00};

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
            CSR_MINSTRET, CSR_INSTRET:  csr_rdata = minstret[31:0];
            CSR_MINSTRETH, CSR_INSTRETH: csr_rdata = minstret[63:32];
            CSR_TIME:      csr_rdata = mtime[31:0];
            CSR_TIMEH:     csr_rdata = mtime[63:32];
            default:       csr_rdata = 32'd0;               // the read-zero ones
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
        end else begin
            // a trap and a CSR write never land together: the trap kills the CSR instruction
            if (trap) begin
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

            if (w_minstret)       minstret[31:0]  <= wd;
            else if (w_minstreth) minstret[63:32] <= wd;
            else if (retire)      minstret        <= minstret + 64'd1;
        end
    end

    // ---------------------------------------------------------------- debug
    generate
        if (DEBUG) begin : g_dbg
            logic                   ebreakm_r;
            logic [2:0]             cause_r;
            logic                   tsel;
            logic [NTRIG-1:0]       t_hit, t_m, t_x, t_st, t_ld;
            logic [NTRIG-1:0][31:0] t_addr;

            // what a debugger can read: everything an instruction can, and the debug CSRs
            always_comb begin
                dbg_csr_err = 1'b0;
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
                    CSR_MINSTRET, CSR_INSTRET:  dbg_csr_rdata = minstret[31:0];
                    CSR_MINSTRETH, CSR_INSTRETH: dbg_csr_rdata = minstret[63:32];
                    CSR_TIME:      dbg_csr_rdata = mtime[31:0];
                    CSR_TIMEH:     dbg_csr_rdata = mtime[63:32];
                    CSR_DCSR:      dbg_csr_rdata = {4'd4, 12'd0, ebreakm_r, 6'd0, cause_r, 3'd0,
                                                    step_r, 2'b11};
                    CSR_DPC:       dbg_csr_rdata = {dpc_r, 2'b00};
                    CSR_TSELECT:   dbg_csr_rdata = {31'd0, tsel};
                    CSR_TDATA1:    dbg_csr_rdata = {4'd2, 1'b1, 6'd0, t_hit[tsel], 4'd0, 4'd1, 5'd0,
                                                    t_m[tsel], 3'd0, t_x[tsel], t_st[tsel], t_ld[tsel]};
                    CSR_TDATA2:    dbg_csr_rdata = t_addr[tsel];
                    CSR_TINFO:     dbg_csr_rdata = 32'h0000_0004;     // type 2 (mcontrol) only
                    default: begin
                        dbg_csr_rdata = 32'd0;
                        dbg_csr_err   = !csr_exists(dbg_csr_addr);   // the read-zero ones are fine
                    end
                endcase
                // read-only (address bits 11:10 = 11): only reads
                if (dbg_csr_addr[11:10] == 2'b11 && dbg_csr_wr) dbg_csr_err = 1'b1;
            end

            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    ebreakm_r <= 1'b0;
                    step_r    <= 1'b0;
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
                        dpc_r   <= trap_pc[31:2];
                        cause_r <= dbg_cause;
                        if (dbg_cause == DBG_TRIGGER) t_hit <= t_hit | dbg_hit;
                    end
                    if (dw) begin
                        case (dbg_csr_addr)
                            CSR_DCSR: begin
                                ebreakm_r <= dbg_csr_wdata[15];
                                step_r    <= dbg_csr_wdata[2];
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
