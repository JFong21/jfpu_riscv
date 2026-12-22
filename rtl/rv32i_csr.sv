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
//   misa      RV32I, plus M with M_EXT, read-only (writes ignored, which WARL allows)
//   mie/mip   MSIE/MSIP (3), MTIE/MTIP (7), MEIE/MEIP (11). mip is read-only: each pending
//             bit follows its source, and the source is cleared at the device
//   mtvec     BASE (31:2), MODE bit 0: 0 direct, 1 vectored (interrupts go to BASE + 4*cause)
//   mscratch, mepc (bits 1:0 read 0), mcause (bit 31 + a 4-bit code), mtval
//   mcycle/minstret (+h), and the read-only cycle/time/instret (+h) user shadows
//   mvendorid, marchid, mimpid, mhartid, mconfigptr, mstatush read 0

module rv32i_csr import rv32i_pkg::*; #(
    parameter bit M_EXT = 1'b1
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
    output logic [31:0] mepc_o         // where mret goes
);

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

    assign irq_pending = mstatus_mie && (msi || mti || mei);
    assign irq_code    = mei ? IRQ_MEI : msi ? IRQ_MSI : IRQ_MTI;

    // an exception, or an interrupt in direct mode, goes to BASE. irq_pending decides which
    // kind a trap is (rv32i_datapath gives an interrupt priority), so this needs no trap input
    assign trap_vector = {mtvec_base + ((irq_pending && mtvec_vec) ? {26'd0, irq_code} : 30'd0),
                          2'b00};
    assign mepc_o      = {mepc, 2'b00};

    // ---------------------------------------------------------------- read
    always_comb begin
        case (csr_addr)
            CSR_MSTATUS:   csr_rdata = mstatus_r;
            CSR_MISA:      csr_rdata = M_EXT ? 32'h4000_1100 : 32'h4000_0100;  // MXL=1 (32-bit), I, M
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

    logic w_mstatus, w_mie, w_mtvec, w_mscratch, w_mepc, w_mcause, w_mtval;
    logic w_mcycle, w_mcycleh, w_minstret, w_minstreth;
    assign w_mstatus   = wr && csr_addr == CSR_MSTATUS;
    assign w_mie       = wr && csr_addr == CSR_MIE;
    assign w_mtvec     = wr && csr_addr == CSR_MTVEC;
    assign w_mscratch  = wr && csr_addr == CSR_MSCRATCH;
    assign w_mepc      = wr && csr_addr == CSR_MEPC;
    assign w_mcause    = wr && csr_addr == CSR_MCAUSE;
    assign w_mtval     = wr && csr_addr == CSR_MTVAL;
    assign w_mcycle    = wr && csr_addr == CSR_MCYCLE;
    assign w_mcycleh   = wr && csr_addr == CSR_MCYCLEH;
    assign w_minstret  = wr && csr_addr == CSR_MINSTRET;
    assign w_minstreth = wr && csr_addr == CSR_MINSTRETH;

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
                mstatus_mie  <= wdata[3];
                mstatus_mpie <= wdata[7];
            end
            if (w_mie) begin
                mie_msie <= wdata[3];
                mie_mtie <= wdata[7];
                mie_meie <= wdata[11];
            end
            if (w_mtvec) begin
                mtvec_base <= wdata[31:2];
                mtvec_vec  <= wdata[0];      // modes 2/3 are reserved: keep only bit 0 (WARL)
            end
            if (w_mscratch) mscratch <= wdata;
            if (w_mepc)     mepc     <= wdata[31:2];
            if (w_mcause) begin
                mcause_irq  <= wdata[31];
                mcause_code <= wdata[3:0];
            end
            if (w_mtval)    mtval    <= wdata;

            // a write beats the count for that cycle, so the value written is what's read next
            if (w_mcycle)       mcycle[31:0]  <= wdata;
            else if (w_mcycleh) mcycle[63:32] <= wdata;
            else                mcycle        <= mcycle + 64'd1;

            if (w_minstret)       minstret[31:0]  <= wdata;
            else if (w_minstreth) minstret[63:32] <= wdata;
            else if (retire)      minstret        <= minstret + 64'd1;
        end
    end

endmodule
