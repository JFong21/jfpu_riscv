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
// fence.i (FENCEI): decoded as a jump to pc + 4 (rv32i_control_unit), so everything fetched behind
// it is dropped and fetched again; it never goes in the branch predictor. Fence marks it in
// EX/MEM, where rv32i_core holds the pipeline (mem_stall) while it cleans the data cache and
// invalidates the instruction cache, before the jump's target is fetched

module rv32i_datapath import rv32i_pkg::*; #(
    parameter IMEM_SYNC = 0,
    parameter DMEM_SYNC = 0,    // only changes the hazard rules, see rv32i_hazard_unit LATE_LOAD
    parameter bit M_EXT = 1'b1,
    parameter bit NN_EXT = 1'b1,    // Xjfnn: nn.mac, nn.acc, nn.rq (rv32i_nnu)
    parameter int BTB_ENTRIES = 32, // branch target buffer size; 0 builds no predictor
    parameter bit DEBUG = 1'b0,     // halt/resume/step, register access, triggers (rv32i_dm)
    parameter bit ICACHE = 1'b0,    // fetch can miss (if_miss): rv32i_icache
    parameter bit FENCEI = 1'b0     // fence.i is legal, and marked for MEM (Fence)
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
    input  logic [15:0]  dbg_reg_addr,      // regno: 0x0000-0x0fff CSRs, 0x1000-0x101f x0-x31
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
    output logic         fence_mem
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
    logic [2:0]       dbg_cause;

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
            assign id_instr = if_id_q.valid ? imem_rdata : 32'h00000013;
            assign id_raw   = imem_rdata;
        end else begin : g_imem_async
            assign imem_addr = pc;

            // same valid gate as the sync side: the flush leaves instr alone, so this
            // is what makes a killed instruction inert here
            assign id_instr  = if_id_q.valid ? if_id_q.instr : 32'h00000013;
            assign id_raw    = if_id_q.instr;
        end
    endgenerate

    assign if_id_d = '{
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

    rv32i_control_unit #(.M_EXT(M_EXT), .NN_EXT(NN_EXT), .FENCEI(FENCEI)) u_control_unit (
        .opcode      (opcode   ),
        .funct3      (id_funct3),
        .funct7      (funct7   ),
        .instr       (id_instr ),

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
        .Illegal     (Illegal  )
    );

    rv32i_regfile  u_regfile (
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
    logic [NTRIG-1:0]       id_xhit;
    logic [NTRIG-1:0][31:0] id_base;
    always_comb begin
        for (int i = 0; i < NTRIG; i++) begin
            id_xhit[i] = DEBUG && trig_x[i] && if_id_q.pc == trig_addr[i];
            id_base[i] = DEBUG ? trig_addr[i] - imm : 32'd0;
        end
    end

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
        Trap:      Illegal || Ecall || Ebreak,
        TrapCause: Illegal ? EXC_ILLEGAL : Ebreak ? EXC_EBREAK : EXC_ECALL,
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
    assign ex_reads_mem = reads(id_ex_q.uses_rs1, id_ex_q.uses_rs2, id_ex_q.rs1, id_ex_q.rs2,
                                ex_mem_q.MemRead, ex_mem_q.rd);
    assign ex_reads_wb  = reads(id_ex_q.uses_rs1, id_ex_q.uses_rs2, id_ex_q.rs1, id_ex_q.rs2,
                                mem_wb_q.RegWrite && mem_wb_q.WBSel == 2'b01, mem_wb_q.rd);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hit_mem_q <= 1'b0;
            hit_wb_q  <= 1'b0;
        end else if (!mem_stall) begin
            if (id_ex_en) begin
                hit_mem_q <= reads(uses_rs1, uses_rs2, id_rs1, id_rs2, id_ex_q.MemRead, id_ex_q.rd);
                hit_wb_q  <= reads(uses_rs1, uses_rs2, id_rs1, id_rs2, ex_mem_q.MemRead, ex_mem_q.rd);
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
    assign id_miss      = ICACHE && if_id_q.valid && if_miss;
    assign id_kill      = ICACHE && (id_miss || refetch_q);
    assign if_fill_req  = id_miss && !refetch_q;
    assign if_fill_addr = if_id_q.pc;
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
    logic wb_wr, upd1, upd2;
    assign wb_wr = mem_wb_q.RegWrite && !mem_stall && (mem_wb_q.rd != 5'd0);
    assign upd1  = load_use && wb_wr && (mem_wb_q.rd == id_ex_q.rs1);
    assign upd2  = load_use && wb_wr && (mem_wb_q.rd == id_ex_q.rs2);

    rv32i_pipe_id_ex  u_pipe_id_ex (
        .clk     (clk        ),
        .rst_n   (rst_n      ),
        .en      (id_ex_en   ),
        // while halted: bubbles, so EX stays quiet. A missed fetch goes in as a bubble too
        .flush   (id_ex_flush || dbg_mq || (id_kill && id_ex_en)),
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

    rv32i_forwarding_unit  u_forwarding_unit (
        .ex_rs1        (id_ex_q.rs1      ),
        .ex_rs2        (id_ex_q.rs2      ),
        .mem_rd        (ex_mem_q.rd      ),
        .mem_RegWrite  (ex_mem_q.RegWrite),
        .wb_rd         (mem_wb_q.rd      ),
        .wb_RegWrite   (mem_wb_q.RegWrite),
        .fwd_a         (fwd_a            ),
        .fwd_b         (fwd_b            )
    );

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

    assign alu_op_a = id_ex_q.ALUSrcA ? id_ex_q.pc  : op_a;
    assign alu_op_b = id_ex_q.ALUSrcB ? id_ex_q.imm : op_b;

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
    assign ls_mis  = (id_ex_q.MemRead || id_ex_q.MemWrite) &&
                     (id_ex_q.funct3[1:0] == 2'b01 ? ea[0] :        // lh, lhu, sh
                      id_ex_q.funct3[1:0] == 2'b10 ? |ea   : 1'b0); // lw, sw
    assign jmp_mis = id_ex_q.Jump   && redirect_target[1];
    assign br_mis  = id_ex_q.Branch && redirect_target[1];
    assign exc_early = id_ex_q.Trap || ls_mis || jmp_mis;

    assign irq_take    = ex_go && irq_pending && !dbg_early;
    assign early_take  = ex_go && !irq_pending && !dbg_early && !bp_rp && exc_early;
    assign br_mis_take = ex_go && !irq_pending && !dbg_early && !bp_rp && br_mis && bp_redirect;
    assign exc_take    = early_take || br_mis_take;
    assign trap        = irq_take || exc_take;
    assign mret_take   = ex_go && id_ex_q.Mret && !irq_pending && !dbg_early && !bp_rp;

    assign exc_code  = id_ex_q.Trap             ? id_ex_q.TrapCause :
                       (jmp_mis || br_mis)      ? EXC_IMISALIGN     :
                       id_ex_q.MemWrite         ? EXC_SMISALIGN     : EXC_LMISALIGN;
    assign trap_code = irq_take ? irq_code : exc_code;
    // mtval: the instruction bits for an illegal one (only the low 16 for a 16-bit-length
    // encoding, bits 1:0 != 11), the pc for ebreak, the target for a misaligned jump or
    // branch, the address for a misaligned load or store (the ALU adds it), 0 otherwise
    assign exc_tval  = id_ex_q.Trap ?
                           (id_ex_q.TrapCause == EXC_ILLEGAL ? (id_ex_q.instr[1:0] == 2'b11 ? id_ex_q.instr
                                                               : {16'd0, id_ex_q.instr[15:0]}) :
                            id_ex_q.TrapCause == EXC_EBREAK  ? id_ex_q.pc : 32'd0) :
                       (jmp_mis || br_mis) ? redirect_target : alu_result;
    assign trap_tval = irq_take ? 32'd0 : exc_tval;

    // a trap that isn't a misaligned branch, an mret, or a replay: known early, and it
    // redirects. A misaligned branch redirects through redirect_taken, to the trap vector
    // (never predicted, see bp_ok, so bp_pt is low for one and bp_redirect is redirect_taken)
    // resume_take (debug): back to dpc, which is trap_vector while dbg_mode
    assign sys_redirect        = irq_take || early_take || mret_take || replay_take || resume_take;
    assign sys_target          = mret_take ? mepc : trap_vector;
    assign redirect_any        = sys_redirect || bp_redirect;
    assign redirect_any_target = (irq_take || early_take || mret_take || resume_take) ? sys_target :
                                 bp_rp                                 ? id_ex_q.pc       :
                                 br_mis                                ? sys_target       :
                                 bp_pt                                 ? id_ex_q.pc_plus_4 :
                                                                         redirect_target;
    assign retire              = ex_go && !trap && !replay_take && !dbg_take;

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
                           op_a == id_ex_q.dbg_base[i];
    assign dbg_dtrig  = DEBUG && (|dtrig_hit) && !ls_mis && !irq_pending && !bp_rp;
    assign dbg_take   = ex_go && (dbg_early || dbg_dtrig);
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
            if (dbg_mode_q && !resume_go_q && !ex_mem_q.valid && !mem_wb_q.valid && !mem_stall)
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
    logic dbg_go, dbg_is_gpr, dbg_is_csr, dbg_csr_err;
    logic [31:0] dbg_csr_rdata;
    assign dbg_is_gpr    = dbg_reg_addr[15:5] == 11'h080;        // 0x1000-0x101f
    assign dbg_is_csr    = dbg_reg_addr[15:12] == 4'h0;
    assign dbg_go        = DEBUG && dbg_reg_req && dbg_halted_q && !mem_stall;
    assign dbg_reg_ack   = dbg_go;
    assign dbg_reg_err   = !(dbg_is_gpr || (dbg_is_csr && !dbg_csr_err));
    assign dbg_reg_rdata = dbg_is_gpr ? rd2 : dbg_csr_rdata;

    // the table update (rv32i_btb registers it): at retire, a branch or jal that hit with the
    // offset it was made with moves its counter; any other taken branch or jal is put in,
    // weakly taken; anything else that hit (a stale entry) is dropped, as is a replay's
    logic bp_bj, bp_match, ex_fencei;
    // fence.i is a jump to pc + 4 here, but not a jal: bp_ok would never accept it
    assign ex_fencei = FENCEI && id_ex_q.Jump && id_ex_q.instr[6:0] == OP_FENCE;
    assign bp_bj    = id_ex_q.Branch || (id_ex_q.Jump && !id_ex_q.JumpSrc && !ex_fencei);
    assign bp_match = id_ex_q.bp_hit && id_ex_q.bp_ok;
    assign bpu_en   = (retire && (bp_match || (bp_bj && redirect_taken) || id_ex_q.bp_hit)) ||
                      replay_take;
    assign bpu_drop = replay_take || !(bp_match || (bp_bj && redirect_taken));
    assign bpu_ctr  = !bp_match       ? 2'b10 :
                      redirect_taken  ? (id_ex_q.bp_ctr == 2'b11 ? 2'b11 : id_ex_q.bp_ctr + 2'b01) :
                                        (id_ex_q.bp_ctr == 2'b00 ? 2'b00 : id_ex_q.bp_ctr - 2'b01);

    rv32i_csr #(.M_EXT(M_EXT), .NN_EXT(NN_EXT), .DEBUG(DEBUG)) u_csr (
        .clk         (clk                       ),
        .rst_n       (rst_n                     ),
        .csr_en      (ex_go && id_ex_q.Csr && !irq_pending && !dbg_early && !bp_rp),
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
        .mret        (mret_take                 ),
        .retire      (retire                    ),
        .irq_soft    (irq_soft                  ),
        .irq_timer   (irq_timer                 ),
        .irq_ext     (irq_ext                   ),
        .mtime       (mtime                     ),
        .irq_pending (irq_pending               ),
        .irq_code    (irq_code                  ),
        .trap_vector (trap_vector               ),
        .mepc_o      (mepc                      ),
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
    assign ex_busy = mdu_busy || nnu_busy;

    // lui/jal/jalr writeback values are already known at EX, so fold them in here
    // otherwise forwarding ex_result hands the consumer raw ALU garbage. a CSR read and an
    // M result too
    // The ALU result is the late one (forwarding -> ALU), so it gets the last 2:1 mux alone and
    // everything else, all from flops, is chosen ahead of it
    logic        ex_alu;
    logic [31:0] ex_side;
    assign ex_alu = !id_ex_q.Csr && !(M_EXT && id_ex_q.Mdu) && !(NN_EXT && id_ex_q.Nn) && !id_ex_q.WBSel[1];
    always_comb begin
        if (id_ex_q.Csr)               ex_side = csr_rdata;
        else if (M_EXT && id_ex_q.Mdu) ex_side = mdu_result;
        else if (NN_EXT && id_ex_q.Nn) ex_side = nnu_result;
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
    assign ex_mem_d = '{
        ex_result:  ex_result,
        store_data: op_b,
        rd:         id_ex_q.rd,
        funct3:     id_ex_q.funct3,
        WBSel:      id_ex_q.WBSel,
        RegWrite:   id_ex_q.RegWrite && !trap && !ex_busy && !load_use && !bp_rp && !dbg_take && !dbg_mq,
        MemRead:    id_ex_q.MemRead  && !trap && !load_use && !bp_rp && !dbg_take && !dbg_mq,
        MemWrite:   id_ex_q.MemWrite && !trap && !load_use && !bp_rp && !dbg_take && !dbg_mq,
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
    logic dbg_gpr_w;
    assign dbg_gpr_w = dbg_go && dbg_is_gpr && dbg_reg_wr;
    assign mem_wb_d = dbg_gpr_w ? '{
        ex_result: dbg_reg_wdata,
        rd:        dbg_reg_addr[4:0],
        WBSel:     2'b00,
        RegWrite:  1'b1,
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
