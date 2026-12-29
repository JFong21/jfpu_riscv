// cocotb toplevel: rv32i_core plus a flat trace of what retires, pulled out of the pipeline
// with hierarchical references, so the RTL needs no debug ports.
//
// Sample everything on the falling edge. By then the flops have settled and the
// combinational WB data is valid.
//   tr_rf_*  the register write committing in WB this cycle (rd != 0 only)
//   tr_st_*  the store leaving MEM this cycle, RAM or MMIO alike, before lane alignment
//   tr_ret   WB holds a real instruction rather than a bubble
//   tr_irq   the core takes an interrupt this cycle, on the instruction in EX (tr_irq_pc).
//            tr_mem_v says whether MEM holds an instruction that will still retire ahead of it
//   tr_ex_ret / tr_exc  the instruction in EX commits this cycle / takes an exception: the
//            scoreboard's clock for when each instruction read its CSRs and saw the
//            interrupt lines
//   tr_mtip, tr_msip, tr_mtime  the core's timer, checked every cycle against a model
//   tr_stall  a bus wait froze the pipeline this cycle: nothing above moves, so each of
//            them is gated by it, and the monitor counts the frozen cycles for the timer reads
//
// Memories are loaded through the backdoor: u_core.u_instr_mem.u_base_mem.mem and
// u_core.dm.u_base_mem.mem are marked verilator public.

//
// DEBUG=1 (DebugTest, make -C dv debug): the core's debug module is built and its JTAG pins
// come out here for tb/jtag.py. tr_dstep is dcsr.step, which masks interrupts.
//
// ISSUE = 2 (make -C dv ISSUE=2): the dual-issue core (rtl/rv32i_dual.sv). Up to two register
// writes leave WB a cycle (tr_rf_* is lane 0, the older; tr_rf_*2 lane 1), and up to two
// instructions commit in EX together. The pipeline coverage events (cov_ev) are the
// single-issue datapath's and stay 0; the ISS-side functional coverage still runs.
//
// ICACHE_SETS/DCACHE_SETS > 0 (make -C dv CACHE=1): every address outside the IO window is cached
// (CACHE_MASK = 0), and the memory behind the caches is tb/cache_mem.sv: 4 KiB that aliases like
// the ISS's (CACHE_ABITS = 12), loaded with the program. So every fetch, load and store goes
// through the caches, which are tiny to make them miss and evict all the time. cm_wait picks its
// latency profile (cache_mem.sv)
module rv32i_tb_top #(
    parameter IMEM_SYNC = 0,
    parameter DMEM_SYNC = 0,
    parameter bit DEBUG = 0,
    parameter int ICACHE_SETS = 0,
    parameter int DCACHE_SETS = 0,
    parameter bit DC_WB = 1,
    parameter int ISSUE = 1,        // 2: the dual-issue core (make -C dv ISSUE=2)
    parameter bit OOO = 0,          // the out-of-order core (make -C dv OOO=1)
    // OOO: the testbench's IO registers read like memory (no side effect on a read), so with
    // IOMEM = 1 the core may load them early, on paths it throws away too (IOMEM_LO/HI over
    // 0x10xx_xxxx; the timer at 0x1F00_0000 stays IO with side effects). make -C dv IOMEM=1
    parameter bit IOMEM = 0
)(
    input  logic        clk,
    input  logic        rst_n,

    output logic        wb_cyc_o,
    output logic        wb_stb_o,
    output logic        wb_we_o,
    output logic [31:0] wb_adr_o,
    output logic [31:0] wb_dat_o,
    output logic [3:0]  wb_sel_o,
    input  logic        wb_ack_i,
    input  logic [31:0] wb_dat_i,
    input  logic        wb_stall_i,
    input  logic        irq_ext_i,

    output logic        tr_ret,
    output logic        tr_rf_we,
    output logic [4:0]  tr_rf_rd,
    output logic [31:0] tr_rf_data,
    output logic        tr_st_we,
    output logic [31:0] tr_st_addr,
    output logic [31:0] tr_st_data,
    output logic [2:0]  tr_st_funct3,
    output logic [3:0]  tr_valid,        // IF/ID, ID/EX, EX/MEM, MEM/WB valid bits
    output logic        tr_irq,
    output logic [3:0]  tr_irq_code,
    output logic [31:0] tr_irq_pc,
    output logic        tr_mem_v,
    output logic        tr_ex_ret,
    output logic        tr_exc,
    output logic        tr_mtip,
    output logic        tr_msip,
    output logic [63:0] tr_mtime,
    output logic        tr_stall,
    output logic        tr_dstep,
    output logic        tr_dhalt,        // halted by the debugger
    // ISSUE = 2: lane 1's register write (younger than tr_rf_*), and lane 1's share of
    // tr_ret / tr_ex_ret / tr_mem_v. Always 0 on the single-issue core
    output logic        tr_ret2,
    output logic        tr_rf_we2,
    output logic [4:0]  tr_rf_rd2,
    output logic [31:0] tr_rf_data2,
    output logic        tr_ex_ret2,
    output logic        tr_mem_v2,

    input  logic        dbg_rst_n,    // debug module + DTM reset, separate so it survives program resets
    input  logic        jtag_tck,
    input  logic        jtag_tms,
    input  logic        jtag_tdi,
    output logic        jtag_tdo,

    input  logic [1:0]  cm_wait,      // cache_mem latency profile (cached configs)

    // pipeline coverage events, one bit each, in fcov.PIPE_EVENTS order
    output logic [127:0] cov_ev
);

    logic         cm_valid, cm_ready, cm_we, cm_rvalid;
    logic [27:0]  cm_addr;
    logic [127:0] cm_wdata, cm_rdata;
    logic [15:0]  cm_wbe;
    // always there (cocotb reaches it by name); without caches nothing drives it
    cache_mem #(.WORDS(1024)) u_cmem (
        .clk (clk), .rst_n (rst_n), .wait_mode (cm_wait),
        .m_valid (cm_valid), .m_ready (cm_ready), .m_we (cm_we), .m_addr (cm_addr),
        .m_wdata (cm_wdata), .m_wbe (cm_wbe), .m_rvalid (cm_rvalid), .m_rdata (cm_rdata),
        .n_reads (), .n_writes ()
    );

    rv32i_core #(
        .IMEM_HEXFILE (""),
        .DMEM_HEXFILE (""),
        .IMEM_SYNC    (IMEM_SYNC),
        .DMEM_SYNC    (DMEM_SYNC),
        .DEBUG        (DEBUG),
        .ICACHE_SETS  (ICACHE_SETS),
        .DCACHE_SETS  (DCACHE_SETS),
        .DC_WB        (DC_WB),
        .CACHE_BASE   (32'h0),
        .CACHE_MASK   (32'h0),
        .CACHE_ABITS  (12),
        .ISSUE        (ISSUE),
        .OOO          (OOO),
        .IOMEM_LO     (IOMEM ? 32'h1000_0000 : 32'h0),
        .IOMEM_HI     (IOMEM ? 32'h1100_0000 : 32'h0)
    ) u_core (
        .clk        (clk),
        .rst_n      (rst_n),
        .wb_cyc_o   (wb_cyc_o),
        .wb_stb_o   (wb_stb_o),
        .wb_we_o    (wb_we_o),
        .wb_adr_o   (wb_adr_o),
        .wb_dat_o   (wb_dat_o),
        .wb_sel_o   (wb_sel_o),
        .wb_ack_i   (wb_ack_i),
        .wb_dat_i   (wb_dat_i),
        .wb_stall_i (wb_stall_i),
        .irq_ext_i  (irq_ext_i),
        .dbg_rst_n  (dbg_rst_n),
        .jtag_tck   (jtag_tck),
        .jtag_tms   (jtag_tms),
        .jtag_tdi   (jtag_tdi),
        .jtag_tdo   (jtag_tdo),
        .ndmreset_o (),
        .m_valid    (cm_valid),
        .m_ready    (cm_ready),
        .m_we       (cm_we),
        .m_addr     (cm_addr),
        .m_wdata    (cm_wdata),
        .m_wbe      (cm_wbe),
        .m_rvalid   (cm_rvalid),
        .m_rdata    (cm_rdata),
        .cache_ev   ()
    );
    // what the Python side reads of the datapath, whichever one it is (cocotb's Verilator VPI
    // can't see inside the core's generate blocks): the register file, the pc, two conditions
    logic [31:0] tb_rf [1:31];
    logic [31:0] tb_pc;
    logic        tb_load_use, tb_redirect;

    generate if (OOO) begin : g_tro
        // the out-of-order datapath (rtl/rv32i_ooo.sv): everything is seen at commit, up to two
        // a cycle (tr_*2 the younger). Stores reach memory after they commit, from the store
        // queue, in order: tr_st_* is that access (the M stage). An instruction's clock (EX on
        // the in-order cores: where it reads CSRs and the interrupt lines) is its commit cycle,
        // except an IO load's, which is the cycle it was sent (it can't be interrupted after
        // that, and it reads the device in the next cycle, as an in-order load in MEM does)
        wire stall      = u_core.mem_stall;
        wire io_issue   = u_core.g_ooo.dp.mem_ld && !stall && (u_core.g_ooo.dp.lq[u_core.g_ooo.dp.ld_i].io ||
                                                     u_core.g_ooo.dp.lq[u_core.g_ooo.dp.ld_i].tm) &&
                          !u_core.g_ooo.dp.lq[u_core.g_ooo.dp.ld_i].sp;
        assign tb_rf       = u_core.g_ooo.dp.arf;
        assign tb_pc       = u_core.g_ooo.dp.pc;
        assign tb_load_use = u_core.g_ooo.dp.mp_q;
        assign tb_redirect = u_core.g_ooo.dp.red;
        assign tr_stall    = stall;
        assign tr_dstep    = 1'b0;
        assign tr_dhalt    = 1'b0;
        assign tr_ret      = u_core.g_ooo.dp.c0;
        assign tr_ret2     = u_core.g_ooo.dp.c1;
        assign tr_rf_we    = u_core.g_ooo.dp.aw_e[0] && u_core.g_ooo.dp.aw_rd[0] != 5'd0;
        assign tr_rf_rd    = u_core.g_ooo.dp.aw_rd[0];
        assign tr_rf_data  = u_core.g_ooo.dp.aw_d[0];
        assign tr_rf_we2   = u_core.g_ooo.dp.aw_e[1] && u_core.g_ooo.dp.aw_rd[1] != 5'd0;
        assign tr_rf_rd2   = u_core.g_ooo.dp.aw_rd[1];
        assign tr_rf_data2 = u_core.g_ooo.dp.aw_d[1];
        assign tr_st_we    = u_core.g_ooo.dp.m_v && !u_core.g_ooo.dp.m_ld && !stall;
        assign tr_st_addr  = u_core.g_ooo.dp.m_addr;
        assign tr_st_data  = u_core.g_ooo.dp.m_wd;
        assign tr_st_funct3 = u_core.g_ooo.dp.m_f3;
        assign tr_valid    = {u_core.g_ooo.dp.cnt != '0, 1'b0, 1'b0, u_core.g_ooo.dp.r_q[0].v};
        assign tr_irq      = u_core.g_ooo.dp.irq_take;
        assign tr_irq_code = u_core.g_ooo.dp.irq_code;
        assign tr_irq_pc   = u_core.g_ooo.dp.rob_pc[u_core.g_ooo.dp.head];
        assign tr_mem_v    = 1'b0;
        assign tr_mem_v2   = 1'b0;
        assign tr_ex_ret   = (u_core.g_ooo.dp.c0 && !u_core.g_ooo.dp.io_pend) || io_issue;
        assign tr_ex_ret2  = u_core.g_ooo.dp.c1;
        assign tr_exc      = u_core.g_ooo.dp.exc_take;
        assign tr_mtip     = u_core.irq_timer;
        assign tr_msip     = u_core.irq_soft;
        assign tr_mtime    = u_core.mtime;
        assign cov_ev      = '0;
    end else if (ISSUE == 2) begin : g_trd
        assign tb_rf       = u_core.g_dual.dp.u_regfile.reg_list;
        assign tb_pc       = u_core.g_dual.dp.pc;
        assign tb_load_use = u_core.g_dual.dp.load_use;
        assign tb_redirect = u_core.g_dual.dp.redirect_any;
        // the dual-issue datapath: lane 0 is the older of a pair
        wire stall      = u_core.mem_stall;
        assign tr_stall    = stall;
        assign tr_dstep    = 1'b0;
        assign tr_dhalt    = 1'b0;
        assign tr_ret      = u_core.g_dual.dp.w_q[0].v && !stall;
        assign tr_ret2     = u_core.g_dual.dp.w_q[1].v && !stall;
        assign tr_rf_we    = u_core.g_dual.dp.w_q[0].RegWrite && u_core.g_dual.dp.w_q[0].rd != 5'd0 && !stall;
        assign tr_rf_rd    = u_core.g_dual.dp.w_q[0].rd;
        assign tr_rf_data  = u_core.g_dual.dp.wb_data[0];
        assign tr_rf_we2   = u_core.g_dual.dp.w_q[1].RegWrite && u_core.g_dual.dp.w_q[1].rd != 5'd0 && !stall;
        assign tr_rf_rd2   = u_core.g_dual.dp.w_q[1].rd;
        assign tr_rf_data2 = u_core.g_dual.dp.wb_data[1];
        assign tr_st_we    = u_core.g_dual.dp.mm_we && !stall;
        assign tr_st_addr  = u_core.g_dual.dp.mm_addr;
        assign tr_st_data  = u_core.g_dual.dp.mm_wdata;
        assign tr_st_funct3 = u_core.g_dual.dp.mm_f3;
        assign tr_valid    = {u_core.g_dual.dp.w_q[0].v, u_core.g_dual.dp.m_q[0].v,
                              u_core.g_dual.dp.x_q[0].v, u_core.g_dual.dp.sl_v[0]};
        assign tr_irq      = u_core.g_dual.dp.irq_take;
        assign tr_irq_code = u_core.g_dual.dp.irq_code;
        assign tr_irq_pc   = u_core.g_dual.dp.x_q[0].pc;
        assign tr_mem_v    = u_core.g_dual.dp.m_q[0].v;
        assign tr_mem_v2   = u_core.g_dual.dp.m_q[1].v;
        assign tr_ex_ret   = u_core.g_dual.dp.retire0;
        assign tr_ex_ret2  = u_core.g_dual.dp.retire1;
        assign tr_exc      = u_core.g_dual.dp.trap && !u_core.g_dual.dp.irq_take;
        assign tr_mtip     = u_core.irq_timer;
        assign tr_msip     = u_core.irq_soft;
        assign tr_mtime    = u_core.mtime;
        assign cov_ev      = '0;
    end else begin : g_trs
        assign tb_rf       = u_core.g_single.dp.u_regfile.reg_list;
        assign tb_pc       = u_core.g_single.dp.pc;
        assign tb_load_use = u_core.g_single.dp.load_use;
        assign tb_redirect = u_core.g_single.dp.redirect_taken;
        assign tr_ret2     = 1'b0;
        assign tr_rf_we2   = 1'b0;
        assign tr_rf_rd2   = 5'd0;
        assign tr_rf_data2 = 32'd0;
        assign tr_ex_ret2  = 1'b0;
        assign tr_mem_v2   = 1'b0;
        assign tr_dstep = u_core.g_single.dp.dcsr_step;
        assign tr_dhalt = u_core.g_single.dp.dbg_halted_q;

        wire   stall        = u_core.mem_stall;
        assign tr_stall     = stall;
        assign tr_ret       = u_core.g_single.dp.mem_wb_q.valid && !stall;
        // a debugger's register write (abstract command, put in MEM/WB while halted) is not an
        // instruction's result: the ISS mustn't see it. DebugTest puts the old value back
        logic dbg_wb_q;
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n)      dbg_wb_q <= 1'b0;
            else if (!stall) dbg_wb_q <= u_core.g_single.dp.dbg_gpr_w;
        assign tr_rf_we     = u_core.g_single.dp.mem_wb_q.RegWrite && (u_core.g_single.dp.mem_wb_q.rd != 5'd0) && !stall
                           && !dbg_wb_q;
        assign tr_rf_rd     = u_core.g_single.dp.mem_wb_q.rd;
        assign tr_rf_data   = u_core.g_single.dp.wb_data;
        assign tr_st_we     = u_core.g_single.dp.ex_mem_q.MemWrite && !stall;
        assign tr_st_addr   = u_core.g_single.dp.ex_mem_q.ex_result;
        assign tr_st_data   = u_core.g_single.dp.ex_mem_q.store_data;
        assign tr_st_funct3 = u_core.g_single.dp.ex_mem_q.funct3;
        assign tr_valid     = {u_core.g_single.dp.mem_wb_q.valid, u_core.g_single.dp.ex_mem_q.valid,
                               u_core.g_single.dp.id_ex_q.valid, u_core.g_single.dp.if_id_q.valid};
        assign tr_irq       = u_core.g_single.dp.irq_take;
        assign tr_irq_code  = u_core.g_single.dp.irq_code;
        assign tr_irq_pc    = u_core.g_single.dp.id_ex_q.pc;
        assign tr_mem_v     = u_core.g_single.dp.ex_mem_q.valid;
        assign tr_ex_ret    = u_core.g_single.dp.retire;
        assign tr_exc       = u_core.g_single.dp.exc_take;
        assign tr_mtip      = u_core.irq_timer;
        assign tr_msip      = u_core.irq_soft;
        assign tr_mtime     = u_core.mtime;

        // ------------------------------------------------------------ coverage events
        // Everything here is what the RTL did this cycle, read off the real control signals,
        // so a forwarding or stall bin is only hit when the mux or the stall actually fired.
        wire        ex_v    = u_core.g_single.dp.id_ex_q.valid;
        wire        ex_br   = ex_v && u_core.g_single.dp.id_ex_q.Branch;
        wire        ex_jalr = ex_v && u_core.g_single.dp.id_ex_q.Jump && u_core.g_single.dp.id_ex_q.JumpSrc;
        wire        ex_jal  = ex_v && u_core.g_single.dp.id_ex_q.Jump && !u_core.g_single.dp.id_ex_q.JumpSrc;
        wire        ex_st   = ex_v && u_core.g_single.dp.id_ex_q.MemWrite;
        wire        ex_ld   = ex_v && u_core.g_single.dp.id_ex_q.MemRead;
        // R/I-type ALU ops: write back the ALU, with rs1 (not pc) on port A. Not CSR ops, which
        // share that write-back path: their rs1 has its own events (trap:csr_src_fwd_*), and the
        // immediate forms don't read rs1 at all, though the forwarding mux still follows the field
        wire        ex_alu  = ex_v && u_core.g_single.dp.id_ex_q.RegWrite && u_core.g_single.dp.id_ex_q.WBSel == 2'b00 &&
                              !u_core.g_single.dp.id_ex_q.ALUSrcA && !u_core.g_single.dp.id_ex_q.Csr;
        wire        ex_rr   = ex_alu && !u_core.g_single.dp.id_ex_q.ALUSrcB;
        wire [1:0]  fa      = u_core.g_single.dp.fwd_a;
        wire [1:0]  fb      = u_core.g_single.dp.fwd_b;
        wire [4:0]  ex_rs1  = u_core.g_single.dp.id_ex_q.rs1;
        wire [4:0]  ex_rs2  = u_core.g_single.dp.id_ex_q.rs2;
        wire        m_we    = u_core.g_single.dp.ex_mem_q.RegWrite;
        wire [4:0]  m_rd    = u_core.g_single.dp.ex_mem_q.rd;
        wire        w_we    = u_core.g_single.dp.mem_wb_q.RegWrite;
        wire [4:0]  w_rd    = u_core.g_single.dp.mem_wb_q.rd;
        wire        ex_a    = ex_alu || ex_br || ex_st || ex_ld || ex_jalr;   // really reads rs1
        wire        ex_b    = ex_rr || ex_br || ex_st;                        // really reads rs2
        wire        id_v    = u_core.g_single.dp.if_id_q.valid;
        wire        lu      = u_core.g_single.dp.load_use;
        // tkn: the branch or jump in EX is taken. redir: EX redirects fetch for it, which with the
        // branch predictor is only a taken one it didn't predict or a predicted one that fell through
        wire        tkn     = u_core.g_single.dp.redirect_taken;
        wire        redir   = u_core.g_single.dp.bp_redirect;
        // load-use, as rv32i_hazard_unit sees it from EX: hz_ex* the load one ahead (in MEM),
        // hz_m* (LATE_LOAD) the load two ahead (in WB). The bin names (stall:ex:*, stall:mem:*)
        // date from when the consumer waited in ID with the load in EX or MEM
        wire        ex_u1   = ex_v && u_core.g_single.dp.id_ex_q.uses_rs1;
        wire        ex_u2   = ex_v && u_core.g_single.dp.id_ex_q.uses_rs2;
        wire        w_load  = u_core.g_single.dp.mem_wb_q.RegWrite && u_core.g_single.dp.mem_wb_q.WBSel == 2'b01;
        wire        hz_ex1  = u_core.g_single.dp.ex_mem_q.MemRead && m_rd != 0 && ex_u1 && m_rd == ex_rs1;
        wire        hz_ex2  = u_core.g_single.dp.ex_mem_q.MemRead && m_rd != 0 && ex_u2 && m_rd == ex_rs2;
        wire        hz_m1   = DMEM_SYNC && w_load && w_rd != 0 && ex_u1 && w_rd == ex_rs1;
        wire        hz_m2   = DMEM_SYNC && w_load && w_rd != 0 && ex_u2 && w_rd == ex_rs2;
        // the load-use flags (computed a cycle ahead in rv32i_datapath) against the direct compare
        always_ff @(posedge clk)
            if (rst_n && u_core.g_single.dp.load_use != u_core.g_single.dp.load_use_ref)
                $error("load-use flags say %0d, the direct compare %0d", u_core.g_single.dp.load_use, u_core.g_single.dp.load_use_ref);
        // the forwarding selects (register-number compares a cycle ahead) against the direct
        // compare, whenever EX holds a valid instruction
        always_ff @(posedge clk)
            if (rst_n && u_core.g_single.dp.ex_v &&
                (u_core.g_single.dp.fwd_a != u_core.g_single.dp.fwd_a_ref ||
                 u_core.g_single.dp.fwd_b != u_core.g_single.dp.fwd_b_ref))
                $error("forwarding selects %0d/%0d, the direct compare %0d/%0d",
                       u_core.g_single.dp.fwd_a, u_core.g_single.dp.fwd_b,
                       u_core.g_single.dp.fwd_a_ref, u_core.g_single.dp.fwd_b_ref);
        always_ff @(posedge clk)
            if (rst_n && u_core.g_single.dp.ex_v &&
                (u_core.g_single.dp.alu_op_a != u_core.g_single.dp.alu_a_ref ||
                 u_core.g_single.dp.alu_op_b != u_core.g_single.dp.alu_b_ref))
                $error("ALU inputs %h/%h, the old form %h/%h",
                       u_core.g_single.dp.alu_op_a, u_core.g_single.dp.alu_op_b,
                       u_core.g_single.dp.alu_a_ref, u_core.g_single.dp.alu_b_ref);
        always_ff @(posedge clk)
            if (rst_n && u_core.g_single.dp.ex_v && u_core.g_single.dp.lcn_q != u_core.g_single.dp.lcn_ref)
                $error("late-check flag %0d, the direct form %0d", u_core.g_single.dp.lcn_q, u_core.g_single.dp.lcn_ref);
        // a load-use stall that holds for two cycles of its own; a bus freeze doesn't count
        logic       lu_q;
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n) lu_q <= 1'b0; else if (!stall) lu_q <= lu;

        // traps, see fcov.PIPE_EVENTS
        wire        irq     = u_core.g_single.dp.irq_take;
        wire        exc     = u_core.g_single.dp.exc_take;
        wire        ex_csr  = ex_v && u_core.g_single.dp.id_ex_q.Csr;
        wire [2:0]  mip3    = {u_core.irq_ext_i, u_core.irq_timer, u_core.irq_soft};
        wire [2:0]  mie3    = {u_core.g_single.dp.u_csr.mie_meie, u_core.g_single.dp.u_csr.mie_mtie, u_core.g_single.dp.u_csr.mie_msie};
        wire        gie     = u_core.g_single.dp.u_csr.mstatus_mie;
        // set by an mret, cleared once the first instruction behind it has been in EX
        logic       mret_q;
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n)                     mret_q <= 1'b0;
            else if (u_core.g_single.dp.mret_take)   mret_q <= 1'b1;
            else if (ex_v)                  mret_q <= 1'b0;

        // misaligned exceptions and bus waits
        wire        ls_mis   = ex_v && u_core.g_single.dp.ls_mis;
        wire        mis_any  = ls_mis || (ex_v && u_core.g_single.dp.jmp_mis) || (ex_br && u_core.g_single.dp.br_mis && tkn);
        wire        wb_wait  = u_core.u_dbus.wb_wait;
        wire        mem_wait = u_core.u_dbus.mem_wait;
        wire        w_valid  = u_core.g_single.dp.mem_wb_q.valid;
        wire        w_ld     = w_valid && u_core.g_single.dp.mem_wb_q.WBSel == 2'b01;
        wire        m_v      = u_core.g_single.dp.ex_mem_q.valid;
        wire        m_tmr    = m_v && u_core.u_dbus.is_tmr && (u_core.g_single.dp.dmem_re || u_core.g_single.dp.dmem_we);
        wire        m_ram_st = m_v && u_core.ram_we;
        logic [1:0] wait_run;               // consecutive wb_wait cycles, saturating at 3
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n)       wait_run <= 2'd0;
            else if (wb_wait) wait_run <= (wait_run == 2'd3) ? 2'd3 : wait_run + 2'd1;
            else              wait_run <= 2'd0;

        // M extension (rv32i_mdu). ex_mem_m/mem_wb_m: the instruction in EX/MEM, MEM/WB is an M one
        wire        m_busy   = u_core.g_single.dp.mdu_busy;
        wire        m_start  = u_core.g_single.dp.g_mdu.u_mdu.start;
        wire        m_run    = u_core.g_single.dp.g_mdu.u_mdu.run_q;
        wire        m_done   = u_core.g_single.dp.g_mdu.u_mdu.done_q;
        wire        m_req    = ex_v && u_core.g_single.dp.id_ex_q.Mdu;
        wire        m_ret    = u_core.g_single.dp.retire && u_core.g_single.dp.id_ex_q.Mdu;
        logic       ex_mem_m, mem_wb_m, m_left;
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n) begin
                ex_mem_m <= 1'b0; mem_wb_m <= 1'b0; m_left <= 1'b0;
            end else if (!stall) begin
                ex_mem_m <= m_ret;
                mem_wb_m <= ex_mem_m;
                m_left   <= m_ret;
            end

        // Xjfnn (rv32i_nnu). n_rd: the nn instruction in EX is nn.acc or nn.rq (waits in EX)
        wire        n_busy   = u_core.g_single.dp.nnu_busy;
        wire        n_start  = u_core.g_single.dp.g_nnu.u_nnu.start;
        wire        n_run    = u_core.g_single.dp.g_nnu.u_nnu.run_q;
        wire        n_done   = u_core.g_single.dp.g_nnu.u_nnu.done_q;
        wire        n_inflt  = u_core.g_single.dp.g_nnu.u_nnu.v0 || u_core.g_single.dp.g_nnu.u_nnu.v1;
        wire        n_req    = ex_v && u_core.g_single.dp.id_ex_q.Nn;
        wire        n_mac    = n_req && u_core.g_single.dp.id_ex_q.funct3 == 3'b000;
        wire        n_rd     = n_req && u_core.g_single.dp.id_ex_q.funct3 != 3'b000;
        wire        n_ret    = u_core.g_single.dp.retire && u_core.g_single.dp.id_ex_q.Nn;
        logic       ex_mem_n, mem_wb_n;
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n) begin
                ex_mem_n <= 1'b0; mem_wb_n <= 1'b0;
            end else if (!stall) begin
                ex_mem_n <= n_ret && u_core.g_single.dp.id_ex_q.funct3 != 3'b000;
                mem_wb_n <= ex_mem_n;
            end

        // branch prediction (rv32i_btb): bp_go, the instruction in EX commits this cycle
        wire        bp_go    = u_core.g_single.dp.ex_go;
        wire        bp_pt    = u_core.g_single.dp.bp_pt;
        wire        bp_hit   = u_core.g_single.dp.id_ex_q.bp_hit;
        wire [1:0]  bp_ctr   = u_core.g_single.dp.id_ex_q.bp_ctr;
        wire        bp_bj    = ex_br || ex_jal;
        wire        bp_upd   = u_core.g_single.dp.bpu_en && !u_core.g_single.dp.bpu_drop;
        // pc[31:7]: the tag of the default 32-entry table
        wire        bp_pend  = u_core.g_single.dp.g_btb.u_btb.w_en && u_core.g_single.dp.g_btb.u_btb.valid[u_core.g_single.dp.g_btb.u_btb.r_idx]
                               && u_core.g_single.dp.g_btb.u_btb.r_ent.tag == u_core.g_single.dp.pc[31:7]
                               && u_core.g_single.dp.g_btb.u_btb.w_idx == u_core.g_single.dp.g_btb.u_btb.r_idx;

        wire [51:0] ev_pipe;
        assign cov_ev = {
            1'd0,
            n_busy && (u_core.g_single.dp.retire || exc || irq),                  // nn:busy_retire (illegal)
            n_ret && u_core.g_single.dp.id_ex_q.funct3 == 3'b010,                 // nn:rq_done
            n_ret && u_core.g_single.dp.id_ex_q.funct3 == 3'b001,                 // nn:acc_done
            !stall && (ex_a && fa == 2'b10 || ex_b && fb == 2'b10) && mem_wb_n, // nn:result_fwd:wb
            !stall && (ex_a && fa == 2'b01 || ex_b && fb == 2'b01) && ex_mem_n, // nn:result_fwd:mem
            irq && n_rd,                                                 // nn:irq_takes_rd
            n_busy && u_core.g_single.dp.irq_pending,                             // nn:irq_waits
            n_start && (fa != 2'b00 || fb != 2'b00),                     // nn:start_fwd
            n_rd && !n_run && !n_done && !n_inflt && (stall || lu),      // nn:start_held
            n_rd && !n_done && n_inflt,                                  // nn:drain_wait
            irq && n_mac,                                                // nn:irq_kills_mac
            n_mac && (stall || lu),                                      // nn:mac_held
            n_ret && n_mac && (fa != 2'b00 || fb != 2'b00),              // nn:mac_fwd
            n_ret && n_mac && u_core.g_single.dp.g_nnu.u_nnu.v0,                  // nn:mac_back_to_back
            // a stale entry or a replay: impossible with a fixed program (illegal bins)
            bp_go && u_core.g_single.dp.retire && bp_hit && !u_core.g_single.dp.id_ex_q.bp_ok,  // bp:stale
            u_core.g_single.dp.replay_take,                                       // bp:replay
            bp_pend,                                                     // bp:pending_miss
            bp_go && irq && bp_pt,                                       // bp:irq_on_predicted
            !stall && lu && bp_pt,                                       // bp:held_load_use
            stall && bp_pt,                                              // bp:held_wait
            u_core.g_single.dp.mdu_busy && u_core.g_single.dp.if_id_q.bp_taken && id_v,    // bp:held_mdu
            bp_upd && u_core.g_single.dp.bp_match && !tkn && bp_ctr == 2'b00,     // bp:ctr_floor
            bp_upd && u_core.g_single.dp.bp_match && tkn && bp_ctr == 2'b11,      // bp:ctr_ceiling
            bp_upd && u_core.g_single.dp.bp_match && !tkn && bp_ctr == 2'b10,     // bp:ctr_to_not_taken
            bp_upd && u_core.g_single.dp.bp_match && tkn && bp_ctr == 2'b01,      // bp:ctr_to_taken
            bp_upd && !u_core.g_single.dp.bp_match,                               // bp:alloc
            bp_go && !u_core.g_single.dp.trap && bp_hit && !bp_pt && ex_br && tkn, // bp:hit_not_predicted
            bp_go && bp_pt && ex_br && !tkn && fa != 2'b00,              // bp:fallthrough_fwd
            bp_go && bp_pt && ex_br && !tkn,                             // bp:fallthrough
            bp_go && bp_pt && ex_jal,                                    // bp:jal
            bp_go && bp_pt && ex_br && tkn && fa != 2'b00,               // bp:taken_fwd
            bp_go && bp_pt && ex_br && tkn,                              // bp:taken
            m_busy && (u_core.g_single.dp.retire || exc || irq),                  // mdu:busy_retire (illegal)
            m_busy && u_core.g_single.dp.redirect_any,                            // mdu:busy_redirect (illegal)
            !stall && (ex_a && fa == 2'b10 || ex_b && fb == 2'b10) && mem_wb_m, // mdu:result_fwd:wb
            !stall && (ex_a && fa == 2'b01 || ex_b && fb == 2'b01) && ex_mem_m, // mdu:result_fwd:mem
            m_ret && u_core.g_single.dp.id_ex_q.funct3[2],                        // mdu:div_done
            m_ret && !u_core.g_single.dp.id_ex_q.funct3[2],                       // mdu:mul_done
            m_busy && lu,                                                // mdu:busy_load_use
            m_start && m_left,                                           // mdu:back_to_back
            irq && u_core.g_single.dp.id_ex_q.Mdu,                                // mdu:irq_takes
            m_busy && u_core.g_single.dp.irq_pending,                             // mdu:irq_waits
            m_done && m_req && stall,                                    // mdu:done_held
            m_run && stall,                                              // mdu:wait_while_running
            m_req && !m_run && !m_done && stall,                         // mdu:start_held
            !stall && m_run && w_we && w_rd != 0 &&
                (w_rd == ex_rs1 || w_rd == ex_rs2),                      // mdu:drains_wb_operand
            !stall && m_busy && m_v,                                     // mdu:drains_mem
            m_start && fb == 2'b10,                                      // mdu:start_fwd_b:wb
            m_start && fb == 2'b01,                                      // mdu:start_fwd_b:mem
            m_start && fa == 2'b10,                                      // mdu:start_fwd_a:wb
            m_start && fa == 2'b01,                                      // mdu:start_fwd_a:mem
            // a request while the one before still waits for its ack: must never happen
            wb_stb_o && u_core.u_dbus.io_out && !wb_ack_i,               // wait:stb_while_waiting
            wb_stall_i && !wb_stb_o,                                     // wait:stall_i_idle
            wb_stb_o && wb_ack_i,                                        // wait:stb_on_ack
            wb_wait && wait_run == 2'd3,                                 // wait:ack_long
            wb_wait && !u_core.u_dbus.io_read,                           // wait:store
            wb_wait && u_core.u_dbus.io_read,                            // wait:load
            mem_wait && wb_ack_i && u_core.u_dbus.io_read,               // wait:held_io
            mem_wait && w_ld && !u_core.u_dbus.io_read && !u_core.u_dbus.tmr_read, // wait:held_ram
            mem_wait && w_ld && u_core.u_dbus.tmr_read,                  // wait:held_timer
            wb_wait && m_ram_st,                                         // wait:ram_store_in_mem
            wb_wait && m_tmr,                                            // wait:timer_in_mem
            stall && ex_v && u_core.g_single.dp.id_ex_q.Csr,                      // wait:csr_in_ex
            stall && ex_v && (u_core.g_single.dp.exc_early || u_core.g_single.dp.br_mis && tkn),  // wait:exc_in_ex
            stall && ex_v && u_core.g_single.dp.irq_pending,                      // wait:irq_due
            stall && redir,                                              // wait:redirect
            stall && lu,                                                 // wait:load_use
            mem_wait && wb_wait,                                         // wait:both (illegal)
            mem_wait,                                                    // wait:stall_i
            wb_wait,                                                     // wait:ack
            !stall && irq && mis_any,                                    // trap:irq_beats_misalign
            !stall && exc && u_core.g_single.dp.br_mis && tkn && fa != 2'b00,    // trap:misalign_br_fwd
            !stall && exc && ls_mis && fa != 2'b00,                      // trap:misalign_base_fwd
            !stall && exc && ls_mis && u_core.g_single.dp.id_ex_q.MemWrite && m_v && u_core.g_single.dp.ex_mem_q.MemWrite, // trap:misalign_store_behind_store
            !stall && ex_br && u_core.g_single.dp.br_mis && !tkn,                 // trap:misalign_br_not_taken
            ev_pipe
        };

        // the events from before wait states: what the pipeline did in a cycle it moved
        assign ev_pipe = stall ? 52'd0 : {
            u_core.g_single.dp.id_ex_q.Trap && !ex_v,                             // trap:squashed_exc
            irq && mret_q,                                               // trap:irq_after_mret
            irq && mip3[2] && mie3[2] && (mip3[0] && mie3[0]),           // trap:prio_ext_over_soft
            irq && !mip3[2] && (mip3[0] && mie3[0]) && (mip3[1] && mie3[1]), // trap:prio_soft_over_timer
            !gie && |(mip3 & mie3),                                      // trap:pending_masked_mie
            gie && |mip3 && !(|(mip3 & mie3)),                           // trap:pending_masked_ie
            ex_csr && !irq && fa == 2'b10,                               // trap:csr_src_fwd_wb
            ex_csr && !irq && fa == 2'b01,                               // trap:csr_src_fwd_mem
            irq && u_core.g_single.dp.ex_mem_q.MemRead,                           // trap:irq_older_load
            u_core.g_single.dp.irq_pending && lu,                                 // trap:irq_during_stall
            irq && u_core.g_single.dp.id_ex_q.Trap,                               // trap:irq_beats_exc
            irq && u_core.g_single.dp.id_ex_q.Mret,                               // trap:irq_kills_mret
            irq && u_core.g_single.dp.id_ex_q.Csr,                                // trap:irq_kills_csr
            irq && u_core.g_single.dp.id_ex_q.MemWrite,                           // trap:irq_kills_store
            irq && u_core.g_single.dp.id_ex_q.MemRead,                            // trap:irq_kills_load
            irq && redir,                                                // trap:irq_beats_redirect
            exc && id_v,                                                 // trap:exc_kills_id
            irq && id_v,                                                 // trap:irq_kills_id
            // stall:ld_x0 - load to x0 in MEM, EX reads x0: must not stall
            lu && u_core.g_single.dp.ex_mem_q.MemRead && m_rd == 0 &&
                ((ex_u1 && ex_rs1 == 0) || (ex_u2 && ex_rs2 == 0)) &&
                !hz_ex1 && !hz_ex2 && !hz_m1 && !hz_m2,
            // fwd_wb:load - only when EX uses it: a held instruction's forwarding mux result is dropped,
            // and so is the one in EX while the core is halted (dbg_mq: it is flushed, never runs)
            !lu && !u_core.g_single.dp.dbg_mq && (ex_a && fa == 2'b10 || ex_b && fb == 2'b10) && u_core.g_single.dp.mem_wb_q.WBSel == 2'b01,
            redir && id_v,                                               // redirect:kills_id
            redir && ex_jalr, redir && ex_jal, redir && ex_br,
            lu && redir,                                                 // stall:with_redirect
            lu && lu_q,                                                  // stall:two_cycles
            hz_m2, hz_m1, hz_ex2, hz_ex1,
            // register file write-first bypass into ID
            id_v && u_core.g_single.dp.uses_rs2 && w_we && w_rd != 0 && w_rd == u_core.g_single.dp.id_rs2,
            id_v && u_core.g_single.dp.uses_rs1 && w_we && w_rd != 0 && w_rd == u_core.g_single.dp.id_rs1,
            // an x0 write where a forward would otherwise match
            w_we && w_rd == 0 && ((ex_a && ex_rs1 == 0) || (ex_b && ex_rs2 == 0)),
            m_we && m_rd == 0 && ((ex_a && ex_rs1 == 0) || (ex_b && ex_rs2 == 0)),
            // both stages hold the register: the forward must take EX/MEM
            ex_b && m_we && w_we && m_rd != 0 && m_rd == w_rd && m_rd == ex_rs2,
            ex_a && m_we && w_we && m_rd != 0 && m_rd == w_rd && m_rd == ex_rs1,
            fb == 2'b10 && ex_st, fb == 2'b10 && ex_br, fb == 2'b10 && ex_rr,
            fb == 2'b01 && ex_st, fb == 2'b01 && ex_br, fb == 2'b01 && ex_rr,
            fa == 2'b10 && ex_jalr, fa == 2'b10 && ex_ld, fa == 2'b10 && ex_st, fa == 2'b10 && ex_br,
            fa == 2'b10 && ex_alu,
            fa == 2'b01 && ex_jalr, fa == 2'b01 && ex_ld, fa == 2'b01 && ex_st, fa == 2'b01 && ex_br,
            fa == 2'b01 && ex_alu
        };

    end endgenerate

endmodule
