#!/usr/bin/env python3
"""Inject known pipeline bugs into a private copy of the RTL and check the ISA checks catch them.

Each mutant names the sby task expected to fail. A mutant that passes means the checks have
a blind spot. Runs N mutants in parallel:  python3 formal/mutate.py [jobs [mutant ...]]
"""
import concurrent.futures as cf
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

# name: (file, old, new, task that must fail)
MUTANTS = {
    "fwd_priority": ("rv32i_forwarding_unit.sv",
        "assign fwd_a = (mem_RegWrite && (mem_rd != 5'd0) && (mem_rd == ex_rs1)) ? 2'b01 :\n"
        "                   (wb_RegWrite  && (wb_rd  != 5'd0) && (wb_rd  == ex_rs1)) ? 2'b10 :",
        "assign fwd_a = (wb_RegWrite  && (wb_rd  != 5'd0) && (wb_rd  == ex_rs1)) ? 2'b10 :\n"
        "                   (mem_RegWrite && (mem_rd != 5'd0) && (mem_rd == ex_rs1)) ? 2'b01 :",
        "reg_i0d0"),
    "no_ifid_flush": ("rv32i_hazard_unit.sv",
        "assign if_id_flush = !hold && (redirect_taken || refetch);", "assign if_id_flush = 1'b0;", "pc_i0d0"),
    "no_late_load_stall": ("rv32i_hazard_unit.sv",
        "(hit_mem || (LATE_LOAD && hit_wb))", "(hit_mem || (1'b0 && hit_wb))", "reg_i0d1"),
    "sra_is_srl": ("rv32i_alu.sv",
        "alu_op == ALU_SRA  ? sra_result :", "alu_op == ALU_SRA  ? a >> b[4:0] :", "alu_i0d0"),
    "load_use_rs2": ("rv32i_datapath.sv",
        "hit_mem_q <= reads(uses_rs1, uses_rs2,", "hit_mem_q <= reads(uses_rs1, 1'b0,", "reg_i0d0"),
    "ld_flag_held": ("rv32i_datapath.sv",
        "hit_wb_q  <= ex_reads_mem;", "hit_wb_q  <= 1'b0;", "reg_i0d1"),
    # load-use caught in EX: the held instruction refreshes its operands and commits nothing
    "ld_no_refresh": ("rv32i_datapath.sv",
        "assign upd1  = load_use && wb_wr", "assign upd1  = 1'b0 && wb_wr", "reg_i0d1"),
    "ld_hold_commits": ("rv32i_datapath.sv",
        "assign ex_go = ex_v && !mem_stall && !ex_busy && !load_use;",
        "assign ex_go = ex_v && !mem_stall && !ex_busy;", "pc_i0d0"),
    "ld_held_store": ("rv32i_datapath.sv",
        "MemWrite:   id_ex_q.MemWrite && !trap && !load_use && !bp_rp && !dbg_take && !dbg_mq &&", "MemWrite:   id_ex_q.MemWrite && !trap && !bp_rp && !dbg_take && !dbg_mq &&", "pc_i0d0"),
    # the bubble's load reaches the bus (valid = 0): mem_rd_valid in a pc task. The load-use flag
    # check (ld_flags) no longer sees it: ex_reads_mem counts only valid loads, because an AMO's
    # read micro-op is a valid = 0 load that EX waits for itself
    "ld_held_load": ("rv32i_datapath.sv",
        "id_ex_q.MemRead  && !trap && !load_use && !lc_hold && !bp_rp && !dbg_take && !dbg_mq &&", "id_ex_q.MemRead  && !trap && !lc_hold && !bp_rp && !dbg_take && !dbg_mq &&", "pc_i0d0"),
    "ld_held_regwrite": ("rv32i_datapath.sv",
        "id_ex_q.RegWrite && !trap && !ex_busy && !load_use && !bp_rp && !dbg_take && !dbg_mq &&",
        "id_ex_q.RegWrite && !trap && !ex_busy && !bp_rp && !dbg_take && !dbg_mq &&", "reg_i0d0"),
    "ld_no_refresh2": ("rv32i_datapath.sv",
        "assign upd2  = load_use && wb_wr", "assign upd2  = 1'b0 && wb_wr", "reg_i0d1"),
    "ld_flag_frozen": ("rv32i_datapath.sv",
        "end else if (!mem_stall) begin\n            if (id_ex_en) begin",
        "end else begin\n            if (id_ex_en) begin", "stall_reg_i0d0"),
    "ld_mdu_starts": ("rv32i_datapath.sv",
        ".hold     (mem_stall || load_use        ),", ".hold     (mem_stall                    ),", "reg_i0d0"),
    "jalr_lsb": ("rv32i_target_adder.sv",
        "(rs1 + imm) & ~32'b1", "(rs1 + imm)", "ctrl_i0d0"),
    # traps and interrupts (docs/interrupts.md): each one against trap_* or regtrap_*
    "trap_store_survives": ("rv32i_datapath.sv",
        "MemWrite:   id_ex_q.MemWrite && !trap && !load_use && !bp_rp && !dbg_take && !dbg_mq &&", "MemWrite:   id_ex_q.MemWrite && !load_use && !bp_rp && !dbg_take && !dbg_mq &&", "trap_i0d0"),
    "mepc_plus4": ("rv32i_datapath.sv",
        ".trap_pc     (id_ex_q.pc                ),", ".trap_pc     (id_ex_q.pc_plus_4         ),", "trap_i0d0"),
    "irq_ignores_mie": ("rv32i_csr.sv",
        "assign m_en   = priv_r != PRV_M || mstatus_mie;",
        "assign m_en   = 1'b1;", "trap_i0d0"),
    "irq_prio": ("rv32i_csr.sv",
        "return p[IRQ_MEI] ? IRQ_MEI : p[IRQ_MSI] ? IRQ_MSI :",
        "return p[IRQ_MSI] ? IRQ_MSI : p[IRQ_MEI] ? IRQ_MEI :", "trap_i0d0"),
    "no_vectoring": ("rv32i_csr.sv",
        "((irq_pending && v_vec) ? {26'd0, irq_code} : 30'd0)", "30'd0", "trap_i0d0"),
    "trap_no_flush": ("rv32i_datapath.sv",
        ".redirect_taken  (redirect_any    ),", ".redirect_taken  (redirect_taken  ),", "trap_i0d0"),
    "csrrc_wrong": ("rv32i_csr.sv",
        "default: wdata = csr_rdata & ~src;", "default: wdata = csr_rdata | ~src;", "trap_i0d0"),
    "csr_src_unforwarded": ("rv32i_datapath.sv",
        ".csr_src     (op_a                      ),", ".csr_src     (id_ex_q.rs1_val           ),", "trap_i0d0"),
    "store_f3_legal": ("rv32i_control_unit.sv",
        "legal    = funct3[2:1] == 2'b00 || funct3 == 3'b010;",
        "legal    = funct3[2] == 1'b0;", "trap_i0d0"),
    "mret_no_mie": ("rv32i_csr.sv",
        "mstatus_mie  <= mstatus_mpie;", "mstatus_mie  <= 1'b0;", "trap_i0d0"),
    "ebreak_tval": ("rv32i_datapath.sv",
        "(id_ex_q.TrapCause == EXC_EBREAK || id_ex_q.TrapCause == EXC_IPAGE ||",
        "(id_ex_q.TrapCause == EXC_IPAGE ||", "trap_i0d0"),
    "csr_kill_no_stall": ("rv32i_control_unit.sv",
        "uses_rs1 = !funct3[2];          // csrrwi/si/ci take uimm from the rs1 field",
        "uses_rs1 = 1'b0;", "regtrap_i0d0"),
    # misaligned-access traps
    "mis_half_unchecked": ("rv32i_datapath.sv",
        "(id_ex_q.funct3[1:0] == 2'b01 ? ea[0] :", "(id_ex_q.funct3[1:0] == 2'b01 ? 1'b0 :", "trap_i0d0"),
    "mis_word_bit1_only": ("rv32i_datapath.sv",
        "id_ex_q.funct3[1:0] == 2'b10 ? |ea   : 1'b0);", "id_ex_q.funct3[1:0] == 2'b10 ? ea[1] : 1'b0);", "trap_i0d0"),
    "mis_branch_not_taken": ("rv32i_datapath.sv",
        "assign br_mis_take = ex_go && !irq_pending && !dbg_early && !bp_rp && lc_q && lc_br_q;",
        "assign br_mis_take = ex_go && !irq_pending && !dbg_early && !bp_rp && lc_q;", "trap_i0d0"),
    # guide 64 (late checks): a misaligned branch held a cycle in EX whose operands aren't kept
    # fresh meanwhile, so the second cycle's compare (the redirect) can use a stale one
    "lc_no_refresh": ("rv32i_datapath.sv",
        "assign upd1  = (load_use || fp_hold || lc_hold) && wb_wr", "assign upd1  = (load_use || fp_hold) && wb_wr", "trap_i0d0"),
    # ... or that traps from the second cycle's flop without having been held (taken never registered)
    # ... or that marks its compare taken while a load-use stall still holds stale operands
    # (the flops keep the old answer; lc_br_fresh/lc_dt_fresh see it at once)
    "lc_flag_early": ("rv32i_datapath.sv",
        "else if (lc_hold && !load_use && !fp_hold && !mem_stall) lc_q <= 1'b1;",
        "else if (lc_hold && !fp_hold && !mem_stall) lc_q <= 1'b1;", "pc_i0d0"),
    "lc_no_hold": ("rv32i_datapath.sv",
        "                     v_csr_wait || lc_hold;", "                     v_csr_wait;", "trap_i0d0"),
    # forwarding selects from flops (guide 64): ID/EX's next rs1 taken from ID even while EX holds
    # (the WB flag: on the first held cycle WB gets EX/MEM's instruction, which really writes. The
    # MEM flag's version of this mutant isn't caught: a held EX sends EX/MEM a bubble, so the stale
    # flag meets RegWrite = 0, except an AMO/sc result in X_CHK, which these configs don't build),
    # and EX/MEM's next rd taken while the bus freezes everything
    "fwd_rs_from_id": ("rv32i_datapath.sv",
        "fw1_q <= ex_mem_q.RegWrite && (fw_ld ? fwd_d[0] : fwq[0]);", "fw1_q <= ex_mem_q.RegWrite && fwd_d[0];", "stall_reg_i0d0"),
    # guide 68: the RegWrite bits folded into the flags. EX/MEM's current one instead of its next
    "fwd_mem_we_stale": ("rv32i_datapath.sv",
        "fm1_q <= ex_mem_d.RegWrite && (", "fm1_q <= ex_mem_q.RegWrite && (", "alu_i0d0"),
    # ... and the ALU's own copy: a forward selected although the ALU takes pc (auipc, jal)
    "alu_fwd_srca": ("rv32i_datapath.sv",
        "fmd[0]  && !id_ex_d.ALUSrcA :", "fmd[0] :", "alu_i0d0"),
    "fwd_rd_in_stall": ("rv32i_datapath.sv",
        "        end else if (!mem_stall) begin\n            fm1_q <=", "        end else begin\n            fm1_q <=", "stall_reg_i0d0"),
    # guide 68: the misaligned-jump check from the low bits (jal from ID, jalr from op_a[1:0])
    "mis_jump_unchecked": ("rv32i_datapath.sv",
        "assign jmp_mis = jmj_q || (", "assign jmp_mis = (", "trap_i0d0"),
    "mis_jalr_carry": ("rv32i_datapath.sv",
        "(op_a[1] ^ id_ex_q.imm[1] ^ (op_a[0] & id_ex_q.imm[0])));", "(op_a[1] ^ id_ex_q.imm[1]));", "trap_i0d0"),
    # guide 68: minstret counts a cycle late. A write that drops an earlier instruction's pending
    # count from the half it doesn't write, or a writing instruction counted after its own write
    "instret_pend_lost": ("rv32i_csr.sv",
        "if (w_minstret)       minstret <= {minstret_a[63:32], wd};",
        "if (w_minstret)       minstret <= {minstret[63:32], wd};", "trap_i0d0"),
    "instret_own_counted": ("rv32i_csr.sv",
        "ret_q  <= retire  && !w_minstret && !w_minstreth;", "ret_q  <= retire;", "trap_i0d0"),
    "mis_tval_pc": ("rv32i_datapath.sv",
        "xm_exc              ? va_q            : alu_result;",
        "xm_exc              ? va_q            : id_ex_q.pc;", "trap_i0d0"),
    "mis_store_cause_load": ("rv32i_datapath.sv",
        "id_ex_q.MemWrite         ? EXC_SMISALIGN     : EXC_LMISALIGN;",
        "EXC_LMISALIGN;", "trap_i0d0"),
    # bus wait states (mem_stall): the frozen pipeline (stall_* tasks)
    "stall_idex_runs": ("rv32i_hazard_unit.sv",
        "assign id_ex_en    = !hold;", "assign id_ex_en    = !(ex_busy || load_use);", "stall_pc_i0d0"),
    "stall_ifid_runs": ("rv32i_hazard_unit.sv",
        "assign if_id_en    = !hold;", "assign if_id_en    = !(ex_busy || load_use);", "stall_pc_i0d0"),
    "stall_ex_commits": ("rv32i_datapath.sv",
        "assign ex_go = ex_v && !mem_stall && !ex_busy && !load_use;",
        "assign ex_go = ex_v && !ex_busy && !load_use;", "stall_trap_i0d0"),
    "stall_wb_runs": ("rv32i_datapath.sv",
        ".en     (!mem_stall),\n        .d      (mem_wb_d),", ".en     (1'b1),\n        .d      (mem_wb_d),", "stall_reg_i0d0"),
    # M extension (rv32i_mdu, checked with RV32I_MDU_ALTOPS)
    "mdu_no_hold": ("rv32i_hazard_unit.sv",
        "assign hold = mem_stall || ex_busy || load_use;", "assign hold = mem_stall || load_use;", "pc_i0d0"),
    "mdu_bubble_writes": ("rv32i_datapath.sv",
        "id_ex_q.RegWrite && !trap && !ex_busy && !load_use && !bp_rp && !dbg_take && !dbg_mq &&",
        "id_ex_q.RegWrite && !trap && !load_use && !bp_rp && !dbg_take && !dbg_mq &&",
        "regtrap_i0d0"),
    "mdu_unforwarded": ("rv32i_datapath.sv",
        ".a        (op_a                         ),", ".a        (id_ex_q.rs1_val              ),", "reg_i0d0"),
    "mdu_commits_busy": ("rv32i_datapath.sv",
        "assign ex_go = ex_v && !mem_stall && !ex_busy && !load_use;",
        "assign ex_go = ex_v && !mem_stall && !load_use;", "pc_i0d0"),
    "mdu_mul_early": ("rv32i_mdu.sv",
        "if (!is_div && mv[2]) begin", "if (!is_div && mv[1]) begin", "alu_i0d0"),
    "mdu_stale_result": ("rv32i_datapath.sv",
        ".advance  (id_ex_en || id_ex_flush      ),", ".advance  (id_ex_flush                  ),", "alu_i0d0"),
    "mdu_irq_mid_run": ("rv32i_datapath.sv",
        "assign irq_take    = ex_go && irq_pending && !dbg_early && !amo_lock;",
        "assign irq_take    = (ex_go || ex_v && mdu_busy) && irq_pending && !dbg_early && !amo_lock;", "trap_i0d0"),
    # Xjfnn (rv32i_nnu, checked with RV32I_NNU_ALTOPS against the harness's sh_acc)
    # an nn.mac held in EX (load-use, bus wait) counts once per cycle instead of once
    "nn_held_counts": ("rv32i_datapath.sv",
        ".commit   (retire && id_ex_q.Nn         ),", ".commit   (ex_v && id_ex_q.Nn           ),",
        "nn_alu_i0d0"),
    "nn_no_drain": ("rv32i_nnu.sv",
        "assign start   = rd_req && !run_q && !done_q && drained && (got_q || take);",
        "assign start   = rd_req && !run_q && !done_q && (got_q || take);", "alu_i0d0"),
    "nn_late_operand": ("rv32i_nnu.sv",
        "assign cfg_in  = got_q ? cfg_q : a;", "assign cfg_in  = a;", "reg_i0d0"),
    "nn_take_held": ("rv32i_nnu.sv",
        "assign take    = rd_req && !got_q && !run_q && !done_q && !hold;",
        "assign take    = rd_req && !got_q && !run_q && !done_q;", "reg_i0d1"),
    "nn_no_wait": ("rv32i_datapath.sv",
        "assign ex_busy = mdu_busy || nnu_busy || xm_busy;", "assign ex_busy = mdu_busy || xm_busy;", "alu_i0d0"),
    "nn_wrong_acc": ("rv32i_nnu.sv",
        "acc[i1] <= acc[i1] + dot;", "acc[i0] <= acc[i0] + dot;", "nn_alu_i0d0"),
    # with interrupts and traps (nn_trap: the alu check with TRAPS=1; regtrap checks only
    # registers and passed both of these): an nn.mac killed in EX by an interrupt or a trap
    # still counts, and a read killed after its result was in still sets its accumulator
    "nn_killed_counts": ("rv32i_datapath.sv",
        ".commit   (retire && id_ex_q.Nn         ),", ".commit   (ex_go && id_ex_q.Nn          ),",
        "nn_trap_i0d0"),
    "nn_killed_sets": ("rv32i_nnu.sv",
        "else if (commit && !is_mac)", "else if (rd_req && done_q && !hold)", "nn_trap_i0d0"),
    # branch prediction (rv32i_btb, docs/branch_prediction.md): each one sends fetch down the
    # wrong path or lets a replayed instruction act. Only correctness: a predictor that guesses
    # badly but is always checked (no pending-update miss, a wrong counter) is invisible here.
    # A replay needs a stale entry: a taken branch retires, is fetched again as something else,
    # and that one reaches EX, about 9 steps; seeing what the replay did wrong takes a few more,
    # past the pc tasks' depth 12, so those mutants run on the trap tasks (depth 16, which check
    # pc_cont and mem_valid too). A wrong redirect target only shows against the spec
    # (insn_next, the ctrl tasks): the pc tasks follow the pipeline's own redirects.
    # Not here: rv32i_pipe_id_ex clearing bp_pt/bp_rp on a flush. A flushed slot also loses
    # valid, Branch and Jump, so a stale bp_pt/bp_rp there changes nothing; the clears just
    # keep the bubble tidy in waveforms
    "bp_ok_unchecked": ("rv32i_datapath.sv",
        "assign bp_ok   = (bp_isb", "assign bp_ok   = 1'b1 || (bp_isb", "pc_i0d0"),
    "bp_offset_unchecked": ("rv32i_datapath.sv",
        "bp_bimm[20:2] == if_id_q.bp_off", "1'b1", "pc_i1d1"),
    "bp_jal_is_branch": ("rv32i_datapath.sv",
        "assign bp_isj  = id_instr[6:0] == OP_JAL;", "assign bp_isj  = id_instr[6:0] == OP_JALR;", "trap_i0d0"),
    "bp_no_fallthrough": ("rv32i_datapath.sv",
        ".funct3          (id_ex_q.funct3 ^ {2'b00, id_ex_q.bp_pt}),",
        ".funct3          (id_ex_q.funct3                       ),", "ctrl_i0d0"),
    "bp_jal_redirects": ("rv32i_datapath.sv",
        ".Jump            (id_ex_q.Jump && !id_ex_q.bp_pt      ),",
        ".Jump            (id_ex_q.Jump                        ),", "ctrl_i1d1"),
    "bp_fix_to_target": ("rv32i_datapath.sv",
        "(bp_pt || id_ex_q.CsrFl)              ? id_ex_q.pc_plus_4 :",
        "(bp_pt || id_ex_q.CsrFl)              ? redirect_target   :", "ctrl_i1d0"),
    "bp_replay_retires": ("rv32i_datapath.sv",
        "assign retire              = ex_go && !trap && !replay_take && !dbg_take;",
        "assign retire              = ex_go && !trap && !dbg_take;", "ctrl_i0d0"),
    "bp_replay_stores": ("rv32i_datapath.sv",
        "MemWrite:   id_ex_q.MemWrite && !trap && !load_use && !bp_rp && !dbg_take && !dbg_mq &&",
        "MemWrite:   id_ex_q.MemWrite && !trap && !load_use && !dbg_take && !dbg_mq &&", "trap_i0d0"),
    "bp_replay_to_next": ("rv32i_datapath.sv",
        "bp_rp                                 ? id_ex_q.pc       :",
        "bp_rp                                 ? id_ex_q.pc_plus_4 :", "trap_i0d0"),
    "btb_target_unsigned": ("rv32i_btb.sv",
        "assign target = pc + {{11{r_ent.off[18]}}, r_ent.off, 2'b00};",
        "assign target = pc + {11'd0, r_ent.off, 2'b00};", "pc_i0d0"),
    # a replayed instruction must not act in any other way either. A replayed load reaching the
    # bus matters on the SoC (an IO read can pop a FIFO): caught by mem_rd_valid
    "bp_replay_regwrite": ("rv32i_datapath.sv",
        "id_ex_q.RegWrite && !trap && !ex_busy && !load_use && !bp_rp && !dbg_take && !dbg_mq &&",
        "id_ex_q.RegWrite && !trap && !ex_busy && !load_use && !dbg_take && !dbg_mq &&", "regtrap_i0d0"),
    "bp_replay_loads": ("rv32i_datapath.sv",
        "id_ex_q.MemRead  && !trap && !load_use && !lc_hold && !bp_rp && !dbg_take && !dbg_mq &&",
        "id_ex_q.MemRead  && !trap && !load_use && !lc_hold && !dbg_take && !dbg_mq &&", "trap_i0d0"),
    "bp_replay_csr": ("rv32i_datapath.sv",
        ".csr_en      (ex_go && id_ex_q.Csr && !irq_pending && !dbg_early && !bp_rp),",
        ".csr_en      (ex_go && id_ex_q.Csr && !irq_pending && !dbg_early),", "trap_i0d0"),
    "bp_replay_mret": ("rv32i_datapath.sv",
        "assign mret_take   = ex_go && id_ex_q.Mret && !irq_pending && !dbg_early && !bp_rp;",
        "assign mret_take   = ex_go && id_ex_q.Mret && !irq_pending && !dbg_early;", "trap_i0d0"),
    # debug halts (docs/debug.md), against the dbg_* tasks (DEBUG=1, free halt/resume requests)
    "dbg_mode_store": ("rv32i_datapath.sv",
        "MemWrite:   id_ex_q.MemWrite && !trap && !load_use && !bp_rp && !dbg_take && !dbg_mq &&",
        "MemWrite:   id_ex_q.MemWrite && !trap && !load_use && !bp_rp && !dbg_take &&", "dbg_pc_i0d0"),
    "dbg_take_store": ("rv32i_datapath.sv",
        "MemWrite:   id_ex_q.MemWrite && !trap && !load_use && !bp_rp && !dbg_take && !dbg_mq &&",
        "MemWrite:   id_ex_q.MemWrite && !trap && !load_use && !bp_rp && !dbg_mq &&", "dbg_pc_i0d0"),
    "dbg_mode_regwrite": ("rv32i_datapath.sv",
        "id_ex_q.RegWrite && !trap && !ex_busy && !load_use && !bp_rp && !dbg_take && !dbg_mq &&",
        "id_ex_q.RegWrite && !trap && !ex_busy && !load_use && !bp_rp && !dbg_take &&", "dbg_reg_i0d0"),
    "dbg_resume_past_dpc": ("rv32i_csr.sv",
        "assign trap_vector = (DEBUG && dbg_mode) ? {dpc_r, 2'b00} :",
        "assign trap_vector = (DEBUG && dbg_mode) ? {dpc_r + 30'd1, 2'b00} :", "dbg_pc_i0d0"),
    "dbg_resume_running": ("rv32i_datapath.sv",
        "if (dbg_resume_req && dbg_halted_q)", "if (dbg_resume_req)", "dbg_pc_i1d1"),
    # instruction cache refetch (docs/caches.md), against the ic_* tasks (ICACHE=1, free misses)
    "ic_miss_runs": ("rv32i_datapath.sv",
        "assign id_kill      = ICACHE && (id_miss || refetch_q);",
        "assign id_kill      = ICACHE && refetch_q;", "ic_pc_i1d1"),
    "ic_refetch_next": ("rv32i_datapath.sv",
        "if (pc_en && !refetch_q) refetch_pc <= if_id_q.pc;",
        "if (pc_en && !refetch_q) refetch_pc <= if_id_q.pc + 32'd4;", "ic_pc_i1d1"),
    "ic_no_ifid_flush": ("rv32i_hazard_unit.sv",
        "assign if_id_flush = !hold && (redirect_taken || refetch);",
        "assign if_id_flush = !hold && redirect_taken;", "ic_pc_i1d1"),
    "ic_refetch_beats_redirect": ("rv32i_datapath.sv",
        "if (redirect_any || refetch_q) refetch_q <= 1'b0;",
        "if (refetch_q) refetch_q <= 1'b0;", "ic_pc_i1d1"),
    # Sv32 translation (rv32i_mmu, MMU=1), against mmu.sby's mmu_bmc (rv32i_mmu_formal.sv)
    "mmu_no_imask": ("rv32i_mmu.sv", "                i_hit = !fl_q;", "                i_hit = 1'b1;", "mmu_bmc"),
    "mmu_no_dmask": ("rv32i_mmu.sv", "                d_hit = !fl_q;", "                d_hit = 1'b1;", "mmu_bmc"),
    "mmu_fill_killed": ("rv32i_mmu.sv", "                        if (!kill) begin", "                        if (1'b1) begin", "mmu_bmc"),
    "mmu_no_flush_kill": ("rv32i_mmu.sv", "                if (ws != W_IDLE) kill <= 1'b1;", "                ;", "mmu_bmc"),
    "mmu_mega_misaligned": ("rv32i_mmu.sv", "else if (leaf && lvl && pte[19:10] != 0) f = 2'd1;", "else if (1'b0) f = 2'd1;", "mmu_bmc"),
    "mmu_ptr_level0": ("rv32i_mmu.sv", "else if (!leaf && !lvl)                 f = 2'd1;", "else if (1'b0)                          f = 2'd1;", "mmu_bmc"),
    "mmu_past_4g": ("rv32i_mmu.sv", "else if (pte[31:30] != 2'b00)           f = 2'd2;", "else if (1'b0)                          f = 2'd2;", "mmu_bmc"),
    "mmu_w_without_r": ("rv32i_mmu.sv", "if (!pv || (!pr && pw))", "if (!pv)", "mmu_bmc"),
    "mmu_root_past_4g": ("rv32i_mmu.sv", "if (satp_ppn[21:20] != 2'b00) begin", "if (1'b0) begin", "mmu_bmc"),
    "mmu_s_fetch_u": ("rv32i_mmu.sv", "(fetch || !sum))  ok = 1'b0;", "(!sum))           ok = 1'b0;", "mmu_bmc"),
    "mmu_no_mxr": ("rv32i_mmu.sv", "ok = e.r || (mxr && e.x);", "ok = e.r;", "mmu_bmc"),
    "mmu_no_dirty": ("rv32i_mmu.sv", "ok = e.w && e.d;", "ok = e.w;", "mmu_bmc"),
    "mmu_no_accessed": ("rv32i_mmu.sv", "return !ok || !e.a;", "return !ok;", "mmu_bmc"),
    "mmu_mega_pa": ("rv32i_mmu.sv", "return e.mega ? {e.ppn[19:10], va[21:12]} : e.ppn;", "return e.ppn;", "mmu_bmc"),
    "mmu_match_mega": ("rv32i_mmu.sv", "(e.mega || e.vpn[9:0] == va[21:12])", "(1'b1 || e.vpn[9:0] == va[21:12])", "mmu_bmc"),
    "mmu_l0_addr": ("rv32i_mmu.sv", "a   <= {pte[29:10], va[21:12], 2'b00};", "a   <= {pte[29:10], va[31:22], 2'b00};", "mmu_bmc"),
    "mmu_ifault_kept": ("rv32i_mmu.sv", "if (fl_q || i_clr) ifault_v <= 1'b0;", "if (i_clr) ifault_v <= 1'b0;", "mmu_bmc"),
    "mmu_ifault_any_page": ("rv32i_mmu.sv", "assign i_wf = ifault_v && ifault_vpn == i_va[31:12] && !fl_q;", "assign i_wf = ifault_v && !fl_q;", "mmu_bmc"),
    "mmu_ifault_kind": ("rv32i_mmu.sv", "ifault_af  <= f == 2'd2;", "ifault_af  <= f == 2'd1;", "mmu_bmc"),
    "mmu_done_for_fetch": ("rv32i_mmu.sv", "assign d_done = ws == W_COOL && is_d;", "assign d_done = ws == W_COOL;", "mmu_bmc"),
    "mmu_fetch_first": ("rv32i_mmu.sv", "                    is_d <= d_req;", "                    is_d <= d_req && !i_req;", "mmu_bmc"),
    # coherence for several harts (rv32i_dcache SNOOP, rv32i_coh), against coh.sby's coh_bmc
    "coh_no_inval": ("rv32i_dcache.sv", "if (SNOOP && snp_hit) valid[s_idx] <= 1'b0;", "if (1'b0) valid[s_idx] <= 1'b0;", "coh_bmc"),
    "coh_no_fkill": ("rv32i_dcache.sv", "valid[w_idx] <= !(SNOOP && (fkill || snp_fill));", "valid[w_idx] <= 1'b1;", "coh_bmc"),
    "coh_fkill_late": ("rv32i_dcache.sv", "valid[w_idx] <= !(SNOOP && (fkill || snp_fill));", "valid[w_idx] <= !(SNOOP && fkill);", "coh_bmc"),
    "coh_fill_rwait": ("rv32i_dcache.sv", "(st == S_RD || st == S_RWAIT || st == S_FILL);", "(st == S_RD || st == S_FILL);", "coh_bmc"),
    "coh_rd_no_drain": ("rv32i_dcache.sv", "S_RD:  if (c_ready && !wbuf_v) st <= S_RWAIT;", "S_RD:  if (c_ready) st <= S_RWAIT;", "coh_bmc"),
    "coh_snoop_self": ("rv32i_coh.sv", "snp_valid[h] <= take && m_we && pick != HW'(h);", "snp_valid[h] <= take && m_we && pick == HW'(h);", "coh_bmc"),
    "coh_snoop_line": ("rv32i_coh.sv", "if (take && m_we) snp_line[h] <= m_addr;", "if (take && m_we) snp_line[h] <= c_addr[h];", "coh_bmc"),
    "coh_no_lock": ("rv32i_coh.sv", "(c_we[h] ? (!lk_v || lk_own == HW'(h)) : !rq_full)", "(c_we[h] ? 1'b1 : !rq_full)", "coh_bmc"),
    "coh_route": ("rv32i_coh.sv", "c_rvalid[h] = m_rvalid && rq_n != '0 && rq[rq_rd] == HW'(h);", "c_rvalid[h] = m_rvalid && rq_n != '0 && rq[rq_wr] == HW'(h);", "coh_bmc"),
    # the bus lock of one hart (COH), against lock.sby's lock_bmc. lock_rewait_after_walk is the
    # 2026-12 two-hart xv6 hang: an amo back from the walker in L_HOLD waits for L_REQ for ever
    "lock_rewait_after_walk": ("rv32i_datapath.sv",
        "!(((lk_s == L_REQ && lk_gnt && lk_gnt_q) || lk_s == L_HOLD) && dr_ok)",
        "!((lk_s == L_REQ && lk_gnt && lk_gnt_q) && dr_ok)", "lock_bmc"),
    "lock_one_grant_cycle": ("rv32i_datapath.sv",
        "(lk_s == L_REQ && lk_gnt && lk_gnt_q)", "(lk_s == L_REQ && lk_gnt)", "lock_bmc"),
    "lock_kept_after_trap": ("rv32i_datapath.sv",
        "else if (x_adv || !x_atom)                   lk_s <= L_IDLE;",
        "else if (1'b0)                               lk_s <= L_IDLE;", "lock_bmc"),
    "lock_no_wdone_wait": ("rv32i_datapath.sv",
        "L_HOLD: if (lk_st)                                   lk_s <= L_PEND;",
        "L_HOLD: if (lk_st)                                   lk_s <= L_IDLE;", "lock_bmc"),
    # F extension (F_EXT=1, docs/f_extension.md): the core's F tasks in isa.sby, the unit in fpu.sby
    "f_pend_wb": ("rv32i_datapath.sv", "pend_wb_q  <= emf_q && id_names(ex_mem_q.rd);", "pend_wb_q  <= 1'b0;", "f_insn_i0d0"),
    "f_no_bypass": ("rv32i_datapath.sv", "return (fw_v && fw_rd == r) ? fw_d : fregs[r];", "return fregs[r];", "f_reg_i0d0"),
    "f_fsw_int": ("rv32i_datapath.sv", "assign st_b         = idf_q.FpSt ? frs2 : op_b;", "assign st_b         = op_b;", "f_reg_i0d0"),
    "f_flw_clean": ("rv32i_datapath.sv", "assign fp_dirty     = retire && (idf_q.FpLd ||", "assign fp_dirty     = retire && (1'b0 ||", "f_insn_i0d0"),
    # the two illegal cases F adds, against the trap spec's shadow of mstatus.FS and frm
    "f_frm5": ("rv32i_datapath.sv", "(idf_q.FpDyn && frm > 3'd4)", "(idf_q.FpDyn && frm > 3'd5)", "f_trap_i0d0"),
    "f_fs_off": ("rv32i_datapath.sv", "assign fp_ill  = idf_q.FpAny && (fs_off ||", "assign fp_ill  = idf_q.FpAny && (1'b0 ||", "f_trap_i0d0"),
    "f_sgnjx": ("rv32i_fpu.sv", "sp_r = {a_q[31] ^ b_q[31], a_q[30:0]}; end", "sp_r = {a_q[31] ^ !b_q[31], a_q[30:0]}; end", "fpu_exact"),
    "f_cvtw_sticky": ("rv32i_fpu.sv", "cup    = rnd_up(rm_q, sx_q, ci_q[0], cg_q, cs_q);", "cup    = rnd_up(rm_q, sx_q, ci_q[0], cg_q, 1'b0);", "fpu_cvtw"),
    "f_fma_infzero": ("rv32i_fpu.sv", "sp_f[4] = any_snan || inf_zero;", "sp_f[4] = any_snan;", "fpu_spfma"),
    "f_rnd_sticky": ("rv32i_fpu.sv", "up_r  = rnd_up(rm_q, sr_q, md_q[54], g_r, k_r);", "up_r  = rnd_up(rm_q, sr_q, md_q[54], g_r, 1'b0);", "fpu_cvts"),
    # dual issue (rv32i_dual, ISSUE = 2), against dual.sby's tasks (task names prefixed dual:)
    # a pair with a RAW between its halves: lane 1 reads the old value
    "dual_no_raw": ("rv32i_dual.sv",
        "!(is_mem[1] && is_ct[0]) && !raw && !waw &&",
        "!(is_mem[1] && is_ct[0]) && !waw &&", "dual:reg_d0"),
    # a pair writing the same register: lane 0's write would have to lose
    "dual_no_waw": ("rv32i_dual.sv",
        "!(is_mem[1] && is_ct[0]) && !raw && !waw &&",
        "!(is_mem[1] && is_ct[0]) && !raw &&", "dual:reg_d0"),
    # a load/store behind a branch: its trap and the branch's redirect can meet (early1_e has no bred[0])
    "dual_mem_behind_ct": ("rv32i_dual.sv",
        "!(is_mem[1] && is_ct[0]) && !raw",
        "!raw", "dual:trap_d0"),
    # WB's lane 0 forwards ahead of MEM's lane 1 (older value wins)
    "dual_fwd_order": ("rv32i_dual.sv",
        "else if (hits(m_q[1], r)) return m_q[1].res;\n        else if (hits(w_q[0], r)) return wbf[0];",
        "else if (hits(w_q[0], r)) return wbf[0];\n        else if (hits(m_q[1], r)) return m_q[1].res;", "dual:reg_d0"),
    # lane 1 held in EX misses what WB writes meanwhile
    "dual_no_refresh1": ("rv32i_dual.sv",
        "x_q[1] <= refresh(x_q[1], w_q[0], wb_data[0], w_q[1], wb_data[1]);",
        "x_q[1] <= x_q[1];", "dual:reg_d0"),
    # lane 0's taken branch doesn't kill lane 1 (the wrong-path instruction retires). Not the pc
    # tasks: a pair's lane-0 next pc is lane 1's pc by construction, only insn_next checks it
    "dual_l0_red_no_kill": ("rv32i_dual.sv",
        "!(br_mis[1] && bred[1]) && !bred[0];",
        "!(br_mis[1] && bred[1]);", "dual:ctrl_d0"),
    # lane 1 retires under an interrupt or replay that kills lane 0
    "dual_irq_l1_retires": ("rv32i_dual.sv",
        "assign alive1       = x_q[1].v && ex_go && l0_ok;",
        "assign alive1       = x_q[1].v && ex_go && !early0;", "dual:trap_d0"),
    # a misaligned lane-1 access retires instead of trapping
    "dual_l1_exc_retires": ("rv32i_dual.sv",
        "assign retire1 = alive1 && !early1 &&",
        "assign retire1 = alive1 &&", "dual:trap_d0"),
    # lane 1's trap saves lane 0's pc in mepc
    "dual_l1_mepc": ("rv32i_dual.sv",
        ".trap_pc     (t1 && !irq_take ? x_q[1].pc : x_q[0].pc),",
        ".trap_pc     (x_q[0].pc),", "dual:trap_d0"),
    # a trapping lane-1 store still writes memory
    "dual_l1_store_killed": ("rv32i_dual.sv",
        "mm_we  <= ml_q ? x_q[1].MemWrite && retire1",
        "mm_we  <= ml_q ? x_q[1].MemWrite && alive1", "dual:trap_d0"),
    # fetch queue: after a cycle that issued one, slot 1 comes from the arriving pair instead of
    # the queue's second entry (a wrong instruction pairs, and the one it skipped comes after it)
    "dual_s1_select": ("rv32i_dual.sv",
        "n_pop == 2'd1 ? av_m1 >= (QB+1)'(2) : av_m2 >= (QB+1)'(2);",
        "n_pop == 2'd1 ? av_m1 >= (QB+1)'(3) : av_m2 >= (QB+1)'(2);", "dual:pc_d0"),
    # the second fetch port reads pc + 8: words no longer match their pcs (only imem sees it)
    "dual_imem2_addr": ("rv32i_dual.sv",
        "assign imem_addr2 = pc4;",
        "assign imem_addr2 = pc8;", "dual:imem_d0"),
    # a bus wait doesn't freeze MEM: the instruction waiting there is lost (stall_* tasks)
    "dual_stall_mem_moves": ("rv32i_dual.sv",
        "end else if (!mem_stall) begin\n            m_q[0] <= m_d[0];",
        "end else begin\n            m_q[0] <= m_d[0];", "dual:stall_pc_d1"),
    # the second word of a pair takes the first port's word
    "dual_fb_word": ("rv32i_dual.sv",
        "instr: imem_rdata2, bp_hit: fb_hit",
        "instr: imem_rdata,  bp_hit: fb_hit", "dual:imem_d0"),
    # vector loads and stores (rv32i_vec), against vls.sby's instruction shapes (prefix vls:)
    # the review's VS rule bug class: a segment load killed on field 1 of element vstart
    "vls_no_wrote": ("rv32i_vec.sv", "if (l_issue && !stall && !l_store) wrote_q <= 1'b1;",
        "if (1'b0) wrote_q <= 1'b1;", "vls:ld_seg2_xl"),
    # an interrupt with a full slot reports the element being prepared, not the slot's
    "vls_stop_vk": ("rv32i_vec.sv", "vk_q   <= s_v ? s_ei[6:0] : li_q[6:0];",
        "vk_q   <= li_q[6:0];", "vls:ld_e32"),
    # masked-off elements accessed anyway (element by element)
    "vls_no_mask": ("rv32i_vec.sv", "        l_act    = vm_q[0];", "        l_act    = 1'b1;", "vls:ld_str_m"),
    # a misaligned element reports the physical address in mtval
    "vls_tval_pa": ("rv32i_vec.sv", "fault(l_store ? EXC_SMISALIGN : EXC_LMISALIGN, s_ei, s_pva);",
        "fault(l_store ? EXC_SMISALIGN : EXC_LMISALIGN, s_ei, s_pa);", "vls:st_str_xl"),
    # segment fields: the second field's register is the first one's
    "vls_field_reg": ("rv32i_vec.sv", "l_rf     = dq.vd + 5'(lf_q << dq.fl);", "l_rf     = dq.vd;", "vls:ld_seg2_m"),
    # a page fault reported for the element after the one translated
    "vls_pf_elem": ("rv32i_vec.sv", "else if (pf_q) fault(l_store ? EXC_SPAGE : EXC_LPAGE, l_ei, l_pva);",
        "else if (pf_q) fault(l_store ? EXC_SPAGE : EXC_LPAGE, l_ei + 8'd1, l_pva);", "vls:ld_ff_m"),
    # the out-of-order core (rv32i_ooo), against ooo.sby (prefix ooo:). The first four are the
    # bugs its review and dv found on the IO path (docs/out_of_order.md, Verification), put back
    # an IO store leaves the queue while the access before it is held by the bus: lost
    "ooo_io_store_stall": ("rv32i_ooo.sv", "(lq[lh].st ? mem_dr && !mem_stall : lq[lh].iss)",
        "(lq[lh].st ? mem_dr : lq[lh].iss)", "ooo:inv"),
    # a memory-like IO load killed while the bus holds it in M moves to W after the kill pulse
    # and reaches the CDB with its old tag
    "ooo_killed_m_load": ("rv32i_ooo.sv", "w_v  <= m_v && !(m_ld && (m_k || kill(m_tag)));",
        "w_v  <= m_v && !(m_ld && kill(m_tag));", "ooo:inv"),
    # the same in W: the held IO load's value goes out a cycle later with the old tag. BMC to
    # depth 13 doesn't reach it; the k-induction's step fails (ind_live on the IO result flop)
    "ooo_killed_w_load": ("rv32i_ooo.sv",
        "io1_v <= w_v && w_ld && w_io && !w_k && !mem_stall && !kill(w_tag);",
        "io1_v <= w_v && w_ld && w_io && !mem_stall && !kill(w_tag);", "ooo:prove"),
    # io_pend set by an IO load picked in a stalled cycle (never sent): with an interrupt due,
    # neither the load nor the interrupt ever goes
    "ooo_io_pend_stall": ("rv32i_ooo.sv", "if (mem_ld && !mem_stall && (lq[ld_i].io",
        "if (mem_ld && (lq[ld_i].io", "ooo:inv"),
    # the second instruction of a renamed pair doesn't see the first one's rd as its rs2
    "ooo_pair_dep_rs2": ("rv32i_ooo.sv", "assign dep11 = r_q[0].wr && r_q[1].ur2",
        "assign dep11 = 1'b0 && r_q[1].ur2", "ooo:insn"),
    # the second instruction of a dispatched pair is recorded with the first one's pc
    "ooo_pair_pc": ("rv32i_ooo.sv", "rob_pc[tg[1]]   <= r_q[1].pc;", "rob_pc[tg[1]]   <= r_q[0].pc;", "ooo:pc"),
    # a draining store goes out with the address of the load the queue would pick
    "ooo_st_addr": ("rv32i_ooo.sv", "m_addr <= mem_dr ? lq[lh].addr : lq[ld_i].addr;",
        "m_addr <= lq[ld_i].addr;", "ooo:st"),
    # a trap saves the second slot's pc in mepc
    "ooo_mepc": ("rv32i_ooo.sv", ".trap_pc     (rob_pc[h0]),", ".trap_pc     (rob_pc[h1]),", "ooo:trap"),
    # the checkpoint LSQ-tail wrap (found by ooo.sby's prove task): a waiting branch's saved tail
    # not kept from falling behind the head. A wrap needs more loads than BMC can reach, so only
    # the k-induction sees it (its result is UNKNOWN, not FAIL: the induction step fails)
    "ooo_ck_tail_wrap": ("rv32i_ooo.sv", "if ((LB+2)'(ck_lt[c] - lhw) < (LB+2)'(lq_pop)) ck_lt[c] <= lq_hn;",
        "if (1'b0) ck_lt[c] <= lq_hn;", "ooo:prove"),
}


def run(name):
    f, old, new, task = MUTANTS[name]
    tmp = tempfile.mkdtemp(prefix=f"mut_{name}_")
    shutil.copytree(os.path.join(ROOT, "rtl"), os.path.join(tmp, "rtl"))
    os.mkdir(os.path.join(tmp, "formal"))
    for x in ("isa.sby", "files.f", "rv32i_isa_formal.sv", "mmu.sby", "rv32i_mmu_formal.sv",
              "coh.sby", "rv32i_coh_formal.sv", "fpu.sby", "rv32i_fpu_formal.sv", "lock.sby",
              "rv32i_lock_formal.sv", "dual.sby", "files_dual.f", "rv32i_dual_formal.sv",
              "vls.sby", "rv32i_vls_formal.sv", "ooo.sby", "files_ooo.f", "rv32i_ooo_formal.sv"):
        shutil.copy(os.path.join(HERE, x), os.path.join(tmp, "formal"))
    p = os.path.join(tmp, "rtl", f)
    s = open(p).read()
    assert old in s, f"{name}: pattern not found in {f}"
    open(p, "w").write(s.replace(old, new, 1))
    sby = ("ooo.sby" if task.startswith("ooo:") else "vls.sby" if task.startswith("vls:") else "dual.sby" if task.startswith("dual:") else "mmu.sby" if task.startswith("mmu_") else "coh.sby" if task.startswith("coh_") else
           "fpu.sby" if task.startswith("fpu_") else "lock.sby" if task.startswith("lock_") else "isa.sby")
    r = subprocess.run(["sby", "-f", sby, task.split(":")[-1]], cwd=os.path.join(tmp, "formal"),
                       capture_output=True, text=True)
    m = re.findall(r"DONE \((\w+)", r.stdout)
    if re.search(r"\(abc bmc3\) returned FAIL", r.stdout):   # no trace from abc, see isa.sby
        m = ["FAIL"]
    fails = re.findall(r"failed assertion \S+\.(\w+)", r.stdout)
    if task == "ooo:prove" and m and m[-1] == "UNKNOWN":   # the induction step failed (the
        # unmutated design proves, so the mutant broke an invariant, in a state that may or may
        # not be reachable: a weaker result than a BMC trace)
        m = ["FAIL"]
    shutil.rmtree(tmp)
    return name, task, (m[-1] if m else "ERROR"), (fails[0] if fails else "")


jobs = int(sys.argv[1]) if len(sys.argv) > 1 else 4
only = sys.argv[2:]
if only:
    MUTANTS = {k: v for k, v in MUTANTS.items() if k in only}
missed = 0
with cf.ThreadPoolExecutor(jobs) as ex:
    for name, task, st, what in ex.map(run, MUTANTS):
        ok = st == "FAIL"
        missed += not ok
        print(f"{'caught' if ok else 'MISSED'}  {name:20s} {task:10s} {what}", flush=True)
print(f"\n{len(MUTANTS) - missed}/{len(MUTANTS)} mutants caught")
sys.exit(1 if missed else 0)
