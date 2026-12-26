// ISA-level formal check of the dual-issue datapath (rv32i_dual, ISSUE = 2): the same idea as
// rv32i_isa_formal.sv (read its header first), with two retirement channels.
//
// Each lane carries its own record, EX -> MEM -> WB, like riscv-formal's NRET = 2: the
// instruction word, pc, the operands it used, where the pipeline said the next pc is, and
// whether it retired or trapped. In WB, lane 0 is the older instruction: every check takes
// lane 0 first, then lane 1, as if they had retired one after the other.
//
//   insn   each retired instruction against the spec (rd, next pc, its load/store)
//   reg    operands are the architectural values: lane 0's from the instructions before the
//          pair, lane 1's from those plus lane 0. A pair that issued with a RAW between its two
//          halves, or a forward from the wrong lane, gives lane 1 a value nobody wrote
//   pc     retired instructions and traps form one unbroken path. A lane-0 instruction whose
//          lane 1 retired (or trapped) says its next pc is lane 1's pc, so insn_next on lane 0
//          is the check that lane 1 was the right instruction to pair with it
//   live   something retires at least every LIVE cycles
//   imem   (CHK_IMEM) the word that retires (or traps) with a pc is the word the block RAM
//          holds at that pc. The other checks let every fetch return any word, so on their
//          own they can't see the fetch queue or the second port pair a word with the wrong
//          pc (fb taking port 1's word, imem_addr2 not pc + 4, an entry written to the wrong
//          slot). One watched address with one word, as riscv-formal's imem check does
//   mem    the one data-bus access a pair makes belongs to its load/store lane, only a
//          retiring load or store reaches the bus, and an instruction with no access has none
//   trap   (TRAPS, CHK_TRAP) precise traps against a CSR shadow, as in rv32i_isa_formal:
//          a trap that kills lane 0 (an interrupt on the pair, or a lane-0 exception) has
//          mepc = lane 0's pc and lane 1 does not retire; a trap that lets lane 0 retire is
//          lane 1's own exception (only a misaligned access, jump or branch target can be),
//          with mepc = lane 1's pc and the spec's cause and mtval. Nothing that should trap
//          retires, in either lane, and no interrupt is missed by either lane
//
// The solver feeds both instruction ports any words it likes (each fetch independently: what the
// fetch queue keeps is what was read) and any load data. Assumptions without TRAPS as in rv32i_isa_formal (legal RV32IM + Xjfnn, no SYSTEM, no
// interrupts, nothing misaligned per the spec's values, now for both lanes). With STALLS the
// bus may hold the pipeline while a load or store is in MEM or WB. The M and NN units are built
// with their ALTOPS stand-ins (same functions as rv32i_isa_formal's spec_mdu / nn).
//
// rv32i_dual needs IMEM_SYNC = 1, so there is no IMEM_SYNC parameter here.
module rv32i_dual_formal #(
    parameter DMEM_SYNC = 0,
    parameter int LIVE  = 7,
    parameter bit CHK_INSN_ALU  = 1,
    parameter bit CHK_INSN_CTRL = 1,
    parameter bit CHK_INSN_MEM  = 1,
    parameter bit CHK_REG       = 1,
    parameter bit CHK_PC        = 1,
    parameter bit TRAPS         = 0,
    parameter bit STALLS        = 0,
    parameter bit CHK_TRAP      = 0,
    parameter bit CHK_IMEM      = 0
)(
    input logic        clk,
    input logic [31:0] imem_rdata,
    input logic [31:0] imem_rdata2,
    input logic [31:0] dmem_rdata,
    input logic [2:0]  irq_in,
    input logic        stall_in
);
    logic [1:0] rcnt = 0;
    always @(posedge clk) if (rcnt != 2'd3) rcnt <= rcnt + 1'b1;
    logic rst_n;
    assign rst_n = rcnt >= 2'd2;

    logic [31:0] imem_addr, imem_addr2, dmem_addr, dmem_wdata;
    logic        dmem_re, dmem_we;
    logic [2:0]  funct3, mip;
    assign mip = TRAPS ? irq_in : 3'b000;
    logic        stall;
    assign stall = STALLS && stall_in;

    rv32i_dual #(.IMEM_SYNC(1), .DMEM_SYNC(DMEM_SYNC)) dut (
        .clk(clk), .rst_n(rst_n),
        .imem_addr(imem_addr), .imem_rdata(imem_rdata),
        .imem_addr2(imem_addr2), .imem_rdata2(imem_rdata2),
        .dmem_addr(dmem_addr), .dmem_wdata(dmem_wdata), .dmem_re(dmem_re), .dmem_we(dmem_we),
        .dmem_rdata(dmem_rdata), .dmem_dec(), .funct3(funct3), .mem_stall(stall),
        .irq_soft(mip[0]), .irq_timer(mip[1]), .irq_ext(mip[2]), .mtime(64'd0)
    );

    // ---- the spec (as rv32i_isa_formal, without F) ---------------------------------------
    function automatic logic [31:0] imm_i(input logic [31:0] x); return {{20{x[31]}}, x[31:20]}; endfunction
    function automatic logic [31:0] imm_s(input logic [31:0] x); return {{20{x[31]}}, x[31:25], x[11:7]}; endfunction
    function automatic logic [31:0] imm_b(input logic [31:0] x); return {{19{x[31]}}, x[31], x[7], x[30:25], x[11:8], 1'b0}; endfunction
    function automatic logic [31:0] imm_u(input logic [31:0] x); return {x[31:12], 12'd0}; endfunction
    function automatic logic [31:0] imm_j(input logic [31:0] x); return {{11{x[31]}}, x[31], x[19:12], x[20], x[30:21], 1'b0}; endfunction

    function automatic logic legal(input logic [31:0] x);
        logic [6:0] op; logic [2:0] f3; logic [6:0] f7;
        op = x[6:0]; f3 = x[14:12]; f7 = x[31:25];
        case (op)
            7'b0110111, 7'b0010111, 7'b1101111: return 1'b1;
            7'b1100111: return f3 == 3'b000;
            7'b1100011: return f3 != 3'b010 && f3 != 3'b011;
            7'b0000011: return f3 == 3'b000 || f3 == 3'b001 || f3 == 3'b010 || f3 == 3'b100 || f3 == 3'b101;
            7'b0100011: return f3 == 3'b000 || f3 == 3'b001 || f3 == 3'b010;
            7'b0010011: return (f3 == 3'b001) ? f7 == 7'b0000000 :
                               (f3 == 3'b101) ? (f7 == 7'b0000000 || f7 == 7'b0100000) : 1'b1;
            7'b0110011: return f7 == 7'b0000000 || f7 == 7'b0000001 ||
                               (f7 == 7'b0100000 && (f3 == 3'b000 || f3 == 3'b101));
            7'b0001111: return f3 == 3'b000;
            7'b0001011: return f7[6:2] == 5'd0 &&
                               (f3 == 3'b000 ? x[11:7] == 5'd0 : f3 == 3'b001 ? x[24:20] == 5'd0 : f3 == 3'b010);
            default:    return 1'b0;
        endcase
    endfunction
    function automatic logic is_csr(input logic [31:0] x);
        return x[6:0] == 7'b1110011 && x[14:12] != 3'b000 && x[14:12] != 3'b100;
    endfunction
    function automatic logic csr_writes(input logic [31:0] x);
        return x[13:12] == 2'b01 || x[19:15] != 5'd0;
    endfunction
    function automatic logic legal_sys(input logic [31:0] x);
        if (x[6:0] != 7'b1110011) return 1'b0;
        if (x[14:12] == 3'b000)
            return x == 32'h00000073 || x == 32'h00100073 || x == 32'h30200073 || x == 32'h10500073;
        return is_csr(x) && rv32i_pkg::csr_exists(x[31:20]) && !(x[31:30] == 2'b11 && csr_writes(x));
    endfunction
    function automatic logic uses_rs1(input logic [31:0] x);
        case (x[6:0])
            7'b1100111, 7'b1100011, 7'b0000011, 7'b0100011, 7'b0010011, 7'b0110011, 7'b0001011: return 1'b1;
            7'b1110011: return is_csr(x) && !x[14];
            default: return 1'b0;
        endcase
    endfunction
    function automatic logic uses_rs2(input logic [31:0] x);
        return x[6:0] == 7'b1100011 || x[6:0] == 7'b0100011 || x[6:0] == 7'b0110011 ||
               (x[6:0] == 7'b0001011 && x[14:12] != 3'b001);
    endfunction
    function automatic logic writes_rd(input logic [31:0] x);
        case (x[6:0])
            7'b0110111, 7'b0010111, 7'b1101111, 7'b1100111, 7'b0000011, 7'b0010011, 7'b0110011: return 1'b1;
            7'b1110011: return is_csr(x);
            7'b0001011: return x[14:12] != 3'b000;
            default: return 1'b0;
        endcase
    endfunction
    function automatic logic [31:0] alu(input logic [2:0] f3, input logic alt, input logic [31:0] a, input logic [31:0] b);
        case (f3)
            3'b000: return alt ? a - b : a + b;
            3'b001: return a << b[4:0];
            3'b010: return {31'd0, $signed(a) < $signed(b)};
            3'b011: return {31'd0, a < b};
            3'b100: return a ^ b;
            3'b101: return alt ? 32'($signed(a) >>> b[4:0]) : a >> b[4:0];
            3'b110: return a | b;
            default: return a & b;
        endcase
    endfunction
    function automatic logic taken(input logic [2:0] f3, input logic [31:0] a, input logic [31:0] b);
        case (f3)
            3'b000: return a == b;
            3'b001: return a != b;
            3'b100: return $signed(a) < $signed(b);
            3'b101: return $signed(a) >= $signed(b);
            3'b110: return a < b;
            default: return a >= b;
        endcase
    endfunction
    function automatic logic [31:0] spec_mdu(input logic [2:0] f3, input logic [31:0] a, input logic [31:0] b);
        case (f3)
            3'b000:  return a ^ 32'h5a5a_0f0f;
            3'b001, 3'b010, 3'b011: return b + {30'd0, f3[1:0]};
            3'b100:  return (a - b) ^ 32'd1;
            3'b101:  return a - b;
            3'b110:  return (a ^ b) + 32'd1;
            default: return a ^ b;
        endcase
    endfunction
    function automatic logic [31:0] spec_rd(input logic [31:0] x, input logic [31:0] pc,
                                            input logic [31:0] a, input logic [31:0] b,
                                            input logic [31:0] ld, input logic [31:0] acc);
        case (x[6:0])
            7'b0001011: return x[12] ? acc : acc ^ a;
            7'b0110111: return imm_u(x);
            7'b0010111: return pc + imm_u(x);
            7'b1101111, 7'b1100111: return pc + 32'd4;
            7'b0000011: return ld;
            7'b0010011: return alu(x[14:12], x[14:12] == 3'b101 && x[30], a, imm_i(x));
            default:    return x[25] ? spec_mdu(x[14:12], a, b) : alu(x[14:12], x[30], a, b);
        endcase
    endfunction
    function automatic logic [31:0] spec_next(input logic [31:0] x, input logic [31:0] pc,
                                              input logic [31:0] a, input logic [31:0] b);
        case (x[6:0])
            7'b1101111: return pc + imm_j(x);
            7'b1100111: return (a + imm_i(x)) & ~32'd1;
            7'b1100011: return taken(x[14:12], a, b) ? pc + imm_b(x) : pc + 32'd4;
            default:    return pc + 32'd4;
        endcase
    endfunction
    function automatic logic [5:0] spec_mis(input logic [31:0] x, input logic [31:0] pc,
                                            input logic [31:0] a, input logic [31:0] b);
        logic [31:0] ad;
        case (x[6:0])
            7'b0000011: begin ad = a + imm_i(x);
                        return (x[13:12] == 2'b01 && ad[0]) || (x[13:12] == 2'b10 && ad[1:0] != 0) ? 6'b1_00100 : 6'd0; end
            7'b0100011: begin ad = a + imm_s(x);
                        return (x[13:12] == 2'b01 && ad[0]) || (x[13:12] == 2'b10 && ad[1:0] != 0) ? 6'b1_00110 : 6'd0; end
            7'b1101111, 7'b1100111: return spec_next(x, pc, a, b) % 4 != 0 ? 6'b1_00000 : 6'd0;
            7'b1100011: return taken(x[14:12], a, b) && (pc + imm_b(x)) % 4 != 0 ? 6'b1_00000 : 6'd0;
            default:    return 6'd0;
        endcase
    endfunction
    function automatic logic [31:0] spec_mis_tval(input logic [31:0] x, input logic [31:0] pc,
                                                  input logic [31:0] a, input logic [31:0] b);
        case (x[6:0])
            7'b0000011: return a + imm_i(x);
            7'b0100011: return a + imm_s(x);
            default:    return spec_next(x, pc, a, b);
        endcase
    endfunction
    function automatic logic is_ld(input logic [31:0] x); return x[6:0] == 7'b0000011; endfunction
    function automatic logic is_st(input logic [31:0] x); return x[6:0] == 7'b0100011; endfunction

    // ---- the record, per lane ---------------------------------------------------------------
    // EX: the instruction and pc are in the lane itself. Operands as used: an M instruction's
    // are the ones the (shared) M unit latched, an nn.acc/nn.rq's the ones the NN unit took
    logic        ex_nn_rd, trap0, trap1, follow1;
    assign ex_nn_rd = dut.x_q[0].Nn && dut.x_q[0].funct3 != 3'b000;
    // whose trap it is: one that lets lane 0 retire is lane 1's
    assign trap0   = rst_n && dut.trap && !dut.retire0;
    assign trap1   = rst_n && dut.trap &&  dut.retire0;
    // lane 1 comes next after lane 0 (it retires or traps), so it is lane 0's next pc
    assign follow1 = dut.retire1 || trap1;

    logic [31:0] mem_insn [2], mem_pc [2], mem_rs1 [2], mem_rs2 [2], mem_next [2];
    logic        mem_trap [2], mem_irq, mem_ml;
    logic [3:0]  mem_cause;
    logic [2:0]  mem_mip;
    initial begin mem_trap[0] = 1'b0; mem_trap[1] = 1'b0; end
    always @(posedge clk) if (!stall) begin
        for (int k = 0; k < 2; k++) begin
            mem_insn[k] <= dut.x_q[k].instr;
            mem_pc[k]   <= dut.x_q[k].pc;
            mem_rs1[k]  <= dut.x_q[k].Mdu         ? dut.g_mdu.u_mdu.a_q :
                           (k == 0 && ex_nn_rd)   ? dut.g_nnu.u_nnu.cfg_q : dut.op_a[k];
            mem_rs2[k]  <= dut.x_q[k].Mdu         ? dut.g_mdu.u_mdu.b_q :
                           (k == 0 && ex_nn_rd)   ? dut.g_nnu.u_nnu.nv_q  : dut.op_b[k];
        end
        mem_next[0] <= follow1           ? dut.x_q[1].pc :
                       dut.redirect_any  ? dut.redirect_any_target :
                       dut.x_q[0].bp_pt  ? dut.tgt[0] : dut.x_q[0].pc + 32'd4;
        mem_next[1] <= dut.redirect_any  ? dut.redirect_any_target :
                       dut.x_q[1].bp_pt  ? dut.tgt[1] : dut.x_q[1].pc + 32'd4;
        mem_trap[0] <= trap0;
        mem_trap[1] <= trap1;
        mem_irq     <= dut.irq_take;
        mem_cause   <= dut.trap_code;
        mem_mip     <= mip;
        mem_ml      <= dut.ml_q;          // which lane's access goes on the bus from MEM
    end

    logic [31:0] wb_insn [2], wb_pc [2], wb_rs1 [2], wb_rs2 [2], wb_next [2];
    logic [31:0] wb_maddr, wb_mwdata;
    logic        wb_trap [2], wb_irq, wb_mwe, wb_mre, wb_ml;
    logic [3:0]  wb_cause;
    logic [2:0]  wb_mf3, wb_mip;
    // (the bus record starts empty too: with STALLS the bus may hold from the first cycle, while
    // the core is still in reset, and would otherwise keep whatever these flops started with)
    initial begin wb_trap[0] = 1'b0; wb_trap[1] = 1'b0; wb_mwe = 1'b0; wb_mre = 1'b0; end
    always @(posedge clk) if (!stall) begin
        for (int k = 0; k < 2; k++) begin
            wb_insn[k] <= mem_insn[k];
            wb_pc[k]   <= mem_pc[k];
            wb_rs1[k]  <= mem_rs1[k];
            wb_rs2[k]  <= mem_rs2[k];
            wb_next[k] <= mem_next[k];
            wb_trap[k] <= rst_n && mem_trap[k];
        end
        wb_irq    <= mem_irq;
        wb_cause  <= mem_cause;
        wb_mip    <= mem_mip;
        wb_maddr  <= dmem_addr;
        wb_mwdata <= dmem_wdata;
        wb_mwe    <= dmem_we;
        wb_mre    <= dmem_re;
        wb_mf3    <= funct3;
        wb_ml     <= mem_ml;
    end

    // retirement, per lane
    logic        rv [2], tv [2], rd_we [2];
    logic [4:0]  rd [2];
    logic [31:0] rd_wdata [2];
    for (genvar k = 0; k < 2; k++) begin : g_wb
        assign rv[k]       = rst_n && dut.w_q[k].v && !stall;
        assign tv[k]       = wb_trap[k] && !stall;
        assign rd_we[k]    = dut.w_q[k].RegWrite;
        assign rd[k]       = dut.w_q[k].rd;
        assign rd_wdata[k] = dut.wb_data[k];
    end

    // ---- assumptions --------------------------------------------------------------------------
    always @(*) begin
        if (!TRAPS && rst_n && dut.sl_v[0]) assume(legal(dut.id_instr[0]));
        if (!TRAPS && rst_n && dut.sl_v[1]) assume(legal(dut.id_instr[1]));
        for (int k = 0; k < 2; k++)
            if (!TRAPS && rst_n && dut.x_q[k].v) begin
                assume(spec_next(dut.x_q[k].instr, dut.x_q[k].pc, dut.op_a[k], dut.op_b[k]) % 4 == 0);
                assume(spec_mis(dut.x_q[k].instr, dut.x_q[k].pc, dut.op_a[k], dut.op_b[k]) == 6'd0);
            end
        if (!(dmem_re || dmem_we || wb_mre || wb_mwe)) assume(!stall_in);
    end

    // ---- NN accumulators, as the spec has them (lane order) -----------------------------------
    logic [3:0][31:0] sh_acc, acc_mid;
    function automatic logic [3:0][31:0] acc_step(input logic [3:0][31:0] s, input logic v,
                                                  input logic [31:0] x, input logic [31:0] a,
                                                  input logic [31:0] b);
        logic [3:0][31:0] r = s;
        if (v && x[6:0] == 7'b0001011)
            case (x[13:12])
                2'b00:   r[x[26:25]] = s[x[26:25]] + (a ^ b);
                2'b01:   r[x[26:25]] = a;
                default: r[x[26:25]] = b;
            endcase
        return r;
    endfunction
    assign acc_mid = acc_step(sh_acc, rv[0], wb_insn[0], wb_rs1[0], wb_rs2[0]);
    always @(posedge clk)
        if (!rst_n) sh_acc <= '0;
        else        sh_acc <= acc_step(acc_mid, rv[1], wb_insn[1], wb_rs1[1], wb_rs2[1]);

    // ---- insn ------------------------------------------------------------------------------------
    logic other_mem [2];
    for (genvar k = 0; k < 2; k++) begin : g_insn
        logic [31:0] x, exp_rd, exp_next;
        logic        is_alu, is_mem, is_ctrl, chk;
        assign x        = wb_insn[k];
        assign exp_rd   = spec_rd(x, wb_pc[k], wb_rs1[k], wb_rs2[k], dmem_rdata,
                                  k == 0 ? sh_acc[x[26:25]] : acc_mid[x[26:25]]);
        assign exp_next = spec_next(x, wb_pc[k], wb_rs1[k], wb_rs2[k]);
        assign is_alu   = x[6:0] == 7'b0110011 || x[6:0] == 7'b0010011 || x[6:0] == 7'b0001011;
        assign is_mem   = is_ld(x) || is_st(x) || x[6:0] == 7'b0001111;
        assign is_ctrl  = !is_alu && !is_mem;
        assign chk      = (CHK_INSN_ALU && is_alu) || (CHK_INSN_CTRL && is_ctrl) || (CHK_INSN_MEM && is_mem);
        always @(*) begin
            if (rv[k] && chk) begin
                if (writes_rd(x) && x[11:7] != 5'd0) begin
                    insn_rd_we:   assert(rd_we[k] && rd[k] == x[11:7]);
                    insn_rd_data: assert(rd_wdata[k] == exp_rd);
                end else begin
                    insn_no_rd:   assert(!rd_we[k] || rd[k] == 5'd0);
                end
                insn_next: assert(wb_next[k] == exp_next);
                if (is_st(x)) begin
                    insn_st: assert(wb_mwe && !wb_mre && wb_ml == k && wb_mf3 == x[14:12]
                                    && wb_maddr == wb_rs1[k] + imm_s(x) && wb_mwdata == wb_rs2[k]);
                end else if (is_ld(x)) begin
                    insn_ld: assert(wb_mre && !wb_mwe && wb_ml == k && wb_mf3 == x[14:12]
                                    && wb_maddr == wb_rs1[k] + imm_i(x));
                end else begin
                    // no access of its own (the pair's one access, if any, is the other lane's)
                    insn_nomem: assert(!((wb_mwe || wb_mre) && wb_ml == k));
                end
            end
        end
    end
    // an access always belongs to a retiring load or store in its lane
    always @(*) if ((CHK_INSN_MEM || CHK_PC) && rst_n && !stall && (wb_mwe || wb_mre)) begin
        mem_owner: assert(wb_ml ? (rv[1] && (wb_mwe ? is_st(wb_insn[1]) : is_ld(wb_insn[1])))
                                : (rv[0] && (wb_mwe ? is_st(wb_insn[0]) : is_ld(wb_insn[0]))));
    end
    // ---- mem: nothing from a bubble or a killed instruction reaches the bus --------------------
    always @(*) if ((CHK_PC || CHK_TRAP) && rst_n && (dmem_we || dmem_re))
        mem_valid: assert(mem_ml ? dut.m_q[1].v : dut.m_q[0].v);

    // the slave decode rv32i_dual hands the bus with its address (dmem_dec, made in EX from the
    // same value) matches the address (rv32i_core's default IO and timer windows)
    always @(*) if ((CHK_PC || CHK_TRAP) && rst_n && (dmem_we || dmem_re))
        mem_dec: assert(dut.dmem_dec == {dmem_addr[31:16] == 16'h1F00, dmem_addr[31:28] == 4'h1, 1'b0});

    // the fetch queue's own bookkeeping: the count ID sees is what is held plus what arrives,
    // never more than the queue holds, and the two one-hot heads are one apart
    always @(*) if ((CHK_PC || CHK_TRAP) && rst_n) begin
        q_avail: assert(dut.av_q == dut.qc + dut.arr_n);
        q_room:  assert(dut.qc <= 4'(dut.QN));
        q_heads: assert(dut.hs0 == (8'd1 << dut.qh) && dut.hs1 == {dut.hs0[6:0], dut.hs0[7]});
    end

    // ---- imem: one watched address ia_c holding the word iw_c ----------------------------------
    // (free constants: flops with no reset that reload themselves; read_slang drops anyconst)
    logic [31:0] ia_c, iw_c, ia1_q, ia2_q;
    always @(posedge clk) begin
        ia_c  <= ia_c;
        iw_c  <= iw_c;
        ia1_q <= imem_addr;       // the block RAM's word comes a cycle after its address
        ia2_q <= imem_addr2;
    end
    always @(*) if (CHK_IMEM) begin
        if (ia1_q[31:2] == ia_c[31:2]) assume(imem_rdata  == iw_c);
        if (ia2_q[31:2] == ia_c[31:2]) assume(imem_rdata2 == iw_c);
    end
    for (genvar k = 0; k < 2; k++) begin : g_imem
        always @(*) if (CHK_IMEM && (rv[k] || tv[k]) && wb_pc[k][31:2] == ia_c[31:2])
            imem_word: assert(wb_insn[k] == iw_c);
    end

    // ---- reg: one watched register, lane 0's write before lane 1's ----------------------------
    logic [4:0]  wr;
    always @(posedge clk) wr <= wr;
    logic [31:0] shadow, sh_mid;
    assign sh_mid = (rv[0] && rd_we[0] && rd[0] == wr) ? ((wr == 5'd0) ? 32'd0 : rd_wdata[0]) : shadow;
    always @(posedge clk) begin
        if (!rst_n)                                   shadow <= 32'd0;
        else if (rv[1] && rd_we[1] && rd[1] == wr)    shadow <= (wr == 5'd0) ? 32'd0 : rd_wdata[1];
        else                                          shadow <= sh_mid;
    end
    always @(*) begin
        if (CHK_REG && rv[0]) begin
            if (uses_rs1(wb_insn[0]) && wb_insn[0][19:15] == wr) reg_rs1_l0: assert(wb_rs1[0] == shadow);
            if (uses_rs2(wb_insn[0]) && wb_insn[0][24:20] == wr) reg_rs2_l0: assert(wb_rs2[0] == shadow);
        end
        if (CHK_REG && rv[1]) begin
            if (uses_rs1(wb_insn[1]) && wb_insn[1][19:15] == wr) reg_rs1_l1: assert(wb_rs1[1] == sh_mid);
            if (uses_rs2(wb_insn[1]) && wb_insn[1][24:20] == wr) reg_rs2_l1: assert(wb_rs2[1] == sh_mid);
        end
    end

    // ---- pc: one unbroken path, lane 0 then lane 1 ---------------------------------------------
    logic [31:0] expect_pc, exp_mid;
    assign exp_mid = (rv[0] || tv[0]) ? wb_next[0] : expect_pc;
    always @(posedge clk) begin
        if (!rst_n)              expect_pc <= 32'd0;
        else if (rv[1] || tv[1]) expect_pc <= wb_next[1];
        else                     expect_pc <= exp_mid;
    end
    always @(*) if (CHK_PC || CHK_TRAP) begin
        if (rv[0] || tv[0]) pc_cont_l0: assert(wb_pc[0] == expect_pc);
        if (rv[1] || tv[1]) pc_cont_l1: assert(wb_pc[1] == exp_mid);
        // the two records of one cycle never both trap, and lane 1 never goes alone
        if (rst_n) pc_one_trap: assert(!(wb_trap[0] && wb_trap[1]));
        if (rst_n && dut.w_q[1].v) pc_l1_pair: assert(dut.w_q[0].v);
    end

    // ---- live --------------------------------------------------------------------------------
    logic [3:0] idle, mbusy, nbusy;
    always @(posedge clk) idle <= (!rst_n || rv[0] || rv[1]) ? 4'd0 :
                                  (stall || dut.mdu_busy || dut.nnu_busy) ? idle :
                                  (idle == 4'hf ? idle : idle + 4'd1);
    always @(*) if (CHK_PC && !TRAPS && rst_n) live: assert(idle < 4'(LIVE));
    always @(posedge clk) mbusy <= (!rst_n || !dut.mdu_busy) ? 4'd0 : (stall || dut.load_use) ? mbusy :
                                   (mbusy == 4'hf ? mbusy : mbusy + 4'd1);
    always @(posedge clk) nbusy <= (!rst_n || !dut.nnu_busy) ? 4'd0 : (stall || dut.load_use) ? nbusy :
                                   (nbusy == 4'hf ? nbusy : nbusy + 4'd1);
    // (red, not redirect_any: rv32i_dual builds redirect_any from EX's contents and masks it with
    // hold where it is used, so the effective redirect is red)
    always @(*) if ((CHK_PC || CHK_TRAP) && rst_n) begin
        if (dut.mdu_busy) begin
            mdu_live: assert(mbusy < 4'd5);
            mdu_hold: assert(!dut.retire0 && !dut.retire1 && !dut.trap && !dut.red);
        end
        if (dut.nnu_busy) begin
            nn_live: assert(nbusy < 4'd6);
            nn_hold: assert(!dut.retire0 && !dut.retire1 && !dut.trap && !dut.red);
        end
    end

    // ---- trap: the trap architecture against a CSR shadow, lane by lane -----------------------
    typedef struct packed {
        logic        mie, mpie;
        logic [2:0]  en;            // {MEIE, MTIE, MSIE}
        logic [31:0] mtvec, mepc, mscratch;
    } csh_t;
    // a CSR instruction's old value, as the spec has it: {shadowed, value}
    function automatic logic [32:0] csr_old(input csh_t s, input logic [31:0] x, input logic [2:0] m);
        case (x[31:20])
            12'h300: return {1'b1, 19'd0, 2'b11, 3'd0, s.mpie, 3'd0, s.mie, 3'd0};
            12'h304: return {1'b1, 20'd0, s.en[2], 3'd0, s.en[1], 3'd0, s.en[0], 3'd0};
            12'h305: return {1'b1, s.mtvec};
            12'h340: return {1'b1, s.mscratch};
            12'h341: return {1'b1, s.mepc};
            12'h344: return {1'b1, 20'd0, m[2], 3'd0, m[1], 3'd0, m[0], 3'd0};
            default: return 33'd0;
        endcase
    endfunction
    function automatic csh_t csr_step(input csh_t s, input logic ret, input logic trp,
                                      input logic [31:0] x, input logic [31:0] pc,
                                      input logic [31:0] a, input logic [2:0] m);
        csh_t r = s;
        logic [31:0] old, src, nv;
        old = csr_old(s, x, m)[31:0];
        src = x[14] ? {27'd0, x[19:15]} : a;
        case (x[13:12])
            2'b01:   nv = src;
            2'b10:   nv = old | src;
            default: nv = old & ~src;
        endcase
        if (trp) begin
            r.mepc = pc; r.mpie = s.mie; r.mie = 1'b0;
        end else if (ret) begin
            if (x == 32'h30200073) begin r.mie = s.mpie; r.mpie = 1'b1; end
            if (is_csr(x) && csr_writes(x)) case (x[31:20])
                12'h300: begin r.mie = nv[3]; r.mpie = nv[7]; end
                12'h304: r.en       = {nv[11], nv[7], nv[3]};
                12'h305: r.mtvec    = {nv[31:2], 1'b0, nv[0]};
                12'h340: r.mscratch = nv;
                12'h341: r.mepc     = {nv[31:2], 2'b00};
                default: ;
            endcase
        end
        return r;
    endfunction

    csh_t sh, shm;                  // before the cycle's WB records, and after lane 0's
    assign shm = csr_step(sh, rv[0], tv[0], wb_insn[0], wb_pc[0], wb_rs1[0], wb_mip);
    always @(posedge clk)
        if (!rst_n) sh <= '0;
        else        sh <= csr_step(shm, rv[1], tv[1], wb_insn[1], wb_pc[1], wb_rs1[1], wb_mip);

    for (genvar k = 0; k < 2; k++) begin : g_trap
        csh_t        s;
        logic [31:0] x;
        logic [2:0]  due;
        logic [3:0]  exp_irq;
        logic [31:0] exp_vec, mis_tval;
        logic [5:0]  mis;
        logic [32:0] old;
        logic        lg, ecall, ebreak;
        assign s        = k == 0 ? sh : shm;
        assign x        = wb_insn[k];
        assign due      = s.mie ? (s.en & wb_mip) : 3'd0;
        assign exp_irq  = due[2] ? 4'd11 : due[0] ? 4'd3 : 4'd7;
        assign exp_vec  = {s.mtvec[31:2], 2'b00} + ((wb_irq && s.mtvec[0]) ? {26'd0, wb_cause, 2'b00} : 32'd0);
        assign mis      = spec_mis(x, wb_pc[k], wb_rs1[k], wb_rs2[k]);
        assign mis_tval = spec_mis_tval(x, wb_pc[k], wb_rs1[k], wb_rs2[k]);
        assign old      = csr_old(s, x, wb_mip);
        assign lg       = legal(x) || legal_sys(x);
        assign ecall    = x == 32'h00000073;
        assign ebreak   = x == 32'h00100073;
        always @(*) begin
            if (CHK_TRAP && rv[k]) begin
                trap_no_illegal: assert(lg && !ecall && !ebreak);
                no_misaligned:   assert(mis == 6'd0);
                irq_not_missed:  assert(due == 3'd0);
                if (x == 32'h30200073) mret_next: assert(wb_next[k] == s.mepc);
                if (is_csr(x) && old[32] && x[11:7] != 5'd0) csr_read: assert(rd_we[k] && rd_wdata[k] == old[31:0]);
            end
            if (CHK_TRAP && tv[k]) begin
                trap_vector: assert(wb_next[k] == exp_vec);
                trap_mepc:   assert(dut.u_csr.mepc == wb_pc[k][31:2]);
                trap_cause:  assert(dut.u_csr.mcause_irq == wb_irq && dut.u_csr.mcause_code == wb_cause);
                if (wb_irq) begin
                    // an interrupt goes on the pair, so only ever on lane 0
                    irq_lane0:   assert(k == 0);
                    irq_enabled: assert(due != 3'd0 && wb_cause == exp_irq);
                end else begin
                    exc_due:     assert(!lg || ecall || ebreak || mis[5]);
                    exc_cause:   assert(wb_cause == (!lg ? 4'd2 : ebreak ? 4'd3 : ecall ? 4'd11 : mis[3:0]));
                    exc_tval:    assert(dut.u_csr.mtval == (!lg ? (x[1:0] == 2'b11 ? x : {16'd0, x[15:0]})
                                                       : ebreak ? wb_pc[k] : ecall ? 32'd0 : mis_tval));
                    exc_no_irq:  assert(due == 3'd0);
                end
            end
        end
    end

    // ---- cover: the dual-issue cases happen ---------------------------------------------------
    logic stall_q = 1'b0;
    always @(posedge clk) stall_q <= stall;
    always @(*) begin
        c_pair:       cover(rv[0] && rv[1]);
        c_pair_fwd:   cover(rst_n && dut.x_q[1].v && dut.x_q[0].v && dut.ex_go && dut.m_q[0].RegWrite
                            && dut.m_q[0].rd == dut.x_q[1].rs1 && dut.x_q[1].uses_rs1 && dut.m_q[0].rd != 0);
        c_l1_load:    cover(rv[0] && rv[1] && is_ld(wb_insn[1]));
        c_l1_store:   cover(rv[0] && rv[1] && is_st(wb_insn[1]));
        c_l1_mdu:     cover(rv[0] && rv[1] && wb_insn[1][6:0] == 7'b0110011 && wb_insn[1][25]);
        c_l1_taken:   cover(rv[0] && rv[1] && wb_insn[1][6:0] == 7'b1100011 && wb_next[1] != wb_pc[1] + 4);
        c_l0_kill_l1: cover(rst_n && dut.retire0 && dut.x_q[1].v && dut.bred[0] && !dut.retire1);
        // the fetch queue: full (fetch waits), a predicted-taken branch paired with the instruction
        // at its target, and a pair taken straight from the block RAM (queue empty)
        c_q_full:     cover(rst_n && !dut.fetch_en && dut.qc == 4'd6);
        c_taken_pair: cover(rst_n && dut.retire0 && dut.retire1 && dut.x_q[0].bp_pt && dut.x_q[0].Branch);
        c_q_bypass:   cover(rst_n && !dut.s0_q && dut.pair_ok && !dut.hold && !dut.redirect_any);
        c_l1_bp_hit:  cover(rst_n && dut.retire1 && dut.x_q[1].bp_pt && dut.x_q[1].Branch);
        c_l1_ldu:     cover(rst_n && dut.load_use && dut.x_q[1].v && dut.m_q[0].ld && dut.x_q[1].uses_rs1
                            && dut.m_q[0].rd == dut.x_q[1].rs1 && dut.m_q[0].rd != 0);
        c_rp:         cover(rst_n && dut.replay0);
        if (TRAPS) begin
            c_irq_pair:   cover(rst_n && dut.irq_take && dut.x_q[1].v);
            c_irq:        cover(tv[0] && wb_irq);
            c_l1_trap:    cover(tv[1] && rv[0]);
            c_l1_mis_ld:  cover(tv[1] && wb_cause == 4'd4);
            c_l1_mis_br:  cover(tv[1] && wb_cause == 4'd0 && wb_insn[1][6:0] == 7'b1100011);
            c_l0_mis_st:  cover(tv[0] && !wb_irq && wb_cause == 4'd6);
            c_illegal:    cover(tv[0] && !wb_irq && wb_cause == 4'd2);
            c_mret:       cover(rv[0] && wb_insn[0] == 32'h30200073 && sh.mpie);
            c_irq_mdu_l1: cover(rst_n && dut.irq_take && dut.x_q[1].v && dut.x_q[1].Mdu);
        end
        if (STALLS) begin
            c_stall_pair: cover(rv[0] && rv[1] && stall_q);
        end
    end
endmodule
