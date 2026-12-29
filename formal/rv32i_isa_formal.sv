// ISA-level formal check of the rv32i pipeline: a small, home-made riscv-formal.
//
// The idea (from riscv-formal, YosysHQ): don't check pipeline signals against what we
// think the pipeline should do. Check *retired instructions* against the RISC-V spec.
// For every instruction that reaches writeback, the harness has collected what the
// pipeline actually did with it: the instruction word, its pc, the rs1/rs2 values it
// used (after forwarding), the register it wrote and with what, where it said the next
// pc was, and the memory access it made. That record is what riscv-formal calls RVFI.
// Then four kinds of checks, each written from the spec, not from the RTL:
//
//   insn   the record is right for that one instruction: rd = f(rs1, rs2, imm, pc), the
//          next pc, the load/store address and store data (ISA spec, chapter 2)
//   reg    the rs1/rs2 values it used are the values the last instructions to write
//          those registers wrote. This is the check that catches forwarding and hazard
//          bugs: a stale or wrong forward gives an rs value no earlier instruction wrote.
//   pc     each retired instruction's pc is the previous one's next pc: no instruction
//          was skipped, duplicated or retired from the wrong path after a branch
//   live   an instruction retires at least every LIVE cycles: no deadlock
//   mem    only retiring stores write memory and only retiring loads read it: a wrong-path
//          store or load killed by a branch, a trap or a replay, or a bubble, never reaches
//          the data bus
//
// The solver feeds any instruction words it likes (every legal RV32I instruction, in any
// order, with any register numbers) and any load data, so this covers every hazard and
// forwarding combination up to the depth of the check. It is bounded: BMC from reset,
// DEPTH cycles, like riscv-formal. Every instruction sequence of that length is covered.
//
// What is assumed:
//   - without TRAPS: only legal RV32I encodings, no SYSTEM, interrupt lines low, and
//     nothing misaligned (jump/branch targets 4-byte aligned, loads and stores naturally
//     aligned, all per the spec's values). The insn checks are about the base ISA, and the
//     trap tasks below cover the rest
//   - with TRAPS: any instruction word at all, any operands, the three interrupt lines free
//   - with ICACHE: if_miss is free (any fetch may miss, again and again); live does not count
//     the cycles a miss costs
//   - with STALLS: mem_stall (a bus wait from rv32i_dbus, which this harness leaves out) is
//     free, except that it is only raised while MEM or WB holds a load or store: whatever the
//     bus does, the pipeline must retire the same instructions with the same results.
//     Without it, mem_stall is low
//
// trap (TRAPS, CHK_TRAP): the machine-mode trap architecture, against a shadow of the CSRs
// kept here from the spec (mstatus.MIE/MPIE, mie, mtvec, mepc, mscratch), updated as
// instructions retire and as traps reach WB:
//   - no illegal instruction, ecall, ebreak or misaligned access/jump ever retires; each one
//     traps, with the right mcause and mtval; nothing else takes an exception
//   - a trap is precise: the instruction it kills is the next one on the path, mepc is its
//     pc, and execution continues at mtvec (BASE + 4*cause for a vectored interrupt)
//   - an interrupt is taken only when MIE and its mie bit are set and its line was high,
//     and it is the highest-priority one; and no instruction retires while one was due
//   - mret goes to mepc; a CSR read returns the shadow's value, and its write updates it
// Loads are checked at the datapath boundary (rd gets dmem_rdata); the byte-lane
// extraction lives in rv32i_dbus, which this harness does not include.
//
// M extension (rv32i_mdu): built with RV32I_MDU_ALTOPS, which swaps the multiply and divide
// arithmetic for cheap stand-ins (spec_mdu below computes the same ones) and shortens the
// divide to 2 steps. So the insn and reg checks cover the pipeline around the unit: the stall
// while it runs, its operands (the ones it latched as it started, which is what the record
// takes for an M instruction), forwarding its result, killing it, and an interrupt while it
// runs. The arithmetic itself is checked in simulation (tb_rv32i_mdu, dv). live does not count
// the cycles an M instruction waits in EX; mdu_live bounds those on their own.
//
// Xjfnn (rv32i_nnu): built with RV32I_NNU_ALTOPS, so nn.mac adds a ^ b and nn.rq returns
// acc ^ cfg. The harness keeps its own four accumulators (sh_acc), updated from the spec as
// instructions retire, and nn.acc/nn.rq must return what they hold: an nn.mac that a trap,
// an interrupt or a replay killed must not count, one that retired must have landed before
// a later read, and a read's operands are the ones the unit took (got_q), checked by reg like
// any others. nn_live bounds how long a read waits in EX.
//
// F extension (F_EXT, rv32i_fpu): built with RV32I_FPU_ALTOPS (arithmetic = a stand-in that
// mixes all four operands and the op, and a few cycles quicker; the one-cycle ops stay exact,
// formal/fpu.sby proves those and the unit's special cases on their own) and
// RV32I_FORMAL_FS_INIT (mstatus.FS starts Initial, so F works without a CSR write). The
// record takes the operands the unit latched (and an fsw's store data), the unit's result and
// flags as the instruction left EX, and:
//   insn (CHK_INSN_FP)  every F instruction: the stand-in or exact result for its own op, its
//          flags, an integer result (fmv.x.w, compares, fclass, fcvt.w.s) in the right x
//          register and nothing written to x otherwise; flw/fsw address, width and fsw's data;
//          fflags is the OR of the flags of every F instruction that has left EX, and FS is
//          Dirty exactly when one of them wrote an f register or raised a flag
//   reg    the f registers too: one watched f register (free, like the x one), shadowed from
//          retired F results and flw data, and every F operand (rs1, rs2, rs3, fsw's data) must
//          equal it. This is what catches a missed fp_pend interlock (an F op or fsw reading an
//          f register an flw in MEM/WB is about to write), a stale operand while EX is held, a
//          killed F instruction that writes anyway, a result to the wrong register
//   live   fpu_live bounds how long an F instruction waits in EX; nothing commits meanwhile
// The f registers have no reset, so the shadow starts unknown and is checked once written.
//
// The harness watches the datapath's own pipeline registers through hierarchical
// references (dut.id_ex_q, dut.op_a, ...), so the core needs no RVFI port.
module rv32i_isa_formal #(
    parameter IMEM_SYNC = 0,
    parameter DMEM_SYNC = 0,
    parameter int LIVE  = 7,
    // which checks this run asserts (each one is its own sby task: a smaller problem
    // for the solver, and a failure says at once which kind of check it is)
    parameter bit CHK_INSN_ALU  = 1,    // insn, for OP / OP-IMM
    parameter bit CHK_INSN_CTRL = 1,    // insn, for LUI AUIPC JAL JALR and branches
    parameter bit CHK_INSN_MEM  = 1,    // insn, for loads, stores and FENCE
    parameter bit CHK_REG       = 1,    // reg
    parameter bit CHK_PC        = 1,    // pc, live, mem
    parameter bit TRAPS         = 0,    // free instruction words and interrupt lines
    parameter bit STALLS        = 0,    // free bus waits (mem_stall)
    parameter bit CHK_TRAP      = 0,    // trap (needs TRAPS)
    parameter bit DEBUG         = 0,    // debug halts: the debugger halts and resumes at will
    parameter bit ICACHE        = 0,    // instruction cache misses: any fetch may miss
    parameter bit F_EXT         = 0,    // the F extension (see the header)
    parameter bit CHK_INSN_FP   = 0,    // insn, for F instructions, plus fflags and FS
    parameter bit RF_RESET      = 1     // 0: the x registers have no reset (rv32i_core RF_RESET)
)(
    input logic        clk,
    input logic [31:0] imem_rdata,
    input logic [31:0] dmem_rdata,
    input logic [2:0]  irq_in,           // {ext, timer, soft}, only used with TRAPS
    input logic        stall_in,         // the bus wait, see the header
    input logic        dbg_halt_in,      // haltreq / resumereq, only used with DEBUG
    input logic        dbg_resume_in,
    input logic        miss_in           // the instruction in ID missed, only used with ICACHE
);
    // reset for the first two cycles, then never again
    logic [1:0] rcnt = 0;
    always @(posedge clk) if (rcnt != 2'd3) rcnt <= rcnt + 1'b1;
    logic rst_n;
    assign rst_n = rcnt >= 2'd2;

    logic [31:0] imem_addr, dmem_addr, dmem_wdata;
    logic        dmem_re, dmem_we;
    logic [2:0]  funct3;
    logic [2:0]  mip;                    // {MEIP, MTIP, MSIP}
    assign mip = TRAPS ? irq_in : 3'b000;
    logic        stall;
    assign stall = STALLS && stall_in;
    rv32i_datapath #(.IMEM_SYNC(IMEM_SYNC), .DMEM_SYNC(DMEM_SYNC), .DEBUG(DEBUG),
                     .ICACHE(ICACHE), .F_EXT(F_EXT), .RF_RESET(RF_RESET)) dut (
        .clk(clk), .rst_n(rst_n),
        .imem_addr(imem_addr), .imem_rdata(imem_rdata),
        .dmem_addr(dmem_addr), .dmem_wdata(dmem_wdata), .dmem_re(dmem_re), .dmem_we(dmem_we),
        .dmem_rdata(dmem_rdata), .funct3(funct3), .mem_stall(stall),
        .irq_soft(mip[0]), .irq_timer(mip[1]), .irq_ext(mip[2]), .mtime(64'd0),
        // debug (DEBUG): halt and resume requests are free, so a halt can land on any
        // instruction in any pipeline state, and the checks must see the same retired stream.
        // No abstract register access here: a debugger's register write changes x without
        // an instruction, which reg would rightly flag. Without SYSTEM instructions dcsr,
        // tdata1 stay reset (no stepping, triggers or ebreak entry): those are checked in
        // simulation (dv DebugTest, tests/debug GDB run)
        .dbg_halt_req(DEBUG && dbg_halt_in), .dbg_resume_req(DEBUG && dbg_resume_in),
        .dbg_halted(), .dbg_resume_ack(),
        .dbg_reg_req(1'b0), .dbg_reg_wr(1'b0), .dbg_reg_addr(16'd0), .dbg_reg_wdata(32'd0),
        .dbg_reg_ack(), .dbg_reg_err(), .dbg_reg_rdata(),
        // instruction cache (ICACHE): the solver says when the instruction in ID missed, any
        // time, as often as it likes (the refetched one may miss again). The pipeline must
        // drop it and fetch it again, and retire the same stream. fence.i needs the whole
        // core (rv32i_core's cache sync), so it stays illegal here and dv checks it
        .if_miss(ICACHE && miss_in), .if_fill_req(), .if_fill_addr(), .if_issue(), .fence_mem()
    );

    // ---- the spec -----------------------------------------------------------------------
    function automatic logic [31:0] imm_i(input logic [31:0] x); return {{20{x[31]}}, x[31:20]}; endfunction
    function automatic logic [31:0] imm_s(input logic [31:0] x); return {{20{x[31]}}, x[31:25], x[11:7]}; endfunction
    function automatic logic [31:0] imm_b(input logic [31:0] x); return {{19{x[31]}}, x[31], x[7], x[30:25], x[11:8], 1'b0}; endfunction
    function automatic logic [31:0] imm_u(input logic [31:0] x); return {x[31:12], 12'd0}; endfunction
    function automatic logic [31:0] imm_j(input logic [31:0] x); return {{11{x[31]}}, x[31], x[19:12], x[20], x[30:21], 1'b0}; endfunction

    // F, from the spec's encoding tables (single precision only: fmt 00; rm 101/110 reserved)
    function automatic logic rm_ok(input logic [2:0] f3); return f3 != 3'b101 && f3 != 3'b110; endfunction
    function automatic logic is_fma(input logic [31:0] x);
        return x[6:0] == 7'b1000011 || x[6:0] == 7'b1000111 || x[6:0] == 7'b1001011 || x[6:0] == 7'b1001111;
    endfunction
    function automatic logic is_flw(input logic [31:0] x); return x[6:0] == 7'b0000111; endfunction
    function automatic logic is_fsw(input logic [31:0] x); return x[6:0] == 7'b0100111; endfunction
    function automatic logic is_opfp(input logic [31:0] x); return x[6:0] == 7'b1010011; endfunction
    function automatic logic legal_f(input logic [31:0] x);
        logic [6:0] f7; logic [4:0] r2; logic [2:0] f3;
        f7 = x[31:25]; r2 = x[24:20]; f3 = x[14:12];
        if (is_flw(x) || is_fsw(x)) return f3 == 3'b010;
        if (is_fma(x))              return x[26:25] == 2'b00 && rm_ok(f3);
        if (!is_opfp(x))            return 1'b0;
        case (f7)
            7'b0000000, 7'b0000100, 7'b0001000, 7'b0001100: return rm_ok(f3);   // add sub mul div
            7'b0101100:             return r2 == 5'd0 && rm_ok(f3);              // sqrt
            7'b0010000:             return f3 <= 3'b010;                          // sgnj n x
            7'b0010100:             return f3 <= 3'b001;                          // min max
            7'b1100000, 7'b1101000: return r2 <= 5'd1 && rm_ok(f3);              // fcvt.w(u).s, .s.w(u)
            7'b1110000:             return r2 == 5'd0 && f3 <= 3'b001;            // fmv.x.w, fclass
            7'b1010000:             return f3 <= 3'b010;                          // fle flt feq
            7'b1111000:             return r2 == 5'd0 && f3 == 3'b000;            // fmv.w.x
            default:                return 1'b0;
        endcase
    endfunction
    function automatic logic is_f(input logic [31:0] x);
        return is_fma(x) || is_flw(x) || is_fsw(x) || is_opfp(x);
    endfunction
    // which register file each operand and the result belong to
    function automatic logic fp_int_rs1(input logic [31:0] x);         // x rs1
        return is_flw(x) || is_fsw(x) || (is_opfp(x) && (x[31:25] == 7'b1101000 || x[31:25] == 7'b1111000));
    endfunction
    function automatic logic fp_int_rd(input logic [31:0] x);          // x rd
        return is_opfp(x) && (x[31:25] == 7'b1100000 || x[31:25] == 7'b1110000 || x[31:25] == 7'b1010000);
    endfunction
    function automatic logic f_rs1(input logic [31:0] x);
        return is_fma(x) || (is_opfp(x) && !fp_int_rs1(x));
    endfunction
    function automatic logic f_rs2(input logic [31:0] x);
        return is_fma(x) || is_fsw(x) ||
               (is_opfp(x) && (x[31:25] == 7'b0000000 || x[31:25] == 7'b0000100 || x[31:25] == 7'b0001000 ||
                               x[31:25] == 7'b0001100 || x[31:25] == 7'b0010000 || x[31:25] == 7'b0010100 ||
                               x[31:25] == 7'b1010000));
    endfunction
    function automatic logic f_rd(input logic [31:0] x);
        return is_flw(x) || is_fma(x) || (is_opfp(x) && !fp_int_rd(x));
    endfunction
    // the unit's op number for an F instruction (rv32i_pkg FPU_*), which the stand-in mixes in
    function automatic logic [4:0] fop(input logic [31:0] x);
        if (is_fma(x)) return 5'd3 + {3'd0, x[3:2]};                     // madd msub nmsub nmadd
        case (x[31:25])
            7'b0000000: return 5'd0;  7'b0000100: return 5'd1;  7'b0001000: return 5'd2;
            7'b0001100: return 5'd7;  7'b0101100: return 5'd8;
            7'b0010000: return 5'd9 + {3'd0, x[13:12]};
            7'b0010100: return 5'd12 + {4'd0, x[12]};
            7'b1100000: return 5'd14 + {4'd0, x[20]};
            7'b1101000: return 5'd16 + {4'd0, x[20]};
            7'b1110000: return x[12] ? 5'd23 : 5'd18;
            7'b1111000: return 5'd19;
            default:    return x[13] ? 5'd20 : x[12] ? 5'd21 : 5'd22;       // feq flt fle
        endcase
    endfunction
    // what an F instruction must return, where the harness knows: the ALTOPS stand-in for the
    // arithmetic (flags from its low bits; fcvt.w(u).s can only raise NV and NX), sign
    // injection and the moves exactly. {known, result, flags}
    function automatic logic [37:0] spec_f(input logic [31:0] x, input logic [31:0] a, input logic [31:0] b,
                                           input logic [31:0] c, input logic [31:0] ia);
        logic [4:0] o; logic [31:0] r;
        o = fop(x);
        r = a ^ {b[15:0], b[31:16]} ^ c ^ ia ^ {27'd0, o};
        if (o <= 5'd8 || o == 5'd16 || o == 5'd17) return {1'b1, r, r[4:0]};
        if (o == 5'd14 || o == 5'd15)              return {1'b1, r, r[4], 3'd0, r[0]};
        case (o)
            5'd9:    return {1'b1, b[31], a[30:0], 5'd0};
            5'd10:   return {1'b1, !b[31], a[30:0], 5'd0};
            5'd11:   return {1'b1, a[31] ^ b[31], a[30:0], 5'd0};
            5'd18:   return {1'b1, a, 5'd0};
            5'd19:   return {1'b1, ia, 5'd0};
            default: return '0;                      // min/max, compares, fclass: fpu.sby
        endcase
    endfunction

    // RV32I legal encodings, minus SYSTEM (see the header)
    function automatic logic legal(input logic [31:0] x);
        logic [6:0] op; logic [2:0] f3; logic [6:0] f7;
        op = x[6:0]; f3 = x[14:12]; f7 = x[31:25];
        case (op)
            7'b0110111, 7'b0010111, 7'b1101111: return 1'b1;                 // LUI AUIPC JAL
            7'b1100111: return f3 == 3'b000;                                  // JALR
            7'b1100011: return f3 != 3'b010 && f3 != 3'b011;                  // branches
            7'b0000011: return f3 == 3'b000 || f3 == 3'b001 || f3 == 3'b010 || f3 == 3'b100 || f3 == 3'b101;
            7'b0100011: return f3 == 3'b000 || f3 == 3'b001 || f3 == 3'b010;  // stores
            7'b0010011: return (f3 == 3'b001) ? f7 == 7'b0000000 :           // SLLI
                               (f3 == 3'b101) ? (f7 == 7'b0000000 || f7 == 7'b0100000) : 1'b1;
            7'b0110011: return f7 == 7'b0000000 || f7 == 7'b0000001 ||          // OP, M
                               (f7 == 7'b0100000 && (f3 == 3'b000 || f3 == 3'b101));
            7'b0001111: return f3 == 3'b000;                                  // FENCE
            7'b0001011: return f7[6:2] == 5'd0 &&                             // Xjfnn
                               (f3 == 3'b000 ? x[11:7] == 5'd0 : f3 == 3'b001 ? x[24:20] == 5'd0 : f3 == 3'b010);
            default:    return F_EXT && legal_f(x);
        endcase
    endfunction

    // SYSTEM, from the privileged spec: ecall, ebreak, mret, wfi, and Zicsr on a CSR that
    // exists (rv32i_pkg's list: which CSRs exist is the implementation's choice), never a
    // write to a read-only one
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
            default: return fp_int_rs1(x);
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
            7'b0001011: return x[14:12] != 3'b000;              // nn.acc, nn.rq
            default: return fp_int_rd(x);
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

    // M, the RV32I_MDU_ALTOPS stand-ins (rv32i_mdu): mul a ^ k, mulh/mulhsu/mulhu b + funct3,
    // div (a - b) ^ 1, divu a - b, rem (a ^ b) + 1, remu a ^ b. Each op gives its own answer,
    // so an M instruction that ran as the wrong op, or on the wrong operands, shows up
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

    // the value rd must get, given the operands (loads: whatever memory returned)
    function automatic logic [31:0] spec_rd(input logic [31:0] x, input logic [31:0] pc,
                                            input logic [31:0] a, input logic [31:0] b,
                                            input logic [31:0] ld, input logic [31:0] acc);
        case (x[6:0])
            7'b0001011: return x[12] ? acc : acc ^ a;            // nn.acc; nn.rq (ALTOPS)
            7'b0110111: return imm_u(x);
            7'b0010111: return pc + imm_u(x);
            7'b1101111, 7'b1100111: return pc + 32'd4;
            7'b0000011: return ld;
            7'b0010011: return alu(x[14:12], x[14:12] == 3'b101 && x[30], a, imm_i(x));
            default:    return x[25] ? spec_mdu(x[14:12], a, b)  // M (funct7 0000001)
                                     : alu(x[14:12], x[30], a, b);       // OP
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

    // misaligned per the spec: the cause (0 fetch, 4 load, 6 store) and mtval, given the
    // operands the instruction used
    function automatic logic [5:0] spec_mis(input logic [31:0] x, input logic [31:0] pc,
                                            input logic [31:0] a, input logic [31:0] b);
        logic [31:0] ad;
        case (x[6:0])
            7'b0000011: begin ad = a + imm_i(x);
                        return (x[13:12] == 2'b01 && ad[0]) || (x[13:12] == 2'b10 && ad[1:0] != 0) ? 6'b1_00100 : 6'd0; end
            7'b0100011: begin ad = a + imm_s(x);
                        return (x[13:12] == 2'b01 && ad[0]) || (x[13:12] == 2'b10 && ad[1:0] != 0) ? 6'b1_00110 : 6'd0; end
            // F: flw/fsw are word accesses (a is x[rs1] for both)
            7'b0000111: begin ad = a + imm_i(x); return F_EXT && ad[1:0] != 0 ? 6'b1_00100 : 6'd0; end
            7'b0100111: begin ad = a + imm_s(x); return F_EXT && ad[1:0] != 0 ? 6'b1_00110 : 6'd0; end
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
            7'b0000111: return a + imm_i(x);
            7'b0100111: return a + imm_s(x);
            default:    return spec_next(x, pc, a, b);
        endcase
    endfunction

    // ---- the RVFI record, collected stage by stage ----------------------------------------
    // Every stage holds while stall is high, and so does each step of the record. A record
    // moves on only when its stage does.
    // ID -> EX: follows ID/EX's enable (a flush clears valid, which this doesn't need)
    logic [31:0] ex_insn;
    always @(posedge clk) if (dut.id_ex_en) ex_insn <= dut.id_instr;

    // EX -> MEM: operands as used (after forwarding), and the next pc as EX decided it.
    // An M instruction used the operands rv32i_mdu latched when it started: by the time it
    // leaves EX the forwarding mux may have moved on (its producers have drained)
    // a trap leaves a bubble behind it: the record carries it on, marked, with where the
    // trap sent the pc, so the pc check sees the trap at the point it took effect
    // An nn.acc/nn.rq likewise used the operands rv32i_nnu took in its first cycle in EX
    logic [31:0] mem_insn, mem_pc, mem_rs1, mem_rs2, mem_next;
    logic        ex_nn_rd;
    assign ex_nn_rd = dut.id_ex_q.Nn && dut.id_ex_q.funct3 != 3'b000;
    logic        mem_trap = 1'b0, mem_irq;
    logic [3:0]  mem_cause;
    // F: the unit's latched operands, result and flags (zero unless it left EX retiring), and
    // whether it made FS Dirty
    logic [31:0] fu_a, fu_b, fu_c, fu_ia;
    logic [4:0]  fu_fl;
    generate
        if (F_EXT) begin : g_fu
            assign fu_a  = dut.g_fpu.u_fpu.a_q;
            assign fu_b  = dut.g_fpu.u_fpu.b_q;
            assign fu_c  = dut.g_fpu.u_fpu.c_q;
            assign fu_ia = dut.g_fpu.u_fpu.ia_q;
            assign fu_fl = dut.g_fpu.u_fpu.flags;
        end else begin : g_no_fu
            assign fu_a = '0; assign fu_b = '0; assign fu_c = '0; assign fu_ia = '0; assign fu_fl = '0;
        end
    endgenerate
    logic        ex_fpu, ex_ret;
    assign ex_fpu = F_EXT && dut.id_ex_q.valid && (is_fma(ex_insn) || is_opfp(ex_insn));
    assign ex_ret = rst_n && dut.retire;
    logic [31:0] mem_f1, mem_f2, mem_f3, mem_fres;
    logic [4:0]  mem_fl = '0;
    logic        mem_fd = 1'b0;
    logic [2:0]  mem_mip;
    always @(posedge clk) if (!stall) begin
        mem_insn  <= ex_insn;
        mem_pc    <= dut.id_ex_q.pc;
        mem_rs1   <= dut.id_ex_q.Mdu ? dut.g_mdu.u_mdu.a_q :
                     ex_nn_rd        ? dut.g_nnu.u_nnu.cfg_q :
                     ex_fpu          ? fu_ia                 : dut.op_a;
        mem_f1    <= fu_a;
        mem_f2    <= is_fsw(ex_insn) ? dut.st_b : fu_b;
        mem_f3    <= fu_c;
        mem_fres  <= dut.fpu_result;
        mem_fl    <= (ex_ret && ex_fpu) ? fu_fl : 5'd0;
        mem_fd    <= F_EXT && ex_ret && dut.id_ex_q.valid &&
                     (f_rd(ex_insn) || (ex_fpu && fu_fl != 5'd0));
        mem_rs2   <= dut.id_ex_q.Mdu ? dut.g_mdu.u_mdu.b_q :
                     ex_nn_rd        ? dut.g_nnu.u_nnu.nv_q  : dut.op_b;
        // no redirect: fetch went on at pc + 4, or at the branch's target if rv32i_btb predicted
        // it taken and EX found it right (the pc check below is what holds the predictor to it)
        mem_next  <= dut.redirect_any ? dut.redirect_any_target :
                     dut.bp_pt        ? dut.redirect_target     : dut.id_ex_q.pc + 32'd4;
        mem_trap  <= rst_n && dut.trap;
        mem_irq   <= dut.irq_take;
        mem_cause <= dut.trap_code;
        mem_mip   <= mip;            // the lines as EX saw them
    end

    // MEM -> WB: plus the memory access MEM made
    logic [31:0] wb_insn, wb_pc, wb_rs1, wb_rs2, wb_next, wb_maddr, wb_mwdata;
    logic        wb_mwe, wb_mre, wb_trap = 1'b0, wb_irq;
    logic [31:0] wb_f1, wb_f2, wb_f3, wb_fres;
    logic [4:0]  wb_fl = '0;
    logic        wb_fd = 1'b0;
    logic [3:0]  wb_cause;
    logic [2:0]  wb_mf3, wb_mip;
    always @(posedge clk) if (!stall) begin
        wb_trap   <= rst_n && mem_trap;
        wb_irq    <= mem_irq;
        wb_cause  <= mem_cause;
        wb_mip    <= mem_mip;
        wb_insn   <= mem_insn;
        wb_pc     <= mem_pc;
        wb_rs1    <= mem_rs1;
        wb_rs2    <= mem_rs2;
        wb_next   <= mem_next;
        wb_maddr  <= dmem_addr;
        wb_mwdata <= dmem_wdata;
        wb_mwe    <= dmem_we;
        wb_mre    <= dmem_re;
        wb_mf3    <= funct3;
        wb_f1     <= mem_f1;
        wb_f2     <= mem_f2;
        wb_f3     <= mem_f3;
        wb_fres   <= mem_fres;
        wb_fl     <= mem_fl;
        wb_fd     <= mem_fd;
    end

    // retirement: the instruction leaving WB this cycle (it waits while stall is high)
    logic        rvfi_valid, rd_we, wb_trap_v;
    logic [4:0]  rd;
    logic [31:0] rd_wdata;
    assign rvfi_valid = rst_n && dut.mem_wb_q.valid && !stall;
    assign wb_trap_v  = wb_trap && !stall;
    assign rd_we      = dut.mem_wb_q.RegWrite;
    assign rd         = dut.mem_wb_q.rd;
    assign rd_wdata   = dut.wb_data;

    logic [4:0] rs1, rs2;
    assign rs1 = wb_insn[19:15];
    assign rs2 = wb_insn[24:20];

    // ---- assumptions: the instruction stream --------------------------------------------
    always @(*) begin
        if (!TRAPS && rst_n && dut.if_id_q.valid) assume(legal(dut.id_instr));
        // without TRAPS nothing is misaligned: jumps and branches go somewhere 4-byte aligned,
        // loads and stores are naturally aligned. Stated on the *spec's* values, not the
        // pipeline's: assuming the pipeline's own target is aligned would hide a pipeline that
        // computes it wrong (a JALR that forgets to clear bit 0 was missed exactly that way,
        // see mutate.py). With TRAPS, anything goes and the trap check takes it
        if (!TRAPS && rst_n && dut.id_ex_q.valid) begin
            assume(spec_next(ex_insn, dut.id_ex_q.pc, dut.op_a, dut.op_b) % 4 == 0);
            assume(spec_mis(ex_insn, dut.id_ex_q.pc, dut.op_a, dut.op_b) == 6'd0);
        end
        // the bus can only make the pipeline wait while it is doing something for it
        if (!(dmem_re || dmem_we || wb_mre || wb_mwe)) assume(!stall_in);
    end

    // ---- insn: each retired instruction against the spec -----------------------------------
    // Xjfnn: the accumulators as the spec has them, after every older retired instruction
    logic [3:0][31:0] sh_acc;
    logic [1:0]       wb_k;
    assign wb_k = wb_insn[26:25];
    always @(posedge clk) begin
        if (!rst_n) sh_acc <= '0;
        else if (rvfi_valid && wb_insn[6:0] == 7'b0001011)
            case (wb_insn[13:12])
                2'b00:   sh_acc[wb_k] <= sh_acc[wb_k] + (wb_rs1 ^ wb_rs2);   // nn.mac (ALTOPS)
                2'b01:   sh_acc[wb_k] <= wb_rs1;                             // nn.acc
                default: sh_acc[wb_k] <= wb_rs2;                             // nn.rq
            endcase
    end

    logic [31:0] exp_rd, exp_next;
    assign exp_rd   = spec_rd(wb_insn, wb_pc, wb_rs1, wb_rs2, dmem_rdata, sh_acc[wb_k]);
    assign exp_next = spec_next(wb_insn, wb_pc, wb_rs1, wb_rs2);

    logic is_alu, is_ctrl, is_mem, chk_insn;
    assign is_alu   = wb_insn[6:0] == 7'b0110011 || wb_insn[6:0] == 7'b0010011 || wb_insn[6:0] == 7'b0001011;
    assign is_mem   = wb_insn[6:0] == 7'b0000011 || wb_insn[6:0] == 7'b0100011 || wb_insn[6:0] == 7'b0001111;
    assign is_ctrl  = !is_alu && !is_mem && !is_f(wb_insn);
    assign chk_insn = (CHK_INSN_ALU && is_alu) || (CHK_INSN_CTRL && is_ctrl) || (CHK_INSN_MEM && is_mem);

    always @(*) begin
        if (rvfi_valid && chk_insn) begin
            if (writes_rd(wb_insn) && wb_insn[11:7] != 5'd0) begin
                insn_rd_we:   assert(rd_we && rd == wb_insn[11:7]);
                insn_rd_data: assert(rd_wdata == exp_rd);
            end else begin
                insn_no_rd:   assert(!rd_we || rd == 5'd0);
            end
            insn_next: assert(wb_next == exp_next);
            if (wb_insn[6:0] == 7'b0100011) begin
                insn_st:      assert(wb_mwe && !wb_mre && wb_mf3 == wb_insn[14:12]
                                     && wb_maddr == wb_rs1 + imm_s(wb_insn) && wb_mwdata == wb_rs2);
            end else if (wb_insn[6:0] == 7'b0000011) begin
                insn_ld:      assert(wb_mre && !wb_mwe && wb_mf3 == wb_insn[14:12]
                                     && wb_maddr == wb_rs1 + imm_i(wb_insn));
            end else begin
                insn_nomem:   assert(!wb_mwe && !wb_mre);
            end
        end
    end

    // F instructions (CHK_INSN_FP)
    logic [37:0] f_exp;
    assign f_exp = spec_f(wb_insn, wb_f1, wb_f2, wb_f3, wb_rs1);
    always @(*) begin
        if (F_EXT && CHK_INSN_FP && rvfi_valid && is_f(wb_insn)) begin
            if (fp_int_rd(wb_insn) && wb_insn[11:7] != 5'd0) begin
                f_rd_we:    assert(rd_we && rd == wb_insn[11:7]);
                f_rd_data:  assert(rd_wdata == wb_fres);
            end else begin
                f_no_rd:    assert(!rd_we || rd == 5'd0);
            end
            f_next: assert(wb_next == wb_pc + 32'd4);
            if (is_fsw(wb_insn)) begin
                f_st:       assert(wb_mwe && !wb_mre && wb_mf3 == 3'b010
                                   && wb_maddr == wb_rs1 + imm_s(wb_insn) && wb_mwdata == wb_f2);
            end else if (is_flw(wb_insn)) begin
                f_ld:       assert(wb_mre && !wb_mwe && wb_mf3 == 3'b010
                                   && wb_maddr == wb_rs1 + imm_i(wb_insn));
            end else begin
                f_nomem:    assert(!wb_mwe && !wb_mre);
                if (f_exp[37]) f_res: assert(wb_fres == f_exp[36:5] && wb_fl == f_exp[4:0]);
            end
        end
    end
    // fflags and FS: the spec's accumulation, every cycle. The flags of an F instruction land
    // as it leaves EX, so the ones still in MEM and WB count too. Not with TRAPS: there CSR
    // instructions write them
    logic [4:0] sh_ff;
    logic       sh_fd;
    always @(posedge clk) begin
        if (!rst_n) begin sh_ff <= 5'd0; sh_fd <= 1'b0; end
        else if (rvfi_valid) begin sh_ff <= sh_ff | wb_fl; sh_fd <= sh_fd | wb_fd; end
    end
    always @(*) if (F_EXT && CHK_INSN_FP && !TRAPS && rst_n) begin
        f_fflags: assert(dut.u_csr.fflags_r == (sh_ff | wb_fl | mem_fl));
        f_fs:     assert((dut.u_csr.fs_r == 2'b11) == (sh_fd | wb_fd | mem_fd));
    end

    // ---- mem: no store or load from a bubble or a killed instruction --------------------------------
    always @(*) if ((CHK_PC || CHK_TRAP) && rst_n && dmem_we) mem_valid: assert(dut.ex_mem_q.valid);
    // nor a load: a read can have side effects too (an IO register that pops a FIFO on read),
    // so a killed or replayed load must not reach the bus either
    always @(*) if ((CHK_PC || CHK_TRAP) && rst_n && dmem_re) mem_rd_valid: assert(dut.ex_mem_q.valid);

    // ---- reg: operands are what the register file holds, architecturally -------------------
    // One register is watched, chosen by the solver (a free constant: a flop that keeps its
    // unconstrained initial value). The register file resets to zero; with RF_RESET = 0 it
    // starts with anything in it (the solver picks), so the watched register is checked once
    // written (sh_v), like the f registers below; x0 is known (0) from the start. (Also making
    // the first read of an unwritten register the reference took ABC from ~6 minutes to over
    // 20 without reaching depth 14, so that consistency is left to the simulations.)
    logic [4:0]  wr;
    always @(posedge clk) wr <= wr;
    logic [31:0] shadow;
    logic        sh_v;
    always @(posedge clk) begin
        if (!rst_n) begin
            shadow <= 32'd0;
            sh_v   <= RF_RESET || wr == 5'd0;
        end else if (rvfi_valid && rd_we && rd == wr) begin
            shadow <= (wr == 5'd0) ? 32'd0 : rd_wdata;
            sh_v   <= 1'b1;
        end
    end
    always @(*) begin
        if (CHK_REG && rvfi_valid && sh_v) begin
            if (uses_rs1(wb_insn) && rs1 == wr) reg_rs1: assert(wb_rs1 == shadow);
            if (uses_rs2(wb_insn) && rs2 == wr) reg_rs2: assert(wb_rs2 == shadow);
        end
    end

    // the f registers: one watched, the same way (no reset: unknown until first written)
    logic [4:0]  fwr;
    always @(posedge clk) fwr <= fwr;
    logic [31:0] fshadow;
    logic        fsh_v;
    always @(posedge clk) begin
        if (!rst_n) fsh_v <= 1'b0;
        else if (F_EXT && rvfi_valid && f_rd(wb_insn) && wb_insn[11:7] == fwr) begin
            fsh_v   <= 1'b1;
            fshadow <= is_flw(wb_insn) ? dmem_rdata : wb_fres;
        end
    end
    always @(*) begin
        if (F_EXT && CHK_REG && rvfi_valid && fsh_v) begin
            if (f_rs1(wb_insn) && rs1 == fwr)              freg_rs1: assert(wb_f1 == fshadow);
            if (f_rs2(wb_insn) && rs2 == fwr)              freg_rs2: assert(wb_f2 == fshadow);
            if (is_fma(wb_insn) && wb_insn[31:27] == fwr)  freg_rs3: assert(wb_f3 == fshadow);
        end
    end

    // ---- pc: retired instructions form one unbroken path from the reset vector -------------
    logic        seen;
    logic [31:0] expect_pc;
    always @(posedge clk) begin
        if (!rst_n) begin
            seen      <= 1'b0;
            expect_pc <= 32'd0;                      // reset vector
        end else if (rvfi_valid || wb_trap_v) begin
            seen      <= 1'b1;
            expect_pc <= wb_next;
        end
    end
    always @(*) if ((CHK_PC || CHK_TRAP) && (rvfi_valid || wb_trap_v)) pc_cont: assert(wb_pc == expect_pc);

    // ---- live: something retires at least every LIVE cycles the bus lets it -----------------
    // the cycles an M instruction waits in EX don't count here (mdu_live bounds those), nor
    // an nn.acc/nn.rq's (nn_live)
    logic [3:0] idle, mbusy, nbusy, fbusy;
    // (halted in debug mode doesn't count either: nothing retires until the debugger resumes)
    always @(posedge clk) idle <= (!rst_n || rvfi_valid || (DEBUG && dut.dbg_mode_q)) ? 4'd0 :
                                  (stall || dut.mdu_busy || dut.nnu_busy || dut.fpu_busy || (ICACHE && (miss_in || dut.refetch_q))) ? idle :
                                  (idle == 4'hf ? idle : idle + 4'd1);
    // (not with TRAPS: a trap to an illegal instruction traps forever, and nothing retires)
    always @(*) if (CHK_PC && !TRAPS && rst_n) live: assert(idle < 4'(LIVE));
    // an M instruction waits at most 5 cycles of its own (ALTOPS: 4 for a multiply, 5 for the
    // 2-step divide), bus waits not counted, nor the cycles it first waits in EX on a load
    // (load_use: the unit hasn't started), and nothing commits in EX meanwhile
    always @(posedge clk) mbusy <= (!rst_n || !dut.mdu_busy) ? 4'd0 : (stall || dut.load_use) ? mbusy :
                                   (mbusy == 4'hf ? mbusy : mbusy + 4'd1);
    // an nn.acc/nn.rq waits at most 6 cycles of its own: two for older nn.macs to land, then
    // one (nn.acc) or four (nn.rq), bus waits and load-use not counted
    always @(posedge clk) nbusy <= (!rst_n || !dut.nnu_busy) ? 4'd0 : (stall || dut.load_use) ? nbusy :
                                   (nbusy == 4'hf ? nbusy : nbusy + 4'd1);
    // an F instruction keeps the unit busy at most 5 cycles (ALTOPS: fdiv/fsqrt), not counting
    // bus waits, load-use or an flw it waits on (fp_pend: the unit hasn't started)
    always @(posedge clk) fbusy <= (!rst_n || !dut.fpu_busy) ? 4'd0 :
                                   (stall || dut.load_use || dut.fp_pend) ? fbusy :
                                   (fbusy == 4'hf ? fbusy : fbusy + 4'd1);
    // the hazard unit's load-use flags (computed a cycle ahead) agree with the direct compare
    always @(*) if (rst_n) ld_flags: assert(dut.load_use == dut.load_use_ref);
    // and so do the forwarding selects (register-number compares made a cycle ahead), whenever
    // EX holds a valid instruction (a debugger's register write is left out of them)
    always @(*) if (rst_n && dut.ex_v) fwd_flags: assert(dut.fwd_a == dut.fwd_a_ref && dut.fwd_b == dut.fwd_b_ref);
    // guide 68: the misaligned-jump check from the low bits equals the target adder's bit 1
    always @(*) if (rst_n && dut.ex_v) alu_ops: assert(dut.alu_op_a == dut.alu_a_ref && dut.alu_op_b == dut.alu_b_ref);
    always @(*) if (rst_n && dut.ex_v) jmp_flag: assert(dut.jmp_mis == dut.jmp_ref);
    // and minstret, which now counts a cycle after retire, always reads what the old counter
    // (counting in the cycle of retire, a write instead of the writer's own count) would hold
    logic [63:0] instret_ref;
    always @(posedge clk)
        if (!rst_n)                     instret_ref <= 64'd0;
        else if (dut.u_csr.w_minstret)  instret_ref[31:0]  <= dut.u_csr.wd;
        else if (dut.u_csr.w_minstreth) instret_ref[63:32] <= dut.u_csr.wd;
        else if (dut.retire)            instret_ref <= instret_ref + 64'd1;
    always @(*) if (rst_n) instret_eq: assert(dut.u_csr.minstret_a == instret_ref);
    // and the late-check flag (lcn_q, worked out in ID) equals its direct form in EX
    always @(*) if (rst_n && dut.ex_v) lcn_flag: assert(dut.lcn_q == dut.lcn_ref);
    // and in a late check's second cycle the flops it decides from (lc_br_q, lc_dt_q) hold what
    // the live compares give now: the held operands were kept fresh, so the trap, the redirect
    // and a watchpoint all see one answer. (No trigger is ever armed here, but lc_dt_q is
    // registered on every late check, so this still checks it was taken on fresh operands)
    always @(*) if (rst_n && dut.ex_v && dut.lc_q) begin
        lc_br_fresh: assert(dut.lc_br_q == dut.bp_redirect);
        lc_dt_fresh: assert(dut.lc_dt_q == {dut.op_a == dut.id_ex_q.dbg_base[1],
                                            dut.op_a == dut.id_ex_q.dbg_base[0]});
    end
    // and so does F's fp_pend, whenever EX holds an F instruction or fsw (all it is used for)
    always @(*) if (F_EXT && rst_n && dut.id_ex_q.valid && (dut.idf_q.Fpu || dut.idf_q.FpSt))
        fp_pend_ok: assert(dut.fp_pend == dut.fp_pend_ref);
    always @(*) if ((CHK_PC || CHK_TRAP) && rst_n) begin
        if (dut.mdu_busy) begin
            mdu_live: assert(mbusy < 4'd5);     // mbusy = busy cycles before this one
            mdu_hold: assert(!dut.retire && !dut.trap && !dut.redirect_any);
        end
        if (dut.nnu_busy) begin
            nn_live: assert(nbusy < 4'd6);
            nn_hold: assert(!dut.retire && !dut.trap && !dut.redirect_any);
        end
        // (an interrupt may cut a waiting F instruction short: it is killed and runs again)
        if (dut.fpu_busy) begin
            fpu_live: assert(fbusy < 4'd5);
            fpu_hold: assert(!dut.retire && (TRAPS || (!dut.trap && !dut.redirect_any)));
        end
    end

    // ---- trap: the trap architecture, against a shadow of the CSRs ---------------------------
    logic        sh_mie_bit, sh_mpie;
    logic [2:0]  sh_mie;                     // {MEIE, MTIE, MSIE}
    logic [31:0] sh_mtvec, sh_mepc, sh_mscratch;

    logic [11:0] wb_csr;
    logic [31:0] csr_old, csr_src, csr_new;
    logic        wb_is_csr, wb_mret, wb_ecall, wb_ebreak, wb_legal, shadowed;
    assign wb_csr    = wb_insn[31:20];
    assign wb_is_csr = is_csr(wb_insn);
    assign wb_mret   = wb_insn == 32'h30200073;
    assign wb_ecall  = wb_insn == 32'h00000073;
    assign wb_ebreak = wb_insn == 32'h00100073;
    // F (F_EXT): mstatus.FS, frm and fflags are shadowed too, so the trap spec knows the two
    // illegal cases F adds: every F instruction and every fflags/frm/fcsr access while FS is
    // Off, and an instruction that rounds dynamically (rm 111) while frm holds 5-7
    logic [1:0]  sh_fs;
    logic [2:0]  sh_frm;
    logic [4:0]  sh_ffl;
    logic        wb_fcsr, wb_fdyn, wb_fill;
    assign wb_fcsr = F_EXT && is_csr(wb_insn) && wb_csr inside {12'h001, 12'h002, 12'h003};
    assign wb_fdyn = wb_insn[14:12] == 3'b111 &&
                     (is_fma(wb_insn) || (is_opfp(wb_insn) &&
                      wb_insn[31:25] inside {7'b0000000, 7'b0000100, 7'b0001000, 7'b0001100,
                                             7'b0101100, 7'b1100000, 7'b1101000}));
    assign wb_fill = F_EXT && ((is_f(wb_insn) && legal_f(wb_insn)) || wb_fcsr) &&
                     (sh_fs == 2'b00 || (wb_fdyn && sh_frm > 3'd4));
    assign wb_legal  = (legal(wb_insn) || legal_sys(wb_insn) || wb_fcsr) && !wb_fill;
    always @(*) begin
        shadowed = 1'b1;
        case (wb_csr)
            12'h300: csr_old = {sh_fs == 2'b11, 16'd0, sh_fs, 2'b11, 3'd0, sh_mpie, 3'd0, sh_mie_bit, 3'd0};
            12'h001: begin csr_old = {27'd0, sh_ffl};         shadowed = F_EXT; end
            12'h002: begin csr_old = {29'd0, sh_frm};         shadowed = F_EXT; end
            12'h003: begin csr_old = {24'd0, sh_frm, sh_ffl}; shadowed = F_EXT; end
            12'h304: csr_old = {20'd0, sh_mie[2], 3'd0, sh_mie[1], 3'd0, sh_mie[0], 3'd0};
            12'h305: csr_old = sh_mtvec;
            12'h340: csr_old = sh_mscratch;
            12'h341: csr_old = sh_mepc;
            12'h344: csr_old = {20'd0, wb_mip[2], 3'd0, wb_mip[1], 3'd0, wb_mip[0], 3'd0};
            default: begin csr_old = 32'd0; shadowed = 1'b0; end
        endcase
        csr_src = wb_insn[14] ? {27'd0, wb_insn[19:15]} : wb_rs1;
        case (wb_insn[13:12])
            2'b01:   csr_new = csr_src;
            2'b10:   csr_new = csr_old | csr_src;
            default: csr_new = csr_old & ~csr_src;
        endcase
    end

    always @(posedge clk) begin
        if (!rst_n) begin
`ifdef RV32I_FORMAL_FS_INIT
            sh_fs <= F_EXT ? 2'b01 : 2'b00;
`else
            sh_fs <= 2'b00;
`endif
            sh_frm <= 3'd0; sh_ffl <= 5'd0;
        end else if (rvfi_valid) begin
            sh_ffl <= sh_ffl | wb_fl;
            if (wb_fd) sh_fs <= 2'b11;
            if (wb_fcsr && csr_writes(wb_insn)) begin
                sh_fs <= 2'b11;
                if (wb_csr != 12'h002) sh_ffl <= csr_new[4:0];
                if (wb_csr == 12'h002) sh_frm <= csr_new[2:0];
                if (wb_csr == 12'h003) sh_frm <= csr_new[7:5];
            end
            if (F_EXT && wb_is_csr && csr_writes(wb_insn) && wb_csr == 12'h300) sh_fs <= csr_new[14:13];
        end
    end
    always @(posedge clk) begin
        if (!rst_n) begin
            sh_mie_bit <= 1'b0; sh_mpie <= 1'b0; sh_mie <= 3'd0;
            sh_mtvec <= 32'd0; sh_mepc <= 32'd0; sh_mscratch <= 32'd0;
        end else if (wb_trap_v) begin
            sh_mepc    <= wb_pc;
            sh_mpie    <= sh_mie_bit;
            sh_mie_bit <= 1'b0;
        end else if (rvfi_valid) begin
            if (wb_mret) begin
                sh_mie_bit <= sh_mpie;
                sh_mpie    <= 1'b1;
            end
            if (wb_is_csr && csr_writes(wb_insn)) case (wb_csr)
                12'h300: begin sh_mie_bit <= csr_new[3]; sh_mpie <= csr_new[7]; end
                12'h304: sh_mie      <= {csr_new[11], csr_new[7], csr_new[3]};
                12'h305: sh_mtvec    <= {csr_new[31:2], 1'b0, csr_new[0]};   // MODE 0/1 only
                12'h340: sh_mscratch <= csr_new;
                12'h341: sh_mepc     <= {csr_new[31:2], 2'b00};
                default: ;
            endcase
        end
    end

    // what is pending and enabled, as EX saw it for the instruction now in WB
    logic [2:0] due;
    assign due = sh_mie_bit ? (sh_mie & wb_mip) : 3'd0;
    logic [3:0] exp_irq;                     // the highest priority: external, software, timer
    assign exp_irq = due[2] ? 4'd11 : due[0] ? 4'd3 : 4'd7;
    logic [31:0] exp_vec;
    assign exp_vec = {sh_mtvec[31:2], 2'b00} + ((wb_irq && sh_mtvec[0]) ? {26'd0, wb_cause, 2'b00} : 32'd0);

    logic [5:0]  wb_mis;
    logic [31:0] wb_mis_tval;
    assign wb_mis      = spec_mis(wb_insn, wb_pc, wb_rs1, wb_rs2);
    assign wb_mis_tval = spec_mis_tval(wb_insn, wb_pc, wb_rs1, wb_rs2);

    always @(*) begin
        if (CHK_TRAP && rvfi_valid) begin
            trap_no_illegal: assert(wb_legal && !wb_ecall && !wb_ebreak);
            no_misaligned:   assert(wb_mis == 6'd0);
            irq_not_missed:  assert(due == 3'd0);
            if (wb_mret) mret_next: assert(wb_next == sh_mepc);
            if (wb_is_csr && shadowed && wb_insn[11:7] != 5'd0) csr_read: assert(rd_we && rd_wdata == csr_old);
        end
        if (CHK_TRAP && wb_trap_v) begin
            trap_vector: assert(wb_next == exp_vec);
            trap_mepc:   assert(dut.u_csr.mepc == wb_pc[31:2]);
            trap_cause:  assert(dut.u_csr.mcause_irq == wb_irq && dut.u_csr.mcause_code == wb_cause);
            if (wb_irq) begin
                irq_enabled: assert(due != 3'd0 && wb_cause == exp_irq);
            end else begin
                exc_due:     assert(!wb_legal || wb_ecall || wb_ebreak || wb_mis[5]);
                exc_cause:   assert(wb_cause == (!wb_legal ? 4'd2 : wb_ebreak ? 4'd3 : wb_ecall ? 4'd11 : wb_mis[3:0]));
                exc_tval:    assert(dut.u_csr.mtval == (!wb_legal ? (wb_insn[1:0] == 2'b11 ? wb_insn : {16'd0, wb_insn[15:0]})
                                                  : wb_ebreak ? wb_pc : wb_ecall ? 32'd0 : wb_mis_tval));
                exc_no_irq:  assert(due == 3'd0);    // an interrupt due would have won
            end
        end
    end

    // ---- cover: the interesting hazards actually happen -------------------------------------
    logic dbg_resumed = 1'b0;
    always @(posedge clk) if (DEBUG && dut.dbg_halted_q && dbg_resume_in) dbg_resumed <= 1'b1;
    logic stall_q = 1'b0, stall_qq = 1'b0;
    always @(posedge clk) begin stall_q <= stall; stall_qq <= stall_q; end
    always @(*) begin
        c_fwd_mem:  cover(rst_n && dut.id_ex_q.valid && dut.fwd_a == 2'b01);
        c_fwd_wb:   cover(rst_n && dut.id_ex_q.valid && dut.fwd_b == 2'b10);
        c_loaduse:  cover(rst_n && dut.load_use && dut.id_ex_q.valid);
        c_taken:    cover(rst_n && rvfi_valid && wb_insn[6:0] == 7'b1100011 && wb_next != wb_pc + 4);
        c_store:    cover(rst_n && rvfi_valid && wb_insn[6:0] == 7'b0100011);
        // branch prediction: a taken branch fetched on from its predicted target, one predicted
        // taken that fell through, a jal predicted, and a replay (an entry that no longer
        // matches the instruction at its pc: the solver can change what a pc holds)
        c_bp_hit:   cover(rst_n && dut.ex_go && dut.bp_pt && dut.id_ex_q.Branch && dut.redirect_taken);
        c_bp_wrong: cover(rst_n && dut.ex_go && dut.bp_pt && dut.id_ex_q.Branch && !dut.redirect_taken);
        c_bp_jal:   cover(rst_n && dut.ex_go && dut.bp_pt && dut.id_ex_q.Jump);
        c_bp_rp:    cover(rst_n && dut.replay_take);
        c_jalr_dep: cover(rst_n && rvfi_valid && wb_insn[6:0] == 7'b1100111 && rs1 == wr && wr != 0);
        // RF_RESET = 0: an instruction retires reading junk (not 0) from a register nothing
        // wrote (task rf0_cover; without this the rf0 reg checks could be vacuous)
        if (!RF_RESET) begin
            c_rf_junk: cover(rst_n && rvfi_valid && !sh_v && uses_rs1(wb_insn) && rs1 == wr
                             && wr != 0 && wb_rs1 != 32'd0);
        end
        // M: a divide whose operand was forwarded from MEM as it started, and one whose result
        // goes straight on to the next instruction
        c_mdu_fwd:  cover(rst_n && dut.g_mdu.u_mdu.start && dut.id_ex_q.funct3[2] && dut.fwd_a == 2'b01);
        c_mdu_res:  cover(rst_n && !stall && dut.id_ex_q.valid && dut.ex_mem_q.valid && dut.fwd_b == 2'b01
                          && mem_insn[6:0] == 7'b0110011 && mem_insn[25]);
        // Xjfnn: a read waiting for an older nn.mac to land with its operand forwarded from MEM
        // (taken before the producer drains), and a read's result forwarded on
        c_nn_drain: cover(rst_n && dut.g_nnu.u_nnu.take && dut.g_nnu.u_nnu.v1 && dut.fwd_a == 2'b01);
        c_nn_res:   cover(rst_n && !stall && dut.id_ex_q.valid && dut.ex_mem_q.valid && dut.fwd_b == 2'b01
                          && mem_insn[6:0] == 7'b0001011);
        if (F_EXT) begin
            // an F op waiting on an flw (fp_pend), one whose f operand the watched register
            // feeds after an flw wrote it, an fsw waiting on an flw, an F op's integer result
            // forwarded on, an fdiv held by a bus wait, and the flags reaching fflags
            c_f_pend:   cover(rst_n && dut.fp_pend && dut.fpu_busy && dut.id_ex_q.valid);
            c_f_flw:    cover(rvfi_valid && fsh_v && f_rs1(wb_insn) && rs1 == fwr && is_fma(wb_insn));
            c_fsw_pend: cover(rst_n && dut.fsw_busy);
            c_f_ires:   cover(rst_n && !stall && dut.id_ex_q.valid && dut.ex_mem_q.valid && dut.fwd_a == 2'b01
                              && fp_int_rd(mem_insn));
            c_f_flags:  cover(rst_n && sh_ff == 5'h1f);
            if (TRAPS) begin
                c_irq_fpu:  cover(rst_n && dut.irq_take && dut.idf_q.Fpu);
                // the two illegal cases F adds (the f_trap tasks aren't vacuous): an F
                // instruction while FS is Off, and dynamic rounding with frm 5-7 (FS on)
                c_fs_off:   cover(wb_trap_v && !wb_irq && wb_fill && sh_fs == 2'b00 && is_f(wb_insn));
                c_frm_bad:  cover(wb_trap_v && !wb_irq && wb_fill && sh_fs != 2'b00);
            end
        end
        if (DEBUG) begin
            // a halt, then a retirement after the resume (the debug tasks aren't vacuous), and
            // a halt that killed a store in EX
            c_dbg:       cover(rst_n && rvfi_valid && dbg_resumed);
            c_dbg_st:    cover(rst_n && dut.dbg_take && dut.id_ex_q.MemWrite);
            // with TRAPS: a halt that beats a pending interrupt, and one that kills an
            // instruction that would have trapped (the dbg_trap tasks aren't vacuous)
            if (TRAPS) begin
                c_dbg_irq:  cover(rst_n && dut.dbg_take && dut.irq_pending);
                c_dbg_exc:  cover(rst_n && dut.dbg_take && dut.exc_early);
            end
        end
        if (TRAPS) begin
            c_irq:        cover(wb_trap && wb_irq);
            c_irq_vec:    cover(wb_trap && wb_irq && sh_mtvec[0]);
            c_illegal:    cover(wb_trap && !wb_irq && !wb_legal);
            c_ecall:      cover(wb_trap && !wb_irq && wb_ecall);
            c_mret:       cover(rvfi_valid && wb_mret && sh_mpie);
            c_csr_fwd:    cover(rst_n && dut.id_ex_q.valid && dut.id_ex_q.Csr && dut.fwd_a == 2'b01);
            c_irq_branch: cover(rst_n && dut.irq_take && dut.redirect_taken);
            c_irq_mdu:    cover(rst_n && dut.irq_take && dut.id_ex_q.Mdu);
            c_irq_nnmac:  cover(rst_n && dut.irq_take && dut.id_ex_q.Nn && dut.id_ex_q.funct3 == 3'b000);
            c_mis_load:   cover(wb_trap_v && !wb_irq && wb_cause == 4'd4);
            c_mis_store:  cover(wb_trap_v && !wb_irq && wb_cause == 4'd6);
            c_mis_jalr:   cover(wb_trap_v && !wb_irq && wb_cause == 4'd0 && wb_insn[6:0] == 7'b1100111);
            c_mis_branch: cover(wb_trap_v && !wb_irq && wb_cause == 4'd0 && wb_insn[6:0] == 7'b1100011);
            c_mis_br_nt:  cover(rvfi_valid && wb_insn[6:0] == 7'b1100011 && (wb_pc + imm_b(wb_insn)) % 4 != 0);
        end
        if (STALLS) begin                    // a bus wait of 2+ cycles, and what it holds
            c_stall_ld:   cover(rvfi_valid && wb_insn[6:0] == 7'b0000011 && stall_q && stall_qq);
            c_stall_fwd:  cover(rst_n && !stall && stall_q && dut.id_ex_q.valid && dut.fwd_a == 2'b10);
            if (TRAPS)
                c_irq_stall: cover(rst_n && dut.irq_take && stall_q);
        end
    end
endmodule
