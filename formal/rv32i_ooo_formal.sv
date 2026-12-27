// ISA-level formal check of the out-of-order datapath (rv32i_ooo, OOO = 1), docs/out_of_order.md.
//
// The out-of-order core has one place where the architectural state changes: commit, at the
// reorder buffer's head, up to two instructions a cycle, in program order. So the record here is
// built at commit (no pipeline of records as in rv32i_isa_formal / rv32i_dual_formal):
// instruction word and pc from the reorder buffer, the rd write from the arf's write ports.
// The operands an instruction should have used are the architectural values, and at commit
// those are in the arf: everything older has committed, nothing younger has (for the second
// instruction of a pair, the arf plus the first one's write). The arf itself is checked against
// the commit writes (`arf_*`), so this is not circular: the arf holds exactly what commits
// wrote, and each commit write is checked against the spec on the arf's values. A wrong
// operand anywhere on the way (rename, wake-up, a stale CDB value, a checkpoint restore) shows
// as a wrong result at commit.
//
// The solver writes the program: both instruction ports return any word, every cycle.
// Data memory: one watched word (address wa_c, any non-IO word, initial value mem0, both free
// constants) is modelled in two copies: spec_mem as program order has it (committed stores,
// from the spec's address and data) and bus_mem as the bus has it (stores that reached the
// bus). A load that reaches the bus from the watched word gets bus_mem; a load that commits from
// it must have spec_mem. A load that passed an older store to the word, or a store that
// reached the bus out of order, gives different values. Every other load gets any value.
//
// Checks (each group can be turned off; the .sby tasks pick them):
//   insn   (CHK_INSN) each committed instruction against the spec: rd written with the spec's
//          value (loads: the watched word's program-order value, or the value an IO load read),
//          no rd write for instructions without one
//   pc     (CHK_PC) committed instructions and traps form one unbroken path from the reset
//          vector: each one's pc is the spec's next pc of the one before (taken branches, jalr,
//          traps to mtvec, mret to mepc)
//   imem   (CHK_IMEM) the word committed with a pc is the word the RAM holds there (one
//          watched address, as riscv-formal's imem check)
//   arf    (always) arf[wr_c] equals the last commit write to register wr_c (any register)
//   st     (CHK_ST) the stores on the bus are exactly the committed stores, in commit order,
//          each once, with the spec's address, data and width; no store from an instruction
//          that didn't commit; a committed store reaches the bus within SLIVE free bus cycles;
//          CSR instructions and mret commit only after every older store is on the bus
//   io     (CHK_IO) IO with side effects (the IO window, not the memory-like IOMEM window):
//          a read reaches the bus only for the instruction that commits next, once, after
//          every older store is on the bus, and the value it read is what that load commits;
//          an instruction never traps (or is interrupted) after its IO read went out
//   trap   (TRAPS, CHK_TRAP) the trap architecture against a CSR shadow, as in
//          rv32i_dual_formal: no illegal instruction, ecall, ebreak or misaligned access,
//          jump or taken branch commits; each traps with the spec's mcause and mtval, mepc is
//          its pc and the pc goes to mtvec (vectored for interrupts); an interrupt is taken only
//          when enabled and pending, with the spec's priority, and nothing commits while one is
//          due (except an IO load already on the bus: that one completes first, then the
//          interrupt); mret goes to mepc; CSR reads return the shadow's value
//   live   (CHK_LIVE) something commits or traps at least every LIVE cycles, not counting
//          cycles the bus holds (mem_stall). Catches deadlocks (the interrupt vs IO-load freeze)
//   inv    (CHK_INV) internal: every result on the CDB is for an instruction in flight that
//          hasn't finished (the RTL's own simulation check, as an assertion); stores are kept
//          (every store that committed is still in the load/store queue, in M, or on the bus:
//          none dropped); io_pend (an IO load went out for the head) only for a load that
//          really reached the bus
//   ind    (CHK_IND) the invariants that make inv inductive, for the k-induction (ooo.sby
//          prove): where an unfinished instruction can be (each in exactly one place, each in
//          flight), the load/store queue's shape (count, committed prefix, ages, ROB links), the
//          memory stages, and each checkpoint's saved state (owned by an unfinished branch in
//          flight, its saved queue tail between the head and the current tail)
//
// Assumptions: without TRAPS, legal RV32IM + Xjfnn words only, no SYSTEM instructions, no
// interrupts, and the instruction at the head is not misaligned by the spec's values (on the
// arf: wrong-path misaligned instructions still happen). With TRAPS: any words, any interrupt
// lines. With STALLS the bus may hold (mem_stall) for any number of cycles, but only while the
// access in M or in W is IO (as rv32i_dbus: RAM answers in a cycle, a Wishbone slave may wait).
// The ALU, M and NN units use their ALTOPS stand-ins (RV32I_ALU_ALTOPS: a cheap function of
// the operands and the op, as the M/NN ones; the real ALU is proven in isa.sby, M and NN
// arithmetic in simulation): this checks the out-of-order machinery, not the arithmetic.
// rv32i_ooo's sizes are parameters: the SMALL tasks shrink every queue so that it fills,
// wraps and runs out within the depth the solver reaches.
module rv32i_ooo_formal #(
    parameter int ROB_N = 16,
    parameter int IQ_N  = 8,
    parameter int LQ_N  = 8,
    parameter int NCK   = 4,
    parameter int RAS_N = 4,
    parameter int QDEPTH = 8,
    parameter int BTB_ENTRIES = 32,
    parameter bit NN_EXT = 1,
    parameter int REGS  = 32,       // programs use x0..x(REGS-1) only (fewer: deeper bounds)
    parameter bit NO_MDU = 0,       // no M instructions in the program
    parameter int LIVE  = 16,
    parameter int SLIVE = 8,
    parameter bit CHK_INSN = 1,
    parameter bit CHK_PC   = 1,
    parameter bit CHK_IMEM = 1,
    parameter bit CHK_ST   = 1,
    parameter bit CHK_IO   = 1,
    parameter bit CHK_TRAP = 0,
    parameter bit CHK_LIVE = 0,
    parameter bit CHK_INV  = 1,
    parameter bit CHK_IND  = 0,     // the invariants that make CHK_INV inductive (prove tasks)
    parameter bit TRAPS    = 0,
    parameter bit STALLS   = 0
)(
    input logic        clk,
    input logic [31:0] imem_rdata,
    input logic [31:0] imem_rdata2,
    input logic [31:0] ld_in,           // what a load from anywhere but the watched word reads
    input logic [2:0]  irq_in,
    input logic        stall_in
);
    logic [1:0] rcnt = 0;
    always @(posedge clk) if (rcnt != 2'd3) rcnt <= rcnt + 1'b1;
    logic rst_n;
    assign rst_n = rcnt >= 2'd2;

    localparam logic [31:0] IOMEM_LO = 32'h1100_0000;   // memory-like IO: 0x11xx_xxxx
    localparam logic [31:0] IOMEM_HI = 32'h1200_0000;

    logic [31:0] imem_addr, imem_addr2, dmem_addr, dmem_wdata, dmem_rdata;
    logic        dmem_re, dmem_we;
    logic [2:0]  funct3, mip, dmem_dec;
    assign mip = TRAPS ? irq_in : 3'b000;
    logic        stall;
    assign stall = STALLS && stall_in;

    rv32i_ooo #(.IMEM_SYNC(1), .DMEM_SYNC(1), .M_EXT(1'b1), .NN_EXT(NN_EXT),
                .BTB_ENTRIES(BTB_ENTRIES), .QDEPTH(QDEPTH), .ROB_N(ROB_N), .IQ_N(IQ_N),
                .LQ_N(LQ_N), .NCK(NCK), .RAS_N(RAS_N),
                .IOMEM_LO(IOMEM_LO), .IOMEM_HI(IOMEM_HI), .TIMER_EN(1'b1)) dut (
        .clk(clk), .rst_n(rst_n),
        .imem_addr(imem_addr), .imem_rdata(imem_rdata),
        .imem_addr2(imem_addr2), .imem_rdata2(imem_rdata2),
        .dmem_addr(dmem_addr), .dmem_wdata(dmem_wdata), .dmem_re(dmem_re), .dmem_we(dmem_we),
        .dmem_rdata(dmem_rdata), .dmem_dec(dmem_dec), .funct3(funct3), .mem_stall(stall),
        .irq_soft(mip[0]), .irq_timer(mip[1]), .irq_ext(mip[2]), .mtime(64'd0)
    );

    // ---- the spec (as rv32i_dual_formal) -------------------------------------------------------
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
            7'b0001011: return NN_EXT && f7[6:2] == 5'd0 &&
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
    function automatic logic writes_rd(input logic [31:0] x);
        case (x[6:0])
            7'b0110111, 7'b0010111, 7'b1101111, 7'b1100111, 7'b0000011, 7'b0010011, 7'b0110011: return 1'b1;
            7'b1110011: return is_csr(x);
            7'b0001011: return x[14:12] != 3'b000;
            default: return 1'b0;
        endcase
    endfunction
    // with RV32I_ALU_ALTOPS (rv32i_alu's formal stand-in), the same function of the ALU op
    function automatic logic [31:0] alt_alu(input logic [3:0] op, input logic [31:0] a, input logic [31:0] b);
        return a ^ {b[7:0], b[31:8]} ^ {28'd0, op};
    endfunction
    function automatic logic [31:0] alu(input logic [2:0] f3, input logic alt, input logic [31:0] a, input logic [31:0] b);
`ifdef RV32I_ALU_ALTOPS
        case (f3)
            3'b000: return alt_alu(alt ? 4'd1 : 4'd0, a, b);
            3'b001: return alt_alu(4'd2, a, b);
            3'b010: return alt_alu(4'd3, a, b);
            3'b011: return alt_alu(4'd4, a, b);
            3'b100: return alt_alu(4'd5, a, b);
            3'b101: return alt_alu(alt ? 4'd7 : 4'd6, a, b);
            3'b110: return alt_alu(4'd8, a, b);
            default: return alt_alu(4'd9, a, b);
        endcase
`endif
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
                                            input logic [31:0] acc);
        case (x[6:0])
            7'b0001011: return x[12] ? acc : acc ^ a;
            7'b0110111: return imm_u(x);
`ifdef RV32I_ALU_ALTOPS
            7'b0010111: return alt_alu(4'd0, pc, imm_u(x));
`else
            7'b0010111: return pc + imm_u(x);
`endif
            7'b1101111, 7'b1100111: return pc + 32'd4;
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
    function automatic logic is_ser(input logic [31:0] x);
        return is_csr(x) || x == 32'h30200073 || x[6:0] == 7'b0001011;
    endfunction

    // the address map (rv32i_core's defaults)
    function automatic logic io_a(input logic [31:0] a); return a[31:28] == 4'h1; endfunction
    function automatic logic tm_a(input logic [31:0] a); return a[31:16] == 16'h1F00; endfunction
    // IO with side effects on a read: the IO window but not the memory-like part (the timer is
    // inside the IO window and never memory-like)
    function automatic logic se_a(input logic [31:0] a);
        return io_a(a) && !(a[31:24] >= IOMEM_LO[31:24] && a[31:24] < IOMEM_HI[31:24] && !tm_a(a));
    endfunction

    // byte lanes (the RAM's job, outside rv32i_ooo; modelled so the watched word can be any size
    // of access)
    function automatic logic [31:0] lext(input logic [31:0] w, input logic [1:0] o, input logic [2:0] f3);
        logic [31:0] s;
        s = w >> {o, 3'b000};
        case (f3)
            3'b000:  return {{24{s[7]}}, s[7:0]};
            3'b001:  return {{16{s[15]}}, s[15:0]};
            3'b100:  return {24'd0, s[7:0]};
            3'b101:  return {16'd0, s[15:0]};
            default: return w;
        endcase
    endfunction
    function automatic logic [31:0] smerge(input logic [31:0] w, input logic [1:0] o, input logic [2:0] f3,
                                           input logic [31:0] d);
        logic [31:0] m, v;
        case (f3[1:0])
            2'b00:   begin m = 32'hff   << {o, 3'b000};   v = {4{d[7:0]}};  end
            2'b01:   begin m = 32'hffff << {o[1], 4'b0000}; v = {2{d[15:0]}}; end
            default: begin m = 32'hffff_ffff;              v = d;            end
        endcase
        return (w & ~m) | (v & m);
    endfunction

    // ---- free constants (flops with no reset that reload themselves: read_slang drops anyconst)
    logic [31:0] wa_c, mem0, ia_c, iw_c;
    logic [4:0]  wr_c;
    always @(posedge clk) begin
        wa_c <= wa_c; mem0 <= mem0; ia_c <= ia_c; iw_c <= iw_c; wr_c <= wr_c;
    end
    always @(*) assume(!io_a(wa_c));

    // ---- the data bus -------------------------------------------------------------------------
    // An access is in M while dmem_re/we is up; it moves to W in a cycle without a stall (its
    // read data comes in W and stays until the next access moves: rv32i_dbus keeps it)
    logic        xfer, w_io;
    logic [31:0] bus_mem, rdata_q;
    assign xfer = rst_n && !stall && (dmem_re || dmem_we);
    initial w_io = 1'b0;
    always @(posedge clk) begin
        if (!stall) w_io <= (dmem_re || dmem_we) && io_a(dmem_addr);
        if (xfer && dmem_re) rdata_q <= dmem_addr[31:2] == wa_c[31:2] ? lext(bus_mem, dmem_addr[1:0], funct3) : ld_in;
    end
    assign dmem_rdata = rdata_q;
    always @(posedge clk)
        if (!rst_n)                                             bus_mem <= mem0;
        else if (xfer && dmem_we && dmem_addr[31:2] == wa_c[31:2]) bus_mem <= smerge(bus_mem, dmem_addr[1:0], funct3, dmem_wdata);
    // the bus holds only for IO (RAM answers in a cycle)
    always @(*) if (stall_in) assume(((dmem_re || dmem_we) && io_a(dmem_addr)) || w_io);

    // ---- assumptions on the program --------------------------------------------------------------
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
    function automatic logic small_regs(input logic [31:0] x);
        return (!uses_rs1(x) || 32'(x[19:15]) < REGS) && (!uses_rs2(x) || 32'(x[24:20]) < REGS) &&
               (!writes_rd(x) || 32'(x[11:7]) < REGS) &&
               !(NO_MDU && x[6:0] == 7'b0110011 && x[25]);
    endfunction
    always @(*) if (!TRAPS) begin
        assume(legal(imem_rdata));
        assume(legal(imem_rdata2));
    end
    always @(*) begin
        assume(small_regs(imem_rdata));
        assume(small_regs(imem_rdata2));
    end
    // imem: the watched address holds the watched word (the word comes a cycle after its address)
    logic [31:0] ia1_q, ia2_q;
    always @(posedge clk) begin ia1_q <= imem_addr; ia2_q <= imem_addr2; end
    always @(*) if (CHK_IMEM) begin
        if (ia1_q[31:2] == ia_c[31:2]) assume(imem_rdata  == iw_c);
        if (ia2_q[31:2] == ia_c[31:2]) assume(imem_rdata2 == iw_c);
    end

    // ---- architectural registers, as the arf holds them -------------------------------------------
    logic [31:0] arfv [32];
    always @(*) begin
        arfv[0] = 32'd0;
        for (int i = 1; i < 32; i++) arfv[i] = dut.arf[i];
    end
    // the arf holds what commit wrote: one watched register, any one
    logic [31:0] shadow;
    always @(posedge clk)
        if (!rst_n)                                                    shadow <= 32'd0;
        else if (dut.aw_e[1] && dut.aw_rd[1] == wr_c && wr_c != 5'd0) shadow <= dut.aw_d[1];
        else if (dut.aw_e[0] && dut.aw_rd[0] == wr_c && wr_c != 5'd0) shadow <= dut.aw_d[0];
    always @(*) if (rst_n) arf_reg: assert(arfv[wr_c] == shadow);

    // ---- the two commit events of a cycle: e0 (commit or trap on the head), e1 (second commit)
    logic        cv [2], tv;
    logic [31:0] x [2], pc [2], ra [2], rb [2], rdv [2];
    logic        rwe [2];
    logic [4:0]  rdn [2];
    assign cv[0] = rst_n && dut.c0;
    assign cv[1] = rst_n && dut.c1;
    assign tv    = rst_n && dut.trap;
    assign x[0]  = dut.rob_ins[dut.h0];
    assign x[1]  = dut.rob_ins[dut.h1];
    assign pc[0] = dut.rob_pc[dut.h0];
    assign pc[1] = dut.rob_pc[dut.h1];
    for (genvar k = 0; k < 2; k++) begin : g_ev
        assign rwe[k] = dut.aw_e[k] && dut.aw_rd[k] != 5'd0;
        assign rdn[k] = dut.aw_rd[k];
        assign rdv[k] = dut.aw_d[k];
    end
    // operands: the arf; the second also sees the first's write
    assign ra[0] = arfv[x[0][19:15]];
    assign rb[0] = arfv[x[0][24:20]];
    assign ra[1] = (rwe[0] && rdn[0] == x[1][19:15]) ? rdv[0] : arfv[x[1][19:15]];
    assign rb[1] = (rwe[0] && rdn[0] == x[1][24:20]) ? rdv[0] : arfv[x[1][24:20]];

    // without traps the head is never misaligned by the spec's values (wrong-path ones may be)
    always @(*) if (!TRAPS && rst_n && dut.cnt != 0 && !dut.fl_q)
        assume(spec_mis(x[0], pc[0], ra[0], rb[0]) == 6'd0);

    // ---- NN accumulators as the spec has them (Xjfnn instructions are serial: e0 only) ------------
    logic [3:0][31:0] sh_acc;
    always @(posedge clk)
        if (!rst_n) sh_acc <= '0;
        else if (cv[0] && x[0][6:0] == 7'b0001011)
            case (x[0][13:12])
                2'b00:   sh_acc[x[0][26:25]] <= sh_acc[x[0][26:25]] + (ra[0] ^ rb[0]);
                2'b01:   sh_acc[x[0][26:25]] <= ra[0];
                default: sh_acc[x[0][26:25]] <= rb[0];
            endcase

    // ---- the watched word in program order, the IO read in flight --------------------------------
    logic [31:0] spec_mem, sm [3];      // sm[k]: before event k (sm[2]: after both)
    logic [31:0] ea [2];                // load/store address by the spec
    assign ea[0] = ra[0] + (is_st(x[0]) ? imm_s(x[0]) : imm_i(x[0]));
    assign ea[1] = ra[1] + (is_st(x[1]) ? imm_s(x[1]) : imm_i(x[1]));
    assign sm[0] = spec_mem;
    assign sm[1] = (cv[0] && is_st(x[0]) && ea[0][31:2] == wa_c[31:2]) ? smerge(sm[0], ea[0][1:0], x[0][14:12], rb[0]) : sm[0];
    assign sm[2] = (cv[1] && is_st(x[1]) && ea[1][31:2] == wa_c[31:2]) ? smerge(sm[1], ea[1][1:0], x[1][14:12], rb[1]) : sm[1];
    always @(posedge clk) if (!rst_n) spec_mem <= mem0; else spec_mem <= sm[2];

    // an IO read with side effects that went out on the bus: how many (0 or 1), where, what it read
    logic [1:0]  io_n;
    logic [31:0] io_addr, io_val;
    logic [2:0]  io_f3;
    logic        io_rd, io_c0, io_c1;
    assign io_rd = xfer && dmem_re && se_a(dmem_addr);
    assign io_c0 = cv[0] && is_ld(x[0]) && se_a(ea[0]);
    assign io_c1 = cv[1] && is_ld(x[1]) && se_a(ea[1]);
    always @(posedge clk) begin
        if (!rst_n) io_n <= 2'd0;
        else io_n <= io_n - 2'(io_c0) - 2'(io_c1) + 2'(io_rd);
        if (io_rd) begin
            io_addr <= dmem_addr;
            io_f3   <= funct3;
            io_val  <= ld_in;
        end
    end

    // ---- insn ------------------------------------------------------------------------------------
    for (genvar k = 0; k < 2; k++) begin : g_insn
        logic [31:0] exp;
        assign exp = spec_rd(x[k], pc[k], ra[k], rb[k], sh_acc[x[k][26:25]]);
        always @(*) if (CHK_INSN && cv[k]) begin
            if (writes_rd(x[k]) && x[k][11:7] != 5'd0) begin
                insn_rd_we: assert(rwe[k] && rdn[k] == x[k][11:7]);
                if (is_ld(x[k])) begin
                    if (ea[k][31:2] == wa_c[31:2]) insn_ld_mem: assert(rdv[k] == lext(sm[k], ea[k][1:0], x[k][14:12]));
                    if (se_a(ea[k]))               insn_ld_io:  assert(rdv[k] == io_val);
                end else if (!is_csr(x[k])) begin
                    insn_rd: assert(rdv[k] == exp);
                end
            end else begin
                insn_no_rd: assert(!rwe[k]);
            end
        end
    end

    // ---- imem --------------------------------------------------------------------------------------
    always @(*) if (CHK_IMEM) begin
        if ((cv[0] || tv) && pc[0][31:2] == ia_c[31:2]) imem_e0: assert(x[0] == iw_c);
        if (cv[1] && pc[1][31:2] == ia_c[31:2])          imem_e1: assert(x[1] == iw_c);
    end

    // ---- st: committed stores, in order, are the bus's stores ------------------------------------
    localparam int FD = LQ_N + 3;
    logic [31:0] sf_a [FD], sf_d [FD];
    logic [2:0]  sf_f [FD];
    logic [$clog2(FD+1)-1:0] sf_n;
    logic        bus_st, push0, push1;
    assign bus_st = xfer && dmem_we;
    assign push0  = cv[0] && is_st(x[0]);
    assign push1  = cv[1] && is_st(x[1]);
    always @(posedge clk) begin
        automatic logic [31:0] a [FD], d [FD];
        automatic logic [2:0]  f [FD];
        automatic int n;
        for (int i = 0; i < FD; i++) begin a[i] = sf_a[i]; d[i] = sf_d[i]; f[i] = sf_f[i]; end
        n = int'(sf_n);
        if (bus_st && n != 0) begin
            for (int i = 0; i < FD - 1; i++) begin a[i] = a[i+1]; d[i] = d[i+1]; f[i] = f[i+1]; end
            n = n - 1;
        end
        if (push0 && n < FD) begin a[n] = ea[0]; d[n] = rb[0]; f[n] = x[0][14:12]; n = n + 1; end
        if (push1 && n < FD) begin a[n] = ea[1]; d[n] = rb[1]; f[n] = x[1][14:12]; n = n + 1; end
        for (int i = 0; i < FD; i++) begin sf_a[i] <= a[i]; sf_d[i] <= d[i]; sf_f[i] <= f[i]; end
        sf_n <= rst_n ? $bits(sf_n)'(n) : '0;
    end
    logic [3:0] st_wait;
    always @(posedge clk) st_wait <= (!rst_n || sf_n == 0 || bus_st) ? 4'd0 :
                                     stall ? st_wait : (st_wait == 4'hf ? st_wait : st_wait + 4'd1);
    always @(*) if (CHK_ST && rst_n) begin
        if (bus_st) begin
            st_committed: assert(sf_n != 0);
            st_match:     assert(dmem_addr == sf_a[0] && dmem_wdata == sf_d[0] && funct3 == sf_f[0]);
        end
        st_room: assert(!(push0 || push1) || int'(sf_n) + int'(push0) + int'(push1) <= FD);
        st_live: assert(st_wait < 4'(SLIVE));
        if (cv[0] && is_ser(x[0])) st_ser: assert(sf_n == 0);
    end

    // ---- io: a read with side effects only for the instruction that commits next -----------------
    always @(*) if (CHK_IO && rst_n) begin
        io_once: assert(io_n <= 2'd1);
        if (io_rd) begin
            io_head:   assert(io_n == 2'd0);
            io_stores: assert(sf_n == 0);
        end
        if (io_n != 0) begin
            // the next instruction to commit is that load, from that address (and it commits:
            // no trap, no interrupt)
            if (cv[0]) io_next: assert(io_c0 && ea[0] == io_addr && x[0][14:12] == io_f3);
            io_no_trap: assert(!tv);
        end
        // a committing IO load read the bus first, exactly once
        if (io_c0) io_read0: assert(io_n == 2'd1);
        io_not_c1: assert(!io_c1);
    end

    // ---- live --------------------------------------------------------------------------------------
    logic [5:0] idle;
    always @(posedge clk) idle <= (!rst_n || cv[0] || tv) ? 6'd0 : stall ? idle :
                                  (idle == 6'h3f ? idle : idle + 6'd1);
    always @(*) if (CHK_LIVE && rst_n) live: assert(idle < 6'(LIVE));

    // ---- trap: the trap architecture against a CSR shadow -----------------------------------------
    typedef struct packed {
        logic        mie, mpie;
        logic [2:0]  en;            // {MEIE, MTIE, MSIE}
        logic [31:0] mtvec, mepc, mscratch;
    } csh_t;
    function automatic logic [32:0] csr_old(input csh_t s, input logic [31:0] xi, input logic [2:0] m);
        case (xi[31:20])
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
                                      input logic [31:0] xi, input logic [31:0] p,
                                      input logic [31:0] a, input logic [2:0] m);
        csh_t r = s;
        logic [31:0] old, src, nv;
        old = csr_old(s, xi, m)[31:0];
        src = xi[14] ? {27'd0, xi[19:15]} : a;
        case (xi[13:12])
            2'b01:   nv = src;
            2'b10:   nv = old | src;
            default: nv = old & ~src;
        endcase
        if (trp) begin
            r.mepc = p; r.mpie = s.mie; r.mie = 1'b0;
        end else if (ret) begin
            if (xi == 32'h30200073) begin r.mie = s.mpie; r.mpie = 1'b1; end
            if (is_csr(xi) && csr_writes(xi)) case (xi[31:20])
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

    // only e0 changes the shadow (a pair never has a serial instruction or a trap in it)
    csh_t sh;
    always @(posedge clk)
        if (!rst_n) sh <= '0;
        else        sh <= csr_step(sh, cv[0], tv, x[0], pc[0], ra[0], mip);

    logic [31:0] trap_to;
    logic [2:0]  due;
    logic [3:0]  exp_irq, cause_now;
    logic        irq_now;
    assign due      = sh.mie ? (sh.en & mip) : 3'd0;
    assign exp_irq  = due[2] ? 4'd11 : due[0] ? 4'd3 : 4'd7;
    assign irq_now  = dut.irq_take;
    assign cause_now = dut.irq_take ? dut.irq_code : dut.rob_cause[dut.h0];
    assign trap_to  = {sh.mtvec[31:2], 2'b00} + ((irq_now && sh.mtvec[0]) ? {26'd0, cause_now, 2'b00} : 32'd0);

    // the CSRs a trap writes are seen the cycle after it
    logic        tq, tq_irq;
    logic [3:0]  tq_cause;
    logic [31:0] tq_pc, tq_tval;
    initial tq = 1'b0;
    for (genvar k = 0; k < 2; k++) begin : g_trap
        logic [5:0]  mis;
        logic [32:0] old;
        logic        lg, ecall, ebreak;
        assign mis    = spec_mis(x[k], pc[k], ra[k], rb[k]);
        assign old    = csr_old(sh, x[k], mip);
        assign lg     = legal(x[k]) || legal_sys(x[k]);
        assign ecall  = x[k] == 32'h00000073;
        assign ebreak = x[k] == 32'h00100073;
        always @(*) if (CHK_TRAP && cv[k]) begin
            trap_no_illegal: assert(lg && !ecall && !ebreak);
            no_misaligned:   assert(mis == 6'd0);
            // nothing commits while an interrupt is due, except an IO load already on the bus
            irq_not_missed:  assert(due == 3'd0 || (k == 0 && io_c0 && io_n == 2'd1));
            if (is_csr(x[k]) && old[32] && x[k][11:7] != 5'd0) csr_read: assert(rwe[k] && rdv[k] == old[31:0]);
        end
        if (k == 0) begin : g_e0
            always @(posedge clk) begin
                tq       <= CHK_TRAP && tv;
                tq_irq   <= irq_now;
                tq_cause <= irq_now ? exp_irq : !lg ? 4'd2 : ebreak ? 4'd3 : ecall ? 4'd11 : mis[3:0];
                tq_pc    <= pc[0];
                tq_tval  <= irq_now ? 32'd0 : !lg ? (x[0][1:0] == 2'b11 ? x[0] : {16'd0, x[0][15:0]})
                                             : ebreak ? pc[0] : ecall ? 32'd0 : spec_mis_tval(x[0], pc[0], ra[0], rb[0]);
            end
            always @(*) if (CHK_TRAP && tv) begin
                if (irq_now) begin
                    irq_enabled: assert(due != 3'd0 && dut.irq_code == exp_irq);
                end else begin
                    exc_due:    assert(!lg || ecall || ebreak || mis[5]);
                    exc_no_irq: assert(due == 3'd0);
                end
            end
        end
    end
    always @(*) if (CHK_TRAP && tq) begin
        trap_mepc:  assert(dut.u_csr.mepc == tq_pc[31:2]);
        trap_cause: assert(dut.u_csr.mcause_irq == tq_irq && dut.u_csr.mcause_code == tq_cause);
        trap_tval:  assert(dut.u_csr.mtval == tq_tval);
    end

    // ---- pc: one unbroken path --------------------------------------------------------------------
    logic [31:0] exp_pc, nx [2];
    // where the path goes after event 0: a trap to its vector (checked with the trap group), an
    // mret to mepc, anything else by the spec
    assign nx[0] = tv ? trap_to : x[0] == 32'h30200073 ? sh.mepc
                                : spec_next(x[0], pc[0], ra[0], rb[0]);
    assign nx[1] = spec_next(x[1], pc[1], ra[1], rb[1]);
    always @(posedge clk)
        if (!rst_n)      exp_pc <= 32'd0;
        else if (cv[1])  exp_pc <= nx[1];
        else if (cv[0] || tv) exp_pc <= nx[0];
    always @(*) if (CHK_PC) begin
        if (cv[0] || tv) pc_e0: assert(pc[0] == exp_pc);
        if (cv[1])       pc_e1: assert(pc[1] == nx[0]);
        if (rst_n)       pc_one: assert(!(dut.c0 && dut.trap));
    end

    // ---- inv: the RTL's CDB check -------------------------------------------------------------------
    localparam int RB = $clog2(ROB_N);
    localparam int LB = $clog2(LQ_N);
    localparam int CB = NCK > 1 ? $clog2(NCK) : 1;
    function automatic logic [RB-1:0] posn(input logic [RB-1:0] t); return t - dut.head; endfunction
    function automatic logic killed(input logic [RB-1:0] t);
        return dut.fl_q || (dut.mp_q && posn(t) > posn(dut.mp_tag));
    endfunction
    // committed stores not yet on the bus are exactly the committed stores still in the
    // load/store queue plus a store in M (nothing leaves the queue unless M takes it)
    // (counted from the reorder buffer's own store flag: this group is about rv32i_ooo's
    // bookkeeping; the st group checks the stores against the spec)
    logic [3:0] st_out;
    always @(posedge clk)
        if (!rst_n) st_out <= 4'd0;
        else        st_out <= st_out + 4'(cv[0] && dut.rob_st[dut.h0]) + 4'(cv[1] && dut.rob_st[dut.h1]) - 4'(xfer && dmem_we);
    logic [3:0] st_q;
    always @(*) begin
        st_q = 4'(dut.m_v && !dut.m_ld);
        for (int i = 0; i < LQ_N; i++) st_q = st_q + 4'(dut.lq[i].v && dut.lq[i].st && dut.lq[i].cm);
    end
    always @(*) if (CHK_INV && rst_n) st_kept: assert(st_out == st_q);
    // io_pend (an IO load with side effects went out, so an interrupt must wait for it) is set
    // only once the head's load really went: its queue entry, if still there, has issued
    logic [LB-1:0] hq;
    assign hq = dut.rob_lq[dut.h0];
    always @(*) if (CHK_INV && rst_n && dut.io_pend)
        io_pend_sent: assert(dut.cnt != 0 && !(dut.lq[hq].v && dut.lq[hq].tag == dut.h0 && !dut.lq[hq].iss));
    always @(*) if (CHK_IND && rst_n && dut.io_pend)
        ind_io_pend: assert(dut.rob_mem[dut.h0] && !dut.rob_st[dut.h0] && !dut.rob_ser[dut.h0] && !dut.rob_exc[dut.h0]);

    // ---- ind: invariants of rv32i_ooo's bookkeeping, so that inv holds at any depth ------------
    // (k-induction assumes the asserts for k steps and must show them in the next one: these
    // say what every reachable state looks like, in terms of the reorder buffer)
    function automatic logic inf(input logic [RB-1:0] t);   // in flight
        return {1'b0, posn(t)} < dut.cnt;
    endfunction
    function automatic logic live_t(input logic [RB-1:0] t);   // in flight and not finished
        return inf(t) && !dut.rob_done[t];
    endfunction
    // every place an unfinished instruction can be, as (valid, tag)
    localparam int NP = IQ_N + LQ_N + 9;
    logic          pv [NP];
    logic [RB-1:0] pt [NP];
    always @(*) begin
        for (int i = 0; i < IQ_N; i++) begin pv[i] = dut.iq[i].v; pt[i] = dut.iq[i].tag; end
        for (int i = 0; i < LQ_N; i++) begin
            pv[IQ_N+i] = dut.lq[i].v && !dut.lq[i].cm && !(dut.lq[i].st ? dut.lq[i].av : dut.lq[i].iss);
            pt[IQ_N+i] = dut.lq[i].tag;
        end
        pv[IQ_N+LQ_N+0] = dut.ir[0].v;                       pt[IQ_N+LQ_N+0] = dut.ir[0].tag;
        pv[IQ_N+LQ_N+1] = dut.ir[1].v;                       pt[IQ_N+LQ_N+1] = dut.ir[1].tag;
        pv[IQ_N+LQ_N+2] = dut.ir[2].v;                       pt[IQ_N+LQ_N+2] = dut.ir[2].tag;
        pv[IQ_N+LQ_N+3] = dut.md1_v;                         pt[IQ_N+LQ_N+3] = dut.md1_tag;
        pv[IQ_N+LQ_N+4] = dut.m_v && dut.m_ld && !dut.m_k;   pt[IQ_N+LQ_N+4] = dut.m_tag;
        pv[IQ_N+LQ_N+5] = dut.w_v && dut.w_ld && !dut.w_k;   pt[IQ_N+LQ_N+5] = dut.w_tag;
        pv[IQ_N+LQ_N+6] = dut.io1_v;                         pt[IQ_N+LQ_N+6] = dut.io1_tag;
        pv[IQ_N+LQ_N+7] = dut.ar_q;                          pt[IQ_N+LQ_N+7] = dut.ar_tag;
        pv[IQ_N+LQ_N+8] = 1'b0;                              pt[IQ_N+LQ_N+8] = '0;
    end
    always @(*) if (CHK_IND && rst_n)
        ind_cnt: assert(dut.cnt <= (RB+1)'(ROB_N) && RB'(dut.tail - dut.head) == dut.cnt[RB-1:0]);
    for (genvar i = 0; i < NP; i++) begin : g_ind
        always @(*) if (CHK_IND && rst_n && pv[i]) ind_live: assert(live_t(pt[i]) && !dut.rob_ser[pt[i]]);
        for (genvar j = i + 1; j < NP; j++) begin : g_one
            always @(*) if (CHK_IND && rst_n && pv[i] && pv[j]) ind_one: assert(pt[i] != pt[j]);
        end
    end
    // the load/store queue: a ring from lh, lc long, in program order; committed entries are a
    // run from the head; the others belong to in-flight instructions that point back at them
    function automatic logic [LB:0] lage(input int i); return (LB+1)'(LB'(LB'(i) - dut.lh)); endfunction
    always @(*) if (CHK_IND && rst_n)
        ind_lq_cnt: assert(dut.lc <= (LB+1)'(LQ_N) && (LB+2)'(dut.ltw - dut.lhw) == (LB+2)'(dut.lc));
    for (genvar i = 0; i < LQ_N; i++) begin : g_lq
        logic dbg_v, dbg_st, dbg_cm, dbg_iss, dbg_av; logic [RB-1:0] dbg_tag;
        assign {dbg_v, dbg_st, dbg_cm, dbg_iss, dbg_av, dbg_tag} = {dut.lq[i].v, dut.lq[i].st, dut.lq[i].cm, dut.lq[i].iss, dut.lq[i].av, dut.lq[i].tag};
        always @(*) if (CHK_IND && rst_n) begin
            ind_lq_v: assert(dut.lq[i].v == (lage(i) < dut.lc));
            // a load commits only once it has gone to memory
            if (dut.lq[i].v && dut.lq[i].cm && !dut.lq[i].st) ind_lq_ldcm: assert(dut.lq[i].iss);
            if (dut.lq[i].v && (dut.lq[i].cm || dut.lq[i].iss)) ind_lq_av: assert(dut.lq[i].av);
            // a store with its address is finished, or will be next cycle (ar_q)
            if (dut.lq[i].v && dut.lq[i].st && !dut.lq[i].cm)
                ind_lq_stdone: assert(dut.lq[i].av == (dut.rob_done[dut.lq[i].tag] || (dut.ar_q && dut.ar_tag == dut.lq[i].tag)));
            if (dut.lq[i].v && !dut.lq[i].cm)
                ind_lq_rob: assert(inf(dut.lq[i].tag) && dut.rob_mem[dut.lq[i].tag] &&
                                   dut.rob_lq[dut.lq[i].tag] == LB'(i) && dut.rob_st[dut.lq[i].tag] == dut.lq[i].st);
        end
        for (genvar j = 0; j < LQ_N; j++) begin : g_lq2
            if (i != j) begin : g_ne
                always @(*) if (CHK_IND && rst_n && dut.lq[i].v && dut.lq[j].v && lage(j) < lage(i)) begin
                    ind_lq_cm:  assert(!dut.lq[i].cm || dut.lq[j].cm);
                    if (!dut.lq[j].cm && !dut.lq[i].cm) ind_lq_age: assert(posn(dut.lq[j].tag) < posn(dut.lq[i].tag));
                end
            end
        end
    end
    // the memory stages: IO and RAM never share them, the bus model agrees with them, and a
    // remembered kill (m_k / w_k) is only ever on a held IO load
    always @(*) if (CHK_IND && rst_n) begin
        ind_ovl:  assert(!(dut.m_v && dut.w_v && dut.m_io != dut.w_io));
        if (dut.m_v) ind_mio: assert(dut.m_io == io_a(dut.m_addr));
        if (dut.w_v) ind_wio: assert(dut.w_io == w_io);
        // a RAM access in M never has an IO access waiting in W behind it (the bus can't hold it)
        if (dut.m_v && !dut.m_io) ind_mram: assert(!w_io);
        if (dut.m_k) ind_mk:  assert(dut.m_v && dut.m_ld && dut.m_io);
        if (dut.w_k) ind_wk:  assert(dut.w_v && dut.w_ld && dut.w_io);
    end
    for (genvar i = 0; i < LQ_N; i++) begin : g_lqa
        always @(*) if (CHK_IND && rst_n && dut.lq[i].v && dut.lq[i].av)
            ind_lq_io: assert(dut.lq[i].io == io_a(dut.lq[i].addr) && dut.lq[i].tm == tm_a(dut.lq[i].addr) &&
                              dut.lq[i].sp == (io_a(dut.lq[i].addr) && !se_a(dut.lq[i].addr)));
    end
    // branch checkpoints: one per unresolved branch in flight, owned by it; its load/store queue
    // tail splits the queue into older and younger than the branch
    logic ck_in_iq [NCK];
    always @(*) for (int c = 0; c < NCK; c++) begin
        ck_in_iq[c] = 1'b0;
        for (int i = 0; i < IQ_N; i++)
            if (dut.iq[i].v && dut.iq[i].br && dut.iq[i].tag == dut.ck_own[c] && dut.iq[i].ck == CB'(c)) ck_in_iq[c] = 1'b1;
    end
    for (genvar c = 0; c < NCK; c++) begin : g_ck
        logic signed [LB+1:0] d;
        assign d = $signed(dut.ck_lt[c] - dut.lhw);
        always @(*) if (CHK_IND && rst_n && dut.ck_v[c]) begin
            ind_ck_own:  assert(inf(dut.ck_own[c]) && !dut.rob_mem[dut.ck_own[c]] && !dut.rob_ser[dut.ck_own[c]]);
            // its branch waits in the issue queue or is in ALU0, or resolved last cycle
            ind_ck_where: assert(ck_in_iq[c] || (dut.ir[0].v && dut.ir[0].br && dut.ir[0].tag == dut.ck_own[c] && dut.ir[0].ck == CB'(c)) ||
                                 (dut.bu_free && dut.bu_ck == CB'(c)) || (dut.mp_q && dut.mp_ck == CB'(c)));
            // (behind the head by at most the number of younger instructions in flight)
            // never behind the head (rv32i_ooo moves it along as younger loads leave), never
            // past the tail
            ind_ck_lt:   assert(d >= 0 && d <= $signed((LB+2)'(dut.lc)));
        end
        for (genvar i = 0; i < LQ_N; i++) begin : g_ckq
            always @(*) if (CHK_IND && rst_n && dut.ck_v[c] && dut.lq[i].v)
                ind_ck_split: assert(($signed({1'b0, lage(i)}) < d) == (dut.lq[i].cm || posn(dut.lq[i].tag) < posn(dut.ck_own[c])));
        end
        for (genvar c2 = c + 1; c2 < NCK; c2++) begin : g_ck2
            always @(*) if (CHK_IND && rst_n && dut.ck_v[c] && dut.ck_v[c2])
                ind_ck_two: assert(dut.ck_own[c] != dut.ck_own[c2]);
        end
    end
    always @(*) if (CHK_IND && rst_n) begin
        if (dut.mp_q)    ind_mp:   assert(32'(dut.mp_ck) < NCK && dut.ck_v[dut.mp_ck] && dut.ck_own[dut.mp_ck] == dut.mp_tag && inf(dut.mp_tag));
        if (dut.bu_free) ind_bu:   assert(32'(dut.bu_ck) < NCK && dut.ck_v[dut.bu_ck] && !dut.mp_q);
        if (dut.ir[0].v && dut.ir[0].br) ind_ir_ck: assert(32'(dut.ir[0].ck) < NCK && dut.ck_v[dut.ir[0].ck] && dut.ck_own[dut.ir[0].ck] == dut.ir[0].tag);
    end
    for (genvar i = 0; i < IQ_N; i++) begin : g_iqck
        logic dbg_v, dbg_br; logic [CB-1:0] dbg_ck; logic [RB-1:0] dbg_tag;
        assign dbg_v = dut.iq[i].v; assign dbg_br = dut.iq[i].br; assign dbg_ck = dut.iq[i].ck; assign dbg_tag = dut.iq[i].tag;
        always @(*) if (CHK_IND && rst_n && dut.iq[i].v) ind_iq_cls: assert(!(dut.iq[i].br && dut.iq[i].mdu));
        always @(*) if (CHK_IND && rst_n && dut.iq[i].v && dut.iq[i].br)
            ind_iq_ck: assert(32'(dut.iq[i].ck) < NCK && dut.ck_v[dut.iq[i].ck] && dut.ck_own[dut.iq[i].ck] == dut.iq[i].tag);
    end
    // the rename register holds what decode made: an exception is finished at dispatch
    for (genvar k = 0; k < 2; k++) begin : g_rq
        always @(*) if (CHK_IND && rst_n && dut.r_q[k].v && dut.r_q[k].exc) ind_rq_exc: assert(dut.r_q[k].cls == 3'd6 && !dut.r_q[k].wr);
    end
    for (genvar e = 0; e < ROB_N; e++) begin : g_rob
        // an exception is recorded only with the finish (or at dispatch, finished at once)
        always @(*) if (CHK_IND && rst_n && inf(RB'(e)) && !dut.rob_done[e]) ind_rob_exc: assert(!dut.rob_exc[e]);
        always @(*) if (CHK_IND && rst_n && inf(RB'(e)) && dut.rob_st[e])
            ind_rob_st: assert(dut.lq[dut.rob_lq[e]].v && dut.lq[dut.rob_lq[e]].tag == RB'(e) &&
                               dut.lq[dut.rob_lq[e]].st && !dut.lq[dut.rob_lq[e]].cm && dut.rob_mem[e]);
    end
    for (genvar k = 0; k < 4; k++) begin : g_inv
        always @(*) if (CHK_INV && rst_n && dut.cdb_v[k] && !killed(dut.cdb_tag[k]))
            cdb_in_flight: assert({1'b0, posn(dut.cdb_tag[k])} < dut.cnt && !dut.rob_done[dut.cdb_tag[k]]);
    end

    // ---- cover --------------------------------------------------------------------------------------
    logic stall_q = 1'b0, mp_seen = 1'b0;
    always @(posedge clk) begin
        stall_q <= stall;
        if (rst_n && dut.mp_q) mp_seen <= 1'b1;
    end
    always @(*) begin
        c_pair:       cover(cv[0] && cv[1]);
        c_pair_ld:    cover(cv[0] && cv[1] && is_ld(x[1]));
        c_mispredict: cover(rst_n && dut.mp_q);
        c_after_mp:   cover(cv[0] && mp_seen && is_ld(x[0]) && ea[0][31:2] == wa_c[31:2]);
        c_st_ld:      cover(cv[0] && is_ld(x[0]) && ea[0][31:2] == wa_c[31:2] && sm[0] != mem0);
        c_ld_early:   cover(xfer && dmem_re && dut.cnt > 2);
        c_mdu:        cover(cv[0] && x[0][6:0] == 7'b0110011 && x[0][25]);
        c_st2:        cover(push0 && push1);
        c_io_ld:      cover(io_c0);
        c_rob_full:   cover(rst_n && dut.cnt == ROB_N);
        if (NN_EXT)
            c_nn:        cover(cv[0] && x[0][6:0] == 7'b0001011 && x[0][14:12] == 3'b010);
        if (STALLS) begin
            c_stall_io:  cover(bus_st && stall_q && se_a(dmem_addr));
            c_sp_kill:   cover(rst_n && dut.m_k);
            c_sp_killw:  cover(rst_n && dut.w_k);
        end
        if (TRAPS) begin
            c_irq:       cover(tv && irq_now);
            c_irq_io:    cover(cv[0] && io_c0 && due != 3'd0);
            c_exc:       cover(tv && !irq_now);
            c_mret:      cover(cv[0] && x[0] == 32'h30200073);
            c_csr:       cover(cv[0] && is_csr(x[0]) && x[0][31:20] == 12'h305);
        end
    end
endmodule
