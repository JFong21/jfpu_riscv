// pipeline register payloads, one struct per stage boundary, plus the encodings the
// modules have to agree on. these were `defines once - global macros in an IP that other
// designs compile alongside their own code is asking for a collision

package rv32i_pkg;

    // alu_op. rv32i_control_unit picks it, rv32i_alu decodes it
    localparam logic [3:0] ALU_ADD  = 4'b0000;
    localparam logic [3:0] ALU_SUB  = 4'b0001;
    localparam logic [3:0] ALU_SLL  = 4'b0010;
    localparam logic [3:0] ALU_SLT  = 4'b0011;
    localparam logic [3:0] ALU_SLTU = 4'b0100;
    localparam logic [3:0] ALU_XOR  = 4'b0101;
    localparam logic [3:0] ALU_SRL  = 4'b0110;
    localparam logic [3:0] ALU_SRA  = 4'b0111;
    localparam logic [3:0] ALU_OR   = 4'b1000;
    localparam logic [3:0] ALU_AND  = 4'b1001;

    localparam logic [6:0] OP_RTYPE  = 7'b0110011;
    localparam logic [6:0] OP_ITYPE  = 7'b0010011;
    localparam logic [6:0] OP_LOAD   = 7'b0000011;
    localparam logic [6:0] OP_STORE  = 7'b0100011;
    localparam logic [6:0] OP_BRANCH = 7'b1100011;
    localparam logic [6:0] OP_JAL    = 7'b1101111;
    localparam logic [6:0] OP_JALR   = 7'b1100111;
    localparam logic [6:0] OP_LUI    = 7'b0110111;
    localparam logic [6:0] OP_AUIPC  = 7'b0010111;
    localparam logic [6:0] OP_FENCE  = 7'b0001111;
    localparam logic [6:0] OP_SYSTEM = 7'b1110011;
    localparam logic [6:0] OP_CUSTOM0 = 7'b0001011;  // Xjfnn (rv32i_nnu), with NN_EXT
    localparam logic [6:0] OP_AMO    = 7'b0101111;  // A extension: lr/sc/amo*.w, with A_EXT

    // F extension (F_EXT, docs/f_extension.md)
    localparam logic [6:0] OP_LOAD_FP  = 7'b0000111;   // flw
    localparam logic [6:0] OP_STORE_FP = 7'b0100111;   // fsw
    localparam logic [6:0] OP_FMADD    = 7'b1000011;
    localparam logic [6:0] OP_FMSUB    = 7'b1000111;
    localparam logic [6:0] OP_FNMSUB   = 7'b1001011;
    localparam logic [6:0] OP_FNMADD   = 7'b1001111;
    localparam logic [6:0] OP_FP       = 7'b1010011;

    // rv32i_fpu's operations, decoded by rv32i_control_unit
    localparam logic [4:0] FPU_ADD    = 5'd0;
    localparam logic [4:0] FPU_SUB    = 5'd1;
    localparam logic [4:0] FPU_MUL    = 5'd2;
    localparam logic [4:0] FPU_MADD   = 5'd3;
    localparam logic [4:0] FPU_MSUB   = 5'd4;
    localparam logic [4:0] FPU_NMSUB  = 5'd5;
    localparam logic [4:0] FPU_NMADD  = 5'd6;
    localparam logic [4:0] FPU_DIV    = 5'd7;
    localparam logic [4:0] FPU_SQRT   = 5'd8;
    localparam logic [4:0] FPU_SGNJ   = 5'd9;
    localparam logic [4:0] FPU_SGNJN  = 5'd10;
    localparam logic [4:0] FPU_SGNJX  = 5'd11;
    localparam logic [4:0] FPU_MIN    = 5'd12;
    localparam logic [4:0] FPU_MAX    = 5'd13;
    localparam logic [4:0] FPU_CVTWS  = 5'd14;   // fcvt.w.s
    localparam logic [4:0] FPU_CVTWUS = 5'd15;   // fcvt.wu.s
    localparam logic [4:0] FPU_CVTSW  = 5'd16;   // fcvt.s.w
    localparam logic [4:0] FPU_CVTSWU = 5'd17;   // fcvt.s.wu
    localparam logic [4:0] FPU_MVXW   = 5'd18;   // fmv.x.w
    localparam logic [4:0] FPU_MVWX   = 5'd19;   // fmv.w.x
    localparam logic [4:0] FPU_EQ     = 5'd20;
    localparam logic [4:0] FPU_LT     = 5'd21;
    localparam logic [4:0] FPU_LE     = 5'd22;
    localparam logic [4:0] FPU_CLASS  = 5'd23;

    // SYSTEM whole-word encodings, rv32i_control_unit
    localparam logic [31:0] INSN_ECALL  = 32'h0000_0073;
    localparam logic [31:0] INSN_EBREAK = 32'h0010_0073;
    localparam logic [31:0] INSN_MRET   = 32'h3020_0073;
    localparam logic [31:0] INSN_WFI    = 32'h1050_0073;   // legal, runs as a nop
    localparam logic [31:0] INSN_SRET   = 32'h1020_0073;   // MMU (S-mode) only
    // sfence.vma rs1, rs2: funct7 0001001, rd 0, funct3 0. MMU only
    localparam logic [31:0] SFENCE_MASK = 32'hFE00_7FFF;
    localparam logic [31:0] SFENCE_BITS = 32'h1200_0073;

    // privilege levels (MMU adds S and U; without it the core is always in M)
    localparam logic [1:0] PRV_U = 2'd0;
    localparam logic [1:0] PRV_S = 2'd1;
    localparam logic [1:0] PRV_M = 2'd3;

    // mcause exception codes this core raises (interrupt codes are the mip bit numbers)
    localparam logic [3:0] EXC_IMISALIGN = 4'd0;  // jump or taken branch to a target with bit 1 set
    localparam logic [3:0] EXC_ILLEGAL = 4'd2;
    localparam logic [3:0] EXC_EBREAK  = 4'd3;
    localparam logic [3:0] EXC_LMISALIGN = 4'd4;  // lh/lhu/lw at an address it doesn't divide
    localparam logic [3:0] EXC_SMISALIGN = 4'd6;  // sh/sw likewise
    localparam logic [3:0] EXC_ECALL   = 4'd11;   // ecall from M-mode (8 + the privilege level)
    // MMU (docs/mmu.md): access faults, page faults, ecall from U/S
    localparam logic [3:0] EXC_IACCESS = 4'd1;    // a translated fetch from outside the cached region
    localparam logic [3:0] EXC_LACCESS = 4'd5;    // load / lr: a page-table entry past 4 GB, lr to IO
    localparam logic [3:0] EXC_SACCESS = 4'd7;    // store / sc / amo: likewise, sc or amo to IO
    localparam logic [3:0] EXC_ECALL_U = 4'd8;
    localparam logic [3:0] EXC_ECALL_S = 4'd9;
    localparam logic [3:0] EXC_IPAGE   = 4'd12;
    localparam logic [3:0] EXC_LPAGE   = 4'd13;
    localparam logic [3:0] EXC_SPAGE   = 4'd15;
    localparam logic [3:0] IRQ_SSI     = 4'd1;
    localparam logic [3:0] IRQ_STI     = 4'd5;
    localparam logic [3:0] IRQ_SEI     = 4'd9;
    localparam logic [3:0] IRQ_MSI     = 4'd3;
    localparam logic [3:0] IRQ_MTI     = 4'd7;
    localparam logic [3:0] IRQ_MEI     = 4'd11;

    // the CSRs that exist. rv32i_control_unit flags anything else as an illegal instruction,
    // rv32i_csr reads them, and the two share this list so they can't disagree
    localparam logic [11:0] CSR_MSTATUS    = 12'h300;
    localparam logic [11:0] CSR_MISA       = 12'h301;
    localparam logic [11:0] CSR_MIE        = 12'h304;
    localparam logic [11:0] CSR_MTVEC      = 12'h305;
    localparam logic [11:0] CSR_MSTATUSH   = 12'h310;
    localparam logic [11:0] CSR_MSCRATCH   = 12'h340;
    localparam logic [11:0] CSR_MEPC       = 12'h341;
    localparam logic [11:0] CSR_MCAUSE     = 12'h342;
    localparam logic [11:0] CSR_MTVAL      = 12'h343;
    localparam logic [11:0] CSR_MIP        = 12'h344;
    localparam logic [11:0] CSR_MCYCLE     = 12'hB00;
    localparam logic [11:0] CSR_MINSTRET   = 12'hB02;
    localparam logic [11:0] CSR_MCYCLEH    = 12'hB80;
    localparam logic [11:0] CSR_MINSTRETH  = 12'hB82;
    localparam logic [11:0] CSR_CYCLE      = 12'hC00;
    localparam logic [11:0] CSR_TIME       = 12'hC01;
    localparam logic [11:0] CSR_INSTRET    = 12'hC02;
    localparam logic [11:0] CSR_CYCLEH     = 12'hC80;
    localparam logic [11:0] CSR_TIMEH      = 12'hC81;
    localparam logic [11:0] CSR_INSTRETH   = 12'hC82;
    localparam logic [11:0] CSR_MVENDORID  = 12'hF11;
    localparam logic [11:0] CSR_MARCHID    = 12'hF12;
    localparam logic [11:0] CSR_MIMPID     = 12'hF13;
    localparam logic [11:0] CSR_MHARTID    = 12'hF14;
    localparam logic [11:0] CSR_MCONFIGPTR = 12'hF15;

    // MMU (S and U modes, Sv32): supervisor CSRs, delegation, counter enables, and the PMP
    // CSRs, which exist and read zero (no PMP entries; the spec's way of having none)
    localparam logic [11:0] CSR_SSTATUS    = 12'h100;
    localparam logic [11:0] CSR_SIE        = 12'h104;
    localparam logic [11:0] CSR_STVEC      = 12'h105;
    localparam logic [11:0] CSR_SCOUNTEREN = 12'h106;
    localparam logic [11:0] CSR_SSCRATCH   = 12'h140;
    localparam logic [11:0] CSR_SEPC       = 12'h141;
    localparam logic [11:0] CSR_SCAUSE     = 12'h142;
    localparam logic [11:0] CSR_STVAL      = 12'h143;
    localparam logic [11:0] CSR_SIP        = 12'h144;
    localparam logic [11:0] CSR_SATP       = 12'h180;
    localparam logic [11:0] CSR_MEDELEG    = 12'h302;
    localparam logic [11:0] CSR_MIDELEG    = 12'h303;
    localparam logic [11:0] CSR_MCOUNTEREN = 12'h306;

    // ---- debug (docs/debug.md): the CSRs only the debugger reaches, through the debug module's
    // abstract commands. An instruction that names one is illegal, as the spec says for dcsr
    // and dpc outside Debug Mode (this core never runs code in Debug Mode)
    localparam int          NTRIG          = 2;        // mcontrol triggers
    localparam logic [11:0] CSR_TSELECT    = 12'h7A0;
    localparam logic [11:0] CSR_TDATA1     = 12'h7A1;
    localparam logic [11:0] CSR_TDATA2     = 12'h7A2;
    localparam logic [11:0] CSR_TINFO      = 12'h7A4;
    localparam logic [11:0] CSR_DCSR       = 12'h7B0;
    localparam logic [11:0] CSR_DPC        = 12'h7B1;
    // dcsr.cause
    localparam logic [2:0]  DBG_EBREAK     = 3'd1;
    localparam logic [2:0]  DBG_TRIGGER    = 3'd2;
    localparam logic [2:0]  DBG_HALTREQ    = 3'd3;
    localparam logic [2:0]  DBG_STEP       = 3'd4;

    function automatic logic csr_exists(input logic [11:0] a);
        case (a)
            CSR_MSTATUS, CSR_MISA, CSR_MIE, CSR_MTVEC, CSR_MSTATUSH, CSR_MSCRATCH, CSR_MEPC,
            CSR_MCAUSE, CSR_MTVAL, CSR_MIP, CSR_MCYCLE, CSR_MINSTRET, CSR_MCYCLEH, CSR_MINSTRETH,
            CSR_CYCLE, CSR_TIME, CSR_INSTRET, CSR_CYCLEH, CSR_TIMEH, CSR_INSTRETH,
            CSR_MVENDORID, CSR_MARCHID, CSR_MIMPID, CSR_MHARTID, CSR_MCONFIGPTR: return 1'b1;
            default: return 1'b0;
        endcase
    endfunction

    // the CSRs the F extension adds (user level, read-write)
    localparam logic [11:0] CSR_FFLAGS     = 12'h001;
    localparam logic [11:0] CSR_FRM        = 12'h002;
    localparam logic [11:0] CSR_FCSR       = 12'h003;
    function automatic logic csr_exists_f(input logic [11:0] a);
        return a == CSR_FFLAGS || a == CSR_FRM || a == CSR_FCSR;
    endfunction

    // V_EXT (Zve32x, docs/vector.md): the vector CSRs
    localparam logic [11:0] CSR_VSTART = 12'h008;
    localparam logic [11:0] CSR_VXSAT  = 12'h009;
    localparam logic [11:0] CSR_VXRM   = 12'h00A;
    localparam logic [11:0] CSR_VCSR   = 12'h00F;
    localparam logic [11:0] CSR_VL     = 12'hC20;
    localparam logic [11:0] CSR_VTYPE  = 12'hC21;
    localparam logic [11:0] CSR_VLENB  = 12'hC22;
    function automatic logic csr_exists_v(input logic [11:0] a);
        return a == CSR_VSTART || a == CSR_VXSAT || a == CSR_VXRM || a == CSR_VCSR ||
               a == CSR_VL || a == CSR_VTYPE || a == CSR_VLENB;
    endfunction
    localparam logic [6:0] OP_V = 7'b1010111;      // OP-V: vector arithmetic and vset*vl*

    // rv32i_vlane operations (rv32i_vec decodes into these)
    localparam logic [5:0] VL_ADD   = 6'd0;
    localparam logic [5:0] VL_SUB   = 6'd1;
    localparam logic [5:0] VL_RSUB  = 6'd2;
    localparam logic [5:0] VL_AND   = 6'd3;
    localparam logic [5:0] VL_OR    = 6'd4;
    localparam logic [5:0] VL_XOR   = 6'd5;
    localparam logic [5:0] VL_MIN   = 6'd6;
    localparam logic [5:0] VL_MAX   = 6'd7;
    localparam logic [5:0] VL_SLL   = 6'd8;
    localparam logic [5:0] VL_SR    = 6'd9;
    localparam logic [5:0] VL_NSR   = 6'd10;
    localparam logic [5:0] VL_MERGE = 6'd11;
    localparam logic [5:0] VL_MV    = 6'd12;
    localparam logic [5:0] VL_EXT   = 6'd13;
    localparam logic [5:0] VL_VID   = 6'd14;
    localparam logic [5:0] VL_ADC   = 6'd15;
    localparam logic [5:0] VL_SBC   = 6'd16;
    localparam logic [5:0] VL_MADC  = 6'd17;
    localparam logic [5:0] VL_MSBC  = 6'd18;
    localparam logic [5:0] VL_SEQ   = 6'd19;
    localparam logic [5:0] VL_SNE   = 6'd20;
    localparam logic [5:0] VL_SLT   = 6'd21;
    localparam logic [5:0] VL_SLE   = 6'd22;
    localparam logic [5:0] VL_SGT   = 6'd23;
    localparam logic [5:0] VL_SADD  = 6'd24;
    localparam logic [5:0] VL_SSUB  = 6'd25;
    localparam logic [5:0] VL_AADD  = 6'd26;
    localparam logic [5:0] VL_ASUB  = 6'd27;
    localparam logic [5:0] VL_SSR   = 6'd28;
    localparam logic [5:0] VL_NCLIP = 6'd29;
    localparam logic [5:0] VL_MUL   = 6'd30;
    localparam logic [5:0] VL_MULH  = 6'd31;
    localparam logic [5:0] VL_MACC  = 6'd32;
    localparam logic [5:0] VL_NMSAC = 6'd33;
    localparam logic [5:0] VL_MADD  = 6'd34;
    localparam logic [5:0] VL_NMSUB = 6'd35;
    localparam logic [5:0] VL_SMUL  = 6'd36;

    // F's decode bits ride beside ID/EX in a register of their own (rv32i_datapath idf_q), built
    // only with F_EXT, so the pipeline structs and the core without F stay exactly as they were.
    // Fpu: rv32i_fpu runs it (FpOp), and its result goes to the floating-point register rd
    // (FpWr) or, through RegWrite, to the integer one. FpLd: flw (a load whose data goes to the
    // floating-point registers at WB). FpSt: fsw (store data from f[rs2]). FpAny: any F
    // instruction or a CSR instruction on fflags/frm/fcsr: illegal while mstatus.FS is Off.
    // FpDyn: it rounds with frm (rm field 111), illegal while frm holds 5-7
    typedef struct packed {
        logic        Fpu;
        logic [4:0]  FpOp;
        logic        FpWr;
        logic        FpLd;
        logic        FpSt;
        logic        FpAny;
        logic        FpDyn;
    } id_ex_f_t;

    // the CSRs MMU adds
    function automatic logic csr_exists_mmu(input logic [11:0] a);
        case (a)
            CSR_SSTATUS, CSR_SIE, CSR_STVEC, CSR_SCOUNTEREN, CSR_SSCRATCH, CSR_SEPC, CSR_SCAUSE,
            CSR_STVAL, CSR_SIP, CSR_SATP, CSR_MEDELEG, CSR_MIDELEG, CSR_MCOUNTEREN: return 1'b1;
            default: return a[11:4] == 8'h3A || (a >= 12'h3B0 && a <= 12'h3EF);  // pmpcfg, pmpaddr
        endcase
    endfunction

    // imm_fmt, rv32i_control_unit to rv32i_imm_gen
    localparam logic [2:0] IMM_I = 3'b000;
    localparam logic [2:0] IMM_S = 3'b001;
    localparam logic [2:0] IMM_B = 3'b010;
    localparam logic [2:0] IMM_U = 3'b011;
    localparam logic [2:0] IMM_J = 3'b100;
    localparam logic [2:0] IMM_4 = 3'b101;   // the constant 4: fence.i jumps to pc + 4
    localparam logic [2:0] IMM_Z = 3'b110;   // zero: lr/sc/amo address rs1 alone

    typedef struct packed {
        // MMU (docs/mmu.md): what IF's instruction TLB lookup found for this pc, up top so the
        // older fields keep their bit positions. xl: the fetch is translated (S or U mode with
        // satp on). it_hit: the TLB holds the page; it_pf: ... but this mode may not execute
        // it; it_wf: the page-table walk for this page found no translation; it_pa: the
        // physical page. All flops in ID; rv32i_datapath works out the rest there
        logic        xl;
        logic        it_hit;
        logic        it_pf;
        logic        it_wf;
        logic [19:0] it_pa;
        // branch prediction (rv32i_btb): what IF's lookup found for this pc. bp_taken means
        // fetch went on at pc + bp_off*4 instead of pc + 4
        logic        bp_hit;
        logic        bp_taken;
        logic [1:0]  bp_ctr;
        logic [18:0] bp_off;
        logic [31:0] pc;
        logic [31:0] pc_plus_4;
        logic [31:0] instr;
        logic        valid;
    } if_id_t;

    typedef struct packed {
        // MMU / A extension (docs/mmu.md), up top so the older fields keep their bit positions.
        // Amo: lr/sc/amo (instr[31:27] says which). Sret, Sfence (sfence.vma), CsrFl: a CSR
        // instruction whose write changes how fetch translates (satp): it refetches pc + 4
        logic        Amo;
        logic        Sret;
        logic        Sfence;
        logic        CsrFl;
        // branch prediction (rv32i_btb, rv32i_datapath "branch prediction"), worked out in ID.
        // bp_ok: a branch or jal whose offset is the one the table holds, so a predicted target
        // is its real target. bp_pt: predicted taken and bp_ok. bp_rp: predicted taken, not
        // bp_ok (replay). A flush clears bp_pt and bp_rp; the rest is only read at retire
        logic        bp_hit;
        logic        bp_pt;
        logic        bp_rp;
        logic        bp_ok;
        logic [1:0]  bp_ctr;
        // debug triggers (docs/debug.md), worked out in ID. dbg_xhit: the execute triggers
        // whose address is this pc. dbg_base: each trigger's address minus this instruction's
        // immediate, so EX finds a load/store match by comparing it with rs1 alone (no adder)
        logic [NTRIG-1:0]        dbg_xhit;
        logic [NTRIG-1:0][31:0]  dbg_base;
        // EX-side load-use check (rv32i_hazard_unit): which sources the instruction reads.
        // Up top like the trap fields, and a flush leaves them alone (the check is gated by valid)
        logic        uses_rs1;
        logic        uses_rs2;
        // traps, up top so the older fields keep their bit positions. a flush doesn't clear
        // these: everything in EX that reads them is gated by valid, which it does clear
        logic        Mdu;        // M extension: funct3 is the op, rv32i_mdu computes it
        logic        Nn;         // Xjfnn: funct3 is the op, instr[26:25] the accumulator (rv32i_nnu)
        logic        Csr;        // csrrw/s/c(i): funct3 is the op, imm[11:0] the address
        logic        Mret;
        logic        Trap;       // ecall, ebreak or an illegal instruction, cause in TrapCause
        logic [3:0]  TrapCause;
        logic [31:0] instr;      // for mtval on an illegal instruction
        logic [31:0] pc;
        logic [31:0] pc_plus_4;
        logic [31:0] rs1_val;
        logic [31:0] rs2_val;
        logic [31:0] imm;
        logic [4:0]  rs1;        // carried for the forwarding compares
        logic [4:0]  rs2;
        logic [4:0]  rd;
        logic [2:0]  funct3;
        logic [3:0]  ALUOp;
        logic        ALUSrcA;
        logic        ALUSrcB;
        logic        RegWrite;
        logic        MemRead;
        logic        MemWrite;
        logic        Branch;
        logic        Jump;
        logic        JumpSrc;
        logic [1:0]  WBSel;
        logic        valid;
    } id_ex_t;

    // Branch, Jump, JumpSrc, ALUOp, imm and pc all die at EX
    typedef struct packed {
        logic [31:0] ex_result;
        logic [31:0] store_data;
        logic [4:0]  rd;
        logic [2:0]  funct3;
        logic [1:0]  WBSel;
        logic        RegWrite;
        logic        MemRead;
        logic        MemWrite;
        logic        Fence;      // fence.i (rv32i_core with caches): clean + invalidate from MEM
        logic        valid;
    } ex_mem_t;

    // no mem_data - load data reaches WB straight from rv32i_dbus, which owns the read latency
    typedef struct packed {
        logic [31:0] ex_result;
        logic [4:0]  rd;
        logic [1:0]  WBSel;
        logic        RegWrite;
        logic        valid;
    } mem_wb_t;

    // load/store widths, shared by rv32i_data_mem and rv32i_dbus so RAM and MMIO can't disagree
    // funct3: LB/SB 000, LH/SH 001, LW/SW 010, LBU 100, LHU 101. anything else touches nothing

    function automatic logic [3:0] store_lanes(input logic [2:0] funct3, input logic [1:0] off);
        case (funct3)
            3'b000:  return 4'b0001 << off;
            3'b001:  return off[1] ? 4'b1100 : 4'b0011;
            3'b010:  return 4'b1111;
            default: return 4'b0000;
        endcase
    endfunction

    // write data moved up onto its lanes, e.g. sb at offset 2 lands in [23:16]
    function automatic logic [31:0] store_align(input logic [2:0]  funct3, input logic [1:0] off,
                                                input logic [31:0] data);
        logic [31:0] aligned;
        aligned = '0;
        case (funct3)
            3'b000:  aligned[8*off +: 8]      = data[7:0];
            3'b001:  aligned[16*off[1] +: 16] = data[15:0];
            3'b010:  aligned                  = data;
            default: ;
        endcase
        return aligned;
    endfunction

    function automatic logic [3:0] load_lanes(input logic [2:0] funct3, input logic [1:0] off);
        case (funct3)
            3'b000, 3'b100: return 4'b0001 << off;
            3'b001, 3'b101: return off[1] ? 4'b1100 : 4'b0011;
            3'b010:         return 4'b1111;
            default:        return 4'b0000;
        endcase
    endfunction

    // pull the addressed lanes out of a full word and sign/zero extend them
    function automatic logic [31:0] load_extend(input logic [2:0]  funct3, input logic [1:0] off,
                                                input logic [31:0] word);
        logic [7:0]  b;
        logic [15:0] h;
        b = word[8*off +: 8];
        h = word[16*off[1] +: 16];
        case (funct3)
            3'b000:  return {{24{b[7]}},  b};
            3'b001:  return {{16{h[15]}}, h};
            3'b010:  return word;
            3'b100:  return {24'd0, b};
            3'b101:  return {16'd0, h};
            default: return 32'd0;
        endcase
    endfunction

endpackage
