// vector unit: the RISC-V vector extension 1.0, Zve32x profile (docs/vector.md)
//
// VLEN = 128, ELEN = 32: SEW 8/16/32, LMUL 1/4..8 (1/8 needs ELEN 64), every Zve32x integer
// instruction: vset{i}vl{i}; unit-stride, strided, indexed (ordered and unordered), segment,
// whole-register, mask and fault-only-first loads and stores; integer, fixed-point, widening,
// narrowing, multiply/divide, mask, reduction and permutation instructions. Anything else in
// OP-V and the vector load/store encodings (64-bit elements, floating point) is an illegal
// instruction. rv32i_datapath runs it in EX the way it runs an M or F instruction: the
// instruction waits there (busy) while this unit works, then retires or traps.
//
// What the instruction in EX goes through (st):
//   ST_DEC   decode into dq, latch rs1/rs2 (x1_q, x2_q). Waits here while the engine still
//            works on an older instruction (bg_q), or the operands aren't in (hold)
//   ST_GO    from flops: illegal? -> ST_DONE with ill. Waits here while an older vector load is
//            still in MEM or WB (pend), unless this one neither reads nor writes what it might
//            write (an unmasked unit-stride or strided load). Single-cycle instructions finish
//            here (vset*, mask logical, vmsbf/sif/sof, vcpop/vfirst, vmv.x.s). Everything else
//            but loads and stores starts the engine in the background (bg_q) and retires: it
//            can't trap any more, so the scalar instructions behind it go on while it works
//   ST_RUN   loads and stores (the sequencer below): they can trap, so they stay in EX
//   ST_DONE  busy low: retire, or trap (ill, exc) or be killed (stop)
// The engine (bg_q): the elementwise engine (P elements a cycle), a serial engine (one element
// a cycle: slides, gathers, compress, iota, vmv.s.x) or the divider; fin_q is the last write of
// a mask result or a reduction. rv32i_datapath holds a vector CSR access in EX until it is done
// (vxsat is set as it finishes, vxrm must not change under it).
//
// Elementwise engine: P = min(LANES, VLEN / the widest EEW the instruction touches) elements
// a cycle, through three stages: S0 reads whole registers (async LUTRAM read, registered),
// S1 picks the elements and runs rv32i_vlane stage A, S2 its stage B and writes. vstart must
// be 0 for every non-memory instruction (it traps otherwise, as Spike does): only loads and
// stores ever stop part way.
//
// Loads and stores go through the scalar pipeline: each element access (or, for unit-stride,
// each aligned word) is a micro-op this unit hands to EX/MEM (mo_*), so the data cache, the
// Wishbone bus and wait states all work unchanged. Load data come back in WB with a tag that
// says where they go in the register file. Translation (MMU) uses the data TLB through
// rv32i_datapath's d_* port, page by page. An access that would fault stops the instruction
// with vstart = the element; an interrupt (irq_pend) stops it between elements the same way,
// so a long vector load never holds off an interrupt for long. Everything before vstart is
// done, everything from it on is redone when the instruction runs again.
//
// Register file: 16 byte columns of 32 x 8 LUTRAM, each column with its own address, so a
// word that straddles two registers (a misaligned unit-stride base) reads and writes in one go.
// v0 is also kept in flops (v0q) for the mask bits.

module rv32i_vec import rv32i_pkg::*; #(
    parameter int          LANES   = 4,              // elements a cycle: 1, 2, 4, 8 or 16
    parameter logic [31:0] IO_BASE = 32'h1000_0000,  // no word merging here (reads can have side effects)
    parameter logic [31:0] IO_MASK = 32'hF000_0000
)(
    input  logic        clk,
    input  logic        rst_n,

    // the instruction in EX
    input  logic        req,        // a vector instruction is in EX and may run
    input  logic        hold,       // its operands aren't in (load_use) or the pipeline is frozen
    input  logic        stall,      // mem_stall: the micro-op in EX/MEM doesn't move
    input  logic        advance,    // EX takes something new
    input  logic [31:0] instr,
    input  logic [31:0] rs1v,
    input  logic [31:0] rs2v,
    input  logic        irq_pend,   // an interrupt or debug halt is waiting (from flops)

    // CSR state (flops in rv32i_csr)
    input  logic        vs_off,
    input  logic [7:0]  vl,
    input  logic [7:0]  vtype,      // vma vta vsew[2:0] vlmul[2:0]
    input  logic        vill,
    input  logic [6:0]  vstart,
    input  logic [1:0]  vxrm,

    output logic        busy,
    output logic        lock,       // has written state that can't be undone: retire only
    output logic [31:0] result,     // rd
    output logic        ill,        // with busy low: illegal instruction
    output logic        exc,        // with busy low: a load/store exception at element vk
    output logic [3:0]  exc_code,
    output logic [31:0] exc_tval,
    output logic        stop,       // with busy low: stopped for an interrupt; kill, vstart = vk
    output logic [6:0]  vk,         // vstart if the instruction is killed now
    output logic        set_vl,     // with retire: vl, vtype (and vill) take these
    output logic [7:0]  new_vl,
    output logic [7:0]  new_vtype,
    output logic        new_vill,
    output logic        sat,        // vxsat |= 1 (as the background engine finishes)
    output logic        bg,         // the engine still works on a retired instruction

    // micro-ops into EX/MEM, the tag a load carries down to WB, and that load in WB
    output logic        mo_re,
    output logic        mo_we,
    output logic [31:0] mo_addr,
    output logic [31:0] mo_wdata,
    output logic [2:0]  mo_f3,
    output logic [17:0] mo_tag,
    input  logic        wb_we,      // the vector load in WB writes now
    input  logic [17:0] wb_tag,
    input  logic [31:0] wb_data,
    input  logic        pend,       // a vector load is in MEM or WB

    // data TLB (MMU builds): xl = loads and stores are translated
    input  logic        xl,
    output logic [31:0] d_va,
    output logic        d_st,
    output logic        d_req,
    input  logic        d_hit,
    input  logic        d_pf,
    input  logic [31:0] d_pa,
    input  logic        d_done,
    input  logic [1:0]  d_flt,
    output logic        quiet       // from flops: no micro-op goes out this cycle (the walker may have MEM next)
);
    localparam int VLENB = 16;
    localparam int LP    = $clog2(LANES);

    // ------------------------------------------------------------------ decode
    typedef enum logic [3:0] {C_CFG, C_AR, C_MASKL, C_RED, C_SER, C_MSF, C_POP, C_MVXS,
                              C_DIV, C_LD, C_ST} cls_t;
    // serial sub-operations (C_SER)
    localparam logic [5:0] S_UP = 6'd0, S_DOWN = 6'd1, S_UP1 = 6'd2, S_DOWN1 = 6'd3,
                           S_GATH = 6'd4, S_GATHV = 6'd5, S_COMP = 6'd6, S_IOTA = 6'd7,
                           S_MVSX = 6'd8;
    typedef struct packed {
        cls_t        cls;
        logic [5:0]  op;        // lane op / reduction op / serial op / divide op / ...
        logic [1:0]  ea, eb, ed;    // EEW codes: vs2, vs1 (or scalar), vd
        logic [1:0]  es;        // SEW
        logic        md;        // mask destination
        logic [1:0]  bsel;      // b: 0 vs1, 1 rs1, 2 simm5, 3 uimm5
        logic        sa, sb;
        logic        vm;
        logic        mall;      // every body element is active (vmerge, vadc, vmadc, ...)
        logic [4:0]  vd, vs1, vs2;
        logic        drain;     // wait for older vector loads first
        logic [LP:0] p;         // elements a step (elementwise, reductions)
        logic [2:0]  lp;        // log2 p
        logic [7:0]  evl;
        logic [7:0]  vlmax;
        // loads and stores
        logic [1:0]  mop;
        logic [2:0]  nf;
        logic [1:0]  le;        // data EEW
        logic [1:0]  ie;        // index EEW
        logic        ff;
        logic        word;      // unit-stride with one field: whole aligned words
        logic [1:0]  fl;        // log2 registers per segment field
        logic        ill;
    } vdec_t;
    vdec_t dn, dq;

    logic [5:0] f6;
    logic [2:0] f3;
    logic [4:0] i_vd, i_vs1, i_vs2;
    logic       i_vm;
    logic signed [3:0] lm;       // log2 LMUL, -3..3
    logic [1:0] sw;              // SEW code (3 = e64: illegal)
    assign f6   = instr[31:26];
    assign i_vm = instr[25];
    assign i_vs2 = instr[24:20];
    assign i_vs1 = instr[19:15];
    assign f3   = instr[14:12];
    assign i_vd = instr[11:7];
    assign sw   = vtype[5:3] > 3'd2 ? 2'd3 : vtype[4:3];
    assign lm   = {vtype[2], vtype[2:0]};

    function automatic logic al(input logic [4:0] r, input int el);   // r aligned to 2^el regs
        if (el <= 0) return 1'b1;
        return (int'(r) & ((1 << el) - 1)) == 0;
    endfunction
    function automatic int sz(input int el);                          // registers in a group
        return el <= 0 ? 1 : (1 << el);
    endfunction
    function automatic logic ovl(input int a, input int as, input int b, input int bs);
        int hi, lo;
        hi = (a + as > b + bs) ? a + as : b + bs;
        lo = a < b ? a : b;
        return hi - lo < as + bs;
    endfunction
    // a widening destination may overlap its source only in its highest-numbered part
    function automatic logic ovlw(input int a, input int as, input int b, input int bs);
        if (a < b && ovl(a, as, b, bs) && !ovl(a, as, b + bs, bs)) return 1'b0;
        return ovl(a, as, b, bs);
    endfunction

    // the static checks, Spike's (riscv-isa-sim v_ext_macros.h), so reserved encodings trap
    // the same way there and here
    typedef enum logic [4:0] {K_SSS, K_SSX, K_DSS, K_DSX, K_DDS, K_DDX, K_SDS, K_SDX, K_MSS,
                              K_MSX, K_EXT2, K_EXT4, K_RED, K_SLIDE, K_SLUP, K_GATH, K_GATHX,
                              K_GATH16, K_COMP, K_IOTA, K_VID, K_MSF, K_NONE, K_WMV} chk_t;
    chk_t       chk;
    logic       dec_ok, need_vm1, need_vm0, alu;
    logic [2:0] nreg_l;
    int         l, s, ewl;

    always_comb begin
        dn       = '0;
        dn.vd    = i_vd;
        dn.vs1   = i_vs1;
        dn.vs2   = i_vs2;
        dn.vm    = i_vm;
        dn.es    = sw;
        dn.ea    = sw;
        dn.eb    = sw;
        dn.ed    = sw;
        dn.cls   = C_AR;
        dn.op    = VL_ADD;
        dn.drain = 1'b1;
        dn.bsel  = (f3 == 3'b100 || f3 == 3'b110) ? 2'd1 : (f3 == 3'b011) ? 2'd2 : 2'd0;
        chk      = K_SSS;
        dec_ok   = 1'b0;
        need_vm1 = 1'b0;
        need_vm0 = 1'b0;
        alu      = 1'b1;
        nreg_l   = 3'd0;
        l        = int'(lm);
        s        = int'(sw);

        if (instr[6:0] == OP_V) begin
            case (f3)
                // ---- OPIVV / OPIVX / OPIVI
                3'b000, 3'b100, 3'b011: begin
                    logic vv, vx, vi;
                    vv = f3 == 3'b000; vx = f3 == 3'b100; vi = f3 == 3'b011;
                    if (!vv) chk = K_SSX;
                    case (f6)
                        6'b000000: begin dec_ok = 1'b1; dn.op = VL_ADD; end
                        6'b000010: begin dec_ok = !vi; dn.op = VL_SUB; end
                        6'b000011: begin dec_ok = !vv; dn.op = VL_RSUB; end
                        6'b000100: begin dec_ok = !vi; dn.op = VL_MIN; end
                        6'b000101: begin dec_ok = !vi; dn.op = VL_MIN; dn.sa = 1; dn.sb = 1; end
                        6'b000110: begin dec_ok = !vi; dn.op = VL_MAX; end
                        6'b000111: begin dec_ok = !vi; dn.op = VL_MAX; dn.sa = 1; dn.sb = 1; end
                        6'b001001: begin dec_ok = 1'b1; dn.op = VL_AND; end
                        6'b001010: begin dec_ok = 1'b1; dn.op = VL_OR; end
                        6'b001011: begin dec_ok = 1'b1; dn.op = VL_XOR; end
                        6'b001100: begin                     // vrgather
                            dec_ok = 1'b1; dn.cls = C_SER;
                            dn.op  = vv ? S_GATHV : S_GATH;
                            chk    = vv ? K_GATH : K_GATHX;
                            if (vi) dn.bsel = 2'd3;
                        end
                        6'b001110: begin                     // vslideup / vrgatherei16
                            dec_ok = 1'b1; dn.cls = C_SER;
                            if (vv) begin dn.op = S_GATHV; dn.eb = 2'd1; chk = K_GATH16; end
                            else begin dn.op = S_UP; chk = K_SLUP; if (vi) dn.bsel = 2'd3; end
                        end
                        6'b001111: begin                     // vslidedown
                            dec_ok = !vv; dn.cls = C_SER; dn.op = S_DOWN; chk = K_SLIDE;
                            if (vi) dn.bsel = 2'd3;
                        end
                        6'b010000: begin dec_ok = 1'b1; dn.op = VL_ADC; dn.mall = 1; need_vm0 = 1; end
                        6'b010001: begin dec_ok = 1'b1; dn.op = VL_MADC; dn.mall = 1; dn.md = 1;
                                         chk = vx ? K_MSX : (vi ? K_MSX : K_MSS); end
                        6'b010010: begin dec_ok = !vi; dn.op = VL_SBC; dn.mall = 1; need_vm0 = 1; end
                        6'b010011: begin dec_ok = !vi; dn.op = VL_MSBC; dn.mall = 1; dn.md = 1;
                                         chk = vx ? K_MSX : K_MSS; end
                        6'b010111: begin                     // vmerge / vmv.v.*
                            dec_ok = i_vm ? i_vs2 == 5'd0 : 1'b1;
                            dn.op  = i_vm ? VL_MV : VL_MERGE;
                            dn.mall = 1;
                        end
                        6'b011000, 6'b011001, 6'b011010, 6'b011011,
                        6'b011100, 6'b011101, 6'b011110, 6'b011111: begin
                            dn.md = 1;
                            chk   = vv ? K_MSS : K_MSX;
                            case (f6[2:0])
                                3'b000: begin dec_ok = 1'b1; dn.op = VL_SEQ; end
                                3'b001: begin dec_ok = 1'b1; dn.op = VL_SNE; end
                                3'b010: begin dec_ok = !vi; dn.op = VL_SLT; end
                                3'b011: begin dec_ok = !vi; dn.op = VL_SLT; dn.sa = 1; dn.sb = 1; end
                                3'b100: begin dec_ok = 1'b1; dn.op = VL_SLE; end
                                3'b101: begin dec_ok = 1'b1; dn.op = VL_SLE; dn.sa = 1; dn.sb = 1; end
                                3'b110: begin dec_ok = !vv; dn.op = VL_SGT; end
                                default: begin dec_ok = !vv; dn.op = VL_SGT; dn.sa = 1; dn.sb = 1; end
                            endcase
                        end
                        6'b100000: begin dec_ok = 1'b1; dn.op = VL_SADD; end
                        6'b100001: begin dec_ok = 1'b1; dn.op = VL_SADD; dn.sa = 1; dn.sb = 1; end
                        6'b100010: begin dec_ok = !vi; dn.op = VL_SSUB; end
                        6'b100011: begin dec_ok = !vi; dn.op = VL_SSUB; dn.sa = 1; dn.sb = 1; end
                        6'b100101: begin dec_ok = 1'b1; dn.op = VL_SLL; if (vi) dn.bsel = 2'd3; end
                        6'b100111: begin
                            if (vi) begin                    // vmv<nr>r.v
                                dec_ok = i_vm && (i_vs1 == 5'd0 || i_vs1 == 5'd1 ||
                                                  i_vs1 == 5'd3 || i_vs1 == 5'd7);
                                dn.op  = VL_EXT;             // a straight copy of vs2
                                dn.mall = 1;
                                chk    = K_WMV;
                                nreg_l = i_vs1 == 5'd7 ? 3'd3 : i_vs1 == 5'd3 ? 3'd2 :
                                         i_vs1 == 5'd1 ? 3'd1 : 3'd0;
                            end else begin
                                dec_ok = 1'b1; dn.op = VL_SMUL; dn.sa = 1; dn.sb = 1;
                            end
                        end
                        6'b101000: begin dec_ok = 1'b1; dn.op = VL_SR; if (vi) dn.bsel = 2'd3; end
                        6'b101001: begin dec_ok = 1'b1; dn.op = VL_SR; dn.sa = 1; if (vi) dn.bsel = 2'd3; end
                        6'b101010: begin dec_ok = 1'b1; dn.op = VL_SSR; if (vi) dn.bsel = 2'd3; end
                        6'b101011: begin dec_ok = 1'b1; dn.op = VL_SSR; dn.sa = 1; if (vi) dn.bsel = 2'd3; end
                        6'b101100, 6'b101101, 6'b101110, 6'b101111: begin   // narrowing
                            dec_ok = 1'b1;
                            dn.op  = f6[1] ? VL_NCLIP : VL_NSR;
                            dn.sa  = f6[0];
                            dn.ea  = sw + 2'd1;
                            chk    = vv ? K_SDS : K_SDX;
                            if (vi) dn.bsel = 2'd3;
                        end
                        6'b110000, 6'b110001: begin          // vwredsumu / vwredsum
                            dec_ok = vv; dn.cls = C_RED; dn.op = 6'd0; dn.sa = f6[0];
                            dn.eb  = sw + 2'd1; dn.ed = sw + 2'd1; chk = K_RED;
                        end
                        default: ;
                    endcase
                end
                // ---- OPMVV / OPMVX
                3'b010, 3'b110: begin
                    logic vv;
                    vv = f3 == 3'b010;
                    if (!vv) chk = K_SSX;
                    case (f6)
                        6'b000000, 6'b000001, 6'b000010, 6'b000011,
                        6'b000100, 6'b000101, 6'b000110, 6'b000111: begin   // reductions
                            dec_ok = vv; dn.cls = C_RED; dn.op = {3'd0, f6[2:0]};
                            dn.sa  = f6[2] && f6[0]; chk = K_RED;
                        end
                        6'b001000: begin dec_ok = 1'b1; dn.op = VL_AADD; end
                        6'b001001: begin dec_ok = 1'b1; dn.op = VL_AADD; dn.sa = 1; dn.sb = 1; end
                        6'b001010: begin dec_ok = 1'b1; dn.op = VL_ASUB; end
                        6'b001011: begin dec_ok = 1'b1; dn.op = VL_ASUB; dn.sa = 1; dn.sb = 1; end
                        6'b001110: begin dec_ok = !vv; dn.cls = C_SER; dn.op = S_UP1; chk = K_SLUP; end
                        6'b001111: begin dec_ok = !vv; dn.cls = C_SER; dn.op = S_DOWN1; chk = K_SLIDE; end
                        6'b010000: begin
                            chk = K_NONE;
                            if (vv) begin
                                need_vm1 = i_vs1 == 5'd0;
                                if (i_vs1 == 5'd0) begin dec_ok = 1'b1; dn.cls = C_MVXS; end
                                else if (i_vs1 == 5'd16 || i_vs1 == 5'd17) begin
                                    dec_ok = 1'b1; dn.cls = C_POP; dn.op = {5'd0, i_vs1[0]};
                                end
                            end else begin                   // vmv.s.x
                                dec_ok = i_vs2 == 5'd0; need_vm1 = 1'b1;
                                dn.cls = C_SER; dn.op = S_MVSX;
                            end
                        end
                        6'b010010: begin                     // vzext / vsext
                            dec_ok = vv && (i_vs1 == 5'd4 || i_vs1 == 5'd5 || i_vs1 == 5'd6 || i_vs1 == 5'd7);
                            dn.op  = VL_EXT;
                            dn.sa  = i_vs1[0];
                            dn.ea  = i_vs1[1] ? sw - 2'd1 : sw - 2'd2;
                            chk    = i_vs1[1] ? K_EXT2 : K_EXT4;
                        end
                        6'b010100: begin
                            if (vv && (i_vs1 == 5'd1 || i_vs1 == 5'd2 || i_vs1 == 5'd3)) begin
                                dec_ok = 1'b1; dn.cls = C_MSF; dn.op = {4'd0, i_vs1[1:0]}; chk = K_MSF;
                            end else if (vv && i_vs1 == 5'd16) begin
                                dec_ok = 1'b1; dn.cls = C_SER; dn.op = S_IOTA; chk = K_IOTA;
                            end else if (vv && i_vs1 == 5'd17) begin
                                dec_ok = i_vs2 == 5'd0; dn.op = VL_VID; chk = K_VID;
                            end
                        end
                        6'b010111: begin dec_ok = vv && i_vm; dn.cls = C_SER; dn.op = S_COMP; chk = K_COMP; end
                        6'b011000, 6'b011001, 6'b011010, 6'b011011,
                        6'b011100, 6'b011101, 6'b011110, 6'b011111: begin
                            dec_ok = vv; dn.cls = C_MASKL; dn.op = {3'd0, f6[2:0]}; chk = K_NONE;
                        end
                        6'b100000, 6'b100001, 6'b100010, 6'b100011: begin
                            dec_ok = 1'b1; dn.cls = C_DIV; dn.op = {4'd0, f6[1:0]};
                            dn.sa = f6[0]; dn.sb = f6[0];
                        end
                        6'b100100: begin dec_ok = 1'b1; dn.op = VL_MULH; end
                        6'b100101: begin dec_ok = 1'b1; dn.op = VL_MUL; end
                        6'b100110: begin dec_ok = 1'b1; dn.op = VL_MULH; dn.sa = 1; end
                        6'b100111: begin dec_ok = 1'b1; dn.op = VL_MULH; dn.sa = 1; dn.sb = 1; end
                        6'b101001: begin dec_ok = 1'b1; dn.op = VL_MADD; end
                        6'b101011: begin dec_ok = 1'b1; dn.op = VL_NMSUB; end
                        6'b101101: begin dec_ok = 1'b1; dn.op = VL_MACC; end
                        6'b101111: begin dec_ok = 1'b1; dn.op = VL_NMSAC; end
                        6'b110000, 6'b110001, 6'b110010, 6'b110011: begin   // vwadd(u) / vwsub(u)
                            dec_ok = 1'b1; dn.op = f6[1] ? VL_SUB : VL_ADD;
                            dn.sa = f6[0]; dn.sb = f6[0]; dn.ed = sw + 2'd1;
                            chk = vv ? K_DSS : K_DSX;
                        end
                        6'b110100, 6'b110101, 6'b110110, 6'b110111: begin   // .w forms
                            dec_ok = 1'b1; dn.op = f6[1] ? VL_SUB : VL_ADD;
                            dn.sa = f6[0]; dn.sb = f6[0]; dn.ea = sw + 2'd1; dn.ed = sw + 2'd1;
                            chk = vv ? K_DDS : K_DDX;
                        end
                        6'b111000: begin dec_ok = 1'b1; dn.op = VL_MUL; dn.ed = sw + 2'd1; chk = vv ? K_DSS : K_DSX; end
                        6'b111010: begin dec_ok = 1'b1; dn.op = VL_MUL; dn.sa = 1; dn.ed = sw + 2'd1; chk = vv ? K_DSS : K_DSX; end
                        6'b111011: begin dec_ok = 1'b1; dn.op = VL_MUL; dn.sa = 1; dn.sb = 1; dn.ed = sw + 2'd1; chk = vv ? K_DSS : K_DSX; end
                        6'b111100: begin dec_ok = 1'b1; dn.op = VL_MACC; dn.ed = sw + 2'd1; chk = vv ? K_DSS : K_DSX; end
                        6'b111101: begin dec_ok = 1'b1; dn.op = VL_MACC; dn.sa = 1; dn.sb = 1; dn.ed = sw + 2'd1; chk = vv ? K_DSS : K_DSX; end
                        6'b111110: begin dec_ok = !vv; dn.op = VL_MACC; dn.sa = 1; dn.ed = sw + 2'd1; chk = K_DSX; end
                        6'b111111: begin dec_ok = 1'b1; dn.op = VL_MACC; dn.sb = 1; dn.ed = sw + 2'd1; chk = vv ? K_DSS : K_DSX; end
                        default: ;
                    endcase
                end
                // ---- vsetvli / vsetivli / vsetvl
                3'b111: begin
                    dec_ok = !instr[31] || instr[31:30] == 2'b11 || instr[31:25] == 7'b1000000;
                    dn.cls = C_CFG; dn.drain = 1'b0; alu = 1'b0; chk = K_NONE;
                end
                default: ;   // OPFVV / OPFVF: no floating point in Zve32x
            endcase
        end else begin
            // ---- loads (LOAD-FP) and stores (STORE-FP): width 000/101/110 = EEW 8/16/32
            logic [1:0] e;
            logic       is_st;
            int         el;
            is_st  = instr[6:0] == OP_STORE_FP;
            e      = f3 == 3'b000 ? 2'd0 : f3 == 3'b101 ? 2'd1 : 2'd2;
            alu    = 1'b0;
            chk    = K_NONE;
            dn.cls = is_st ? C_ST : C_LD;
            dn.mop = instr[27:26];
            dn.nf  = instr[31:29];
            dn.ie  = e;
            dn.le  = dn.mop[0] ? sw : e;             // indexed: data are SEW, the index EEW
            dn.ff  = !is_st && dn.mop == 2'b00 && i_vs2 == 5'b10000;
            dec_ok = (f3 == 3'b000 || f3 == 3'b101 || f3 == 3'b110) && !instr[28];   // mew = 0
            if (dn.mop == 2'b00)
                dec_ok = dec_ok && (i_vs2 == 5'b00000 || i_vs2 == 5'b01000 || i_vs2 == 5'b01011 ||
                                    (!is_st && i_vs2 == 5'b10000));
            // only an unmasked unit-stride or strided load may start with older loads in flight
            dn.drain = is_st || dn.mop[0] || !i_vm;
        end

        // ---- elements a step, and the checks
        ewl = 0;
        begin
            logic [1:0] emax;
            emax = dn.ea;
            if (!dn.md && dn.ed > emax) emax = dn.ed;
            if (dn.bsel == 2'd0 && dn.eb > emax && dn.cls == C_AR) emax = dn.eb;
            if (dn.cls == C_RED) emax = sw;
            if (emax > 2'd2) emax = 2'd2;
            dn.lp = (LP > (4 - int'(emax))) ? 3'(4 - int'(emax)) : 3'(LP);
            dn.p  = (LP+1)'(1) << dn.lp;
        end
        dn.vlmax = (vill || sw == 2'd3) ? 8'd0 :
                   (lm[3] ? (8'(16) >> sw) >> (-l) : (8'(16) >> sw) << l);
        dn.evl   = vl;

        dn.ill = !dec_ok || vs_off;
        if (dn.cls != C_CFG && !(dn.cls inside {C_LD, C_ST} && i_vs2 == 5'b01000 && dn.mop == 2'b00))
            dn.ill = dn.ill || vill || sw == 2'd3;
        if (alu)      dn.ill = dn.ill || vstart != 7'd0;
        if (need_vm1) dn.ill = dn.ill || !i_vm;
        if (need_vm0) dn.ill = dn.ill || i_vm;

        case (chk)
            K_SSS, K_SSX: begin
                if (!i_vm && !dn.mall) dn.ill = dn.ill || i_vd == 5'd0;     // require_vm
                if (dn.mall && !i_vm && dn.op != VL_MV) dn.ill = dn.ill || i_vd == 5'd0;
                if (l > 0) dn.ill = dn.ill || !al(i_vd, l) || !al(i_vs2, l) ||
                                    (chk == K_SSS && !al(i_vs1, l));
            end
            K_MSS, K_MSX: begin
                if (i_vd != i_vs2) dn.ill = dn.ill || ovl(int'(i_vd), 1, int'(i_vs2), sz(l));
                dn.ill = dn.ill || !al(i_vs2, l);
                if (chk == K_MSS) begin
                    if (i_vd != i_vs1) dn.ill = dn.ill || ovl(int'(i_vd), 1, int'(i_vs1), sz(l));
                    dn.ill = dn.ill || !al(i_vs1, l);
                end
            end
            K_DSS, K_DSX, K_DDS, K_DDX: begin
                dn.ill = dn.ill || l > 2 || s > 1 || !al(i_vd, l + 1) || (!i_vm && i_vd == 5'd0);
                if (chk == K_DSS || chk == K_DSX) begin
                    dn.ill = dn.ill || !al(i_vs2, l) ||
                             (l < 0 ? ovl(int'(i_vd), sz(l + 1), int'(i_vs2), sz(l))
                                    : ovlw(int'(i_vd), sz(l + 1), int'(i_vs2), sz(l)));
                end else
                    dn.ill = dn.ill || !al(i_vs2, l + 1);
                if (chk == K_DSS || chk == K_DDS)
                    dn.ill = dn.ill || !al(i_vs1, l) ||
                             (l < 0 ? ovl(int'(i_vd), sz(l + 1), int'(i_vs1), sz(l))
                                    : ovlw(int'(i_vd), sz(l + 1), int'(i_vs1), sz(l)));
            end
            K_SDS, K_SDX: begin
                dn.ill = dn.ill || l > 2 || s > 1 || !al(i_vs2, l + 1) || !al(i_vd, l) ||
                         (!i_vm && i_vd == 5'd0);
                if (i_vd != i_vs2) dn.ill = dn.ill || ovl(int'(i_vd), sz(l), int'(i_vs2), sz(l + 1));
                if (chk == K_SDS) dn.ill = dn.ill || !al(i_vs1, l);
            end
            K_EXT2, K_EXT4: begin
                ewl = (chk == K_EXT2) ? 1 : 2;                // log2 of the factor
                dn.ill = dn.ill || s - ewl < 0 || l - ewl < -3 || !al(i_vd, l) ||
                         !al(i_vs2, l - ewl) || (!i_vm && i_vd == 5'd0);
                if (!dn.ill) begin
                    if (l - ewl < 0) dn.ill = ovl(int'(i_vd), sz(l), int'(i_vs2), sz(l - ewl));
                    else             dn.ill = ovlw(int'(i_vd), sz(l), int'(i_vs2), sz(l - ewl));
                end
            end
            K_RED: dn.ill = dn.ill || (dn.ed != sw && s > 1) || !al(i_vs2, l);
            K_SLIDE, K_SLUP: dn.ill = dn.ill || !al(i_vs2, l) || !al(i_vd, l) ||
                                     (!i_vm && i_vd == 5'd0) || (chk == K_SLUP && i_vd == i_vs2);
            K_GATH: dn.ill = dn.ill || !al(i_vd, l) || !al(i_vs2, l) || !al(i_vs1, l) ||
                             i_vd == i_vs2 || i_vd == i_vs1 || (!i_vm && i_vd == 5'd0);
            K_GATHX: dn.ill = dn.ill || !al(i_vd, l) || !al(i_vs2, l) || i_vd == i_vs2 ||
                              (!i_vm && i_vd == 5'd0);
            K_GATH16: begin
                int el16;
                el16 = l + 1 - s;                           // EMUL of the 16-bit indexes
                dn.ill = dn.ill || el16 < -3 || el16 > 3 || !al(i_vd, l) || !al(i_vs2, l) ||
                         !al(i_vs1, el16) || ovl(int'(i_vd), sz(l), int'(i_vs1), sz(el16)) ||
                         i_vd == i_vs2 || (!i_vm && i_vd == 5'd0);
            end
            K_COMP: dn.ill = dn.ill || !al(i_vd, l) || !al(i_vs2, l) || i_vd == i_vs2 ||
                             ovl(int'(i_vd), sz(l), int'(i_vs1), 1);
            K_IOTA: dn.ill = dn.ill || (!i_vm && i_vd == 5'd0) || !al(i_vd, l) ||
                             ovl(int'(i_vd), sz(l), int'(i_vs2), 1);
            K_VID:  dn.ill = dn.ill || !al(i_vd, l) || (!i_vm && i_vd == 5'd0);
            K_MSF:  dn.ill = dn.ill || (!i_vm && i_vd == 5'd0) || i_vd == i_vs2;
            K_WMV:  dn.ill = dn.ill || !al(i_vd, int'(nreg_l)) || !al(i_vs2, int'(nreg_l));
            default: ;
        endcase

        // ---- loads/stores: EMUL, alignment, segment limits (VI_CHECK_LOAD/STORE/LD_INDEX)
        if (dn.cls == C_LD || dn.cls == C_ST) begin
            int el, nf1, fl;
            nf1 = int'(dn.nf) + 1;
            if (dn.mop == 2'b00 && i_vs2 == 5'b01000) begin          // whole registers
                dn.ill = dn.ill || !(dn.nf == 3'd0 || dn.nf == 3'd1 || dn.nf == 3'd3 || dn.nf == 3'd7) ||
                         !al(i_vd, (dn.nf == 3'd7) ? 3 : (dn.nf == 3'd3) ? 2 : int'(dn.nf)) ||
                         (dn.cls == C_ST && dn.ie != 2'd0);
                dn.evl  = 8'((nf1 * VLENB) >> dn.le);
                dn.word = 1'b1;
                dn.vm   = 1'b1;
                dn.fl   = 2'd0;
                // nf counts registers here, not segment fields: element by element (a
                // misaligned base) it is one field, consecutive elements EEW apart
                dn.nf   = 3'd0;
            end else if (dn.mop == 2'b00 && i_vs2 == 5'b01011) begin  // vlm / vsm
                dn.ill  = dn.ill || dn.nf != 3'd0 || dn.ie != 2'd0 || !i_vm;
                dn.evl  = 8'((int'(vl) + 7) >> 3);
                dn.word = 1'b1;
                dn.vm   = 1'b1;
            end else begin
                if (dn.mop[0]) begin                                  // indexed
                    int ei;
                    ei = l + int'(dn.ie) - s;                         // index EMUL
                    el = l;
                    fl = l < 0 ? 0 : l;
                    dn.ill = dn.ill || ei < -3 || ei > 3 || !al(i_vd, l) || !al(i_vs2, ei) ||
                             nf1 * sz(l) > 8 || int'(i_vd) + nf1 * sz(l) > 32;
                    // destination vs index overlap (loads)
                    if (dn.cls == C_LD) begin
                        for (int f = 0; f < 8; f++) if (f < nf1) begin
                            int sv;
                            sv = int'(i_vd) + sz(l) * f;
                            if (int'(dn.ie) > s) begin
                                if (sv != int'(i_vs2)) dn.ill = dn.ill || ovl(sv, sz(l), int'(i_vs2), sz(ei));
                            end else if (int'(dn.ie) < s) begin
                                if (ei < 0) dn.ill = dn.ill || ovl(sv, sz(l), int'(i_vs2), sz(ei));
                                else        dn.ill = dn.ill || ovlw(sv, sz(l), int'(i_vs2), sz(ei));
                            end
                            // a segment load's fields never overlap the index (any widths)
                            if (nf1 > 1) dn.ill = dn.ill || ovl(sv, sz(l), int'(i_vs2), sz(ei));
                        end
                    end
                end else begin
                    el = l + int'(dn.ie) - s;                         // data EMUL
                    fl = el < 0 ? 0 : el;
                    dn.ill = dn.ill || el < -3 || el > 3 || !al(i_vd, el) ||
                             nf1 * sz(el) > 8 || int'(i_vd) + nf1 * sz(el) > 32;
                end
                if (dn.cls == C_LD) dn.ill = dn.ill || (!i_vm && i_vd == 5'd0);
                dn.fl   = 2'(fl);
                dn.word = dn.mop == 2'b00 && dn.nf == 3'd0;
            end
        end
        if (chk == K_WMV) dn.evl = 8'((VLENB << nreg_l) >> sw);
    end

    // ------------------------------------------------------------------ register file
    // vrf[c][r]: byte c of register r. Each read port and the write port address every column
    // on its own: (R, G) = group starting at register R, byte G of it (0..127); column c then
    // holds group byte G + ((c - G) mod 16), in register R + that / 16
    // (one 32 x 8 memory per column, written through one port: LUTRAM, RAM32M on a 7-series)
    logic [127:0] v0q;

    function automatic logic [4:0] colr(input logic [4:0] r, input logic [7:0] g, input int c);
        logic [7:0] k;
        k = 8'((c - int'(g[3:0])) & 15);
        return r + 5'((g + k) >> 4);
    endfunction

    logic [4:0]   pa_r, pb_r, pc_r;
    logic [7:0]   pa_g, pb_g, pc_g;
    logic [127:0] pa_w, pb_w, pc_w;         // per column, unrotated
    logic [31:0]  pa_4, pb_4, pc_4;         // the 4 bytes from group byte G on
    always_comb begin
        for (int j = 0; j < 4; j++) begin
            pa_4[8*j +: 8] = pa_w[8*((int'(pa_g[3:0]) + j) & 15) +: 8];
            pb_4[8*j +: 8] = pb_w[8*((int'(pb_g[3:0]) + j) & 15) +: 8];
            pc_4[8*j +: 8] = pc_w[8*((int'(pc_g[3:0]) + j) & 15) +: 8];
        end
    end

    // write port: wide (a whole register, byte enables) or narrow (up to 4 bytes from (R, G))
    logic         w_wide, w_nar;
    logic [4:0]   w_r;
    logic [15:0]  w_be;
    logic [127:0] w_d;
    logic [7:0]   w_g;
    logic [3:0]   w_bem;
    logic [31:0]  w_d4;
    logic [VLENB-1:0]  col_we;
    logic [4:0]        col_wa [VLENB];
    logic [7:0]        col_wd [VLENB];
    always_comb begin
        for (int c = 0; c < VLENB; c++) begin
            logic [7:0] k;
            k  = 8'((c - int'(w_g[3:0])) & 15);
            col_we[c] = 1'b0; col_wa[c] = w_r; col_wd[c] = w_d[8*c +: 8];
            if (w_wide) begin
                col_we[c] = w_be[c];
            end else if (w_nar && k < 4 && w_bem[k[1:0]]) begin
                col_we[c] = 1'b1; col_wa[c] = w_r + 5'((w_g + k) >> 4); col_wd[c] = w_d4[8*k[1:0] +: 8];
            end
        end
    end
    for (genvar gc = 0; gc < VLENB; gc++) begin : g_col
        logic [7:0] mem [32];
        always_ff @(posedge clk) if (col_we[gc]) mem[col_wa[gc]] <= col_wd[gc];
        assign pa_w[8*gc +: 8] = mem[colr(pa_r, pa_g, gc)];
        assign pb_w[8*gc +: 8] = mem[colr(pb_r, pb_g, gc)];
        assign pc_w[8*gc +: 8] = mem[colr(pc_r, pc_g, gc)];
        initial for (int r = 0; r < 32; r++) mem[r] = '0;
    end
    always_ff @(posedge clk)
        for (int c = 0; c < VLENB; c++)
            if (col_we[c] && col_wa[c] == 5'd0) v0q[8*c +: 8] <= col_wd[c];
    initial v0q = '0;

    // ------------------------------------------------------------------ control
    typedef enum logic [2:0] {ST_DEC, ST_GO, ST_RUN, ST_DONE} st_t;
    st_t         st;
    logic [31:0] x1_q, x2_q, ins_q;
    logic [31:0] res_q;
    logic        ill_q, exc_q, stop_q, setvl_q, sat_q, nvill_q, irq_q;
    logic        bg_q, bgd_q, fin_q;        // the engine runs in the background; its last write
    logic        got_q;                     // ST_DEC: rs1/rs2 taken (nx1_q, nx2_q)
    logic [31:0] nx1_q, nx2_q;
    logic [3:0]  ecode_q;
    logic [31:0] etval_q;
    logic [6:0]  vk_q;
    logic [7:0]  nvl_q, nvt_q;
    logic        go;                        // ST_GO and allowed to start
    logic        is_ls;
    assign is_ls = dq.cls == C_LD || dq.cls == C_ST;
    assign go    = st == ST_GO && !dq.ill && !(dq.drain && pend);

    assign busy      = req && st != ST_DONE;
    // past ST_GO a non-memory instruction has written registers: it must retire. A load or
    // store may be killed any time before it is done (vstart says how far it got)
    assign lock      = req && !ill_q && !stop_q && ((st != ST_DEC && st != ST_GO && !is_ls) ||
                                         (st == ST_DONE && is_ls && !stop_q && !exc_q));
    assign result    = res_q;
    assign ill       = st == ST_DONE && ill_q;
    assign exc       = st == ST_DONE && exc_q;
    assign exc_code  = ecode_q;
    assign exc_tval  = etval_q;
    assign stop      = st == ST_DONE && stop_q;
    // not started (VS Off, or killed before ST_GO): vstart stays as it is
    assign vk        = st == ST_DEC ? vstart : vk_q;
    assign set_vl    = setvl_q;
    assign new_vl    = nvl_q;
    assign new_vtype = nvt_q;
    assign new_vill  = nvill_q;
    assign sat       = bgd_q && !bg_q && sat_q;   // as the engine finishes
    assign bg        = bg_q || bgd_q;              // (one more cycle: vxsat lands)

    // b operand of the scalar/immediate forms
    logic [31:0] bx;
    always_comb begin
        case (dq.bsel)
            2'd1:    bx = x1_q;
            2'd2:    bx = {{27{ins_q[19]}}, ins_q[19:15]};
            default: bx = {27'd0, ins_q[19:15]};
        endcase
    end

    // vset*: the new vtype, vlmax and vl (Spike's set_vl)
    logic [31:0] cfg_vt, cfg_avl;
    logic        cfg_ill, cfg_keep;
    logic [7:0]  cfg_vlmax, cfg_vl, old_vlmax;
    always_comb begin
        int ll, ss;
        if (ins_q[31:30] == 2'b11) cfg_vt = {22'd0, ins_q[29:20]};
        else if (!ins_q[31])       cfg_vt = {21'd0, ins_q[30:20]};
        else                       cfg_vt = x2_q;
        ll = int'($signed({cfg_vt[2], cfg_vt[2:0]}));
        ss = int'(cfg_vt[5:3]);
        cfg_ill = (cfg_vt[31:8] != 24'd0) || cfg_vt[2:0] == 3'b100 || ss > 2 ||
                  (ll < 0 && ss > 2 + ll);                 // SEW > LMUL x ELEN
        cfg_vlmax = cfg_ill ? 8'd0 : (ll < 0 ? (8'(16) >> ss) >> (-ll) : (8'(16) >> ss) << ll);
        old_vlmax = vill ? 8'd0 : (lm[3] ? (8'(16) >> sw) >> (-l) : (8'(16) >> sw) << l);
        cfg_keep  = ins_q[19:15] == 5'd0 && ins_q[11:7] == 5'd0 && ins_q[31:30] != 2'b11;
        if (cfg_keep && cfg_vlmax != old_vlmax) begin
            cfg_ill   = 1'b1;
            cfg_vlmax = 8'd0;
        end
        cfg_avl = ins_q[31:30] == 2'b11 ? {27'd0, ins_q[19:15]} :
                  ins_q[19:15] != 5'd0  ? x1_q : 32'hFFFF_FFFF;
        if (cfg_vlmax == 8'd0) cfg_vl = 8'd0;
        else if (cfg_keep)     cfg_vl = vl;
        else                   cfg_vl = cfg_avl > 32'(cfg_vlmax) ? cfg_vlmax : cfg_avl[7:0];
    end

    // ------------------------------------------------------------------ single-cycle ops (ST_GO)
    // ports there: A = vs2, B = vs1, C = vd, whole registers
    logic [127:0] body, mact, mres_go, msf_v;
    logic [7:0]   popc, first;
    logic         found;
    logic [127:0] pm, lsb, below;
    logic [2:0]   pc4 [32];
    logic [3:0]   pc8 [16];
    logic [4:0]   pc16 [8];
    logic [5:0]   pc32 [4];
    always_comb begin
        for (int i = 0; i < 128; i++) body[i] = i < int'(vl);
        mact = body & (dq.vm ? {128{1'b1}} : v0q);
        case (dq.op[2:0])
            3'b000:  mres_go = pa_w & ~pb_w;    // vmandn
            3'b001:  mres_go = pa_w &  pb_w;    // vmand
            3'b010:  mres_go = pa_w |  pb_w;    // vmor
            3'b011:  mres_go = pa_w ^  pb_w;    // vmxor
            3'b100:  mres_go = pa_w | ~pb_w;    // vmorn
            3'b101:  mres_go = ~(pa_w & pb_w);  // vmnand
            3'b110:  mres_go = ~(pa_w | pb_w);  // vmnor
            default: mres_go = ~(pa_w ^ pb_w);  // vmxnor
        endcase
        // the active set bits: their count (an adder tree), the lowest (m & -m: a carry chain)
        // and its index (an OR tree), and the bits below it (lowest - 1: all ones if none)
        pm    = pa_w & mact;
        lsb   = pm & (~pm + 128'd1);
        below = lsb - 128'd1;
        found = |pm;
        for (int b = 0; b < 7; b++) begin
            logic o;
            o = 1'b0;
            for (int i = 0; i < 128; i++) if ((i >> b) & 1) o = o | lsb[i];
            first[b] = o;
        end
        first[7] = 1'b0;
        if (!found) first = 8'hFF;
        for (int i = 0; i < 32; i++) pc4[i] = 3'(pm[4*i]) + 3'(pm[4*i+1]) + 3'(pm[4*i+2]) + 3'(pm[4*i+3]);
        for (int i = 0; i < 16; i++) pc8[i] = 4'(pc4[2*i]) + 4'(pc4[2*i+1]);
        for (int i = 0; i < 8; i++)  pc16[i] = 5'(pc8[2*i]) + 5'(pc8[2*i+1]);
        for (int i = 0; i < 4; i++)  pc32[i] = 6'(pc16[2*i]) + 6'(pc16[2*i+1]);
        popc = 8'(7'(pc32[0]) + 7'(pc32[1])) + 8'(7'(pc32[2]) + 7'(pc32[3]));
        // vmsbf (01) / vmsof (10) / vmsif (11)
        case (dq.op[1:0])
            2'b01:   msf_v = below;
            2'b10:   msf_v = lsb;
            default: msf_v = below | lsb;
        endcase
    end

    // ------------------------------------------------------------------ elementwise engine
    // S0 (k_q < nsteps): read whole registers -> s1_*; S1: pick elements, lane stage A; S2: lane
    // stage B and the write. Reductions: S1 reduces the step's elements (rtree -> red_q), S2
    // folds that into acc_q
    logic [7:0]       k_q, nsteps, i0;
    logic             s0_go, s1_v, s2_v, red_v;
    logic [7:0]       s1_i, s2_i;
    logic [127:0]     s1_wa, s1_wb, s1_wc;
    logic [LANES-1:0] s1_m, s1_act, s2_act;
    logic [4:0]       s2_rd;
    logic [7:0]       s2_od;
    logic [127:0]     mres_q;
    logic [32:0]      acc_q, red_q;
    assign nsteps = 8'((int'(dq.evl) + int'(dq.p) - 1) >> dq.lp);
    // the first step's read goes in ST_GO already (go_eng), the rest in the background
    logic       go_eng;
    logic [7:0] k_cur;
    assign go_eng = go && (dq.cls == C_AR || dq.cls == C_RED);
    assign k_cur  = go_eng ? 8'd0 : k_q;
    assign i0     = 8'(k_cur << dq.lp);
    assign s0_go  = ((bg_q && !fin_q) || go_eng) && (dq.cls == C_AR || dq.cls == C_RED) && k_cur < nsteps;

    function automatic logic [7:0] grp(input logic [7:0] i, input logic [1:0] e);  // byte of element i
        return 8'(i << e);
    endfunction
    function automatic logic [31:0] pick(input logic [127:0] w, input logic [7:0] i,
                                         input int j, input logic [1:0] e);
        int byt;
        logic [31:0] r;
        byt = (int'(grp(i, e)) & 15) + (j << e);
        r = '0;
        case (e)
            2'd0:    r[7:0]  = w[8*(byt & 15) +: 8];
            2'd1:    r[15:0] = w[8*(byt & 14) +: 16];
            default: r       = w[8*(byt & 12) +: 32];
        endcase
        return r;
    endfunction
    logic [31:0] la [LANES];
    logic [31:0] lb [LANES];
    logic [31:0] lc [LANES];
    always_comb begin
        for (int j = 0; j < LANES; j++) begin
            la[j] = pick(s1_wa, s1_i, j, dq.ea);
            lb[j] = dq.bsel == 2'd0 ? pick(s1_wb, s1_i, j, dq.eb) : bx;
            lc[j] = pick(s1_wc, s1_i, j, dq.ed);
        end
    end

    logic [31:0]      lres [LANES];
    logic [LANES-1:0] lmb, lsat;
    genvar gj;
    generate
        for (gj = 0; gj < LANES; gj++) begin : g_lane
            localparam int LW = gj < 4 ? 32 : (gj < 8 ? 16 : 8);
            rv32i_vlane #(.W(LW)) u_lane (
                .clk  (clk),
                .en   (1'b1),
                .op   (dq.op),
                .ea   (dq.ea),
                .eb   (dq.eb),
                .ed   (dq.ed),
                .es   (dq.es),
                .sa   (dq.sa),
                .sb   (dq.sb),
                .vxrm (vxrm),
                .a    (la[gj]),
                .b    (lb[gj]),
                .c    (lc[gj]),
                .m    ((dq.op == VL_MADC || dq.op == VL_MSBC) ? (s1_m[gj] && !dq.vm) : s1_m[gj]),
                .idx  (s1_i + 8'(gj)),
                .res  (lres[gj]),
                .mbit (lmb[gj]),
                .sat  (lsat[gj])
            );
        end
    endgenerate

    function automatic logic [32:0] rext(input logic [31:0] v, input logic [1:0] e, input logic s);
        case (e)
            2'd0:    return {{25{s & v[7]}},  v[7:0]};
            2'd1:    return {{17{s & v[15]}}, v[15:0]};
            default: return {s & v[31], v};
        endcase
    endfunction
    // reduction op o (funct6[2:0]; 0 for the widening sums) on 33-bit extended values
    function automatic logic [32:0] rop(input logic [2:0] o, input logic [32:0] x, input logic [32:0] y);
        case (o)
            3'd0:    return x + y;
            3'd1:    return x & y;
            3'd2:    return x | y;
            3'd3:    return x ^ y;
            3'd4:    return (x < y) ? x : y;                       // minu
            3'd6:    return (x < y) ? y : x;                       // maxu
            3'd5:    return ($signed(x) < $signed(y)) ? x : y;     // min
            default: return ($signed(x) < $signed(y)) ? y : x;     // max
        endcase
    endfunction
    function automatic logic [32:0] rid(input logic [2:0] o, input logic [1:0] e);   // identity
        int n;
        n = 8 << e;
        case (o)
            3'd1:    return {33{1'b1}};                            // and
            3'd4:    return (33'd1 << n) - 33'd1;                  // minu: all ones in SEW
            3'd5:    return (33'd1 << (n - 1)) - 33'd1;            // min: the most positive
            3'd7:    return {33{1'b1}} << (n - 1);                 // max: the most negative
            default: return '0;                                    // sum, or, xor, maxu
        endcase
    endfunction
    logic [32:0] rtree;
    always_comb begin
        rtree = rid(dq.op[2:0], dq.es);
        for (int j = 0; j < LANES; j++)
            if (s1_act[j]) rtree = rop(dq.op[2:0], rtree, rext(la[j], dq.ea, dq.sa));
    end

    // ------------------------------------------------------------------ serial engine
    // one element a cycle, the read (async) and the write in the same cycle. k_q is the
    // element (the output one, or for vcompress the input one)
    logic [31:0]  cnt_q, gidx_q;
    logic         gph_q;                    // vrgather.vv: phase 1 (gidx_q holds vs1[k])
    logic [127:0] mreg_q;                   // vcompress: vs1; viota: vs2
    logic         ser_end, ser_next, ser_w, ser_val;
    logic [7:0]   ser_o, ser_s;
    logic [31:0]  ser_d, soff;
    logic [32:0]  ssum;
    function automatic logic [31:0] ezx(input logic [31:0] v, input logic [1:0] e);
        case (e)
            2'd0:    return {24'd0, v[7:0]};
            2'd1:    return {16'd0, v[15:0]};
            default: return v;
        endcase
    endfunction
    always_comb begin
        logic act;
        soff     = dq.bsel == 2'd1 ? x1_q : bx;
        act      = dq.vm || v0q[k_q[6:0]];
        ser_o    = k_q;
        ser_s    = k_q;
        ser_val  = 1'b1;
        ser_d    = ezx(pa_4, dq.es);
        ser_end  = k_q >= dq.evl;
        ser_w    = act;
        ssum     = 33'(k_q) + 33'(soff);
        case (dq.op)
            S_UP:    ser_s = 8'(32'(k_q) - soff);
            S_DOWN:  begin ser_s = ssum[7:0]; ser_val = ssum < 33'(dq.vlmax); end
            S_UP1:   begin ser_s = k_q - 8'd1; if (k_q == 8'd0) ser_d = x1_q; end
            S_DOWN1: begin ser_s = k_q + 8'd1; if (k_q == dq.evl - 8'd1) ser_d = x1_q; end
            S_GATH:  begin ser_s = soff[7:0]; ser_val = soff < 32'(dq.vlmax); end
            S_GATHV: begin ser_s = gidx_q[7:0]; ser_val = gidx_q < 32'(dq.vlmax); end
            S_COMP:  begin ser_o = cnt_q[7:0]; ser_w = mreg_q[k_q[6:0]]; end
            S_IOTA:  ser_d = cnt_q;
            S_MVSX:  begin ser_o = '0; ser_d = x1_q; ser_w = 1'b1; ser_end = k_q != 8'd0 || dq.evl == 8'd0; end
            default: ;
        endcase
        if (!ser_val) ser_d = '0;
        ser_next = !ser_end && !(dq.op == S_GATHV && !gph_q);
        ser_w    = ser_w && ser_next && bg_q && dq.cls == C_SER;
    end

    // ------------------------------------------------------------------ divider (C_DIV)
    // one element at a time, restoring, one quotient bit a cycle (SEW cycles)
    logic        dv_busy;
    logic [5:0]  dv_n;
    logic [31:0] dv_q, dv_r, dv_d, dv_a, dv_ra;
    logic        dv_qneg, dv_rneg, dv_z, dv_ovf, dv_done;
    logic [31:0] dv_res;
    assign dv_done = bg_q && dq.cls == C_DIV && dv_busy && dv_n == 6'd0;
    always_comb begin
        if (dq.op[1]) dv_res = dv_z ? dv_ra : dv_ovf ? 32'd0 : (dv_rneg ? 32'(-dv_r) : dv_r);
        else          dv_res = dv_z ? 32'hFFFF_FFFF : dv_ovf ? dv_ra : (dv_qneg ? 32'(-dv_q) : dv_q);
    end

    // ------------------------------------------------------------------ load/store sequencer
    //   L_SKIP  strided / segment: row_q = base + vstart x row stride, one add a cycle
    //   L_ISS   one access a cycle (unless the pipeline is frozen); element li_q, field lf_q,
    //           or in word mode the aligned word holding element li_q
    //   L_LOOK, L_CHK, L_WALK   the page isn't the one translated last: look it up in the data
    //           TLB (registered), walk if it misses, fault if it has to
    typedef enum logic [2:0] {L_SKIP, L_ISS, L_LOOK, L_CHK, L_WALK} lst_t;
    lst_t        ls;
    logic [7:0]  li_q;
    logic [2:0]  lf_q;
    logic [31:0] row_q, fld_q, lva_q;
    logic        pgv_q, hit_q, pf_q;
    logic [19:0] vpn_q, ppn_q, lpa_q;
    logic [6:0]  skip_q;
    logic [1:0]  de;
    logic [31:0] ew, rstride;
    assign de      = dq.le;
    assign ew      = 32'd1 << de;
    assign rstride = dq.mop == 2'b10 ? x2_q : ((32'(dq.nf) + 32'd1) << de);

    logic        l_store, l_word, l_end, l_act, l_any, l_whole, l_mis, l_hit, l_io, l_issue, l_stop;
    logic [31:0] l_va, l_pva, l_pa, l_idx, l_w, l_firstb;
    logic [7:0]  l_iend, l_ei, l_g0;
    logic [3:0]  l_be, l_bem;
    logic [1:0]  l_j0;
    logic [4:0]  l_rf;
    logic        l_full;
    assign l_store = dq.cls == C_ST;
    assign l_word  = dq.word && (x1_q & (ew - 32'd1)) == 32'd0;
    always_comb begin
        logic [31:0] wend;
        l_rf     = dq.vd + 5'(lf_q << dq.fl);
        l_idx    = ezx(pb_4, dq.ie);
        l_end    = li_q >= dq.evl;
        l_act    = dq.vm || v0q[li_q[6:0]];
        l_firstb = x1_q + (32'(li_q) << de);
        l_w      = l_firstb & ~32'd3;
        wend     = x1_q + (32'(dq.evl) << de);
        l_iend   = 8'((l_w + 32'd4 - x1_q) >> de);
        if (l_iend > dq.evl) l_iend = dq.evl;
        for (int j = 0; j < 4; j++) begin
            logic [31:0] b;
            logic [7:0]  ei;
            b  = l_w + 32'(j);
            ei = 8'((b - x1_q) >> de);
            l_be[j] = b >= l_firstb && b < wend && (dq.vm || v0q[ei[6:0]]);
        end
        l_full = l_be == 4'b1111;
        l_j0   = l_be[0] ? 2'd0 : l_be[1] ? 2'd1 : l_be[2] ? 2'd2 : 2'd3;
        // the element access (element mode, or one element of a word that can't go whole)
        if (lf_q != 3'd0)        l_va = fld_q;
        else if (l_word)         l_va = l_firstb;
        else if (dq.mop[0])      l_va = x1_q + l_idx;
        else                     l_va = row_q;
        // what this step touches, and the address a fault reports: in word mode the first
        // active element of the word
        l_any  = l_word ? l_be != 4'd0 : l_act;
        l_pva  = l_word ? l_w + 32'(l_j0) : l_va;
        l_ei   = l_word ? 8'((l_pva - x1_q) >> de) : li_q;
        l_mis  = (de == 2'd1 && l_pva[0]) || (de == 2'd2 && l_pva[1:0] != 2'd0);
        l_hit  = !xl || (pgv_q && l_pva[31:12] == vpn_q);
        l_pa   = xl ? {ppn_q, l_va[11:0]} : l_va;
        l_io   = ((xl ? {ppn_q, l_w[11:0]} : l_w) & IO_MASK) == IO_BASE;
        // a whole word: not in the IO window (a read there may have side effects), and a store
        // only when every byte of the word is written
        l_whole = l_word && !l_io && (!l_store || l_full);
        l_stop  = lf_q == 3'd0 && irq_q;
        l_issue = st == ST_RUN && is_ls && ls == L_ISS && !l_end && !l_stop && l_any &&
                  !l_mis && l_hit && (l_whole || l_act);
        l_g0    = l_whole ? 8'(l_w + 32'(l_j0) - x1_q) : grp(li_q, de);
        l_bem   = l_whole ? (l_be >> l_j0) : (de == 2'd0 ? 4'b0001 : de == 2'd1 ? 4'b0011 : 4'b1111);
    end

    assign mo_re    = l_issue && !l_store;
    assign mo_we    = l_issue &&  l_store;
    assign mo_addr  = l_whole ? (xl ? {ppn_q, l_w[11:0]} : l_w) : l_pa;
    assign mo_wdata = pc_4;
    assign mo_f3    = l_whole ? 3'b010 : (l_store ? {1'b0, de} : (de == 2'd2 ? 3'b010 : {1'b1, de}));
    assign mo_tag   = {l_whole ? dq.vd : l_rf, l_g0[6:0], l_bem, l_whole ? l_j0 : 2'd0};
    assign d_va     = lva_q;
    assign d_st     = l_store;
    assign d_req    = st == ST_RUN && is_ls && ls == L_WALK;
    assign quiet    = !(st == ST_RUN && is_ls && ls == L_ISS);

    // ------------------------------------------------------------------ register file ports
    always_comb begin
        pa_r = dq.vs2; pa_g = '0;
        pb_r = dq.vs1; pb_g = '0;
        pc_r = dq.vd;  pc_g = '0;
        if (st == ST_RUN || bg_q) begin
            case (dq.cls)
                C_AR, C_RED: begin
                    pa_g = grp(i0, dq.ea) & 8'hF0;
                    pb_g = grp(i0, dq.eb) & 8'hF0;
                    pc_g = grp(i0, dq.ed) & 8'hF0;
                end
                C_SER: begin
                    pa_g = grp(ser_s, dq.es);
                    pb_g = grp(k_q, dq.eb);
                end
                C_DIV: begin
                    pa_g = grp(k_q, dq.es);
                    pb_g = grp(k_q, dq.es);
                end
                default: begin                      // loads/stores
                    pb_r = dq.vs2;
                    pb_g = grp(li_q, dq.ie);
                    pc_r = l_whole ? dq.vd : l_rf;
                    pc_g = l_whole ? 8'(l_w - x1_q) : grp(li_q, de);
                end
            endcase
        end
    end

    always_comb begin
        w_wide = 1'b0; w_nar = 1'b0;
        w_r    = dq.vd; w_be = '0; w_d = '0;
        w_g    = '0; w_bem = '0; w_d4 = '0;
        if (wb_we) begin
            w_nar = 1'b1;
            w_r   = wb_tag[17:13];
            w_g   = {1'b0, wb_tag[12:6]};
            w_bem = wb_tag[5:2];
            w_d4  = wb_data >> (8 * wb_tag[1:0]);
        end else if (go && dq.cls == C_MASKL) begin
            w_wide = 1'b1; w_be = '1;
            w_d    = (body & mres_go) | (~body & pc_w);
        end else if (go && dq.cls == C_MSF) begin
            w_wide = 1'b1; w_be = '1;
            w_d    = (mact & msf_v) | (~mact & pc_w);
        end else if (bg_q && dq.cls == C_AR && s2_v && !dq.md) begin
            w_wide = 1'b1;
            w_r    = s2_rd;
            for (int j = 0; j < LANES; j++) begin
                for (int b = 0; b < 4; b++) begin
                    int pos;
                    pos = int'(s2_od) + (j << dq.ed) + b;
                    if (b < (1 << dq.ed) && s2_act[j] && pos < 16) begin
                        w_be[pos]        = 1'b1;
                        w_d[8*pos +: 8]  = lres[j][8*b +: 8];
                    end
                end
            end
        end else if (fin_q && dq.md) begin
            w_wide = 1'b1; w_be = '1; w_d = mres_q;
        end else if (fin_q && dq.cls == C_RED && dq.evl != 8'd0) begin
            w_nar = 1'b1;
            w_bem = dq.ed == 2'd0 ? 4'b0001 : dq.ed == 2'd1 ? 4'b0011 : 4'b1111;
            w_d4  = acc_q[31:0];
        end else if (ser_w) begin
            w_nar = 1'b1;
            w_g   = grp(ser_o, dq.es);
            w_bem = dq.es == 2'd0 ? 4'b0001 : dq.es == 2'd1 ? 4'b0011 : 4'b1111;
            w_d4  = ser_d;
        end else if (dv_done) begin
            w_nar = 1'b1;
            w_g   = grp(k_q, dq.es);
            w_bem = dq.es == 2'd0 ? 4'b0001 : dq.es == 2'd1 ? 4'b0011 : 4'b1111;
            w_d4  = dv_res;
        end
    end

    // ------------------------------------------------------------------ sequencer
    task automatic fault(input logic [3:0] code);
        // an exception at element l_ei; a fault-only-first load past element 0 just ends there
        if (dq.ff && l_ei != 8'd0) begin
            setvl_q <= 1'b1;
            nvl_q   <= l_ei;
            nvt_q   <= vtype;
            nvill_q <= 1'b0;
        end else begin
            exc_q   <= 1'b1;
            ecode_q <= code;
            etval_q <= l_pva;
            vk_q    <= l_ei[6:0];
        end
        st <= ST_DONE;
    endtask

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st      <= ST_DEC;
            ill_q   <= 1'b0;
            exc_q   <= 1'b0;
            stop_q  <= 1'b0;
            setvl_q <= 1'b0;
            sat_q   <= 1'b0;
            s1_v    <= 1'b0;
            s2_v    <= 1'b0;
            red_v   <= 1'b0;
            dv_busy <= 1'b0;
            ls      <= L_ISS;
            pgv_q   <= 1'b0;
            irq_q   <= 1'b0;
            gph_q   <= 1'b0;
            bg_q    <= 1'b0;
            bgd_q   <= 1'b0;
            got_q   <= 1'b0;
            fin_q   <= 1'b0;
            dq      <= '0;
        end else begin
            irq_q <= irq_pend;
            if (advance || !req) begin
                st      <= ST_DEC;
                got_q   <= 1'b0;
                ill_q   <= 1'b0;
                exc_q   <= 1'b0;
                stop_q  <= 1'b0;
                setvl_q <= 1'b0;
                pgv_q   <= 1'b0;
            end else begin
                case (st)
                    ST_DEC: if (!hold) begin
                        // rs1/rs2 are only right in the first cycle EX doesn't hold (later the
                        // instruction that wrote them may have left the forwarding paths)
                        if (!got_q) begin
                            got_q <= 1'b1;
                            nx1_q <= rs1v;
                            nx2_q <= rs2v;
                        end
                        vk_q <= vstart;
                        // an interrupt or debug halt already waiting: don't start at all
                        if (irq_pend) begin
                            stop_q <= 1'b1;
                            st     <= ST_DONE;
                        end else if (!bg_q) begin      // (the engine's instruction owns dq)
                            dq    <= dn;
                            ins_q <= instr;
                            x1_q  <= got_q ? nx1_q : rs1v;
                            x2_q  <= got_q ? nx2_q : rs2v;
                            st    <= ST_GO;
                        end
                    end
                    ST_GO: begin
                        if (dq.ill) begin
                            ill_q <= 1'b1;
                            st    <= ST_DONE;
                        end else if (go) begin
                            k_q    <= '0;
                            cnt_q  <= '0;
                            gph_q  <= 1'b0;
                            sat_q  <= 1'b0;
                            mres_q <= pc_w;                          // old vd
                            acc_q  <= rext(pb_4, dq.eb, dq.sa);      // vs1[0]
                            mreg_q <= dq.op == S_COMP ? pb_w : pa_w;
                            case (dq.cls)
                                C_CFG: begin
                                    setvl_q <= 1'b1;
                                    nvl_q   <= cfg_vl;
                                    nvt_q   <= cfg_ill ? 8'd0 : cfg_vt[7:0];
                                    nvill_q <= cfg_ill;
                                    res_q   <= {24'd0, cfg_vl};
                                    st      <= ST_DONE;
                                end
                                C_MASKL, C_MSF: st <= ST_DONE;      // written this cycle
                                C_POP: begin
                                    res_q <= dq.op[0] ? (found ? {24'd0, first} : 32'hFFFF_FFFF)
                                                      : {24'd0, popc};
                                    st    <= ST_DONE;
                                end
                                C_MVXS: begin
                                    res_q <= 32'(rext(pa_4, dq.es, 1'b1));
                                    st    <= ST_DONE;
                                end
                                C_LD, C_ST: begin
                                    li_q   <= 8'(vstart);
                                    lf_q   <= '0;
                                    row_q  <= x1_q;
                                    skip_q <= vstart;
                                    ls     <= (dq.mop[0] || l_word) ? L_ISS : L_SKIP;
                                    st     <= ST_RUN;
                                end
                                C_SER: begin
                                    // vslideup starts at element OFFSET (below it nothing changes)
                                    if (dq.op == S_UP)
                                        k_q <= soff > 32'(dq.evl) ? dq.evl : soff[7:0];
                                    bg_q <= 1'b1;
                                    st   <= ST_DONE;
                                end
                                default: begin              // C_AR, C_RED, C_DIV
                                    bg_q <= 1'b1;
                                    st   <= ST_DONE;
                                end
                            endcase
                        end
                    end
                    ST_RUN: begin
                        case (dq.cls)
                            default: begin                       // loads and stores
                                case (ls)
                                    L_SKIP: begin
                                        if (skip_q == 7'd0) ls <= L_ISS;
                                        else begin
                                            row_q  <= row_q + rstride;
                                            skip_q <= skip_q - 7'd1;
                                        end
                                    end
                                    L_ISS: begin
                                        if (l_end) begin
                                            vk_q <= '0;
                                            st   <= ST_DONE;
                                        end else if (l_stop) begin
                                            stop_q <= 1'b1;
                                            vk_q   <= li_q[6:0];
                                            st     <= ST_DONE;
                                        end else if (!l_any || (!l_whole && l_hit && !l_mis && !l_act)) begin
                                            // nothing to access here: the next element (or word)
                                            li_q  <= (l_word && !l_any) ? l_iend : li_q + 8'd1;
                                            row_q <= row_q + rstride;
                                            lf_q  <= '0;
                                        end else if (l_mis) begin
                                            fault(l_store ? EXC_SMISALIGN : EXC_LMISALIGN);
                                        end else if (!l_hit) begin
                                            lva_q <= l_pva;
                                            ls    <= L_LOOK;
                                        end else if (!stall) begin
                                            // the access goes down this cycle (mo_*)
                                            if (l_whole) li_q <= l_iend;
                                            else if (!l_word && lf_q != dq.nf) begin
                                                lf_q  <= lf_q + 3'd1;
                                                fld_q <= l_va + ew;
                                            end else begin
                                                lf_q  <= '0;
                                                li_q  <= li_q + 8'd1;
                                                row_q <= row_q + rstride;
                                            end
                                        end
                                    end
                                    L_LOOK: begin
                                        hit_q <= d_hit;
                                        pf_q  <= d_pf;
                                        lpa_q <= d_pa[31:12];
                                        ls    <= L_CHK;
                                    end
                                    L_CHK: begin
                                        if (!hit_q)    ls <= L_WALK;
                                        else if (pf_q) fault(l_store ? EXC_SPAGE : EXC_LPAGE);
                                        else begin
                                            pgv_q <= 1'b1;
                                            vpn_q <= lva_q[31:12];
                                            ppn_q <= lpa_q;
                                            ls    <= L_ISS;
                                        end
                                    end
                                    L_WALK: if (d_done) begin
                                        if (d_flt == 2'd0)      ls <= L_LOOK;
                                        else if (d_flt == 2'd1) fault(l_store ? EXC_SPAGE : EXC_LPAGE);
                                        else                    fault(l_store ? EXC_SACCESS : EXC_LACCESS);
                                    end
                                    default: ls <= L_ISS;
                                endcase
                            end
                        endcase
                    end
                    default: ;
                endcase
            end
            // ---- the engine, in the background (bg_q): the instruction has retired, and the
            // next vector instruction waits in ST_DEC until it is done. fin_q: the last write
            // of a mask result or reduction
            bgd_q <= bg_q;
            // the elementwise pipeline: S0 -> S1 -> S2 (from ST_GO on, see go_eng)
            s1_v  <= s0_go;
            s2_v  <= s1_v && dq.cls == C_AR;
            red_v <= s1_v && dq.cls == C_RED;
            if (s0_go) begin
                k_q   <= k_cur + 8'd1;
                s1_i  <= i0;
                s1_wa <= pa_w;
                s1_wb <= pb_w;
                s1_wc <= pc_w;
                for (int j = 0; j < LANES; j++) begin
                    s1_m[j]   <= v0q[(int'(i0) + j) & 127];
                    s1_act[j] <= j < int'(dq.p) && (int'(i0) + j) < int'(dq.evl) &&
                                 (dq.vm || dq.mall || v0q[(int'(i0) + j) & 127]);
                end
            end
            if (s1_v) begin
                s2_i   <= s1_i;
                s2_act <= s1_act;
                s2_rd  <= dq.vd + 5'(grp(s1_i, dq.ed) >> 4);
                s2_od  <= grp(s1_i, dq.ed) & 8'd15;
                red_q  <= rtree;
            end
            if (s2_v) begin
                sat_q <= sat_q || |(lsat & s2_act);
                if (dq.md)
                    for (int j = 0; j < LANES; j++)
                        if (s2_act[j]) mres_q[(int'(s2_i) + j) & 127] <= lmb[j];
            end
            if (red_v) acc_q <= rop(dq.op[2:0], acc_q, red_q);
            if (fin_q) begin
                fin_q <= 1'b0;
                bg_q  <= 1'b0;
            end else if (bg_q) begin
                case (dq.cls)
                            C_AR, C_RED:
                                // done as the last step is in S2 (written this cycle)
                                if (k_q >= nsteps && !s0_go && !s1_v) begin
                                    bg_q  <= dq.md || dq.cls == C_RED;
                                    fin_q <= dq.md || dq.cls == C_RED;
                                end
                            C_SER: begin
                                if (dq.op == S_GATHV && !gph_q && !ser_end) begin
                                    gph_q  <= 1'b1;
                                    gidx_q <= ezx(pb_4, dq.eb);
                                end else begin
                                    gph_q <= 1'b0;
                                    if (ser_next) k_q <= k_q + 8'd1;
                                    if (dq.op == S_COMP && ser_w) cnt_q <= cnt_q + 32'd1;
                                    if (dq.op == S_IOTA && !ser_end && (dq.vm || v0q[k_q[6:0]]) &&
                                        mreg_q[k_q[6:0]]) cnt_q <= cnt_q + 32'd1;
                                end
                                if (ser_end) bg_q <= 1'b0;
                            end
                            C_DIV: begin
                                if (!dv_busy) begin
                                    if (k_q >= dq.evl) bg_q <= 1'b0;
                                    else if (!(dq.vm || v0q[k_q[6:0]])) k_q <= k_q + 8'd1;
                                    else begin
                                        logic [31:0] a, b, am, bm;
                                        logic [32:0] ax, bxx, mneg;
                                        a    = ezx(pa_4, dq.es);
                                        b    = dq.bsel == 2'd0 ? ezx(pb_4, dq.es) : bx;
                                        ax   = rext(a, dq.es, dq.sa);
                                        bxx  = rext(b, dq.es, dq.sb);
                                        mneg = rext(32'd1 << ((8 << dq.es) - 1), dq.es, 1'b1);
                                        am   = ax[32]  ? 32'(-ax)  : ax[31:0];
                                        bm   = bxx[32] ? 32'(-bxx) : bxx[31:0];
                                        dv_ra   <= ezx(a, dq.es);
                                        dv_a    <= am << (32 - (8 << dq.es));   // top bit first
                                        dv_d    <= bm;
                                        dv_qneg <= ax[32] ^ bxx[32];
                                        dv_rneg <= ax[32];
                                        dv_z    <= bxx == 33'd0;
                                        dv_ovf  <= dq.sa && ax == mneg && bxx == {33{1'b1}};
                                        dv_q    <= '0;
                                        dv_r    <= '0;
                                        dv_n    <= 6'(8 << dq.es);
                                        dv_busy <= 1'b1;
                                    end
                                end else if (dv_n != 6'd0) begin
                                    logic [32:0] t;
                                    t = {dv_r, dv_a[31]} - {1'b0, dv_d};
                                    if (!t[32]) begin dv_r <= t[31:0];               dv_q <= {dv_q[30:0], 1'b1}; end
                                    else        begin dv_r <= {dv_r[30:0], dv_a[31]}; dv_q <= {dv_q[30:0], 1'b0}; end
                                    dv_a <= dv_a << 1;
                                    dv_n <= dv_n - 6'd1;
                                end else begin
                                    dv_busy <= 1'b0;            // written this cycle (dv_done)
                                    k_q     <= k_q + 8'd1;
                                end
                            end
                    default: bg_q <= 1'b0;
                endcase
            end
        end
    end
endmodule
