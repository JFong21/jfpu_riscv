// F extension arithmetic: IEEE 754 single precision (docs/f_extension.md)
//
// One operation at a time, over several cycles, while the F instruction waits in EX (busy, the
// way rv32i_mdu works). The floating-point registers are not in here: rv32i_datapath reads
// them and hands this unit the raw operands (a, b, c, and ia, rs1 from the integer side), and
// writes the result where it belongs when the instruction retires. So this module is pure
// arithmetic, and its testbench (tb/tb_rv32i_fpu.cpp) checks it against Berkeley SoftFloat.
//
// Everything follows the RISC-V F extension: all five rounding modes (rm is already resolved:
// rv32i_datapath swaps in frm for the dynamic mode, and never asks for 5-7), the five flags
// (NV DZ OF UF NX, fflags' order), subnormals in and out, tininess detected after rounding,
// every NaN result the canonical 0x7fc00000, fmin/fmax as IEEE 754-2019 minimumNumber /
// maximumNumber (a NaN loses to a number, -0 < +0), feq quiet and flt/fle signaling, and
// fused multiply-add with a single rounding (and NV for inf * 0 even when c is a quiet NaN).
//
// The datapath, cycle by cycle (S is the cycle the operands are latched):
//
//   S+1  UNP   unpack the three operands (after the op's own sign and operand choices below),
//              normalize subnormal significands (so every nonzero significand has its top bit
//              set and the exponent goes below -126), and decide the special cases (NaN,
//              infinity, zero) outright. The one-cycle operations finish here: sign injection,
//              min/max, compares, fclass, the moves.
//   fused multiply-add (fadd/fsub as a * 1.0 + b, fmul as a * b + 0):
//   S+2  MUL   P = ma * mb (24 x 24 -> 48 bits, the DSP48s); in parallel the addend c is
//              lined up against P in a 76-bit window, shifted right by its exponent difference
//              (the bits that fall off are kept as one sticky bit)
//   S+3  ADD   P + C or |P - C| (both differences are computed and the positive one kept)
//   S+4  NORM  count the leading zeros and shift the top bit up to bit 77
//   S+5  DEN   a result below the normal range is shifted right again to the subnormal
//              position; tininess (after rounding) is worked out here
//   S+6  RND   round to 24 bits in the requested mode, pack, overflow and the flags
//   S+7        result (busy has dropped)
//   fdiv / fsqrt: UNP, then 13 cycles of 2 quotient (or root) bits each (restoring division,
//              digit-by-digit square root, 26 bits: 24 + guard + one more for sticky), then
//              NORM, DEN, RND as above
//   fcvt.s.w(u): UNP takes |rs1|, then NORM, DEN, RND
//   fcvt.w(u).s: UNP, CVT1 (shift the significand to an integer plus guard and sticky),
//              CVT2 (round, saturate, NV/NX)
//
// So busy lasts 2 cycles for the one-cycle ops (and for any special-case operand: a NaN,
// infinity or zero decided in UNP), 7 for fma/fadd/fsub/fmul, 5 for fcvt.s.w(u), 4 for
// fcvt.w(u).s and 18 for fdiv/fsqrt; the instruction spends one more cycle in EX than that
// (fadd: 8 cycles in EX, 7 more than an add).
//
// Why the window is 76 bits: P has its top bit at 46 or 47 (both significands are normalized).
// C sits at bits 75:52 when it is the bigger one (its shift is clamped at 0: P is then at least
// 4 bits below C's last bit, and only P's sign and that it is nonzero can still matter, which
// the clamped position keeps), and anything shifted below bit 0 only ever happens when P is
// far bigger, so its round bit is far above the sticky bit. The sum needs no more than that.
//
// RV32I_FPU_ALTOPS (formal only): the arithmetic paths (fma family, div, sqrt, the converts)
// return a cheap function of their operands (whatever the operands, special values too) and
// take fewer cycles, so a bounded property check can model them and reach past them
// (rv32i_isa_formal); the one-cycle operations stay exact. The real arithmetic is
// checked in simulation (tb_rv32i_fpu, riscv-tests rv32uf) and, where that is practical, by
// formal/fpu.sby.

module rv32i_fpu import rv32i_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,

    input  logic        req,        // EX holds a valid F instruction for this unit
    input  logic        hold,       // frozen (mem_stall), operands not in (load_use, an flw
                                    // still on its way to a source): don't start
    input  logic        advance,    // ID/EX loads something new this cycle: forget the result
    input  logic [4:0]  op,         // FPU_* (rv32i_pkg)
    input  logic [2:0]  rm,         // resolved rounding mode, 0-4
    input  logic [31:0] a,          // rs1, rs2, rs3 from the floating-point registers
    input  logic [31:0] b,
    input  logic [31:0] c,
    input  logic [31:0] ia,         // rs1 from the integer registers, after forwarding

    output logic        busy,       // EX must hold: no result yet
    output logic [31:0] result,     // valid once busy has dropped, until advance
    output logic [4:0]  flags       // NV DZ OF UF NX, with result
);

    localparam logic [31:0] QNAN = 32'h7FC0_0000;

    typedef enum logic [3:0] {
        S_IDLE, S_UNP, S_MUL, S_ADD, S_ITER, S_NORM, S_DEN, S_RND, S_CVT1, S_CVT2, S_DONE
    } st_t;
    st_t st;

    logic        done_q;
    logic        start;
    assign busy  = req && !done_q;
    assign start = req && st == S_IDLE && !done_q && !hold;

    // ------------------------------------------------------------ operands, latched at start
    logic [4:0]  op_q;
    logic [2:0]  rm_q;
    logic [31:0] a_q, b_q, c_q, ia_q;
    logic [31:0] result_q;
    logic [4:0]  flags_q;
    assign result = result_q;
    assign flags  = flags_q;

    // ------------------------------------------------------------ helpers
    function automatic logic [4:0] lzc24(input logic [23:0] v);
        lzc24 = 5'd24;
        for (int i = 0; i < 24; i++) if (v[i]) lzc24 = 5'(23 - i);
    endfunction
    function automatic logic [6:0] lzc78(input logic [77:0] v);
        lzc78 = 7'd78;
        for (int i = 0; i < 78; i++) if (v[i]) lzc78 = 7'(77 - i);
    endfunction

    // round-up decision: mode, sign, lsb, guard, sticky
    function automatic logic rnd_up(input logic [2:0] m, input logic s, input logic l,
                                    input logic g, input logic k);
        case (m)
            3'd0:    return g && (k || l);       // RNE
            3'd1:    return 1'b0;                // RTZ
            3'd2:    return s && (g || k);       // RDN
            3'd3:    return !s && (g || k);      // RUP
            default: return g;                   // RMM
        endcase
    endfunction

    // one operand, unpacked: class bits, and the significand normalized (top bit at 23) with
    // the unbiased exponent to match (-149 .. 127)
    typedef struct packed {
        logic              s;
        logic              zero, sub, inf, nan, snan;
        logic signed [11:0] e;
        logic [23:0]       m;
    } unp_t;

    function automatic unp_t unpack(input logic [31:0] x);
        unp_t u;
        logic [4:0] lz;
        u.s    = x[31];
        u.zero = x[30:23] == 8'd0  && x[22:0] == 23'd0;
        u.sub  = x[30:23] == 8'd0  && x[22:0] != 23'd0;
        u.inf  = x[30:23] == 8'hFF && x[22:0] == 23'd0;
        u.nan  = x[30:23] == 8'hFF && x[22:0] != 23'd0;
        u.snan = u.nan && !x[22];
        lz     = lzc24({1'b0, x[22:0]});           // 1..24 for a subnormal
        if (x[30:23] != 8'd0) begin
            u.e = 12'($signed({4'b0, x[30:23]})) - 12'sd127;
            u.m = {1'b1, x[22:0]};
        end else begin
            u.e = -12'sd126 - 12'($signed({7'b0, lz}));   // frac * 2^-149, top bit at 23-lz
            u.m = {1'b0, x[22:0]} << lz;
        end
        return u;
    endfunction

    function automatic logic [31:0] fclass(input logic [31:0] x);
        unp_t u;
        u = unpack(x);
        fclass = '0;
        fclass[0] = u.s && u.inf;
        fclass[1] = u.s && !u.inf && !u.nan && !u.zero && !u.sub;
        fclass[2] = u.s && u.sub;
        fclass[3] = u.s && u.zero;
        fclass[4] = !u.s && u.zero;
        fclass[5] = !u.s && u.sub;
        fclass[6] = !u.s && !u.inf && !u.nan && !u.zero && !u.sub;
        fclass[7] = !u.s && u.inf;
        fclass[8] = u.snan;
        fclass[9] = u.nan && !u.snan;
    endfunction

    // a < b on non-NaN values, with -0 < +0 (the order fmin/fmax use)
    function automatic logic lt_tot(input logic [31:0] x, input logic [31:0] y);
        if (x[31] != y[31]) return x[31];
        if (!x[31])         return x[30:0] < y[30:0];
        return x[30:0] > y[30:0];
    endfunction

    // ------------------------------------------------------------ UNP
    // the fused multiply-add family as X * Y + Z:
    //   fadd a*1+b, fsub a*1-b, fmul a*b+0 (a zero of the product's sign: adds nothing, and
    //   never decides a zero's sign), fmadd a*b+c, fmsub a*b-c, fnmsub -(a*b)+c, fnmadd -(a*b)-c
    logic        is_fma, is_div, is_sqrt;
    logic [31:0] xo, yo, zo;
    unp_t        ux, uy, uz;
    always_comb begin
        is_fma  = op_q inside {FPU_ADD, FPU_SUB, FPU_MUL, FPU_MADD, FPU_MSUB, FPU_NMSUB, FPU_NMADD};
        is_div  = op_q == FPU_DIV;
        is_sqrt = op_q == FPU_SQRT;
        xo = a_q;
        yo = b_q;
        zo = c_q;
        case (op_q)
            FPU_ADD:   begin yo = 32'h3F80_0000; zo = b_q; end
            FPU_SUB:   begin yo = 32'h3F80_0000; zo = {~b_q[31], b_q[30:0]}; end
            FPU_MUL:   zo = {a_q[31] ^ b_q[31], 31'd0};
            FPU_MSUB:  zo = {~c_q[31], c_q[30:0]};
            FPU_NMSUB: xo = {~a_q[31], a_q[30:0]};
            FPU_NMADD: begin xo = {~a_q[31], a_q[30:0]}; zo = {~c_q[31], c_q[30:0]}; end
            default: ;
        endcase
        ux = unpack(xo);
        uy = unpack(yo);
        uz = unpack(zo);
    end

    // special cases (and the one-cycle operations): sp_v means the result is decided here
    logic        sp_v;
    logic [31:0] sp_r;
    logic [4:0]  sp_f;
    logic        sgn_p;
    logic        any_nan, any_snan, inf_zero;
    always_comb begin
        sp_v = 1'b0;
        sp_r = '0;
        sp_f = '0;
        sgn_p    = ux.s ^ uy.s;
        any_nan  = ux.nan || uy.nan || uz.nan;
        any_snan = ux.snan || uy.snan || uz.snan;
        inf_zero = (ux.inf && uy.zero) || (ux.zero && uy.inf);
        case (op_q)
            FPU_ADD, FPU_SUB, FPU_MUL, FPU_MADD, FPU_MSUB, FPU_NMSUB, FPU_NMADD: begin
                if (any_nan || inf_zero) begin
                    sp_v = 1'b1; sp_r = QNAN; sp_f[4] = any_snan || inf_zero;
                end else if (ux.inf || uy.inf) begin
                    sp_v = 1'b1;
                    if (uz.inf && uz.s != sgn_p) begin sp_r = QNAN; sp_f[4] = 1'b1; end
                    else sp_r = {sgn_p, 8'hFF, 23'd0};
                end else if (uz.inf) begin
                    sp_v = 1'b1; sp_r = zo;
                end else if (ux.zero || uy.zero) begin
                    sp_v = 1'b1;
                    if (!uz.zero)          sp_r = zo;
                    else if (uz.s == sgn_p) sp_r = {sgn_p, 31'd0};
                    else                   sp_r = {rm_q == 3'd2, 31'd0};
                end
            end
            FPU_DIV: begin
                if (ux.nan || uy.nan) begin
                    sp_v = 1'b1; sp_r = QNAN; sp_f[4] = ux.snan || uy.snan;
                end else if ((ux.inf && uy.inf) || (ux.zero && uy.zero)) begin
                    sp_v = 1'b1; sp_r = QNAN; sp_f[4] = 1'b1;
                end else if (ux.inf) begin
                    sp_v = 1'b1; sp_r = {sgn_p, 8'hFF, 23'd0};
                end else if (uy.zero) begin
                    sp_v = 1'b1; sp_r = {sgn_p, 8'hFF, 23'd0}; sp_f[3] = 1'b1;
                end else if (ux.zero || uy.inf) begin
                    sp_v = 1'b1; sp_r = {sgn_p, 31'd0};
                end
            end
            FPU_SQRT: begin
                if (ux.nan) begin
                    sp_v = 1'b1; sp_r = QNAN; sp_f[4] = ux.snan;
                end else if (ux.zero) begin
                    sp_v = 1'b1; sp_r = a_q;
                end else if (ux.s) begin
                    sp_v = 1'b1; sp_r = QNAN; sp_f[4] = 1'b1;
                end else if (ux.inf) begin
                    sp_v = 1'b1; sp_r = a_q;
                end
            end
            FPU_SGNJ:  begin sp_v = 1'b1; sp_r = {b_q[31], a_q[30:0]}; end
            FPU_SGNJN: begin sp_v = 1'b1; sp_r = {~b_q[31], a_q[30:0]}; end
            FPU_SGNJX: begin sp_v = 1'b1; sp_r = {a_q[31] ^ b_q[31], a_q[30:0]}; end
            FPU_MIN, FPU_MAX: begin
                sp_v = 1'b1;
                sp_f[4] = ux.snan || uy.snan;
                if (ux.nan && uy.nan) sp_r = QNAN;
                else if (ux.nan)      sp_r = b_q;
                else if (uy.nan)      sp_r = a_q;
                else                  sp_r = (lt_tot(a_q, b_q) ^ (op_q == FPU_MAX)) ? a_q : b_q;
            end
            FPU_EQ: begin
                sp_v = 1'b1;
                sp_f[4] = ux.snan || uy.snan;
                sp_r = {31'd0, !ux.nan && !uy.nan && (a_q == b_q || (ux.zero && uy.zero))};
            end
            FPU_LT: begin
                sp_v = 1'b1;
                sp_f[4] = ux.nan || uy.nan;
                sp_r = {31'd0, !ux.nan && !uy.nan && !(ux.zero && uy.zero) && lt_tot(a_q, b_q)};
            end
            FPU_LE: begin
                sp_v = 1'b1;
                sp_f[4] = ux.nan || uy.nan;
                sp_r = {31'd0, !ux.nan && !uy.nan &&
                               ((ux.zero && uy.zero) || a_q == b_q || lt_tot(a_q, b_q))};
            end
            FPU_CLASS: begin sp_v = 1'b1; sp_r = fclass(a_q); end
            FPU_MVXW:  begin sp_v = 1'b1; sp_r = a_q; end
            FPU_MVWX:  begin sp_v = 1'b1; sp_r = ia_q; end
            FPU_CVTSW, FPU_CVTSWU: begin
                if (ia_q == 32'd0) begin sp_v = 1'b1; sp_r = 32'd0; end
            end
            default: ;          // fcvt.w(u).s: CVT1/CVT2 handle NaN and infinity themselves
        endcase
    end

    // ------------------------------------------------------------ registers between stages
    logic                sx_q, sp_q, sz_q, zz_q, sub_q;
    logic signed [11:0]  ex_q, ey_q, ez_q;
    logic [23:0]         mx_q, my_q, mz_q;
    logic                xnan_q, xinf_q;      // fcvt.w.s

    // MUL -> ADD
    logic [47:0]         prod_q;
    logic [75:0]         zw_q;
    logic                zs_q;
    logic signed [11:0]  base_q;              // ADD/NORM: the exponent of bit 1 of mag (see NORM)
    // ADD -> NORM, ITER -> NORM
    logic [77:0]         mag_q;
    logic                sr_q;                // the result's sign
    logic                zr_q;                // an exact zero (cancellation): sign by the rule
    // NORM -> DEN
    logic [77:0]         mn_q;
    logic signed [11:0]  en_q;
    // DEN -> RND
    logic [77:0]         md_q;
    logic [8:0]          eb_q;                // biased exponent - 1 (0 for a subnormal)
    logic                tiny_q;
    // ITER (div / sqrt)
    logic [4:0]          it_cnt;
    logic [26:0]         rem_q;               // div: remainder; sqrt: remainder
    logic [24:0]         dvs_q;               // div: divisor
    logic [25:0]         quo_q;               // quotient / root bits so far
    logic [51:0]         rad_q;               // sqrt: radicand bits still to bring down
    // CVT1 -> CVT2
    logic [32:0]         ci_q;
    logic                cg_q, cs_q, cbig_q;

    // ------------------------------------------------------------ MUL / align (comb)
    logic signed [11:0]  sh_c;
    logic [99:0]         zsh_full;
    logic [75:0]         zw_c;
    logic                zs_c;
    logic signed [11:0]  base_c;
    logic [6:0]          sh7;
    always_comb begin
        sh_c   = ex_q + ey_q - ez_q + 12'sd29;
        sh7    = (sh_c > 12'sd76) ? 7'd76 : 7'(sh_c);
        zsh_full = {mz_q, 76'd0} >> sh7;         // C at bits 99:76 of a 100-bit field, then down
        if (zz_q) begin
            zw_c   = '0;
            zs_c   = 1'b0;
            base_c = ex_q + ey_q - 12'sd46;
        end else if (sh_c <= 12'sd0) begin
            zw_c   = {mz_q, 52'd0};
            zs_c   = 1'b0;
            base_c = ez_q - 12'sd75;
        end else begin
            zw_c   = zsh_full[99:24];
            zs_c   = |zsh_full[23:0] || (sh_c > 12'sd76);
            base_c = ex_q + ey_q - 12'sd46;
        end
    end

    // ------------------------------------------------------------ ADD (comb)
    // window bit k -> bit k+1 of these, bit 0 is C's sticky
    logic [77:0] pa_c, za_c, sum_c, d1_c, d2_c, mag_c;
    logic        neg_c, sr_c, zr_c;
    always_comb begin
        pa_c  = {29'd0, prod_q, 1'b0};
        za_c  = {1'b0, zw_q, zs_q};
        sum_c = pa_c + za_c;
        d1_c  = pa_c - za_c;
        d2_c  = za_c - pa_c;
        neg_c = sub_q && (za_c > pa_c);
        mag_c = !sub_q ? sum_c : (neg_c ? d2_c : d1_c);
        sr_c  = neg_c ? sz_q : sp_q;
        zr_c  = sub_q && (pa_c == za_c);
    end

    // ------------------------------------------------------------ NORM (comb)
    // mag's bit 0 has exponent base - 1, so its top bit k = 77 - lz is 2^(base - 1 + k)
    logic [6:0]          lz_c;
    always_comb lz_c = lzc78(mag_q);

    // ------------------------------------------------------------ DEN (comb)
    logic [5:0]  dd_c;
    logic [77:0] md_c;
    logic        dj_c, tiny_c;
    logic signed [11:0] dsh;
    always_comb begin
        dsh  = -12'sd126 - en_q;
        dd_c = (en_q >= -12'sd126) ? 6'd0 : (dsh > 12'sd26) ? 6'd26 : 6'(dsh);
        md_c = mn_q >> dd_c;
        dj_c = |(mn_q & ~({78{1'b1}} << dd_c));
        // tiny after rounding: below 2^-126 even once rounded to 24 bits as if the exponent
        // went on down (only 2^-127 <= x < 2^-126 can round up out of it)
        tiny_c = (en_q < -12'sd127) ||
                 (en_q == -12'sd127 && !(&mn_q[77:54] &&
                                          rnd_up(rm_q, sr_q, mn_q[54], mn_q[53], |mn_q[52:0])));
    end

    // ------------------------------------------------------------ RND (comb)
    logic        g_r, k_r, up_r, ovf_r;
    logic [24:0] m25_r;
    logic [34:0] pk_r;
    logic [31:0] rnd_res;
    logic [4:0]  rnd_fl;
    always_comb begin
        g_r   = md_q[53];
        k_r   = |md_q[52:0];
        up_r  = rnd_up(rm_q, sr_q, md_q[54], g_r, k_r);
        m25_r = {1'b0, md_q[77:54]} + {24'd0, up_r};
        pk_r  = {3'd0, eb_q, 23'd0} + {10'd0, m25_r};
        ovf_r = pk_r[34:23] >= 12'd255;
        rnd_fl = {1'b0, 1'b0, ovf_r, tiny_q && (g_r || k_r), g_r || k_r || ovf_r};
        if (ovf_r) begin
            // RNE/RMM: infinity; RTZ: the largest finite; RDN/RUP: whichever is toward the mode
            if (rm_q == 3'd1 || (rm_q == 3'd2 && !sr_q) || (rm_q == 3'd3 && sr_q))
                rnd_res = {sr_q, 31'h7F7F_FFFF};
            else
                rnd_res = {sr_q, 8'hFF, 23'd0};
        end else
            rnd_res = {sr_q, pk_r[30:0]};
    end

    // ------------------------------------------------------------ ITER (comb): 2 steps
    // division, restoring: q = rem >= dvs; rem = (rem - q*dvs) << 1 (rem < 2*dvs < 2^26)
    // square root, digit by digit: t = rem*4 + the next two radicand bits; q = t >= root*4 + 1;
    // rem = t - q*(root*4 + 1) (rem <= 2*root < 2^27, t < 2^29)
    logic [26:0] r1, r2;
    logic [28:0] t1, t2, tr1, tr2, s1, s2;
    logic        q1, q2;
    logic [51:0] rad1;
    always_comb begin
        rad1 = rad_q << 2;
        tr1  = {1'b0, quo_q, 2'b01};
        tr2  = '0;
        t1   = {rem_q, rad_q[51:50]};
        t2   = '0;
        s1   = '0;
        s2   = '0;
        if (is_div) begin
            q1 = rem_q >= {2'b0, dvs_q};
            r1 = (q1 ? rem_q - {2'b0, dvs_q} : rem_q) << 1;
            q2 = r1 >= {2'b0, dvs_q};
            r2 = (q2 ? r1 - {2'b0, dvs_q} : r1) << 1;
        end else begin
            q1 = t1 >= tr1;
            s1 = q1 ? t1 - tr1 : t1;
            t2 = {s1[26:0], rad1[51:50]};
            tr2 = {1'b0, quo_q[24:0], q1, 2'b01};
            q2 = t2 >= tr2;
            s2 = q2 ? t2 - tr2 : t2;
            r1 = s1[26:0];
            r2 = s2[26:0];
        end
    end

    // ------------------------------------------------------------ CVT1 (comb): to integer
    // the significand as m * 2^(e - 23); (m << 33) >> (55 - e) keeps one fraction bit (the
    // guard) under the integer, for e <= 31
    logic [56:0] cy_c;
    logic [6:0]  csh;
    logic        cbig_c, cst_c;
    always_comb begin
        cbig_c = xnan_q || xinf_q || ex_q > 12'sd31;
        csh    = (ex_q < -12'sd2) ? 7'd57 : 7'(12'sd55 - ex_q);
        cy_c   = {mx_q, 33'd0} >> csh;
        cst_c  = |({mx_q, 33'd0} & ~({57{1'b1}} << csh));
    end

    // ------------------------------------------------------------ CVT2 (comb)
    logic        cup;
    logic [32:0] cr;
    logic        cvalid, csgn;
    logic [31:0] cres;
    always_comb begin
        csgn   = op_q == FPU_CVTWS;
        cup    = rnd_up(rm_q, sx_q, ci_q[0], cg_q, cs_q);
        cr     = ci_q + {32'd0, cup};
        if (cbig_q)    cvalid = 1'b0;
        else if (csgn) cvalid = sx_q ? (cr <= 33'h0_8000_0000) : (cr <= 33'h0_7FFF_FFFF);
        else           cvalid = sx_q ? (cr == 33'd0)           : (cr <= 33'h0_FFFF_FFFF);
        if (cvalid)
            cres = sx_q ? -cr[31:0] : cr[31:0];
        else if (csgn)
            cres = (sx_q && !xnan_q) ? 32'h8000_0000 : 32'h7FFF_FFFF;
        else
            cres = (sx_q && !xnan_q) ? 32'h0000_0000 : 32'hFFFF_FFFF;
    end

`ifdef RV32I_FPU_ALTOPS
    // formal stand-ins (see the header): a cheap function of the operands, quicker
    logic [31:0] alt_r;
    assign alt_r = a_q ^ {b_q[15:0], b_q[31:16]} ^ c_q ^ ia_q ^ {27'd0, op_q};
    logic        alt_op;          // the ops that get the stand-in (the rest stay exact)
    assign alt_op = op_q <= FPU_SQRT || (op_q >= FPU_CVTWS && op_q <= FPU_CVTSWU);
`endif

    // ------------------------------------------------------------ the sequence
    // the operands are taken every cycle the unit waits, so the last take is the one at start:
    // their enable needn't wait for hold (mem_stall), which would put that stall in front of
    // about a hundred flops
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            op_q <= '0;
            rm_q <= '0;
            a_q  <= '0;
            b_q  <= '0;
            c_q  <= '0;
            ia_q <= '0;
        end else if (st == S_IDLE && !done_q) begin
            op_q <= op;
            rm_q <= rm;
            a_q  <= a;
            b_q  <= b;
            c_q  <= c;
            ia_q <= ia;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st       <= S_IDLE;
            done_q   <= 1'b0;
            result_q <= '0;
            flags_q  <= '0;
            it_cnt   <= '0;
        end else if (advance) begin
            st     <= S_IDLE;
            done_q <= 1'b0;
        end else if (start) begin
            st <= S_UNP;
        end else begin
            case (st)
                S_UNP: begin
`ifdef RV32I_FPU_ALTOPS
                    // formal: arithmetic is the stand-in whatever the operands, and quicker
                    // (fma family and fcvt.s.w 3 cycles busy, div/sqrt 5, fcvt.w.s 4), so a
                    // bounded check reaches past it
                    if (alt_op) begin
                        if (is_div || is_sqrt) begin st <= S_ITER; it_cnt <= 5'd2; end
                        else if (op_q == FPU_CVTWS || op_q == FPU_CVTWUS) st <= S_CVT1;
                        else st <= S_RND;
                    end else
`endif
                    if (sp_v) begin
                        result_q <= sp_r;
                        flags_q  <= sp_f;
                        st       <= S_DONE;
                        done_q   <= 1'b1;
                    end else if (is_fma) st <= S_MUL;
                    else if (is_div || is_sqrt) begin
                        st     <= S_ITER;
                        it_cnt <= 5'd13;
                    end else if (op_q == FPU_CVTWS || op_q == FPU_CVTWUS) st <= S_CVT1;
                    else st <= S_NORM;                      // fcvt.s.w(u)
                end
                S_MUL:  st <= S_ADD;
                S_ADD:  st <= S_NORM;
                S_ITER: begin
                    it_cnt <= it_cnt - 5'd1;
`ifdef RV32I_FPU_ALTOPS
                    if (it_cnt == 5'd1) st <= S_RND;
`else
                    if (it_cnt == 5'd1) st <= S_NORM;
`endif
                end
                S_NORM: st <= S_DEN;
                S_DEN:  st <= S_RND;
                S_RND: begin
                    st     <= S_DONE;
                    done_q <= 1'b1;
`ifdef RV32I_FPU_ALTOPS
                    result_q <= alt_r;
                    flags_q  <= alt_r[4:0];
`else
                    result_q <= zr_q ? {sr_q, 31'd0} : rnd_res;
                    flags_q  <= zr_q ? 5'd0 : rnd_fl;
`endif
                end
                S_CVT1: st <= S_CVT2;
                S_CVT2: begin
                    st       <= S_DONE;
                    done_q   <= 1'b1;
`ifdef RV32I_FPU_ALTOPS
                    result_q <= alt_r;
                    flags_q  <= {alt_r[4], 3'd0, alt_r[0]};
`else
                    result_q <= cres;
                    flags_q  <= {!cvalid, 3'd0, cvalid && (cg_q || cs_q)};
`endif
                end
                default: ;
            endcase
        end
    end

    // datapath registers (no reset needed: every one is written before it is read)
    always_ff @(posedge clk) begin
        if (st == S_UNP) begin
            sx_q   <= ux.s;   ex_q <= ux.e;   mx_q <= ux.m;
            ey_q   <= uy.e;   my_q <= uy.m;
            sz_q   <= uz.s;   ez_q <= uz.e;   mz_q <= uz.m;
            zz_q   <= uz.zero;
            sp_q   <= sgn_p;
            sub_q  <= !uz.zero && (uz.s != sgn_p);
            xnan_q <= ux.nan;
            xinf_q <= ux.inf;
            zr_q   <= 1'b0;
            if (is_div) begin
                // numerator >= divisor, so the quotient's top bit is 1 (bit 25 of 26)
                rem_q  <= (ux.m >= uy.m) ? {3'b0, ux.m} : {2'b0, ux.m, 1'b0};
                dvs_q  <= {1'b0, uy.m};
                quo_q  <= '0;
                sr_q   <= sgn_p;
                // quotient 1.q * 2^e: e = ex - ey (one less if the numerator was doubled);
                // NORM finds the top at 77, so base = e - 76
                base_q <= ux.e - uy.e - ((ux.m >= uy.m) ? 12'sd0 : 12'sd1) - 12'sd76;
            end else if (is_sqrt) begin
                // even exponent: m (or 2m) * 2^e, root = sqrt(M * 2^27) with 26 bits
                rem_q  <= '0;
                quo_q  <= '0;
                rad_q  <= ux.e[0] ? {1'b0, ux.m, 27'd0} << 1 : {1'b0, ux.m, 27'd0};
                sr_q   <= 1'b0;
                base_q <= ((ux.e[0] ? ux.e - 12'sd1 : ux.e) >>> 1) - 12'sd76;
            end else begin
                // fcvt.s.w(u): |rs1| with bit 0 at exponent 0 (base 1)
                mag_q  <= {46'd0, (op_q == FPU_CVTSW && ia_q[31]) ? -ia_q : ia_q};
                sr_q   <= op_q == FPU_CVTSW && ia_q[31];
                base_q <= 12'sd1;
            end
        end
        if (st == S_MUL) begin
            prod_q <= mx_q * my_q;
            zw_q   <= zw_c;
            zs_q   <= zs_c;
            base_q <= base_c;
        end
        if (st == S_ADD) begin
            mag_q <= mag_c;
            sr_q  <= sr_c;
            zr_q  <= zr_c;
            if (zr_c) sr_q <= rm_q == 3'd2;           // x - x is +0, -0 rounding down
        end
        if (st == S_ITER) begin
            rem_q <= r2;
            quo_q <= {quo_q[23:0], q1, q2};
            rad_q <= rad1 << 2;
            if (it_cnt == 5'd1)
                // 26 bits, top at 77; anything left over is sticky, below the guard
                mag_q <= {quo_q[23:0], q1, q2, (r2 != 27'd0), 51'd0};
        end
        if (st == S_NORM) begin
            mn_q <= mag_q << lz_c;
            en_q <= base_q + 12'sd76 - 12'($signed({5'b0, lz_c}));
        end
        if (st == S_DEN) begin
            md_q   <= {md_c[77:1], md_c[0] | dj_c};
            eb_q   <= (en_q >= -12'sd126) ? 9'(en_q + 12'sd126) : 9'd0;
            tiny_q <= tiny_c;
        end
        if (st == S_CVT1) begin
            ci_q   <= cy_c[33:1];
            cg_q   <= cy_c[0];
            cs_q   <= cst_c;
            cbig_q <= cbig_c;
        end
    end

endmodule
