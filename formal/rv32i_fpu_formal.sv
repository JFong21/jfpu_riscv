// Formal checks of rv32i_fpu on its own (formal/fpu.sby, docs/f_extension.md)
//
// The unit is driven the way rv32i_datapath drives it, by free inputs: req, hold and advance
// whenever the solver likes (advance mid-operation is a flush), and op, rm, a, b, c, ia
// changing every cycle (the unit must use what it latched at its start). The harness
// records the operation as it starts (dut.start) and, when it finishes (busy drops), checks
// the result and flags against the IEEE 754 / RISC-V F spec, written out below in a
// different way from the RTL (sortable integer keys for the compares, fixed point and
// remainder comparisons for the conversions), for every input:
//
//   exact      sign injection, fmin/fmax, feq/flt/fle, fclass, fmv.x.w / fmv.w.x:
//              result and flags (task fpu_exact)
//   cvt_w      fcvt.w.s and fcvt.wu.s in all five rounding modes: the integer, NV and NX
//              (saturation for NaN, infinities and out-of-range values; task fpu_cvtw)
//   cvt_s      fcvt.s.w and fcvt.s.wu in all five rounding modes: the float and NX
//              (task fpu_cvts)
//   special    for the arithmetic (fadd ... fnmadd, fdiv, fsqrt): every NaN result is the
//              canonical one, an operation with a NaN operand returns it, NV exactly when the
//              spec says (sNaN, inf - inf, 0 * inf even with a quiet NaN addend, 0/0, inf/inf,
//              sqrt of a negative), DZ for x/0, infinities and signed zeros where the spec
//              puts them, and x - x = +0 (-0 rounding down) for finite x (task fpu_special)
//   protocol   busy lasts at most 18 cycles from the start (hold not counted), the result
//              and flags stay put until advance, and a flushed operation leaves nothing behind
//              (every task)
//
// Not here: rounding of the general add/multiply/fma/divide/square-root results. Proving a
// 24x24 multiplier or a divider against a second one is beyond an SMT solver (formal.md);
// those are checked against Berkeley SoftFloat in simulation (tb_rv32i_fpu: TestFloat's
// generator at level 1 for all five modes, plus random and corner cases, 31.9M checks).

module rv32i_fpu_formal import rv32i_pkg::*; #(
    parameter bit CHK_EXACT   = 1,
    parameter bit CHK_CVTW    = 1,
    parameter bit CHK_CVTS    = 1,
    parameter bit CHK_SPECIAL = 1,
    parameter int OPS         = 0    // 0 any op, 1 exact ones, 2 fcvt.w(u).s, 3 fcvt.s.w(u),
                                     // 4 fma family, 5 fdiv/fsqrt (keeps each task's cone small)
)(
    input logic        clk,
    input logic        req_in,
    input logic        hold_in,
    input logic        adv_in,
    input logic [4:0]  op_in,
    input logic [2:0]  rm_in,
    input logic [31:0] a_in,
    input logic [31:0] b_in,
    input logic [31:0] c_in,
    input logic [31:0] ia_in
);
    logic [1:0] rcnt = 0;
    always @(posedge clk) if (rcnt != 2'd3) rcnt <= rcnt + 1'b1;
    logic rst_n;
    assign rst_n = rcnt >= 2'd2;
    logic p_rst = 1'b0, p_req = 1'b0, p_adv = 1'b0;     // last cycle's values
    always @(posedge clk) begin p_rst <= rst_n; p_req <= req_in; p_adv <= adv_in; end

    logic        busy;
    logic [31:0] result;
    logic [4:0]  flags;
    rv32i_fpu dut (
        .clk(clk), .rst_n(rst_n), .req(req_in), .hold(hold_in), .advance(adv_in),
        .op(op_in), .rm(rm_in), .a(a_in), .b(b_in), .c(c_in), .ia(ia_in),
        .busy(busy), .result(result), .flags(flags)
    );

    // the datapath never asks for an op outside the list, or rm 5-7 (it resolves dyn first)
    always @(*) begin
        assume(op_in <= FPU_CLASS);
        assume(rm_in <= 3'd4);
        case (OPS)
            1: assume(op_in >= FPU_SGNJ && op_in != FPU_CVTWS && op_in != FPU_CVTWUS &&
                      op_in != FPU_CVTSW && op_in != FPU_CVTSWU);
            2: assume(op_in == FPU_CVTWS || op_in == FPU_CVTWUS);
            3: assume(op_in == FPU_CVTSW || op_in == FPU_CVTSWU);
            4: assume(op_in <= FPU_NMADD);
            5: assume(op_in == FPU_DIV || op_in == FPU_SQRT);
            default: ;
        endcase
        // req drops only with advance (the instruction leaves EX or is flushed)
        if (rst_n && p_rst && p_req && !p_adv) assume(req_in);
    end

    // ---------------------------------------------------------------- the operation
    logic        run = 1'b0;        // an operation started and hasn't been abandoned
    logic [4:0]  s_op;
    logic [2:0]  s_rm;
    logic [31:0] s_a, s_b, s_c, s_ia;
    logic [4:0]  cyc;               // cycles since the start, hold not counted
    always @(posedge clk) begin
        if (!rst_n || adv_in) run <= 1'b0;
        else if (dut.start) begin
            run <= 1'b1; s_op <= op_in; s_rm <= rm_in; s_a <= a_in; s_b <= b_in; s_c <= c_in;
            s_ia <= ia_in; cyc <= 5'd0;
        end else if (run && cyc != 5'd31) cyc <= cyc + 5'd1;
    end
    logic fin;                      // the result is in (busy has dropped) for the recorded op
    assign fin = rst_n && run && req_in && !busy;

    // ---------------------------------------------------------------- the spec
    function automatic logic isnan(input logic [31:0] x);  return x[30:23] == 8'hFF && x[22:0] != 0; endfunction
    function automatic logic issnan(input logic [31:0] x); return isnan(x) && !x[22]; endfunction
    function automatic logic isinf(input logic [31:0] x);  return x[30:0] == 31'h7F80_0000; endfunction
    function automatic logic iszero(input logic [31:0] x); return x[30:0] == 31'd0; endfunction
    // a key whose unsigned order is the real order, -0 below +0 (non-NaN only)
    function automatic logic [31:0] key(input logic [31:0] x);
        return x[31] ? ~x : (x | 32'h8000_0000);
    endfunction

    localparam logic [31:0] CNAN = 32'h7FC0_0000;

    logic [31:0] e_res;
    logic [4:0]  e_fl;
    logic        e_chk;             // e_res/e_fl are the exact expected values
    always @(*) begin
        e_res = '0; e_fl = '0; e_chk = 1'b0;
        case (s_op)
            FPU_SGNJ:  begin e_chk = CHK_EXACT; e_res = {s_b[31], s_a[30:0]}; end
            FPU_SGNJN: begin e_chk = CHK_EXACT; e_res = {!s_b[31], s_a[30:0]}; end
            FPU_SGNJX: begin e_chk = CHK_EXACT; e_res = {s_a[31] != s_b[31], s_a[30:0]}; end
            FPU_MVXW:  begin e_chk = CHK_EXACT; e_res = s_a; end
            FPU_MVWX:  begin e_chk = CHK_EXACT; e_res = s_ia; end
            FPU_MIN, FPU_MAX: begin
                e_chk   = CHK_EXACT;
                e_fl[4] = issnan(s_a) || issnan(s_b);
                if (isnan(s_a) && isnan(s_b)) e_res = CNAN;
                else if (isnan(s_a))          e_res = s_b;
                else if (isnan(s_b))          e_res = s_a;
                else if (s_op == FPU_MIN)     e_res = key(s_a) <= key(s_b) ? s_a : s_b;
                else                          e_res = key(s_a) >= key(s_b) ? s_a : s_b;
            end
            FPU_EQ: begin
                e_chk   = CHK_EXACT;
                e_fl[4] = issnan(s_a) || issnan(s_b);
                e_res   = {31'd0, !isnan(s_a) && !isnan(s_b) &&
                                  (s_a == s_b || (iszero(s_a) && iszero(s_b)))};
            end
            FPU_LT, FPU_LE: begin
                e_chk   = CHK_EXACT;
                e_fl[4] = isnan(s_a) || isnan(s_b);
                if (isnan(s_a) || isnan(s_b))     e_res = 32'd0;
                else if (iszero(s_a) && iszero(s_b)) e_res = {31'd0, s_op == FPU_LE};
                else e_res = {31'd0, s_op == FPU_LT ? key(s_a) < key(s_b) : key(s_a) <= key(s_b)};
            end
            FPU_CLASS: begin
                e_chk = CHK_EXACT;
                if (isnan(s_a))                     e_res = issnan(s_a) ? 32'h100 : 32'h200;
                else if (isinf(s_a))                e_res = s_a[31] ? 32'h001 : 32'h080;
                else if (iszero(s_a))               e_res = s_a[31] ? 32'h008 : 32'h010;
                else if (s_a[30:23] == 8'd0)        e_res = s_a[31] ? 32'h004 : 32'h020;
                else                                e_res = s_a[31] ? 32'h002 : 32'h040;
            end
            default: ;
        endcase
    end

    // ---- float -> integer: |x| as 32.64 fixed point plus a sticky for what's below 2^-64
    function automatic logic rup(input logic [2:0] m, input logic neg, input logic odd,
                                 input logic [63:0] fr, input logic below);
        // fr: the fraction (bit 63 = 1/2), below: something nonzero under it
        logic gt, eq, nz;
        gt = fr > 64'h8000_0000_0000_0000 || (fr == 64'h8000_0000_0000_0000 && below);
        eq = fr == 64'h8000_0000_0000_0000 && !below;
        nz = fr != 0 || below;
        case (m)
            3'd0:    return gt || (eq && odd);
            3'd1:    return 1'b0;
            3'd2:    return neg && nz;
            3'd3:    return !neg && nz;
            default: return gt || eq;
        endcase
    endfunction

    logic [95:0]  fx;
    logic         fx_below;
    logic [23:0]  fm;
    logic [7:0]   fe;
    logic [32:0]  fint;
    logic [31:0]  w_res;
    logic         w_nv, w_nx, w_up;
    always @(*) begin
        fe = s_a[30:23];
        fm = {fe != 0, s_a[22:0]};
        // value = fm * 2^(e - 150) (e = 1 for a subnormal), fixed point bit 64 = 2^0, so fm's
        // bit 0 sits at bit e - 86
        if (fe == 0) begin fx = {72'd0, fm} >> 85; fx_below = fm != 0; end
        else if (fe >= 8'd86) begin
            fx = (fe > 8'd158) ? '0 : {72'd0, fm} << (fe - 8'd86);
            fx_below = 1'b0;
        end else begin
            fx = {72'd0, fm} >> (8'd86 - fe);
            fx_below = (fm & ~(24'hFF_FFFF << ((8'd86 - fe) > 8'd24 ? 8'd24 : (8'd86 - fe)))) != 0;
        end
        w_up = rup(s_rm, s_a[31], fx[64], fx[63:0], fx_below);
        fint = {1'b0, fx[95:64]} + {32'd0, w_up};
        w_nv = 1'b0; w_nx = 1'b0;
        if (isnan(s_a) || fe > 8'd158) begin                   // NaN, inf, |x| >= 2^32
            w_nv = 1'b1;
        end else if (s_op == FPU_CVTWS) begin
            w_nv = s_a[31] ? fint > 33'h0_8000_0000 : fint > 33'h0_7FFF_FFFF;
        end else begin
            w_nv = s_a[31] ? fint != 0 : fint[32];
        end
        w_nx = !w_nv && (fx[63:0] != 0 || fx_below);
        if (!w_nv)                     w_res = s_a[31] ? -fint[31:0] : fint[31:0];
        else if (s_op == FPU_CVTWS)    w_res = (s_a[31] && !isnan(s_a)) ? 32'h8000_0000 : 32'h7FFF_FFFF;
        else                           w_res = (s_a[31] && !isnan(s_a)) ? 32'h0000_0000 : 32'hFFFF_FFFF;
    end

    // ---- integer -> float: the top bit's position, the kept bits, the remainder against half
    logic [31:0] iv;
    logic        ineg;
    logic [4:0]  itop;
    logic [31:0] iq, ir, ihalf;
    logic        iup, inx;
    logic [24:0] iq2;
    logic [7:0]  iexp;
    logic [31:0] s_res;
    always @(*) begin
        ineg = s_op == FPU_CVTSW && s_ia[31];
        iv   = ineg ? -s_ia : s_ia;
        itop = 5'd0;
        for (int i = 0; i < 32; i++) if (iv[i]) itop = 5'(i);
        if (itop <= 5'd23) begin
            iq = iv << (5'd23 - itop); ir = 32'd0; ihalf = 32'd1;
        end else begin
            iq    = iv >> (itop - 5'd23);
            ir    = iv - (iq << (itop - 5'd23));
            ihalf = 32'd1 << (itop - 5'd24);
        end
        case (s_rm)
            3'd0:    iup = ir > ihalf || (ir == ihalf && itop > 5'd23 && iq[0]);
            3'd1:    iup = 1'b0;
            3'd2:    iup = ineg && ir != 0;
            3'd3:    iup = !ineg && ir != 0;
            default: iup = itop > 5'd23 && ir >= ihalf;
        endcase
        iq2  = {1'b0, iq[23:0]} + {24'd0, iup};
        iexp = 8'd127 + {3'd0, itop} + {7'd0, iq2[24]};
        inx  = ir != 0;
        s_res = iv == 0 ? 32'd0 : {ineg, iexp, iq2[24] ? 23'd0 : iq2[22:0]};
    end

    // ---------------------------------------------------------------- checks
    logic is_cvtw, is_cvts, is_arith;
    assign is_cvtw  = s_op == FPU_CVTWS || s_op == FPU_CVTWUS;
    assign is_cvts  = s_op == FPU_CVTSW || s_op == FPU_CVTSWU;
    assign is_arith = s_op <= FPU_SQRT;

    // what the special-case rules say, for the arithmetic (x * y + z form, as rv32i_fpu
    // builds it: fadd a*1+b, fsub a*1-b, fmul a*b+0, the fma family with its signs)
    logic [31:0] sx, sy, sz;
    logic        any_nan, any_snan, nv_inv, sp_known;
    logic [31:0] sp_exp;
    logic [4:0]  sp_fl;
    always @(*) begin
        sx = s_a; sy = s_b; sz = s_c;
        case (s_op)
            FPU_ADD:   begin sy = 32'h3F80_0000; sz = s_b; end
            FPU_SUB:   begin sy = 32'h3F80_0000; sz = {!s_b[31], s_b[30:0]}; end
            FPU_MUL:   sz = {s_a[31] != s_b[31], 31'd0};
            FPU_MSUB:  sz = {!s_c[31], s_c[30:0]};
            FPU_NMSUB: sx = {!s_a[31], s_a[30:0]};
            FPU_NMADD: begin sx = {!s_a[31], s_a[30:0]}; sz = {!s_c[31], s_c[30:0]}; end
            default: ;
        endcase
        sp_known = 1'b0; sp_exp = '0; sp_fl = '0;
        any_nan = 1'b0; any_snan = 1'b0; nv_inv = 1'b0;
        if (s_op == FPU_DIV) begin
            any_nan  = isnan(s_a) || isnan(s_b);
            any_snan = issnan(s_a) || issnan(s_b);
            nv_inv   = (isinf(s_a) && isinf(s_b)) || (iszero(s_a) && iszero(s_b));
            if (any_nan || nv_inv) begin sp_known = 1; sp_exp = CNAN; sp_fl = {any_snan || nv_inv, 4'd0}; end
            else if (isinf(s_a))   begin sp_known = 1; sp_exp = {s_a[31] ^ s_b[31], 31'h7F80_0000}; end
            // DZ only for a finite nonzero dividend (inf / 0 is an exact infinity)
            else if (iszero(s_b))  begin sp_known = 1; sp_exp = {s_a[31] ^ s_b[31], 31'h7F80_0000}; sp_fl = 5'b01000; end
            else if (iszero(s_a) || isinf(s_b)) begin sp_known = 1; sp_exp = {s_a[31] ^ s_b[31], 31'd0}; end
        end else if (s_op == FPU_SQRT) begin
            if (isnan(s_a))                 begin sp_known = 1; sp_exp = CNAN; sp_fl = {issnan(s_a), 4'd0}; end
            else if (iszero(s_a))           begin sp_known = 1; sp_exp = s_a; end
            else if (s_a[31])               begin sp_known = 1; sp_exp = CNAN; sp_fl = 5'b10000; end
            else if (isinf(s_a))            begin sp_known = 1; sp_exp = s_a; end
        end else if (is_arith) begin
            any_nan  = isnan(sx) || isnan(sy) || isnan(sz);
            any_snan = issnan(sx) || issnan(sy) || issnan(sz);
            nv_inv   = (isinf(sx) && iszero(sy)) || (iszero(sx) && isinf(sy)) ||
                       ((isinf(sx) || isinf(sy)) && !isnan(sx) && !isnan(sy) && isinf(sz) &&
                        (sx[31] ^ sy[31]) != sz[31]);
            if (any_nan || nv_inv) begin
                sp_known = 1; sp_exp = CNAN; sp_fl = {any_snan || nv_inv, 4'd0};
            end else if (isinf(sx) || isinf(sy)) begin
                sp_known = 1; sp_exp = {sx[31] ^ sy[31], 31'h7F80_0000};
            end else if (isinf(sz)) begin
                sp_known = 1; sp_exp = sz;
            end else if ((iszero(sx) || iszero(sy)) && iszero(sz)) begin
                sp_known = 1;
                sp_exp = {((sx[31] ^ sy[31]) == sz[31]) ? sz[31] : (s_rm == 3'd2), 31'd0};
            end else if (iszero(sx) || iszero(sy)) begin
                sp_known = 1; sp_exp = sz;
            end else if ((s_op == FPU_ADD || s_op == FPU_SUB) && sx[30:0] == sz[30:0] &&
                         sx[31] != sz[31]) begin
                sp_known = 1; sp_exp = {s_rm == 3'd2, 31'd0};            // x - x
            end
        end
    end

    always @(*) if (fin) begin
        if (e_chk) begin
            exact_res:   assert(result == e_res);
            exact_flags: assert(flags == e_fl);
        end
        if (CHK_CVTW && is_cvtw) begin
            cvtw_res:    assert(result == w_res);
            cvtw_flags:  assert(flags == {w_nv, 3'd0, w_nx});
        end
        if (CHK_CVTS && is_cvts) begin
            cvts_res:    assert(result == s_res);
            cvts_flags:  assert(flags == {4'd0, inx});
        end
        if (CHK_SPECIAL && is_arith) begin
            // a NaN result is always the canonical one; NV and DZ only where the spec says
            nan_canon:   assert(!isnan(result) || result == CNAN);
            if (sp_known) begin
                sp_res:  assert(result == sp_exp);
                sp_flags: assert(flags == sp_fl);
            end else begin
                no_nan:  assert(!isnan(result));
                no_nvdz: assert(flags[4:3] == 2'b00);
            end
        end
    end

    // protocol: at most 18 cycles from the start; the result holds until advance
    always @(*) if (rst_n && run && busy) live: assert(cyc < 5'd18);
    logic        fin_q = 1'b0;
    logic [31:0] res_q;
    logic [4:0]  fl_q;
    always @(posedge clk) begin
        fin_q <= fin && !adv_in;
        res_q <= result;
        fl_q  <= flags;
    end
    always @(*) if (fin_q && fin) begin
        hold_res: assert(result == res_q && flags == fl_q);
    end
    // after advance nothing is left: no busy without a new request
    always @(*) if (rst_n && p_rst && p_adv && !req_in) no_ghost: assert(!busy);

    // reachability: each kind of result, and a flush mid-operation
    always @(*) begin
        c_exact: cover(fin && s_op == FPU_MIN && isnan(s_a) && !isnan(s_b));
        c_cvtw:  cover(fin && s_op == FPU_CVTWS && s_rm == 3'd0 && w_nx && !w_nv);
        c_cvts:  cover(fin && s_op == FPU_CVTSWU && inx && s_rm == 3'd4);
        c_sp:    cover(fin && s_op == FPU_NMADD && sp_known && sp_fl[4]);
        c_flush: cover(rst_n && adv_in && busy && run && cyc == 5'd3);
    end
endmodule
