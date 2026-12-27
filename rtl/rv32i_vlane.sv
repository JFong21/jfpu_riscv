// one lane of the vector unit's arithmetic datapath (rv32i_vec, docs/vector.md): the
// elementwise integer operations of the RISC-V V extension for one element, two pipeline
// stages (A, then B), one element per cycle.
//
// W is the widest element this lane ever sees (32, 16 or 8). rv32i_vec runs P elements a
// cycle, P = min(LANES, VLEN / widest EEW of the instruction), so lanes 4 and up only ever get
// 16-bit elements and lanes 8 and up 8-bit ones; they are built that narrow.
//
// Every operand is first extended from its element width (EEW: 0 = 8, 1 = 16, 2 = 32 bits) to
// W + 1 bits, signed or unsigned as the instruction says, and the operation is done on those
// exact values. The result is then cut to the destination EEW. That one rule gives the
// widening forms (vwadd: narrow sources, wide destination), the narrowing ones (vnsrl: wide
// vs2, narrow destination), vzext/vsext and the plain ones, with nothing special for each.
//
// stage A  extend; add/sub/compare/min/max/logic/shift; the multiplier's product (registered,
//          so the DSP blocks get their output register); shifts with rounding find their
//          rounding increment
// stage B  multiply-accumulate (vmacc & co. add the product to the addend), vmulh's upper half,
//          vsmul's rounding and saturation, vnclip's and vssrl's rounding (+ saturation)
//
// fixed point (vxrm rounding modes): rnu 0, rne 1, rdn 2, rod 3. sat: the result was clipped
// (vxsat), only for an active element
module rv32i_vlane import rv32i_pkg::*; #(
    parameter int W = 32
)(
    input  logic        clk,
    input  logic        en,         // the engine moves (a stall holds both stages)
    // stage A inputs (registered by rv32i_vec)
    input  logic [5:0]  op,
    input  logic [1:0]  ea,         // EEW of a (vs2)
    input  logic [1:0]  eb,         // EEW of b (vs1, rs1 or the immediate)
    input  logic [1:0]  ed,         // EEW of the result (and of c, the old vd)
    input  logic [1:0]  es,         // SEW: shift amounts, vmulh's half, vsmul's shift
    input  logic        sa,         // a is signed
    input  logic        sb,         // b is signed
    input  logic [1:0]  vxrm,
    input  logic [31:0] a,
    input  logic [31:0] b,
    input  logic [31:0] c,
    input  logic        m,          // v0's bit: vmerge's select, vadc's carry, vsbc's borrow
    input  logic [7:0]  idx,        // the element index (vid)
    // stage B output, two cycles after the inputs
    output logic [31:0] res,
    output logic        mbit,       // a mask result (compares, vmadc/vmsbc)
    output logic        sat
);
    localparam int X = W + 1;       // extended operand width
    localparam int P2 = 2 * X;      // product width

    // sign/zero-extend the low 8 << e bits of v (32 bits wide) to 33 bits, then keep X of them
    function automatic logic signed [X-1:0] ext(input logic [31:0] v, input logic [1:0] e,
                                                input logic s);
        logic [32:0] r;
        case (e)
            2'd0:    r = {{25{s & v[7]}},  v[7:0]};
            2'd1:    r = {{17{s & v[15]}}, v[15:0]};
            default: r = {s & v[31], v};
        endcase
        return r[X-1:0];
    endfunction

    // the rounding increment for shifting v right by d (d < width of v). The bits below d (and
    // below d-1) come from a thermometer of d, not from (1 << d) - 1, which is a carry chain the
    // width of v
    function automatic logic rnd(input logic [P2-1:0] v, input logic [6:0] d, input logic [1:0] mode);
        logic hi, below, any, vd;
        logic [P2-1:0] mlow, mall;
        if (d == 7'd0) return 1'b0;
        for (int i = 0; i < P2; i++) begin
            mall[i] = 7'(i) < d;                 // bits below d
            mlow[i] = 7'(i) + 7'd1 < d;          // bits below d-1
        end
        hi    = v[d - 7'd1];
        vd    = d < 7'(P2) ? v[d] : 1'b0;
        below = |(v & mlow);
        any   = |(v & mall);
        case (mode)
            2'd0:    return hi;                                // rnu
            2'd1:    return hi && (below || vd);               // rne
            2'd2:    return 1'b0;                              // rdn
            default: return !vd && any;                        // rod
        endcase
    endfunction

    // clip a value to N bits (N a constant at each call), signed or not; sat says it had to.
    // The bounds are tests on the bits above N, not compares against shifted constants
    function automatic logic [X:0] clipn(input logic signed [X:0] v, input int N, input logic s,
                                         output logic sat_o);
        logic [X:0] u, hi, lo;
        logic       over, under;
        u = v;
        if (s) begin
            over  = !u[X] && ((u >> (N - 1)) != '0);      // v >= 2^(N-1)
            under =  u[X] && ((~u >> (N - 1)) != '0);     // v < -2^(N-1)
            hi    = (X+1)'((64'd1 << (N - 1)) - 64'd1);
            lo    = (X+1)'(-(64'sd1 <<< (N - 1)));
        end else begin
            over  = !u[X] && ((u >> N) != '0);            // v >= 2^N
            under =  u[X];                                // v < 0
            hi    = (X+1)'((64'd1 << N) - 64'd1);
            lo    = '0;
        end
        sat_o = over || under;
        return over ? hi : under ? lo : u;
    endfunction
    function automatic logic [X:0] clip(input logic signed [X:0] v, input logic [1:0] e,
                                        input logic s, output logic sat_o);
        case (e)
            2'd0:    return clipn(v, 8, s, sat_o);
            2'd1:    return clipn(v, 16, s, sat_o);
            default: return clipn(v, 32, s, sat_o);
        endcase
    endfunction

    // ---- stage A
    logic signed [X-1:0] xa, xb, xc;
    logic signed [X:0]   sum, dif;
    logic                lt, eq;
    logic [5:0]          shamt;
    logic [P2-1:0]       shv;       // the value a fixed-point shift works on, then its result
    logic signed [X-1:0] mx, my;
    logic signed [X:0]   ra;        // the stage A result
    logic                rm, ra_sat, r_inc;
    int unsigned         nsew;

    assign xa = ext(a, ea, sa);
    assign xb = ext(b, eb, sb);
    assign xc = ext(c, ed, 1'b1);
    assign nsew = 8 << es;

    // vadc's carry and vsbc's borrow go in as the adders' carry-in (not a second adder after)
    logic          cin, bin;
    logic [X+1:0]  sum_t, dif_t;
    assign cin   = (op == VL_ADC || op == VL_MADC) && m;
    assign bin   = (op == VL_SBC || op == VL_MSBC) && m;
    assign sum_t = {(X+1)'(xa), 1'b1} + {(X+1)'(xb), cin};      // xa + xb + cin
    assign dif_t = {(X+1)'(xa), 1'b1} + {~(X+1)'(xb), !bin};    // xa - xb - bin
    always_comb begin
        sum   = sum_t[X+1:1];
        dif   = dif_t[X+1:1];
        lt    = dif[X];                 // exact on the extended values: signed or unsigned
        eq    = xa == xb;
        // narrowing shifts (a is 2 x SEW wide) use log2(2 x SEW) bits of the amount
        shamt = (op == VL_NSR || op == VL_NCLIP) ? 6'(b & ((32'd16 << es) - 1)) :
                                                   6'(b & (nsew - 1));
        // vmadd/vnmsub multiply the old vd by vs1 and add vs2; everything else multiplies a, b
        mx    = (op == VL_MADD || op == VL_NMSUB) ? xc : xa;
        my    = xb;
        ra    = '0;
        rm    = 1'b0;
        ra_sat = 1'b0;
        r_inc = 1'b0;
        shv   = '0;
        case (op)
            VL_ADD:   ra = sum;
            VL_SUB:   ra = dif;
            VL_RSUB:  ra = (X+1)'(xb) - (X+1)'(xa);
            VL_AND:   ra = (X+1)'(xa & xb);
            VL_OR:    ra = (X+1)'(xa | xb);
            VL_XOR:   ra = (X+1)'(xa ^ xb);
            VL_MIN:   ra = lt ? (X+1)'(xa) : (X+1)'(xb);
            VL_MAX:   ra = lt ? (X+1)'(xb) : (X+1)'(xa);
            VL_SLL:   ra = (X+1)'(xa) <<< shamt;
            VL_SR:    ra = (X+1)'(xa) >>> shamt;    // a is extended signed (vsra) or not (vsrl)
            VL_NSR:   ra = (X+1)'(xa) >>> shamt;
            VL_MERGE: ra = m ? (X+1)'(xb) : (X+1)'(xa);
            VL_MV:    ra = (X+1)'(xb);
            VL_EXT:   ra = (X+1)'(xa);
            VL_VID:   ra = (X+1)'(idx);
            VL_ADC:   ra = sum;
            VL_SBC:   ra = dif;
            // carry/borrow out of SEW bits: a and b are zero-extended for these
            VL_MADC:  begin ra = sum; rm = ra[nsew]; end
            VL_MSBC:  begin ra = dif; rm = ra[X]; end
            VL_SEQ:   rm = eq;
            VL_SNE:   rm = !eq;
            VL_SLT:   rm = lt;
            VL_SLE:   rm = lt || eq;
            VL_SGT:   rm = !lt && !eq;
            VL_SADD:  ra = clip(sum, es, sa, ra_sat);
            VL_SSUB:  ra = clip(dif, es, sa, ra_sat);
            // averaging add/subtract: (a +- b) >> 1, rounded by vxrm
            VL_AADD, VL_ASUB: begin
                shv   = P2'($signed(op == VL_AADD ? sum : dif));
                r_inc = rnd(shv, 7'd1, vxrm);
                ra    = (X+1)'($signed(shv) >>> 1);
            end
            // scaling shifts and narrowing clips: a >> shamt, rounded (stage B adds r_inc)
            VL_SSR, VL_NCLIP: begin
                shv   = P2'(xa);
                r_inc = rnd(shv, 7'(shamt), vxrm);
                ra    = (X+1)'(xa) >>> shamt;
            end
            default:  ra = sum;
        endcase
    end

    logic signed [P2-1:0] prod;
    assign prod = mx * my;

    // stage A -> B registers
    logic [5:0]          op_q;
    logic [1:0]          ed_q, es_q, vxrm_q;
    logic                sa_q, sb_q;
    logic signed [X:0]   ra_q;
    logic signed [X-1:0] add_q;     // the addend: c, or a for vmadd/vnmsub
    logic signed [P2-1:0] prod_q;
    logic                rm_q, sat_q, inc_q;
    always_ff @(posedge clk) if (en) begin
        op_q   <= op;
        ed_q   <= ed;
        es_q   <= es;
        sa_q   <= sa;
        sb_q   <= sb;
        vxrm_q <= vxrm;
        ra_q   <= ra;
        add_q  <= (op == VL_MADD || op == VL_NMSUB) ? xa : xc;
        prod_q <= prod;
        rm_q   <= rm;
        sat_q  <= ra_sat;
        inc_q  <= r_inc;
    end

    // ---- stage B
    logic signed [P2:0]  acc;
    logic signed [X:0]   rb, rclip;
    logic                rb_sat, csat;
    logic signed [P2-1:0] sm_sh;
    logic                sm_inc;
    int unsigned         nb;
    assign nb = 8 << es_q;
    always_comb begin
        rb     = ra_q;
        rb_sat = sat_q;
        acc    = '0;
        sm_sh  = '0;
        sm_inc = 1'b0;
        rclip  = '0;
        csat   = 1'b0;
        case (op_q)
            VL_MUL:   rb = (X+1)'(prod_q);
            VL_MULH:  rb = (X+1)'(prod_q >>> nb);
            VL_MACC, VL_MADD:   begin acc = (P2+1)'(add_q) + (P2+1)'(prod_q); rb = (X+1)'(acc); end
            VL_NMSAC, VL_NMSUB: begin acc = (P2+1)'(add_q) - (P2+1)'(prod_q); rb = (X+1)'(acc); end
            // vsmul: (a * b) >> (SEW-1), rounded, clipped (only -2^(SEW-1) squared overflows)
            VL_SMUL: begin
                sm_inc = rnd(P2'(prod_q), 7'(nb - 1), vxrm_q);
                sm_sh  = prod_q >>> (nb - 1);
                rclip  = clip((X+1)'(sm_sh) + (X+1)'(sm_inc), es_q, 1'b1, csat);
                rb     = rclip;
                rb_sat = csat;
            end
            VL_AADD, VL_ASUB: rb = ra_q + (X+1)'(inc_q);
            VL_SSR:   rb = ra_q + (X+1)'(inc_q);
            // vnclip: the destination is SEW (ed_q), signed or not as a was extended
            VL_NCLIP: begin
                rclip  = clip(ra_q + (X+1)'(inc_q), ed_q, sa_q, csat);
                rb     = rclip;
                rb_sat = csat;
            end
            default: ;
        endcase
    end

    assign res  = 32'($unsigned(rb));
    assign mbit = rm_q;
    assign sat  = rb_sat;

    // sb_q is carried for symmetry with sa_q (both stages see the same operation word)
    logic unused;
    assign unused = sb_q;
endmodule
