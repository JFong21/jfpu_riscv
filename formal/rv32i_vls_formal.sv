// Vector loads and stores: which micro-ops go out, and how an instruction that stops part way
// (an interrupt, an exception, a fault-only-first trim) leaves vstart (docs/vector.md
// "Loads and stores"). rv32i_vec on its own, one vector load or store, vls.sby runs it.
//
// Each vls.sby task fixes the instruction word, vtype and vl (one instruction shape: unit-stride,
// strided, indexed, segment, whole-register, mask, fault-only-first, masked or not; with every
// shape symbolic the model grew ~4x a frame and BMC stalled around frame 10). The solver picks
// vstart, rs1, rs2, v0 and the index register, and what the TLB says each cycle (hit, miss,
// walk, page or access fault) when the task is translated. The pipeline stalls when it likes,
// interrupts come when they like. The unit's arithmetic and register-file reads are cut
// (vls.sby's cutpoint list): only what reaches the micro-ops matters here.

// The spec here is written from the instruction bits, not from the unit's decode: the
// (element, field) pairs from vstart on, in order, each with its address and its register
// byte. Each micro-op that goes down (mo_re/mo_we without stall) covers either the next active
// pair (an element access: its address, size and register byte), or for unit-stride a word
// holding the next active pair and more (a merged access: the word's address, and the bytes it
// writes back are exactly those of active pairs, whole ones). Checks:
//   vls_op     every micro-op covers the next active pair not yet done, and only active pairs
//              no older active pair is skipped, nothing is done twice, the address (through the
//              TLB when translated), the size, and for loads the tag (register byte, byte enables)
//   vls_done   finishing normally: every active pair was done
//   vls_stop   stopped for an interrupt with vk = K: every active pair of the elements below K
//              was done and nothing of K or above (so running again from vstart = K is right)
//   vls_exc    an exception with vk = K: the next pair is in element K, mtval is its address,
//              the elements below K are done and nothing past the faulting pair is; misaligned
//              only for a misaligned address, page/access faults only when translated
//   vls_ff     fault-only-first past element 0: vl = that element, the elements below done
//   vls_dirty  a load killed after one of its micro-ops went down tells the CSRs to set VS
//              Dirty (vk differs from vstart, or wrote): the review's first bug class
// Covers: an interrupt part way, a fault on field 1 of a segment load, a merged word, a
// fault-only-first trim, a whole-register load of two registers to the end.
//
// The load data never comes back here (wb_we is 0), and v0 and the index register are assumed
// on the cut register-file reads; the store data (mo_wdata) and the WB write itself are checked
// by the simulations (vrand against Spike, vtrap.S), not here. LMUL is 1 and at most 16 pairs,
// to keep the depth in reach: BMC from reset, not a proof of every vl or of longer runs.

module rv32i_vls_formal #(
    // the instruction shape (vls.sby: one task each): the instruction word, vtype, vl
    parameter logic [31:0] P_INSTR = 32'h0000_0407,   // vle8.v v8, (x1), v0.t
    parameter logic [7:0]  P_VT    = 8'h00,
    parameter logic [7:0]  P_VL    = 8'd7,
    parameter bit          XLOK    = 1'b0,            // translated (the TLB answers freely)
    parameter logic [5:0]  P_COV   = 6'b0             // which covers this shape can reach
)(
    input logic        clk,
    input logic        hold_in,
    input logic        stall_in,
    input logic        irq_in,
    input logic        pend_in,
    input logic        d_hit_in,
    input logic        d_pf_in,
    input logic        d_done_in,
    input logic [1:0]  d_flt_in
);
    // ---- clock count, reset, the constants the solver picks (no-init flops that keep their value)
    logic [5:0] cyc = 0;
    always @(posedge clk) if (cyc != 6'd63) cyc <= cyc + 6'd1;
    logic rst_n;
    assign rst_n = cyc >= 6'd2;

    logic [31:0] INSTR, X1, X2, V0W0, IX0, IX1, IX2, IX3;
    logic [7:0]  VT, VL;
    assign INSTR = P_INSTR;
    assign VT    = P_VT;
    assign VL    = P_VL;
    logic [6:0]  VS;
    logic [19:0] KX;
    logic        XL;
    always @(posedge clk) begin
        X1 <= X1; X2 <= X2; VS <= VS; KX <= KX; XL <= XL;
        V0W0 <= V0W0;
        IX0 <= IX0; IX1 <= IX1; IX2 <= IX2; IX3 <= IX3;
    end

    // ---- the instruction, decoded here
    logic       is_ld;
    logic [2:0] nf, wid, vsew;
    logic [1:0] mop;
    logic       vm;
    logic [4:0] umop, vd, vs2;
    assign is_ld = !INSTR[5];
    assign nf    = INSTR[31:29];
    assign mop   = INSTR[27:26];
    assign vm    = INSTR[25];
    assign umop  = INSTR[24:20];
    assign vs2   = INSTR[24:20];
    assign wid   = INSTR[14:12];
    assign vd    = INSTR[11:7];
    assign vsew  = VT[5:3];

    typedef enum logic [2:0] {K_UNIT, K_WHOLE, K_MASK, K_FF, K_STRIDE, K_INDEX, K_BAD} kind_t;
    kind_t kind;
    always_comb begin
        kind = K_BAD;
        case (mop)
            2'b00: case (umop)
                       5'b00000: kind = K_UNIT;
                       5'b01000: kind = K_WHOLE;
                       5'b01011: kind = K_MASK;
                       5'b10000: kind = is_ld ? K_FF : K_BAD;
                       default:  kind = K_BAD;
                   endcase
            2'b10:   kind = K_STRIDE;
            default: kind = K_INDEX;
        endcase
    end
    logic [3:0] eew, sew, ew;           // bytes
    logic [4:0] nfl;                    // fields per element
    logic [7:0] evl;                    // elements in the body
    logic [3:0] emulr;                  // registers between fields
    logic [1:0] lew;                    // log2(ew)
    assign eew = wid == 3'b000 ? 4'd1 : wid == 3'b101 ? 4'd2 : 4'd4;
    assign sew = 4'd1 << vsew;
    assign ew  = kind == K_MASK ? 4'd1 : kind == K_INDEX ? sew : eew;
    assign lew = ew == 4'd1 ? 2'd0 : ew == 4'd2 ? 2'd1 : 2'd2;
    assign nfl = (kind == K_WHOLE || kind == K_MASK) ? 5'd1 : 5'(nf) + 5'd1;
    always_comb begin
        case (kind)
            K_WHOLE: evl = 8'((9'(nf) + 9'd1) * 9'd16 >> lew);
            K_MASK:  evl = 8'((9'(VL) + 9'd7) >> 3);
            default: evl = VL;
        endcase
    end
    assign emulr = kind == K_INDEX ? 4'd1 : (eew > sew ? eew >> vsew : 4'd1);

    // the task's shape must be one this harness models (asserts on constants), then what the
    // solver picks
    logic [31:0] v0;
    assign v0 = V0W0;
    always @(posedge clk) begin
        assert (INSTR[6:0] == 7'b0000111 || INSTR[6:0] == 7'b0100111);
        assert (wid == 3'b000 || wid == 3'b101 || wid == 3'b110);
        assert (INSTR[28] == 1'b0);                                     // mew
        assert (vsew <= 3'd2 && VT[2:0] == 3'd0);                       // SEW 8/16/32, LMUL 1
        assert (VL <= (8'd16 >> vsew));                                 // vl <= VLMAX
        assume (VS < 7'd16);
        // small addresses (the low 13 bits free: two pages, any alignment; bit 28 for the IO
        // window) and strides of -256..255: the arithmetic stays narrow enough for the solver
        assume (X1[27:13] == '0 && X1[31:29] == '0);
        assume (X2[31:8] == '0 || X2[31:8] == '1);
        if (!XLOK) assume (!XL);
        assert (int'(evl) * int'(nfl) <= 16);
        assume (kind != K_INDEX || int'(VL) * int'(eew) <= 16);         // one index register
        if (vs2 == 5'd0) assume (IX0 == V0W0 && IX1 == 32'd0 && IX2 == 32'd0 && IX3 == 32'd0);
    end

    // ---- the pairs: p = i x nfl + f
    logic [3:0]  pi [16];
    logic [2:0]  pf [16];
    logic [15:0] pvalid, act;
    logic [31:0] pa [16];
    logic [9:0]  pdst [16];
    function automatic logic [31:0] idx(input int i);
        logic [127:0] r;
        logic [31:0]  v;
        r = {IX3, IX2, IX1, IX0};
        case (eew)
            4'd1:    v = 32'(r[8*i +: 8]);
            4'd2:    v = 32'(r[16*(i & 7) +: 16]);
            default: v = r[32*(i & 3) +: 32];
        endcase
        return v;
    endfunction
    always_comb begin
        for (int p = 0; p < 16; p++) begin
            pi[p] = '0; pf[p] = '0; pvalid[p] = 1'b0;
        end
        for (int i = 0; i < 16; i++)
            for (int f = 0; f < 8; f++)
                if (f < int'(nfl) && i * int'(nfl) + f < 16 && i < int'(evl)) begin
                    pi[i * int'(nfl) + f]     = 4'(i);
                    pf[i * int'(nfl) + f]     = 3'(f);
                    pvalid[i * int'(nfl) + f] = 1'b1;
                end
        for (int p = 0; p < 16; p++) begin
            act[p] = pvalid[p] && 7'(pi[p]) >= VS &&
                     (vm || kind == K_WHOLE || kind == K_MASK || v0[pi[p]]);
            case (kind)
                K_STRIDE: pa[p] = X1 + 32'(pi[p]) * X2 + 32'(pf[p]) * 32'(ew);
                K_INDEX:  pa[p] = X1 + idx(int'(pi[p])) + 32'(pf[p]) * 32'(ew);
                default:  pa[p] = X1 + 32'(p) * 32'(ew);    // unit, ff, whole, mask
            endcase
            if (kind == K_WHOLE || kind == K_MASK) pdst[p] = 10'(vd) * 10'd16 + 10'(pi[p]) * 10'(ew);
            else pdst[p] = (10'(vd) + 10'(pf[p]) * 10'(emulr)) * 10'd16 + 10'(pi[p]) * 10'(ew);
        end
    end

    // ---- the unit
    logic        req, busy, lock, ill, exc, stop, set_vl, new_vill, sat, bg, quiet;
    logic        mo_re, mo_we, wb_we, d_st, d_req, wrote;
    logic [31:0] result, exc_tval, mo_addr, mo_wdata, wb_data, d_va, d_pa;
    logic [3:0]  exc_code;
    logic [6:0]  vk;
    logic [7:0]  new_vl, new_vtype;
    logic [2:0]  mo_f3;
    logic [17:0] mo_tag, wb_tag;
    logic        done_seen;

    // the register file's reads are cut (vls.sby): v0 is V0W0, and the index register (vs2)
    // reads as IX* in every column whose row is vs2 (the other rows are free)
    assign wb_we = 1'b0; assign wb_tag = '0; assign wb_data = '0;
    always @(posedge clk) begin
        // (not at cycle 0: v0q's `initial` value stays on the cut wire, and smtbmc would hold
        // it to 0 there, which forces V0W0 = 0, every element masked off)
        if (cyc != 6'd0) assume (u_vec.v0q == {96'd0, V0W0});
        for (int c = 0; c < 16; c++)
            if ((c < int'(u_vec.pb_g[3:0]) ? u_vec.pb_b1 : u_vec.pb_b) == vs2)
                assume (u_vec.pb_w[8*c +: 8] == {IX3, IX2, IX1, IX0}[8*c +: 8]);
    end
    assign req  = cyc >= 6'd3 && !done_seen;
    assign d_pa = {d_va[31:12] ^ KX, d_va[11:0]};

    rv32i_vec #(.LANES(4)) u_vec (
        .clk, .rst_n,
        .req, .hold(hold_in), .stall(stall_in), .advance(1'b0), .instr(INSTR),
        .rs1v(X1), .rs2v(X2), .irq_pend(irq_in),
        .vs_off(1'b0), .vl(VL), .vtype(VT), .vill(1'b0), .vstart(VS), .vxrm(2'd0),
        .busy, .lock, .result, .ill, .exc, .exc_code, .exc_tval, .stop, .vk,
        .set_vl, .new_vl, .new_vtype, .new_vill, .sat, .bg, .wrote,
        .mo_re, .mo_we, .mo_addr, .mo_wdata, .mo_f3, .mo_tag,
        .wb_we, .wb_tag, .wb_data, .pend(pend_in),
        .xl(XL), .d_va, .d_st, .d_req, .d_hit(d_hit_in), .d_pf(d_pf_in), .d_pa,
        .d_done(d_done_in), .d_flt(d_flt_in), .quiet
    );

    // ---- following the micro-ops
    logic [15:0] cov;           // pairs done
    logic [3:0]  ptr;           // the next active pair not done
    logic        ptr_v;
    always_comb begin
        ptr = '0; ptr_v = 1'b0;
        for (int p = 15; p >= 0; p--)
            if (act[p] && !cov[p]) begin ptr = 4'(p); ptr_v = 1'b1; end
    end
    logic        iss, fin, wordop;
    logic [31:0] va_exp, pa_exp, w;
    logic [3:0]  m, bem;
    logic [1:0]  j0;
    logic [15:0] c, hole, above;
    logic [9:0]  tdst;
    int          cbytes, mbytes;
    assign iss    = req && (mo_re || mo_we) && !stall_in;
    assign fin    = req && cyc > 6'd3 && !busy;
    assign wordop = (kind == K_UNIT || kind == K_WHOLE || kind == K_MASK || kind == K_FF) &&
                    mo_f3 == 3'b010 && ew < 4'd4;
    assign bem    = mo_tag[5:2];
    assign j0     = mo_tag[1:0];
    assign tdst   = 10'(mo_tag[17:13]) * 10'd16 + 10'(mo_tag[12:6]);
    always_comb begin
        va_exp = wordop ? {pa[ptr][31:2], 2'b00} : pa[ptr];
        pa_exp = XL ? {va_exp[31:12] ^ KX, va_exp[11:0]} : va_exp;
        w      = {pa[ptr][31:2], 2'b00};
        m      = is_ld ? 4'(bem << j0) : 4'hF;
        c      = '0;
        cbytes = 0;
        mbytes = int'(m[0]) + int'(m[1]) + int'(m[2]) + int'(m[3]);
        if (!wordop) c[ptr] = 1'b1;
        else
            for (int p = 0; p < 16; p++)
                if (pvalid[p] && pa[p][31:2] == w[31:2]) begin
                    logic all, any;
                    all = 1'b1; any = 1'b0;
                    for (int b = 0; b < 4; b++)
                        if (b >= int'(pa[p][1:0]) && b < int'(pa[p][1:0]) + int'(ew)) begin
                            all = all && m[b];
                            any = any || m[b];
                        end
                    c[p] = all;
                end
        for (int p = 0; p < 16; p++) if (c[p]) cbytes = cbytes + int'(ew);
        hole  = act & ~(cov | c);
        above = '0;
        for (int p = 14; p >= 0; p--) above[p] = above[p + 1] || c[p + 1];
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            cov       <= '0;
            done_seen <= 1'b0;
        end else begin
            if (iss) cov <= cov | c;
            if (fin) done_seen <= 1'b1;
        end
    end

    // ---- the checks
    logic [6:0] ek;     // the element of the next pair
    assign ek = 7'(pi[ptr]);
    always @(posedge clk) if (rst_n) begin
        // a legal instruction (the unit's own check: decode is proven against the original
        // and run through riscv-vector-tests, so here only the loads and stores it takes)
        if (fin) assume (!ill);
        // micro-ops only while the instruction runs, loads read and stores write
        if (!req) assert (!mo_re && !mo_we);
        if (mo_re || mo_we) assert (mo_re == is_ld && mo_we == !is_ld);
        if (iss) begin : vls_op
            assert (ptr_v);
            assert (mo_addr == pa_exp);
            assert (c[ptr]);
            assert ((c & ~act) == '0);              // only active pairs
            assert ((c & cov) == '0);               // nothing twice
            assert ((hole & above) == '0);          // no active pair skipped
            if (!wordop) begin
                assert (mo_f3 == (is_ld ? (ew == 4'd4 ? 3'b010 : {1'b1, lew}) : {1'b0, lew}));
                if (is_ld) assert (tdst == pdst[ptr] && bem == 4'((1 << ew) - 1) && j0 == 2'd0);
            end else begin
                assert (cbytes == mbytes);          // every byte enabled is an active pair's, whole
                if (is_ld) assert (tdst == pdst[ptr] && j0 == pa[ptr][1:0]);
            end
        end
        if (fin && !exc && !stop) begin
            if (kind == K_FF && set_vl) begin : vls_ff
                assert (ptr_v && new_vl == 8'(ek) && ek != 7'd0);
                for (int p = 0; p < 16; p++) begin
                    if (act[p] && 7'(pi[p]) < ek) assert (cov[p]);
                    if (7'(pi[p]) >= ek) assert (!cov[p]);
                end
            end else begin : vls_done
                assert ((act & ~cov) == '0);
            end
        end
        if (fin && stop) begin : vls_stop
            assert (vk >= VS);
            for (int p = 0; p < 16; p++) begin
                if (act[p] && 7'(pi[p]) < vk) assert (cov[p]);
                if (pvalid[p] && 7'(pi[p]) >= vk) assert (!cov[p]);
            end
        end
        if (fin && exc) begin : vls_exc
            assert (ptr_v && vk == ek && exc_tval == pa[ptr]);
            assert (kind != K_FF || ek == 7'd0);
            for (int p = 0; p < 16; p++) begin
                if (act[p] && 7'(pi[p]) < ek) assert (cov[p]);
                if (p > int'(ptr)) assert (!cov[p]);
            end
            if (exc_code == 4'd4 || exc_code == 4'd6) begin
                assert ((pa[ptr] & 32'(ew - 4'd1)) != 32'd0);
            end else begin
                assert (XL);
            end
        end
        if (fin && (exc || stop) && is_ld && cov != '0) begin : vls_dirty
            assert (vk != VS || wrote);
        end
    end

    // ---- covers
    always @(posedge clk) if (rst_n) begin
        if (P_COV[0]) cover (fin && stop && vk > VS && cov != '0);
        if (P_COV[1]) cover (fin && exc && is_ld && pf[ptr] != 3'd0 && cov != '0);
        if (P_COV[2]) cover (iss && wordop && mbytes > 1);
        if (P_COV[3]) cover (fin && kind == K_FF && set_vl);
        if (P_COV[4]) cover (fin && !exc && !stop && kind == K_WHOLE && nf == 3'd1 && is_ld && VS == 7'd0);
        // any shape: it can run to the end with at least one micro-op, every active pair done
        // (so its vls_op/vls_done checks aren't vacuous)
        if (P_COV[5]) cover (fin && !exc && !stop && cov != '0 && (act & ~cov) == '0);
    end
endmodule
