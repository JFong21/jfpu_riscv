// M extension: mul, mulh, mulhsu, mulhu, div, divu, rem, remu
//
// A multi-cycle unit that sits in EX. While an M instruction waits for its result, busy holds
// IF, ID and EX (rv32i_hazard_unit) and EX sends bubbles on to MEM, so the older instructions
// in MEM and WB drain as usual. When the result is ready busy drops, ex_result takes `result`,
// and the instruction leaves EX like any other ALU op, forwarding included.
//
// Everything that steers the pipeline comes from flops: busy is req (the ID/EX register) and
// done_q. The operands are registered the cycle the instruction starts, after the forwarding
// mux, so nothing here sits on the EX paths the rest of the core already has.
//
// multiply (4 cycles): the operands, sign-extended to 33 bits, split into a 16-bit unsigned
//   low half and a 17-bit signed high half. That makes four 17x17 signed products, each one
//   DSP48E1 (25x18) with its own registers:
//     S    a_q, b_q        <- op_a, op_b (DSP A/B registers)
//     S+1  ll, lh, hl, hh  <- the four partial products (DSP M registers)
//     S+2  mid            <- lh + hl, 35 bits; ll and hh move along
//     S+3  result_q       <- ll + (mid << 16) + (hh << 32), the low or high 32 bits
// divide (35 cycles): restoring, one quotient bit a cycle on the magnitudes, signs after
//     S       a_q, b_q        <- op_a, op_b
//     S+1     magnitudes, quotient and remainder signs, divide-by-zero
//     S+2..33 32 shift-and-subtract steps, a 33-bit subtract each
//     S+34    result_q        <- signed fix-up, or the spec's divide-by-zero answer
//   Divide by zero gives quotient all ones and remainder = the dividend, and
//   INT_MIN / -1 gives INT_MIN rem 0, both as the spec says and with no trap. Neither needs
//   its own path: INT_MIN / -1 comes out of the magnitudes, and divide by zero is fixed up.
//
// A started computation runs to the end, so an interrupt waits for it (at most 35 cycles) and
// is then taken on the M instruction itself, which runs again after mret. A redirect can't
// reach an M instruction in EX: only EX redirects, and it is the one in EX.
//
// RV32I_MDU_ALTOPS (formal only) swaps the arithmetic for cheap stand-ins the property checker
// computes the same way, so formal checks the pipeline around the unit and leaves the math to
// simulation, as riscv-formal's ALTOPS does. The multiply keeps its latency; the divide runs
// 2 steps instead of 32 (5 cycles in all), so it fits in the solver's depth. The control
// around the steps is the same.

module rv32i_mdu (
    input  logic        clk,
    input  logic        rst_n,

    input  logic        req,        // EX holds a valid M instruction
    input  logic        hold,       // frozen (mem_stall) or operands not in (load_use): don't start
    input  logic        advance,    // ID/EX loads something new this cycle: forget the result
    input  logic [2:0]  op,         // funct3
    input  logic [31:0] a,          // op_a, op_b: rs1 and rs2 after forwarding
    input  logic [31:0] b,

    output logic        busy,       // EX must hold: no result yet
    output logic [31:0] result      // valid once busy has dropped, until advance
);

`ifdef RV32I_MDU_ALTOPS
    localparam int DIV_STEPS = 2;
`else
    localparam int DIV_STEPS = 32;
`endif

    logic        run_q, done_q;
    logic [2:0]  op_q;
    logic [31:0] a_q, b_q, result_q;
    logic        start;

    assign busy   = req && !done_q;
    assign start  = req && !run_q && !done_q && !hold;
    assign result = result_q;

    wire is_div = op_q[2];

    // ---------------------------------------------------------------- multiply
    // mulh: signed x signed, mulhsu: signed x unsigned, mulhu and mul: unsigned
    // (mul's low half is the same either way)
    logic               a_sgn, b_sgn;
    logic signed [32:0] a33, b33;
    logic [15:0]        a_lo, b_lo;
    logic signed [16:0] a_hi, b_hi;
    logic [31:0]        pp_ll;          // 16x16 unsigned
    logic signed [33:0] pp_lh, pp_hl, pp_hh;
    logic signed [34:0] mid;
    logic [31:0]        ll_2, hh_2;     // only the low 32 bits of each reach the low 64
    logic [63:0]        prod;
    logic [2:0]         mv;         // multiply stages S+1..S+3 hold a valid value

    assign a_sgn = op_q[1:0] == 2'b01 || op_q[1:0] == 2'b10;
    assign b_sgn = op_q[1:0] == 2'b01;
    assign a33   = {a_sgn & a_q[31], a_q};
    assign b33   = {b_sgn & b_q[31], b_q};
    assign a_lo  = a33[15:0];
    assign b_lo  = b33[15:0];
    assign a_hi  = a33[32:16];
    assign b_hi  = b33[32:16];

    always_ff @(posedge clk) begin
`ifdef RV32I_MDU_ALTOPS
        pp_ll <= a_q ^ 32'h5a5a_0f0f;
        pp_lh <= {2'b0, b_q};
        pp_hl <= '0;
        pp_hh <= {32'b0, op_q[1:0]};
`else
        pp_ll <= 32'(a_lo) * 32'(b_lo);
        pp_lh <= $signed({1'b0, a_lo}) * b_hi;                 // 17x17 signed
        pp_hl <= a_hi * $signed({1'b0, b_lo});
        pp_hh <= a_hi * b_hi;
`endif
        mid  <= pp_lh + pp_hl;
        ll_2 <= pp_ll;
        hh_2 <= pp_hh[31:0];
    end

`ifdef RV32I_MDU_ALTOPS
    // low word a ^ k, high word b + funct3[1:0]: different for each mul op, cheap to model
    assign prod = {mid[31:0] + hh_2, ll_2};
`else
    assign prod = {32'b0, ll_2} + {{13{mid[34]}}, mid, 16'b0} + {hh_2, 32'b0};
`endif

    // ---------------------------------------------------------------- divide
    logic        dv_setup, dv_fix;  // the setup and fix-up cycles
    logic [5:0]  dv_cnt;            // steps left
    logic [31:0] quo, rem, dvs;
    logic        q_neg, r_neg, div0;
    logic [32:0] diff;
    logic [32:0] rem_sh;
    logic        d_sgn;

    assign d_sgn  = !op_q[0];                   // div and rem; divu and remu have bit 0 set
    assign rem_sh = {rem, quo[31]};
    assign diff   = rem_sh - {1'b0, dvs};       // bit 32 set: it didn't go

    logic [31:0] q_fix, r_fix;
`ifdef RV32I_MDU_ALTOPS
    // quotient a - b, remainder a ^ b, each with a different twist for the signed form
    assign q_fix = (a_q - b_q) ^ {31'b0, d_sgn};
    assign r_fix = (a_q ^ b_q) + {31'b0, d_sgn};
`else
    assign q_fix = div0 ? 32'hFFFF_FFFF : (q_neg ? -quo : quo);
    assign r_fix = div0 ? a_q           : (r_neg ? -rem : rem);
`endif

    // ---------------------------------------------------------------- control
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            run_q    <= 1'b0;
            done_q   <= 1'b0;
            mv       <= '0;
            dv_setup <= 1'b0;
            dv_fix   <= 1'b0;
            dv_cnt   <= '0;
            op_q     <= '0;
            a_q      <= '0;
            b_q      <= '0;
            result_q <= '0;
            quo      <= '0;
            rem      <= '0;
            dvs      <= '0;
            q_neg    <= 1'b0;
            r_neg    <= 1'b0;
            div0     <= 1'b0;
        end else if (advance) begin
            // the instruction left EX (or was killed there): ready for the next one
            run_q    <= 1'b0;
            done_q   <= 1'b0;
            mv       <= '0;
            dv_setup <= 1'b0;
            dv_fix   <= 1'b0;
            dv_cnt   <= '0;
        end else if (start) begin
            run_q    <= 1'b1;
            op_q     <= op;
            a_q      <= a;
            b_q      <= b;
            mv       <= op[2] ? 3'b000 : 3'b001;
            dv_setup <= op[2];
        end else if (run_q) begin
            mv <= {mv[1:0], 1'b0};

            if (!is_div && mv[2]) begin
                result_q <= op_q[1:0] == 2'b00 ? prod[31:0] : prod[63:32];
                run_q    <= 1'b0;
                done_q   <= 1'b1;
            end

            if (dv_setup) begin
                dv_setup <= 1'b0;
                quo      <= (d_sgn && a_q[31]) ? -a_q : a_q;
                dvs      <= (d_sgn && b_q[31]) ? -b_q : b_q;
                rem      <= '0;
                q_neg    <= d_sgn && (a_q[31] ^ b_q[31]);
                r_neg    <= d_sgn && a_q[31];
                div0     <= b_q == 32'd0;
                dv_cnt   <= 6'(DIV_STEPS);
            end else if (dv_cnt != 6'd0) begin
                quo    <= {quo[30:0], !diff[32]};
                rem    <= diff[32] ? rem_sh[31:0] : diff[31:0];
                dv_cnt <= dv_cnt - 6'd1;
                dv_fix <= dv_cnt == 6'd1;
            end else if (dv_fix) begin
                dv_fix   <= 1'b0;
                result_q <= op_q[1] ? r_fix : q_fix;
                run_q    <= 1'b0;
                done_q   <= 1'b1;
            end
        end
    end

endmodule
