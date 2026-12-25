// Xjfnn: packed int8 multiply-accumulate for neural networks (docs/nn_extension.md)
//
// Three instructions in the custom-0 opcode space (0001011), R-type, funct7 = 00000aa where
// aa picks one of four 32-bit accumulators that live here, not in the register file:
//
//   nn.mac  aa, rs1, rs2   funct3 000  acc[aa] += sum over i of int8(rs1.byte i) * int8(rs2.byte i)
//                                      rd must be x0: nothing goes to the register file
//   nn.acc  rd, aa, rs1    funct3 001  rd = acc[aa], then acc[aa] = rs1        (rs2 must be x0)
//   nn.rq   rd, aa, rs1, rs2  funct3 010  rd = requant(acc[aa], rs1), then acc[aa] = rs2
//
// requant is the accelerator's (rtl/accel/requant.sv in the SoC): rs1 = {7'b0, relu, 3'b0,
// s[4:0], m[15:0]}, p = acc * m (m unsigned), p = (p + 2^(s-1)) >>> s when s > 0, then clamp
// to [-128, 127], or [0, 127] with relu. The result is that int8, sign-extended.
//
// Why the accumulators live here: with rd as a third source, nn.mac would need a third
// register-file read port and a third forwarding path. Kept here, nn.mac only reads two
// registers and writes none, so it never waits on anything, a dependent nn.mac can follow it
// every cycle, and its math can take as many pipeline stages as timing wants.
//
// nn.mac is fire-and-forget. When it retires in EX (`commit`, the core's retire, so a trap,
// an interrupt, a debug halt or a replay that kills it there leaves no trace) its operands go
// into x_q/w_q, and from there the unit's own little pipeline takes over, whatever the core
// does next (stalls included):
//     C+1  x_q, w_q, i0        <- op_a, op_b, aa              (v0)
//     C+2  p_q[0..3]           <- the four 8x8 signed products (v1)
//     C+3  acc[i1]             <- acc[i1] + p0 + p1 + p2 + p3
// nn.acc and nn.rq read an accumulator, so they wait in EX (busy, like an M instruction)
// until that pipeline is empty. Their operands are taken in their first cycle in EX that
// isn't held (got_q), while the forwarding mux still has them: by the time the drain is
// over, the producers have left MEM and WB and the mux has moved on to stale values. Then:
//     nn.acc  S    r_acc <- acc[aa]; result next cycle           (busy 1 cycle + the drain)
//     nn.rq   S    r_acc, cfg, nv <- acc[aa], rs1, rs2
//             S+1  prod  <- r_acc * m        (a 32x16 multiply, 2 DSP48)
//             S+2  sh1   <- prod >>> (s - 1)          (prod for s = 0)
//             S+3  result <- clamp((sh1 + 1) >>> 1)  (busy 4 cycles + the drain)
// The accumulator write (acc[aa] = rs1 or rs2) waits for the instruction to retire, so if
// an interrupt takes it after the result is in, nothing has changed and it simply runs again
// after mret. The new value is latched at the start, like rv32i_mdu's operands.
//
// busy is built from flops only (the request is the ID/EX register, the rest is here).
//
// RV32I_NNU_ALTOPS (formal only): nn.mac adds a ^ b instead of the dot product and nn.rq
// returns acc ^ cfg, so the property checker can model them cheaply (rv32i_isa_formal); the
// latencies stay the same. The arithmetic is checked in simulation (tb_rv32i_nnu, dv).

module rv32i_nnu (
    input  logic        clk,
    input  logic        rst_n,

    input  logic        req,        // EX holds a valid nn instruction (funct3 below)
    input  logic [2:0]  op,         // funct3: 000 mac, 001 acc, 010 rq
    input  logic [1:0]  idx,        // funct7[1:0], the accumulator
    input  logic        hold,       // frozen (mem_stall) or operands not in (load_use): don't start
    input  logic        advance,    // ID/EX loads something new this cycle: forget the result
    input  logic        commit,     // the nn instruction in EX retires this cycle
    input  logic [31:0] a,          // op_a, op_b: rs1 and rs2 after forwarding
    input  logic [31:0] b,

    output logic        busy,       // EX must hold: no result yet (nn.acc, nn.rq)
    output logic [31:0] result      // valid once busy has dropped, until advance
);

    localparam logic [2:0] NN_MAC = 3'b000;
    localparam logic [2:0] NN_ACC = 3'b001;

    logic [3:0][31:0] acc;

    // ------------------------------------------------------------- nn.mac pipeline
    logic        v0, v1;
    logic [1:0]  i0, i1;
    logic [31:0] x_q, w_q;
    logic signed [3:0][15:0] p_q;
`ifdef RV32I_NNU_ALTOPS
    logic [31:0] alt_q;
`endif
    logic        is_mac;

    assign is_mac = op == NN_MAC;

    // the operand flops just follow EX while it holds an nn.mac; only the last value, from
    // the cycle it retires, counts (v0). No reset: v0 says when they mean something
    always_ff @(posedge clk) begin
        if (req && is_mac) begin
            x_q <= a;
            w_q <= b;
            i0  <= idx;
        end
        for (int i = 0; i < 4; i++)
            p_q[i] <= $signed(x_q[8*i +: 8]) * $signed(w_q[8*i +: 8]);
`ifdef RV32I_NNU_ALTOPS
        alt_q <= x_q ^ w_q;
`endif
        i1 <= i0;
    end

    logic [31:0] dot;
`ifdef RV32I_NNU_ALTOPS
    assign dot = alt_q;
`else
    assign dot = 32'($signed(p_q[0]) + $signed(p_q[1])) + 32'($signed(p_q[2]) + $signed(p_q[3]));
`endif

    // ------------------------------------------------------------- nn.acc / nn.rq
    logic        rd_req, run_q, done_q, start, drained, got_q, take;
    logic [31:0] cfg_in, nv_in;
    logic [2:0]  rv;                   // nn.rq stages S+1..S+3 hold a valid value
    logic [31:0] r_acc, cfg_q, nv_q, result_q;
    logic signed [48:0] prod, sh1, sh;

    assign rd_req  = req && !is_mac;
    assign drained = !v0 && !v1;
    assign busy    = rd_req && !done_q;
    // operands: from the forwarding mux in the first cycle that isn't held, then from got_q's
    // copy. take: that first cycle
    assign take    = rd_req && !got_q && !run_q && !done_q && !hold;
    assign cfg_in  = got_q ? cfg_q : a;
    assign nv_in   = got_q ? nv_q : (op == NN_ACC ? a : b);
    assign start   = rd_req && !run_q && !done_q && drained && (got_q || take);
    assign result  = result_q;

    // requant: m = cfg[15:0] unsigned, s = cfg[20:16], relu = cfg[24]
    logic [4:0]  s_q;
    logic        relu_q;
    logic [4:0]  sm1;
    assign s_q    = cfg_q[20:16];
    assign relu_q = cfg_q[24];
    assign sm1    = (s_q == 5'd0) ? 5'd0 : s_q - 5'd1;

    // (p + 2^(s-1)) >>> s == ((p >>> (s-1)) + 1) >>> 1 for s > 0, so the barrel shift and the
    // rounding add go in different cycles (one stage doing both was the core's worst path)
    always_ff @(posedge clk) begin
        prod <= $signed(r_acc) * $signed({1'b0, cfg_q[15:0]});
        sh1  <= prod >>> sm1;
    end
    assign sh = (s_q == 5'd0) ? sh1 : (sh1 + 49'sd1) >>> 1;

    logic [7:0] clamp;
    always_comb begin
        if (sh > 49'sd127)                        clamp = 8'd127;
        else if (relu_q && sh < 49'sd0)           clamp = 8'd0;
        else if (sh < -49'sd128)                  clamp = 8'h80;
        else                                      clamp = sh[7:0];
    end

    // ------------------------------------------------------------- state
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            acc      <= '0;
            v0       <= 1'b0;
            v1       <= 1'b0;
            run_q    <= 1'b0;
            done_q   <= 1'b0;
            rv       <= '0;
            r_acc    <= '0;
            got_q    <= 1'b0;
            cfg_q    <= '0;
            nv_q     <= '0;
            result_q <= '0;
        end else begin
            v0 <= commit && is_mac;
            v1 <= v0;
            // only one writer at a time: an nn.acc/nn.rq starts after the mac pipeline is
            // empty, and nothing younger can reach it before it has retired
            if (v1)
                acc[i1] <= acc[i1] + dot;
            else if (commit && !is_mac)
                acc[idx] <= nv_q;

            if (advance) begin
                // the instruction left EX (or was killed there): ready for the next one
                run_q  <= 1'b0;
                done_q <= 1'b0;
                got_q  <= 1'b0;
                rv     <= '0;
            end else if (start) begin
                r_acc  <= acc[idx];
                cfg_q  <= cfg_in;
                nv_q   <= nv_in;
                got_q  <= 1'b1;
                if (op == NN_ACC) begin
                    result_q <= acc[idx];
                    done_q   <= 1'b1;
                end else begin
                    run_q <= 1'b1;
                    rv    <= 3'b001;
                end
            end else if (take) begin
                cfg_q  <= a;
                nv_q   <= op == NN_ACC ? a : b;
                got_q  <= 1'b1;
            end else if (run_q) begin
                rv <= {rv[1:0], 1'b0};
                if (rv[2]) begin
`ifdef RV32I_NNU_ALTOPS
                    result_q <= r_acc ^ cfg_q;
`else
                    result_q <= {{24{clamp[7]}}, clamp};
`endif
                    run_q    <= 1'b0;
                    done_q   <= 1'b1;
                end
            end
        end
    end

endmodule
