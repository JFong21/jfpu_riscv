// Xjfnn (rv32i_nnu, docs/nn_extension.md): nn.mac, nn.acc, nn.rq.
// misa's X bit and the encodings agree, whichever way the core was built (NN_EXT): with it,
// the arithmetic, the accumulators, forwarding and load-use into and out of the unit, the
// cycle counts, and the reserved encodings in custom-0 trap. Without it (`make test` runs
// this once with NN_EXT=0) every one of them is an illegal instruction and changes nothing.
// The handler records mcause in s0, mtval in s2, counts traps in s3 and steps over the word.
#include "test.h"

// .insn r opcode, funct3, funct7, rd, rs1, rs2 - funct7 is the accumulator number
#define NN_MAC(a, r1, r2)       .insn r 0x0b, 0, a, x0, r1, r2
#define NN_ACC(rd, a, r1)       .insn r 0x0b, 1, a, rd, r1, x0
#define NN_RQ(rd, a, r1, r2)    .insn r 0x0b, 2, a, rd, r1, r2

// cfg for nn.rq: m[15:0], s[20:16], relu[24]
#define CFG(m, s, relu)         ((m) | ((s) << 16) | ((relu) << 24))

// acc[a] = v, then rd = requant(acc[a], cfg) (and acc[a] = 0)
#define RQ_CASE(num, v, m, s, relu, expect) \
        li      t0, v;                  \
        NN_ACC(x0, 2, t0);              \
        li      t1, CFG(m, s, relu);    \
        NN_RQ(t2, 2, t1, x0);           \
        CHECK(num, t2, expect)

// a reserved custom-0 word: it traps as illegal (cause 2, mtval = the word), a0 untouched
#define BAD(num, insn)                  \
        li      a0, 77;                 \
        li      s3, 0;                  \
        .word   insn;                   \
        CHECK(num, s3, 1);              \
        CHECK(num, s0, 2);              \
        CHECK(num, s2, insn);           \
        CHECK(num, a0, 77)

TEST_BEGIN
        la      t0, handler
        csrw    mtvec, t0
        li      s3, 0

        csrr    t0, misa
        srli    t0, t0, 23
        andi    t0, t0, 1
        beqz    t0, no_nn

        // ---- clear all four, then one dot product each way round
        NN_ACC(x0, 0, x0)
        NN_ACC(x0, 1, x0)
        NN_ACC(x0, 2, x0)
        NN_ACC(x0, 3, x0)
        li      a0, 0x01020304
        li      a1, 0x05060708
        NN_MAC(0, a0, a1)               // 4*8 + 3*7 + 2*6 + 1*5
        NN_ACC(t0, 0, x0)
        CHECK(1, t0, 70)
        NN_ACC(t0, 0, x0)               // the read cleared it
        CHECK(2, t0, 0)

        // signed bytes: 1*1 + 127*127 + (-1)(-1) + (-128)(-128)
        li      a0, 0x80ff7f01
        NN_MAC(1, a0, a0)
        NN_ACC(t0, 1, x0)
        CHECK(3, t0, 32515)
        // -128 * 127, four times
        li      a0, 0x80808080
        li      a1, 0x7f7f7f7f
        NN_MAC(1, a0, a1)
        NN_ACC(t0, 1, x0)
        CHECK(4, t0, -65024)

        // ---- back to back into one accumulator, and interleaved over all four
        li      a0, 0x01010101
        li      a1, 0x02020202          // 8 per mac
        NN_MAC(2, a0, a1)
        NN_MAC(2, a0, a1)
        NN_MAC(2, a0, a1)
        NN_MAC(2, a0, a1)
        NN_MAC(3, a0, a0)               // 4
        NN_MAC(0, a1, a1)               // 16
        NN_MAC(2, a0, a1)
        NN_MAC(1, a0, a1)               // 8
        NN_MAC(3, a0, a0)
        NN_ACC(t0, 2, x0)
        CHECK(5, t0, 40)
        NN_ACC(t0, 3, x0)
        CHECK(6, t0, 8)
        NN_ACC(t0, 0, x0)
        CHECK(7, t0, 16)
        NN_ACC(t0, 1, x0)
        CHECK(8, t0, 8)

        // ---- nn.acc sets the new value and returns the old, rd = rs1 too
        li      t0, 1000
        NN_ACC(x0, 1, t0)
        NN_MAC(1, a0, a1)
        li      t0, -5
        NN_ACC(t0, 1, t0)               // t0 = 1008, acc1 = -5
        CHECK(9, t0, 1008)
        NN_MAC(1, a0, a1)
        NN_ACC(t0, 1, x0)
        CHECK(10, t0, 3)

        // ---- forwarding into nn.mac from EX/MEM and MEM/WB, and a load right behind
        la      t3, data
        li      a0, 0x00000003
        addi    a1, x0, 5               // EX/MEM -> rs2
        NN_MAC(0, a0, a1)               // 15
        addi    a2, x0, 7
        nop
        NN_MAC(0, a2, a0)               // MEM/WB -> rs1: 21
        lw      a3, 0(t3)               // 0x01010101
        NN_MAC(0, a3, a3)               // load-use: 4
        lw      a3, 4(t3)               // 0xfffefdfc: -1 -2 -3 -4
        nop
        NN_MAC(0, a3, a3)               // 1 + 4 + 9 + 16 = 30
        NN_ACC(t0, 0, x0)
        CHECK(11, t0, 70)

        // ---- the result forwards on like an ALU op's, and into another nn instruction
        NN_MAC(3, a1, a1)               // 25
        NN_ACC(t0, 3, x0)
        addi    t0, t0, 1               // EX/MEM
        CHECK(12, t0, 26)
        li      t0, 40
        NN_ACC(x0, 3, t0)
        NN_ACC(t1, 3, x0)               // 40
        NN_ACC(x0, 3, t1)               // straight back in
        NN_ACC(t2, 3, x0)
        CHECK(13, t2, 40)

        // ---- requant: rounding, s = 0, relu, saturation both ways, the largest values
        RQ_CASE(14, 1000, 43384, 24, 1, 3)
        RQ_CASE(15, -1000, 43384, 24, 0, -3)
        RQ_CASE(16, -1000, 43384, 24, 1, 0)
        RQ_CASE(17, 1000000, 43384, 24, 1, 127)
        RQ_CASE(18, -1000000, 43384, 24, 0, -128)
        RQ_CASE(19, 5, 3, 0, 0, 15)
        RQ_CASE(20, -5, 3, 0, 0, -15)
        RQ_CASE(21, 3, 1, 1, 0, 2)              // half rounds up
        RQ_CASE(22, -3, 1, 1, 0, -1)            // ... towards +inf
        RQ_CASE(23, 0x7fffffff, 65535, 31, 0, 127)
        RQ_CASE(24, 0x80000000, 65535, 31, 0, -128)
        RQ_CASE(25, 0x80000000, 65535, 31, 1, 0)
        // nn.rq sets the new value: the bias for the next output
        li      t0, 500
        NN_ACC(x0, 0, t0)
        li      t1, CFG(1, 2, 0)
        li      t2, 12
        NN_RQ(t3, 0, t1, t2)            // (500 + 2) >> 2 = 125, acc0 = 12
        CHECK(26, t3, 125)
        NN_MAC(0, a0, a1)               // + 15
        NN_RQ(t3, 0, t1, x0)            // (27 + 2) >> 2 = 7
        CHECK(27, t3, 7)
        addi    t3, t3, 0               // and forwards on
        CHECK(28, t3, 7)

        // ---- cycles. 16 macs in a row issue one a cycle; nn.acc right behind waits for the
        // last one to land (2 cycles) and then takes one more; nn.rq four
        csrr    s4, mcycle
        .rept 16
        NN_MAC(0, a0, a1)
        .endr
        csrr    s5, mcycle
        sub     t0, s5, s4
        CYCLE_CHECK(29, t0, 17)
        csrr    s4, mcycle
        NN_MAC(1, a0, a1)
        NN_ACC(t0, 1, x0)
        csrr    s5, mcycle
        sub     t0, s5, s4
        CYCLE_CHECK(30, t0, 6)
        csrr    s4, mcycle
        NN_RQ(t0, 1, t1, x0)
        csrr    s5, mcycle
        sub     t0, s5, s4
        CYCLE_CHECK(31, t0, 6)
        NN_ACC(t0, 0, x0)
        CHECK(32, t0, 240)

        // ---- an operand forwarded into nn.acc/nn.rq while it waits for macs to land: it has
        // to be taken as EX gets it, not after the wait (the producer has left by then)
        li      t0, 0x7f7f7f7f          // lui + addi: the addi forwards
        NN_MAC(2, a0, a1)
        NN_ACC(x0, 2, t0)
        NN_ACC(t1, 2, x0)
        CHECK(33, t1, 0x7f7f7f7f)
        li      t2, 0x12345678
        NN_MAC(2, a0, a1)
        NN_RQ(x0, 2, t1, t2)            // rs2 forwarded from the addi two ahead
        NN_ACC(t1, 2, x0)
        CHECK(34, t1, 0x12345678)

        // ---- reserved encodings trap and leave the accumulators alone
        li      t0, 9
        NN_ACC(x0, 0, t0)
        BAD(40, 0x00b5058b)             // nn.mac with rd = a1
        BAD(41, 0x00b5150b)             // nn.acc with rs2 = a1
        BAD(42, 0x00b5350b)             // funct3 011
        BAD(43, 0x08b5250b)             // nn.rq with funct7 0000100
        BAD(44, 0x40b5250b)             // nn.rq with funct7 0100000
        NN_ACC(t0, 0, x0)
        CHECK(45, t0, 9)
        TEST_END

no_nn:
        BAD(51, 0x00b5000b)             // nn.mac acc0, a0, a1
        BAD(52, 0x0005150b)             // nn.acc a0, acc0, a0
        BAD(53, 0x00b5250b)             // nn.rq a0, acc0, a0, a1
        BAD(54, 0x06b5000b)             // nn.mac acc3, a0, a1
        TEST_END

handler:
        csrr    s0, mcause
        csrr    s2, mtval
        addi    s3, s3, 1
        csrr    t6, mepc
        addi    t6, t6, 4
        csrw    mepc, t6
        mret

        .data
        .balign 4
data:
        .word   0x01010101
        .word   0xfffefdfc
