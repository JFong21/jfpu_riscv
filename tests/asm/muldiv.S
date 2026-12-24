// M extension (rv32i_mdu): every op against corner operands, then the pipeline around the
// unit: forwarding into and out of an M instruction, back-to-back dependent ones, a load
// right ahead, a branch on the result, an M instruction killed in a branch shadow or written
// to x0, bus accesses around it, an interrupt that arrives while a divide runs, and the
// cycle count of each (4 extra for a multiply, 35 for a divide)
// The corner table's expected values come from a Python model of the spec, not the RTL
#include "test.h"

        .option arch, +m

TEST_BEGIN
        la      t0, handler
        csrw    mtvec, t0
        li      s3, 0

        // ---- forwarding into an M instruction: from MEM, from WB, from the register file
        li      a0, 6
        mul     a1, a0, a0              // a0 from EX/MEM
        CHECK(1, a1, 36)
        li      a0, 7
        nop
        mul     a1, a0, a0              // a0 from WB
        CHECK(2, a1, 49)
        li      a0, -9
        nop
        nop
        mulh    a1, a0, a0              // a0 from the register file
        CHECK(3, a1, 0)

        // ---- forwarding out of one: its result is in MEM, then in WB, for the next one
        li      a0, 1000
        li      a1, 7
        div     a2, a0, a1
        add     a3, a2, a2              // from EX/MEM
        CHECK(4, a3, 284)
        rem     a2, a0, a1
        nop
        add     a3, a2, a1              // from WB
        CHECK(5, a3, 13)

        // ---- back-to-back, each needing the one before
        li      a0, 12345
        li      a1, -67
        mul     a2, a0, a1
        mulh    a3, a2, a2
        div     a4, a2, a1
        rem     a5, a2, a0
        divu    a6, a4, a1
        CHECK(6, a2, -827115)
        CHECK(7, a3, 159)
        CHECK(8, a4, 12345)
        CHECK(9, a5, 0)
        CHECK(10, a6, 0)

        // ---- a load right ahead of it (load-use), and into both operands
        la      s7, scratch
        li      t0, 0x10001
        sw      t0, 0(s7)
        lw      t1, 0(s7)
        mulhu   t2, t1, t1
        CHECK(11, t2, 1)
        lw      t1, 0(s7)
        nop
        remu    t2, t1, t1
        CHECK(12, t2, 0)

        // ---- a branch on the result, right behind it
        li      a0, 9
        li      a1, 3
        li      t2, 0
        divu    t0, a0, a1
        li      t1, 3
        beq     t0, t1, 1f
        li      t2, 1
1:      CHECK(13, t2, 0)
        mul     t0, a0, a1
        bne     t0, x0, 1f
        li      t2, 1
1:      CHECK(14, t2, 0)

        // ---- the result as a store's data and address
        la      s7, scratch
        li      a0, 4
        li      a1, 1
        mul     t0, a0, a1              // 4: the offset
        add     t4, s7, t0
        mulhsu  t1, a0, a0              // 0
        li      t5, 0x55
        sw      t5, 0(t4)
        sw      t1, 0(t4)
        lw      t6, 4(s7)
        CHECK(15, t6, 0)

        // ---- killed in a branch shadow, or by a jump: nothing written, and no stall left behind
        li      a0, 1
        li      a1, 77
        beq     a0, a0, 1f
        div     a1, a0, a0
        mul     a1, a0, a0
1:      CHECK(16, a1, 77)
        j       1f
        rem     a1, a0, a0
1:      CHECK(17, a1, 77)

        // ---- rd = x0 writes nothing, and a reader of x0 right behind sees 0
        li      a0, 5
        mul     x0, a0, a0
        add     t0, x0, x0
        CHECK(18, t0, 0)
        div     x0, a0, a0
        CHECK(19, x0, 0)

        // ---- bus accesses on either side: an MMIO load into it, its result stored to MMIO
        li      s7, MMIO_BASE
        li      t0, 1234
        sw      t0, 0(s7)
        lw      t1, 0(s7)
        li      t2, 10
        div     t4, t1, t2
        sw      t4, 4(s7)
        lw      t5, 4(s7)
        CHECK(20, t5, 123)
        lw      t1, 0(s7)
        rem     t4, t1, t2
        CHECK(21, t4, 4)

        // ---- cycle counts: mcycle around one M op, the same with a nop in its place
        csrr    t0, mcycle
        nop
        csrr    t1, mcycle
        sub     s4, t1, t0              // baseline
        csrr    t0, mcycle
        mul     a2, a0, a0
        csrr    t1, mcycle
        sub     t1, t1, t0
        sub     t1, t1, s4
        CYCLE_CHECK(22, t1, 4)
        csrr    t0, mcycle
        div     a2, a0, a0
        csrr    t1, mcycle
        sub     t1, t1, t0
        sub     t1, t1, s4
        CYCLE_CHECK(23, t1, 35)

        // ---- an interrupt while divides run: taken once, on one of them, and every
        // result still right (the divide it lands on runs again after mret)
        li      t0, 0x800
        csrw    mie, t0
        csrsi   mstatus, 8
        li      a0, 1000000
        li      a1, 7
        li      s7, IRQ_RAISE
        li      t0, 1
        sw      t0, 0(s7)
        div     a2, a0, a1
        div     a3, a2, a1
        div     a4, a3, a1
        rem     a5, a0, a1
        csrci   mstatus, 8
        CHECK(24, s3, 1)
        CHECK(25, a2, 142857)
        CHECK(26, a3, 20408)
        CHECK(27, a4, 2915)
        CHECK(28, a5, 1)
        CHECK(29, s0, 0x8000000b)
        // it landed on a divide (mepc), not between them
        csrr    t0, mepc
        lw      t1, 0(t0)
        li      t2, 0xfe00707f          // opcode, funct3 and funct7
        and     t1, t1, t2
        li      t2, 0x02004033          // div
        CHECK_REG(30, t1, t2)

        // ---- the spec's corner cases, every op: a table of {a, b, then the eight results in
        // funct3 order}. The subtest number is 100 + row * 8 + op
        la      s1, corners
        li      s2, 100
        la      s5, corners_end
1:      lw      t0, 0(s1)
        lw      t1, 4(s1)
        mul     t2, t0, t1
        lw      s7, 8(s1)
        mv      TESTNUM, s2
        bne     t2, s7, fail
        mulh    t2, t0, t1
        lw      s7, 12(s1)
        addi    TESTNUM, s2, 1
        bne     t2, s7, fail
        mulhsu  t2, t0, t1
        lw      s7, 16(s1)
        addi    TESTNUM, s2, 2
        bne     t2, s7, fail
        mulhu   t2, t0, t1
        lw      s7, 20(s1)
        addi    TESTNUM, s2, 3
        bne     t2, s7, fail
        div     t2, t0, t1
        lw      s7, 24(s1)
        addi    TESTNUM, s2, 4
        bne     t2, s7, fail
        divu    t2, t0, t1
        lw      s7, 28(s1)
        addi    TESTNUM, s2, 5
        bne     t2, s7, fail
        rem     t2, t0, t1
        lw      s7, 32(s1)
        addi    TESTNUM, s2, 6
        bne     t2, s7, fail
        remu    t2, t0, t1
        lw      s7, 36(s1)
        addi    TESTNUM, s2, 7
        bne     t2, s7, fail
        addi    s1, s1, 40
        addi    s2, s2, 8
        bltu    s1, s5, 1b

        TEST_END

// counts interrupts in s3, mcause in s0, and drops the external line
handler:
        addi    s3, s3, 1
        csrr    s0, mcause
        li      t6, IRQ_ACK
        sw      x0, 0(t6)
        mret

        .data
        .balign 4
scratch:
        .word   0, 0, 0, 0

        // a, b, mul, mulh, mulhsu, mulhu, div, divu, rem, remu
corners:
        .word   0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0xffffffff, 0xffffffff, 0x00000000, 0x00000000
        .word   0x00000001, 0x00000001, 0x00000001, 0x00000000, 0x00000000, 0x00000000, 0x00000001, 0x00000001, 0x00000000, 0x00000000
        .word   0x00000003, 0x00000007, 0x00000015, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000003, 0x00000003
        .word   0x00000007, 0x00000003, 0x00000015, 0x00000000, 0x00000000, 0x00000000, 0x00000002, 0x00000002, 0x00000001, 0x00000001
        .word   0xffffffff, 0x00000001, 0xffffffff, 0xffffffff, 0xffffffff, 0x00000000, 0xffffffff, 0xffffffff, 0x00000000, 0x00000000
        .word   0x00000001, 0xffffffff, 0xffffffff, 0xffffffff, 0x00000000, 0x00000000, 0xffffffff, 0x00000000, 0x00000000, 0x00000001
        .word   0xffffffff, 0xffffffff, 0x00000001, 0x00000000, 0xffffffff, 0xfffffffe, 0x00000001, 0x00000001, 0x00000000, 0x00000000
        .word   0x80000000, 0xffffffff, 0x80000000, 0x00000000, 0x80000000, 0x7fffffff, 0x80000000, 0x00000000, 0x00000000, 0x80000000
        .word   0x80000000, 0x00000001, 0x80000000, 0xffffffff, 0xffffffff, 0x00000000, 0x80000000, 0x80000000, 0x00000000, 0x00000000
        .word   0x80000000, 0x80000000, 0x00000000, 0x40000000, 0xc0000000, 0x40000000, 0x00000001, 0x00000001, 0x00000000, 0x00000000
        .word   0x7fffffff, 0x7fffffff, 0x00000001, 0x3fffffff, 0x3fffffff, 0x3fffffff, 0x00000001, 0x00000001, 0x00000000, 0x00000000
        .word   0x7fffffff, 0x80000000, 0x80000000, 0xc0000000, 0x3fffffff, 0x3fffffff, 0x00000000, 0x00000000, 0x7fffffff, 0x7fffffff
        .word   0xfffffff9, 0x00000003, 0xffffffeb, 0xffffffff, 0xffffffff, 0x00000002, 0xfffffffe, 0x55555553, 0xffffffff, 0x00000000
        .word   0x00000007, 0xfffffffd, 0xffffffeb, 0xffffffff, 0x00000006, 0x00000006, 0xfffffffe, 0x00000000, 0x00000001, 0x00000007
        .word   0xfffffff9, 0xfffffffd, 0x00000015, 0x00000000, 0xfffffff9, 0xfffffff6, 0x00000002, 0x00000000, 0xffffffff, 0xfffffff9
        .word   0x075bcd15, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0xffffffff, 0xffffffff, 0x075bcd15, 0x075bcd15
        .word   0x80000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0xffffffff, 0xffffffff, 0x80000000, 0x80000000
        .word   0xffff8000, 0x00008000, 0xc0000000, 0xffffffff, 0xffffffff, 0x00007fff, 0xffffffff, 0x0001ffff, 0x00000000, 0x00000000
        .word   0xdeadbeef, 0x12345678, 0x5621ca08, 0xfda16776, 0xfda16776, 0x0fd5bdee, 0xffffffff, 0x0000000c, 0xf0e21567, 0x0439b14f
        .word   0x0000ffff, 0x0000ffff, 0xfffe0001, 0x00000000, 0x00000000, 0x00000000, 0x00000001, 0x00000001, 0x00000000, 0x00000000
        .word   0x12345678, 0x00010000, 0x56780000, 0x00001234, 0x00001234, 0x00001234, 0x00001234, 0x00001234, 0x00005678, 0x00005678
corners_end:
