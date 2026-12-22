// misaligned exceptions: loads and stores at an address their size doesn't divide, and jumps
// or taken branches to a target with bit 1 set. Each one traps with the right mcause, mepc
// and mtval, and has no effect: no register written, nothing stored to RAM, the bus or the
// timer. The naturally aligned cases next to them don't trap.
// The handler records mcause in s0, mepc in s1, mtval in s2, counts traps in s3, and steps
// mepc over the instruction
#include "test.h"

TEST_BEGIN
        la      t0, handler
        csrw    mtvec, t0
        li      s3, 0
        la      s5, scratch             // 8 bytes: 0x5a5a5a5a 0x01234567

        // loads: lh/lhu at odd addresses, lw at offsets 1..3. rd keeps its old value
        li      a0, 77
1:      lh      a0, 1(s5)
        CHECK(1, s0, 4)
        la      t0, 1b
        CHECK_REG(2, s1, t0)
        addi    t0, s5, 1
        CHECK_REG(3, s2, t0)
        CHECK(4, a0, 77)
        lhu     a0, 3(s5)
        CHECK(5, s0, 4)
        lw      a0, 1(s5)
        lw      a0, 2(s5)
        lw      a0, 3(s5)
        CHECK(6, s3, 5)
        CHECK(7, a0, 77)
        addi    t0, s5, 3
        CHECK_REG(8, s2, t0)

        // aligned neighbours don't trap: lh at +2, lb/lbu anywhere, lw at +4
        li      s3, 0
        lh      a1, 2(s5)
        lb      a1, 3(s5)
        lbu     a1, 1(s5)
        lw      a1, 4(s5)
        CHECK(9, s3, 0)
        CHECK(10, a1, 0x01234567)

        // stores: nothing lands
        li      t1, -1
1:      sh      t1, 1(s5)
        CHECK(11, s0, 6)
        la      t0, 1b
        CHECK_REG(12, s1, t0)
        addi    t0, s5, 1
        CHECK_REG(13, s2, t0)
        sw      t1, 2(s5)
        sw      t1, 5(s5)
        sh      t1, 7(s5)
        CHECK(14, s3, 4)
        lw      t0, 0(s5)
        CHECK(15, t0, 0x5a5a5a5a)
        lw      t0, 4(s5)
        CHECK(16, t0, 0x01234567)
        sb      t1, 1(s5)               // a byte store at any offset is fine
        lw      t0, 0(s5)
        CHECK(17, t0, 0x5a5aff5a)
        CHECK(18, s3, 4)

        // a misaligned store to the bus and to the timer goes nowhere
        li      t2, MMIO_BASE
        li      t1, 0x11223344
        sw      t1, 0(t2)
        li      t1, -1
        sw      t1, 2(t2)
        sh      t1, 1(t2)
        lw      t0, 0(t2)
        CHECK(19, t0, 0x11223344)
        li      t2, MTIMECMP
        sw      x0, 2(t2)               // would make mtimecmp small if it landed
        lw      t0, 0(t2)
        CHECK(20, t0, -1)
        lw      t0, 1(t2)               // and a misaligned timer load
        CHECK(21, s0, 4)
        CHECK(22, s3, 8)

        // the base forwarded from the instruction right before it, and from a load
        li      s3, 0
        addi    a3, s5, 3
        lw      a0, 0(a3)
        CHECK(23, s0, 4)
        CHECK_REG(24, s2, a3)
        la      a4, ptr
        lw      a3, 0(a4)               // a3 = scratch + 2, from memory
        lw      a0, 0(a3)               // load-use stall, then the trap
        CHECK(25, s0, 4)
        CHECK_REG(26, s2, a3)
        CHECK(27, s3, 2)

        // jal to a target with bit 1 set: cause 0, mtval = target, no link written
        li      s3, 0
        li      ra, 55
1:      jal     ra, 2f+2
        CHECK(28, s0, 0)
        la      t0, 1b
        CHECK_REG(29, s1, t0)
        la      t0, 2f+2
        CHECK_REG(30, s2, t0)
        CHECK(31, ra, 55)
        j       3f
2:      j       fail
        j       fail
3:
        // jalr: bit 1 of rs1 + imm traps, bit 0 alone is just cleared
        la      t0, 2f
        li      a2, 66
1:      jalr    a2, 2(t0)
        CHECK(32, s0, 0)
        addi    t1, t0, 2
        CHECK_REG(33, s2, t1)
        CHECK(34, a2, 66)
        jalr    a2, 3(t0)               // (2f + 3) & ~1 = 2f + 2: traps too
        CHECK(35, s3, 3)
        jalr    a2, 1(t0)               // 2f + 1 & ~1 = 2f: fine
        j       fail
2:      CHECK(36, s3, 3)

        // branches: only a taken one traps
        li      s3, 0
        li      t1, 5
        bne     t1, t1, 2f+2            // not taken: no trap
        CHECK(37, s3, 0)
1:      beq     t1, t1, 2f+2
        CHECK(38, s0, 0)
        la      t0, 1b
        CHECK_REG(39, s1, t0)
        la      t0, 2f+2
        CHECK_REG(40, s2, t0)
        addi    t2, t1, 1               // forwarded operand, taken
        blt     t1, t2, 2f-2
        CHECK(41, s3, 2)
        j       3f
2:      j       fail
3:
        TEST_END

handler:
        csrr    s0, mcause
        csrr    s1, mepc
        csrr    s2, mtval
        addi    s3, s3, 1
        addi    t6, s1, 4
        csrw    mepc, t6
        mret

        .data
        .balign 4
scratch: .word 0x5a5a5a5a, 0x01234567
ptr:     .word scratch + 2
