// the pipeline paths, but reached the way a compiler would reach them
// pipe_*.hex covers the same ground hand-encoded

#include "test.h"

    TEST_BEGIN

    // a dependent chain with no gaps at all
    li      t0, 1
    addi    t1, t0, 1
    addi    t2, t1, 1
    addi    s0, t2, 1
    addi    s1, s0, 1
    CHECK(1, s1, 5)

    // load-use inside a loop, so the stall fires ten times over, store data forwarded out of the addi each go
    la      s0, hbuf
    li      t0, 0
    sw      t0, 0(s0)
    li      t0, 10
    li      t1, 0
1:  lw      t2, 0(s0)
    addi    t2, t2, 1
    sw      t2, 0(s0)
    addi    t1, t1, 1
    blt     t1, t0, 1b
    lw      t2, 0(s0)
    CHECK(2, t2, 10)

    // branch operand produced by the instruction right before it
    li      TESTNUM, 3
    li      t0, 5
    add     t1, t0, t0
    li      t2, 10
    beq     t1, t2, 2f
    j       fail
2:

    // jalr base produced by the instruction right before it
    li      TESTNUM, 4
    la      s0, 3f
    jalr    ra, s0, 0
    j       fail
3:

    // a store in a taken branch's shadow must never reach memory
    la      s0, hbuf
    li      t0, 0
    sw      t0, 4(s0)
    li      t0, 0x7ad
    li      t1, 1
    beq     t1, t1, 4f
    sw      t0, 4(s0)
    nop
4:  lw      t2, 4(s0)
    CHECK(5, t2, 0)

    // lui and jal are only right if EX folds them before forwarding sees them
    lui     t0, 0x2b
    addi    t1, t0, 4
    CHECK(6, t1, 0x2b004)

    jal     t0, 5f
    li      t1, 99
5:  addi    t1, t0, 4
    la      t2, 5b
    CHECK_REG(7, t1, t2)

    TEST_END

    .bss
    .align 2
hbuf:
    .space 16
