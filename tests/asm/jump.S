// jal and jalr, link values, and real call/return nesting

#include "test.h"

    TEST_BEGIN

    // jal links to the instruction after itself and skips what follows
    li      t1, 0
    jal     t0, 1f
back1:
    li      t1, 99
1:  la      t2, back1
    CHECK_REG(1, t0, t2)
    CHECK(2, t1, 0)

    // backward jal, returning through the link register
    li      s0, 0
    j       3f
2:  addi    s0, s0, 1
    jr      s1
3:  jal     s1, 2b
    CHECK(3, s0, 1)

    // jalr has to clear bit 0 of the target. fetch ignores addr[1:0], so an uncleared bit
    // doesn't derail the jump - it turns up later, in anything pc-relative
    // checking the pc directly here, not against a label: a la would be computed off the same skewed pc and agree with it
    la      s0, 4f
    ori     s0, s0, 1
    li      t0, 0
    jalr    ra, s0, 0
    li      t0, 99
4:  CHECK(4, t0, 0)
    auipc   t1, 0
    andi    t1, t1, 3
    CHECK(5, t1, 0)
    andi    t1, ra, 3
    CHECK(6, t1, 0)

    // jalr with a non-zero offset
    la      s0, 5f
    addi    s0, s0, -8
    li      t0, 0
    jalr    ra, s0, 8
    li      t0, 99
5:  CHECK(7, t0, 0)

    // ordinary calls, twice over, so ra has to round-trip
    li      a0, 7
    call    addfive
    CHECK(8, a0, 12)
    li      a0, 100
    call    addfive
    CHECK(9, a0, 105)

    // nested calls through the stack
    li      a0, 1
    call    outer
    CHECK(10, a0, 11)

    // jal with rd = x0 is a plain goto and must not disturb ra
    call    addfive
    mv      s0, ra
    jal     x0, 6f
    li      a0, 99
6:  CHECK_REG(11, ra, s0)

    TEST_END

addfive:
    addi    a0, a0, 5
    ret

outer:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    call    inner
    call    inner
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret

inner:
    addi    a0, a0, 5
    ret
