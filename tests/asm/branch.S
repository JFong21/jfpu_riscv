#include "test.h"

    TEST_BEGIN

    TEST_BR(1,  beq,  5, 5, 1)
    TEST_BR(2,  beq,  5, 6, 0)
    TEST_BR(3,  bne,  5, 6, 1)
    TEST_BR(4,  bne,  5, 5, 0)

    TEST_BR(5,  blt,  -1, 1, 1)
    TEST_BR(6,  blt,  1, -1, 0)
    TEST_BR(7,  blt,  5, 5, 0)
    TEST_BR(8,  bge,  1, -1, 1)
    TEST_BR(9,  bge,  5, 5, 1)
    TEST_BR(10, bge,  -1, 1, 0)

    // the same operands, unsigned: -1 is the largest value there is
    TEST_BR(11, bltu, 1, -1, 1)
    TEST_BR(12, bltu, -1, 1, 0)
    TEST_BR(13, bgeu, -1, 1, 1)
    TEST_BR(14, bgeu, 1, -1, 0)
    TEST_BR(15, bgeu, 5, 5, 1)
    TEST_BR(16, bltu, 0, 1, 1)

    // sum 1..10 with a backward branch
    li      t0, 0
    li      t1, 1
1:  add     t0, t0, t1
    addi    t1, t1, 1
    li      t2, 11
    blt     t1, t2, 1b
    CHECK(17, t0, 55)

    // nested loops, so the redirect and flush repeat under a live counter
    li      t0, 0
    li      t1, 0
2:  li      t2, 0
3:  addi    t0, t0, 1
    addi    t2, t2, 1
    li      s0, 4
    blt     t2, s0, 3b
    addi    t1, t1, 1
    li      s0, 3
    blt     t1, s0, 2b
    CHECK(18, t0, 12)

    // a loop that never runs its body
    li      t0, 0
    li      t1, 5
4:  bge     t1, t1, 5f
    addi    t0, t0, 1
    j       4b
5:  CHECK(19, t0, 0)

    TEST_END
