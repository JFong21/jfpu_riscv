#include "test.h"

    TEST_BEGIN

    li      t0, 0
    addi    t1, t0, -2048
    CHECK(1, t1, -2048)
    addi    t1, t0, 2047
    CHECK(2, t1, 2047)

    li      t0, 100
    addi    t1, t0, -1
    CHECK(3, t1, 99)

    li      t0, -1
    slti    t1, t0, 0
    CHECK(4, t1, 1)
    sltiu   t1, t0, 0
    CHECK(5, t1, 0)

    // the immediate sign-extends before the unsigned compare, so -1 here
    // means 0xffffffff and the two are equal
    sltiu   t1, t0, -1
    CHECK(6, t1, 0)
    li      t0, 0
    sltiu   t1, t0, -1
    CHECK(7, t1, 1)

    li      t0, 5
    slti    t1, t0, 5
    CHECK(8, t1, 0)
    slti    t1, t0, 6
    CHECK(9, t1, 1)

    li      t0, 0x0f0f0f0f
    xori    t1, t0, -1
    CHECK(10, t1, 0xf0f0f0f0)
    ori     t1, t0, -1
    CHECK(11, t1, -1)
    andi    t1, t0, -1
    CHECK(12, t1, 0x0f0f0f0f)
    andi    t1, t0, 0xff
    CHECK(13, t1, 0x0f)
    ori     t1, t0, 0x70
    CHECK(14, t1, 0x0f0f0f7f)
    xori    t1, t0, 0x0f0
    CHECK(15, t1, 0x0f0f0fff)

    li      t0, 1
    slli    t1, t0, 31
    CHECK(16, t1, 0x80000000)
    li      t0, 0x80000000
    srli    t1, t0, 31
    CHECK(17, t1, 1)
    srai    t1, t0, 31
    CHECK(18, t1, -1)
    li      t0, -16
    srai    t1, t0, 4
    CHECK(19, t1, -1)
    srli    t1, t0, 4
    CHECK(20, t1, 0x0fffffff)
    li      t0, 0x12345678
    slli    t1, t0, 0
    CHECK(21, t1, 0x12345678)
    srai    t1, t0, 0
    CHECK(22, t1, 0x12345678)

    TEST_END
