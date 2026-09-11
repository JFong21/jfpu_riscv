// the ten R-type ALU ops. sll/srl/sra/xor/or/and had never run outside tb_alu before this

#include "test.h"

    TEST_BEGIN

    // add wraps rather than trapping
    li      t0, 0x7fffffff
    li      t1, 1
    add     t2, t0, t1
    CHECK(1, t2, 0x80000000)

    li      t0, -1
    li      t1, 1
    add     t2, t0, t1
    CHECK(2, t2, 0)

    li      t0, 5
    li      t1, 12
    sub     t2, t0, t1
    CHECK(3, t2, -7)

    li      t0, 1
    li      t1, 31
    sll     t2, t0, t1
    CHECK(4, t2, 0x80000000)

    li      t0, 0x12345678
    li      t1, 0
    sll     t2, t0, t1
    CHECK(5, t2, 0x12345678)

    // only the low 5 bits of the shift amount count
    li      t0, 1
    li      t1, 33
    sll     t2, t0, t1
    CHECK(6, t2, 2)

    li      t0, 0x80000000
    li      t1, 4
    srl     t2, t0, t1
    CHECK(7, t2, 0x08000000)

    sra     t2, t0, t1
    CHECK(8, t2, 0xf8000000)

    li      t0, -1
    li      t1, 31
    sra     t2, t0, t1
    CHECK(9, t2, -1)
    srl     t2, t0, t1
    CHECK(10, t2, 1)

    // slt and sltu disagree on exactly these operands
    li      t0, -1
    li      t1, 1
    slt     t2, t0, t1
    CHECK(11, t2, 1)
    sltu    t2, t0, t1
    CHECK(12, t2, 0)

    li      t0, 0x80000000
    li      t1, 0x7fffffff
    slt     t2, t0, t1
    CHECK(13, t2, 1)
    sltu    t2, t0, t1
    CHECK(14, t2, 0)

    li      t0, 5
    li      t1, 5
    slt     t2, t0, t1
    CHECK(15, t2, 0)

    li      t0, 0xff00ff00
    li      t1, 0x0f0f0f0f
    xor     t2, t0, t1
    CHECK(16, t2, 0xf00ff00f)
    or      t2, t0, t1
    CHECK(17, t2, 0xff0fff0f)
    and     t2, t0, t1
    CHECK(18, t2, 0x0f000f00)

    // same register on both operand ports
    li      t0, 0x5a5a5a5a
    xor     t2, t0, t0
    CHECK(19, t2, 0)
    and     t2, t0, t0
    CHECK(20, t2, 0x5a5a5a5a)
    sub     t2, t0, t0
    CHECK(21, t2, 0)

    TEST_END
