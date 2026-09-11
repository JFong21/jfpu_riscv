// lui and auipc, plus the pc-relative arithmetic behind la

#include "test.h"

    TEST_BEGIN

    lui     t0, 0x12345
    CHECK(1, t0, 0x12345000)
    lui     t0, 0xfffff
    CHECK(2, t0, 0xfffff000)
    lui     t0, 0
    CHECK(3, t0, 0)
    lui     t0, 0x80000
    CHECK(4, t0, 0x80000000)

    // lui then addi, which is how li builds a full 32-bit constant
    lui     t0, 0x12345
    addi    t0, t0, 0x678
    CHECK(5, t0, 0x12345678)

    // the addi sign-extends, so the lui half has to be pre-compensated
    lui     t0, 0x12346
    addi    t0, t0, -1
    CHECK(6, t0, 0x12345fff)

    // auipc 0 is just the address of the auipc itself
1:  auipc   t0, 0
    la      t1, 1b
    CHECK_REG(7, t0, t1)

    // and a non-zero immediate adds a whole number of 4 KiB pages
    auipc   t0, 1
2:  la      t1, 2b
    addi    t1, t1, -4
    li      t2, 0x1000
    add     t1, t1, t2
    CHECK_REG(8, t0, t1)

    TEST_END
