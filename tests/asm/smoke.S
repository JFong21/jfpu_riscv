// proves the toolchain, linker script and crt0 all line up

#include "test.h"

    TEST_BEGIN

    li      t0, 5
    li      t1, 7
    add     t2, t0, t1
    CHECK(1, t2, 12)

    la      t3, scratch
    sw      t2, 0(t3)
    lw      t4, 0(t3)
    CHECK(2, t4, 12)

    TEST_END

    .data
scratch:
    .word 0
