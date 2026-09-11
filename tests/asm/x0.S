// x0 stays zero no matter what gets written to it
// the pipeline case is the one worth having - a discarded write into x0 sits in EX/MEM
// looking like any other result, so forwarding has to refuse to hand it over

#include "test.h"

    TEST_BEGIN

    la      s0, xbuf
    li      t0, 0x12345678
    sw      t0, 0(s0)

    addi    x0, t0, 1
    CHECK(1, x0, 0)
    add     x0, t0, t0
    CHECK(2, x0, 0)
    lui     x0, 0xfffff
    CHECK(3, x0, 0)
    lw      x0, 0(s0)
    CHECK(4, x0, 0)
    jal     x0, 1f
    li      t1, 99
1:  CHECK(5, x0, 0)

    add     t1, x0, x0
    CHECK(6, t1, 0)
    addi    t1, x0, 42
    CHECK(7, t1, 42)

    // discarded write then an immediate read of x0 - forwarding must not treat the in-flight result as x0's value
    li      t0, 5
    addi    x0, t0, 1
    add     t1, x0, x0
    CHECK(8, t1, 0)

    // same thing one stage further back
    li      t0, 5
    addi    x0, t0, 1
    nop
    add     t1, x0, x0
    CHECK(9, t1, 0)

    // and through a load, which also must not trigger a load-use stall
    lw      x0, 0(s0)
    add     t1, x0, x0
    CHECK(10, t1, 0)

    TEST_END

    .bss
    .align 2
xbuf:
    .space 8
