// load-use stalls back to back, and a stall immediately followed by
// something dependent on the instruction that just resolved it - the
// off-by-one case for the bubble/forward interaction

#include "test.h"

    TEST_BEGIN

    la      s0, buf
    li      t0, 10
    sw      t0, 0(s0)
    li      t0, 20
    sw      t0, 4(s0)

    lw      t1, 0(s0)
    addi    t2, t1, 1
    addi    t3, t2, 1
    CHECK(1, t3, 12)

    // second stall chained right onto the tail of the first
    lw      t4, 4(s0)
    addi    t5, t4, 1
    addi    t6, t5, 1
    CHECK(2, t6, 22)

    // two loads back to back, each stalling on its own, one consumer of both
    lw      t1, 0(s0)
    lw      t2, 4(s0)
    add     t3, t1, t2
    CHECK(3, t3, 30)

    TEST_END

    .bss
    .align 2
buf:
    .space 8
