// producer and consumer exactly three instructions apart - the producer's
// WB and the consumer's ID land in the same cycle, past both forwarding
// paths, so this only works if regfile's write-first bypass is real

#include "test.h"

    TEST_BEGIN

    la      s0, buf

    // register operand
    li      t0, 41
    addi    t6, x0, 0
    addi    t6, x0, 0
    add     t1, t0, x0
    CHECK(1, t1, 41)

    // store data operand
    li      t0, 55
    addi    t6, x0, 0
    addi    t6, x0, 0
    sw      t0, 0(s0)
    lw      t1, 0(s0)
    CHECK(2, t1, 55)

    TEST_END

    .bss
    .align 2
buf:
    .space 4
