// branch operand forwarding and the taken/not-taken shadow

#include "test.h"

    TEST_BEGIN

    // rs1 forwarded from MEM/WB, rs2 from EX/MEM, on the same branch
    li      TESTNUM, 1
    li      t0, 7
    addi    t5, x0, 0
    li      t1, 7
    beq     t0, t1, 1f
    j       fail
1:

    // a taken bne with a load in its shadow - the flush has to kill it
    // before it reaches WB, or the sentinel below gets clobbered
    la      s0, buf
    li      t0, 0xdead
    sw      t0, 0(s0)
    li      t4, 0x7ad
    li      t1, 1
    li      t2, 2
    bne     t1, t2, 2f
    lw      t4, 0(s0)
    nop
2:  CHECK(2, t4, 0x7ad)

    // a not-taken branch's fallthrough has to actually run
    li      t0, 0
    li      t1, 5
    li      t2, 6
    beq     t1, t2, 3f
    addi    t0, t0, 1
3:  CHECK(3, t0, 1)

    TEST_END

    .bss
    .align 2
buf:
    .space 4
