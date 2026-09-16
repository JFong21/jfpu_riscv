// a load feeding each of the four EX consumer slots in turn - ALU operand,
// store address, store data, branch operand. each one takes the load-use
// stall then forwards out of MEM/WB

#include "test.h"

    TEST_BEGIN

    la      s0, buf

    // ALU operand
    li      t0, 7
    sw      t0, 0(s0)
    lw      t1, 0(s0)
    addi    t2, t1, 3
    CHECK(1, t2, 10)

    // store address - the load result is the base register, not the data
    la      t4, ptrtgt
    sw      t4, 4(s0)
    lw      t3, 4(s0)
    li      t5, 0xabc
    sw      t5, 0(t3)
    la      t4, ptrtgt
    lw      t6, 0(t4)
    CHECK(2, t6, 0xabc)

    // store data
    li      t0, 0x55
    sw      t0, 8(s0)
    lw      t1, 8(s0)
    sw      t1, 12(s0)
    lw      t2, 12(s0)
    CHECK(3, t2, 0x55)

    // branch operand, load on rs1
    li      TESTNUM, 4
    li      t0, 42
    sw      t0, 16(s0)
    lw      t1, 16(s0)
    li      t2, 42
    beq     t1, t2, 4f
    j       fail
4:

    // branch operand, load on rs2
    li      TESTNUM, 5
    li      t0, 17
    sw      t0, 20(s0)
    lw      t1, 20(s0)
    li      t2, 17
    beq     t2, t1, 5f
    j       fail
5:

    TEST_END

    .bss
    .align 2
buf:
    .space 32
ptrtgt:
    .space 4
