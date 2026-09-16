// same rd, multiple writers in flight - EX/MEM has to win over MEM/WB every time
// real asm isn't reordered by the assembler, so instruction order here is cycle order

#include "test.h"

    TEST_BEGIN

    // two writers: t0's producer is one back (EX/MEM) and two back (MEM/WB) when the add reads it
    li      t0, 5
    addi    t0, t0, 100
    add     t1, t0, x0
    CHECK(1, t1, 105)

    // same shape, reversed sign so a stale MEM/WB read would be obviously wrong not just off by a bit
    li      t0, -1
    addi    t0, t0, 1
    add     t1, t0, x0
    CHECK(2, t1, 0)

    // rs2 side of the mux, not just rs1
    li      t0, 3
    addi    t0, t0, 4
    add     t1, x0, t0
    CHECK(3, t1, 7)

    // three writers to the same rd back to back, reader must land on the youngest
    li      t0, 1
    addi    t0, t0, 1
    addi    t0, t0, 1
    add     t1, t0, x0
    CHECK(4, t1, 3)

    // both operands hazard on the same in-flight producer at once
    li      t0, 9
    addi    t0, t0, 1
    add     t1, t0, t0
    CHECK(5, t1, 20)

    TEST_END
