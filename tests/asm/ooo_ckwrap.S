// rv32i_ooo: an old branch waits while many younger loads come and go
#include "test.h"
        .option arch, +m
    TEST_BEGIN
        la      a0, data
        li      s0, 1000000
        li      s1, 3
        .irp r, 2,3,4,5,6,7,8,9,10,11
        li      s\r, 100+\r
        .endr
        div     t0, s0, s1
        div     t0, t0, s1
        bnez    t0, b_taken          // taken, predicted not taken: a mispredict once it resolves
        .rept 12
        lw      t1, 0(a0)            // 0
        beqz    t1, 1f               // taken, BTB cold: mispredict; the loads after it are wrong path
        lw      t2, 4(a0)
        lw      t2, 4(a0)
        sw      t2, 8(a0)
1:
        .endr
        j       fail
b_taken:
        // a slow instruction, then more stores than the queue holds: they wait behind it
        div     t0, s0, s1
        .irp r, 2,3,4,5,6,7,8,9,10,11
        sw      s\r, 16+4*\r(a0)
        .endr
        .irp r, 2,3,4,5,6,7,8,9,10,11
        lw      t4, 16+4*\r(a0)
        CHECK(\r, t4, 100+\r)
        .endr
    TEST_END
        .data
data:   .word 0, 7, 0, 0
        .space 128
