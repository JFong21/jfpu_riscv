// bare-metal startup. stack, clear .bss, call main
// the assembly tests never return, they jump straight to pass or fail, so the return path
// here is really for the C tests - they report a failing check by returning its number

#include "test.h"

    .section .text.init, "ax"
    .globl _start
_start:
.option push
.option norelax
    la      gp, __global_pointer$
.option pop
    la      sp, _stack_top
    la      t0, _bss_start
    la      t1, _bss_end
1:  bgeu    t0, t1, 2f
    sw      zero, 0(t0)
    addi    t0, t0, 4
    j       1b

2:  call    main
    beqz    a0, pass
    slli    a0, a0, 1
    ori     a0, a0, 1
    j       halt

    .globl fail
fail:
    slli    a0, TESTNUM, 1
    ori     a0, a0, 1
    j       halt

    .globl pass
pass:
    li      a0, 1

halt:
    li      t0, TOHOST
    sw      a0, 0(t0)
3:  j       3b
