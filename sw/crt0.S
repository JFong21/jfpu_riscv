// startup for real programs on rv32i_core: stack, gp, clear .bss, call main
// nothing test-flavoured in here - main isn't expected to return, and if it does we park
// tests/env has its own crt0 with the tohost reporting the harness needs

    .section .text.init, "ax"
    .globl _start
_start:
.option push
.option norelax
    la      gp, __global_pointer$
.option pop
    la      sp, _stack_top

#ifdef __riscv_flen
    // built for the F extension (-march=...f): mstatus.FS starts Off, and every F instruction
    // traps until it isn't. Initial, round to nearest, no flags (docs/f_extension.md)
    li      t0, 0x2000
    csrs    mstatus, t0
    fscsr   zero
#endif
#ifdef __riscv_vector
    // built for the vector extension (-march=..._zve32x): mstatus.VS starts Off, and every
    // vector instruction and vector CSR traps until it isn't. Initial; vxrm round-to-nearest-up
    // (docs/vector.md)
    li      t0, 0x200
    csrs    mstatus, t0
    csrwi   vxrm, 0
#endif

    la      t0, _bss_start
    la      t1, _bss_end
1:  bgeu    t0, t1, 2f
    sw      zero, 0(t0)
    addi    t0, t0, 4
    j       1b

2:  call    main
3:  j       3b
