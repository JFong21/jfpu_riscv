# Vector traps and restart (docs/vector.md) on the V_EXT=1 MMU core (tb_sys, make sys-vtest).
#
# A vector load or store that faults part way stops at the faulting element: vstart = its
# index, the trap value = its address, and everything before it is done. The trap handler
# fixes the cause (maps the page) and returns to the same instruction, which goes on from
# vstart. These tests check each of those facts, and that the elements before vstart are NOT
# done again (the handler changes their memory before resuming; a load must keep the old
# values):
#    1  unit-stride load (e32) crossing into an unmapped page, S mode under Sv32
#    2  unit-stride store, the same; the part before the fault is in memory when it traps
#    3  strided load
#    4  indexed load (unordered) and 5 indexed store (ordered)
#    6  segment load: the fault is in the middle of a segment (vstart = the segment)
#    7  fault-only-first: trims vl, no trap; 8 a fault at element 0 still traps
#    9  misaligned element of a strided load and 10 store (M mode): vstart = that element
#   11  unit-stride e8 load from a misaligned base (word accesses) crossing into the unmapped page
#   12  timer interrupts at a high rate during long loads and stores: the data are right, and
#       some interrupts were taken in the middle of one (vstart != 0 in the handler)
#   13  mstatus.VS Off: vector instructions and vector CSRs are illegal; Dirty after a vector op
#   14  vstart != 0: arithmetic is illegal (vstart kept); a load starts at vstart
#   15  vill after a reserved vtype: vector instructions illegal, vset still fine
#   16  the same as 12 with S mode and translated loads/stores (and page faults on the way)
#   17  a load trapped part way from VS = Clean leaves VS Dirty (it wrote elements)
#
# Result: tohost = 1 on pass, (subtest << 1) | 1 on the first failure. gp holds the subtest.

#define PTE_V 0x01
#define PTE_R 0x02
#define PTE_W 0x04
#define PTE_X 0x08
#define PTE_A 0x40
#define PTE_D 0x80
#define RWXAD (PTE_V|PTE_R|PTE_W|PTE_X|PTE_A|PTE_D)
#define RWAD  (PTE_V|PTE_R|PTE_W|PTE_A|PTE_D)
#define VA0   0x40000000
#define TIMER 0x1F000000

    .macro TEST n
    li      gp, \n
    .endm

    # the handler's record of the last exception: cause, tval, vstart, epc, peek, count
    .macro EXPECT off, v
    la      t0, rec
    lw      t1, \off(t0)
    li      t2, \v
    bne     t1, t2, fail
    .endm
    .macro EXPECT_CAUSE c
    EXPECT  0, \c
    .endm
    .macro EXPECT_TVAL v
    EXPECT  4, \v
    .endm
    .macro EXPECT_VSTART v
    EXPECT  8, \v
    .endm
    .macro EXPECT_COUNT n
    EXPECT  20, \n
    .endm

    # clear the record; act: 0 skip the instruction, 1 map page 1 and retry, 2 also corrupt
    # the word at `peek` (physical) before retrying
    .macro ARM act
    la      t0, rec
    sw      zero, 0(t0)
    sw      zero, 4(t0)
    sw      zero, 8(t0)
    sw      zero, 20(t0)
    li      t1, \act
    la      t0, act
    sw      t1, 0(t0)
    .endm

    # page 1 (VA0 + 0x1000) unmapped
    .macro UNMAP
    la      t0, l0
    sw      zero, 4(t0)
    sfence.vma
    .endm

    # run code at `label` in S mode; it ends with ecall
    .macro RUN label
    la      t0, 1f
    la      t1, resume
    sw      t0, 0(t1)
    li      t0, (3 << 11)
    csrc    mstatus, t0
    li      t0, (1 << 11)
    csrs    mstatus, t0
    la      t0, \label
    csrw    mepc, t0
    mret
1:
    .endm

    # t3 = physical address of buffer offset \off (VA0 + off maps to buf0 + off)
    .macro PA off
    la      t3, buf0
    li      t4, \off
    add     t3, t3, t4
    .endm

    # compare n words at a0 and a1
    .macro CMPW a, b, n
    la      a0, \a
    la      a1, \b
    li      a2, \n
    call    cmpw
    bnez    a0, fail
    .endm

    .section .text.init
    .globl _start
_start:
    la      t0, mtrap
    csrw    mtvec, t0
    li      t0, (1 << 9)                # VS = Initial
    csrs    mstatus, t0
    # fill the three pages with a pattern (word i = i * 0x9E3779B9 + 0x1234567)
    la      t0, buf0
    li      t1, 3072
    li      t2, 0x9E3779B9
    li      t4, 0
1:  mul     t5, t4, t2
    li      t6, 0x1234567
    add     t5, t5, t6
    sw      t5, 0(t0)
    addi    t0, t0, 4
    addi    t4, t4, 1
    bne     t4, t1, 1b
    # page tables: VA 0x8000_0000 megapage identity (S code and data), VA0 -> buf0, buf1, buf2
    la      t0, root
    li      t1, (0x80000 << 10) | RWXAD
    li      t2, 0x200 * 4
    add     t2, t0, t2
    sw      t1, 0(t2)
    la      t1, l0
    srli    t1, t1, 12
    slli    t1, t1, 10
    ori     t1, t1, PTE_V
    li      t2, 0x100 * 4
    add     t2, t0, t2
    sw      t1, 0(t2)
    la      t0, l0
    la      t1, buf0
    srli    t1, t1, 12
    slli    t1, t1, 10
    ori     t1, t1, RWAD
    sw      t1, 0(t0)
    li      t2, 1 << 10
    add     t1, t1, t2
    sw      t1, 4(t0)
    add     t1, t1, t2
    sw      t1, 8(t0)
    la      t0, l0
    lw      t1, 4(t0)
    la      t0, l0pte1
    sw      t1, 0(t0)                   # the valid PTE for page 1, for the handler
    la      t0, root
    srli    t0, t0, 12
    li      t1, 1 << 31
    or      t0, t0, t1
    csrw    satp, t0
    sfence.vma

    # ------------------------------------------------------------ 1: unit-stride load
    TEST 1
    li      t0, 16
    vsetvli t1, t0, e32, m4, ta, ma
    UNMAP
    # expected: 16 words from offset 0xFE0
    PA      0xFE0
    la      t5, exp
    li      t6, 16
1:  lw      t4, 0(t3)
    sw      t4, 0(t5)
    addi    t3, t3, 4
    addi    t5, t5, 4
    addi    t6, t6, -1
    bnez    t6, 1b
    PA      0xFE0
    la      t0, peek
    sw      t3, 0(t0)
    ARM     2
    RUN     s_t1
    EXPECT_COUNT 1
    EXPECT_CAUSE 13
    EXPECT_TVAL VA0 + 0x1000
    EXPECT_VSTART 8
    la      t0, rec                     # epc: the vle itself (after li's two instructions)
    lw      t1, 12(t0)
    la      t2, s_t1 + 8
    bne     t1, t2, fail
    csrr    t1, vstart
    bnez    t1, fail
    la      t0, out
    vse32.v v8, (t0)
    CMPW    out, exp, 16

    # ------------------------------------------------------------ 2: unit-stride store
    TEST 2
    UNMAP
    la      t0, exp                     # v8 = the pattern from test 1, reversed bits
    vle32.v v8, (t0)
    vnot.v  v8, v8
    la      t0, exp
    vse32.v v8, (t0)                    # exp = what memory must hold
    PA      0xFE0
    la      t0, peek
    sw      t3, 0(t0)
    ARM     1
    RUN     s_t2
    EXPECT_COUNT 1
    EXPECT_CAUSE 15
    EXPECT_TVAL VA0 + 0x1000
    EXPECT_VSTART 8
    la      t0, rec                     # the first element was stored before the trap
    lw      t1, 16(t0)
    la      t0, exp
    lw      t2, 0(t0)
    bne     t1, t2, fail
    PA      0xFE0
    la      a0, exp
    mv      a1, t3
    li      a2, 16
    call    cmpw
    bnez    a0, fail

    # ------------------------------------------------------------ 3: strided load
    TEST 3
    li      t0, 16
    vsetvli t1, t0, e32, m4, ta, ma
    UNMAP
    PA      0xC00                       # expected: every 0x100 bytes
    la      t5, exp
    li      t6, 16
1:  lw      t4, 0(t3)
    sw      t4, 0(t5)
    addi    t3, t3, 0x100
    addi    t5, t5, 4
    addi    t6, t6, -1
    bnez    t6, 1b
    PA      0xC00
    la      t0, peek
    sw      t3, 0(t0)
    ARM     2
    RUN     s_t3
    EXPECT_COUNT 1
    EXPECT_CAUSE 13
    EXPECT_TVAL VA0 + 0x1000
    EXPECT_VSTART 4
    la      t0, out
    vse32.v v8, (t0)
    CMPW    out, exp, 16

    # ------------------------------------------------------------ 4: indexed load
    TEST 4
    li      t0, 8
    vsetvli t1, t0, e32, m2, ta, ma
    UNMAP
    la      t0, idx4
    vle32.v v16, (t0)
    la      t0, idx4                    # expected: buf0[idx]
    la      t5, exp
    li      t6, 8
1:  lw      t4, 0(t0)
    la      t3, buf0
    add     t3, t3, t4
    lw      t4, 0(t3)
    sw      t4, 0(t5)
    addi    t0, t0, 4
    addi    t5, t5, 4
    addi    t6, t6, -1
    bnez    t6, 1b
    la      t3, buf0
    la      t0, peek
    sw      t3, 0(t0)                   # element 0 is at offset 0
    ARM     2
    RUN     s_t4
    EXPECT_COUNT 1
    EXPECT_CAUSE 13
    EXPECT_TVAL VA0 + 0x1008
    EXPECT_VSTART 3
    la      t0, out
    vse32.v v8, (t0)
    CMPW    out, exp, 8

    # ------------------------------------------------------------ 5: indexed store (ordered)
    TEST 5
    UNMAP
    li      t0, 8
    vsetvli t1, t0, e32, m2, ta, ma
    vid.v   v8
    vadd.vx v8, v8, gp                  # values 5, 6, ...
    ARM     1
    RUN     s_t5
    EXPECT_COUNT 1
    EXPECT_CAUSE 15
    EXPECT_TVAL VA0 + 0x1008
    EXPECT_VSTART 3
    la      t0, idx4                    # buf0[idx[i]] == 5 + i
    li      t6, 0
1:  lw      t4, 0(t0)
    la      t3, buf0
    add     t3, t3, t4
    lw      t4, 0(t3)
    addi    t5, t6, 5
    bne     t4, t5, fail
    addi    t0, t0, 4
    addi    t6, t6, 1
    li      t5, 8
    bne     t6, t5, 1b

    # ------------------------------------------------------------ 6: segment load
    TEST 6
    li      t0, 8
    vsetvli t1, t0, e8, m1, ta, ma
    UNMAP
    ARM     1
    RUN     s_t6
    EXPECT_COUNT 1
    EXPECT_CAUSE 13
    EXPECT_TVAL VA0 + 0x1000
    EXPECT_VSTART 5
    # field f of segment k = byte 0xFF0 + 3k + f
    la      t0, out
    vse8.v  v4, (t0)
    addi    t0, t0, 8
    vse8.v  v5, (t0)
    addi    t0, t0, 8
    vse8.v  v6, (t0)
    li      t6, 0                       # f*8 + k
1:  andi    t4, t6, 7                   # k
    srli    t5, t6, 3                   # f
    slli    a3, t4, 1
    add     a3, a3, t4
    add     a3, a3, t5
    li      a4, 0xFF0
    add     a3, a3, a4
    la      a4, buf0
    add     a3, a3, a4
    lbu     a3, 0(a3)
    la      a4, out
    add     a4, a4, t6
    lbu     a4, 0(a4)
    bne     a3, a4, fail
    addi    t6, t6, 1
    li      t5, 24
    bne     t6, t5, 1b

    # ------------------------------------------------------------ 7, 8: fault-only-first
    TEST 7
    li      t0, 32
    vsetvli t1, t0, e8, m2, ta, ma
    UNMAP
    ARM     0
    RUN     s_t7
    EXPECT_COUNT 0
    csrr    t1, vl
    li      t2, 16
    bne     t1, t2, fail
    TEST 8
    li      t0, 32
    vsetvli t1, t0, e8, m2, ta, ma
    UNMAP
    ARM     1
    RUN     s_t8
    EXPECT_COUNT 1
    EXPECT_CAUSE 13
    EXPECT_TVAL VA0 + 0x1000
    EXPECT_VSTART 0
    csrr    t1, vl
    li      t2, 32
    bne     t1, t2, fail

    # ------------------------------------------------------------ 9, 10: misaligned (M mode)
    TEST 9
    li      t0, 4
    vsetvli t1, t0, e32, m1, ta, ma
    ARM     0
    la      a0, buf0
    li      a1, 6
    vlse32.v v8, (a0), a1
    EXPECT_COUNT 1
    EXPECT_CAUSE 4
    la      t0, rec
    lw      t1, 4(t0)
    la      t2, buf0 + 6
    bne     t1, t2, fail
    EXPECT_VSTART 1
    csrr    t1, vstart                  # (the handler cleared it)
    bnez    t1, fail
    TEST 10
    ARM     0
    li      a1, 10
    vsse32.v v8, (a0), a1
    EXPECT_COUNT 1
    EXPECT_CAUSE 6
    la      t0, rec
    lw      t1, 4(t0)
    la      t2, buf0 + 10
    bne     t1, t2, fail
    EXPECT_VSTART 1

    # ------------------------------------------------------------ 11: e8 from a misaligned base
    TEST 11
    li      t0, 16
    vsetvli t1, t0, e8, m1, ta, ma
    UNMAP
    PA      0xFFA
    la      t5, exp
    li      t6, 16
1:  lbu     t4, 0(t3)
    sb      t4, 0(t5)
    addi    t3, t3, 1
    addi    t5, t5, 1
    addi    t6, t6, -1
    bnez    t6, 1b
    PA      0xFF8                       # corrupts bytes 0-1 (elements 0-1) and 2 before
    la      t0, peek
    sw      t3, 0(t0)
    ARM     2
    RUN     s_t11
    EXPECT_COUNT 1
    EXPECT_CAUSE 13
    EXPECT_TVAL VA0 + 0x1000
    EXPECT_VSTART 6
    la      t0, out
    vse8.v  v8, (t0)
    CMPW    out, exp, 4

    # ------------------------------------------------------------ 12: interrupts, M mode
    TEST 12
    call    irq_storm_setup
    li      s4, 0                       # iteration
2:  li      t0, 128
    vsetvli t1, t0, e8, m8, ta, ma
    la      a0, buf0
    add     a0, a0, s4                  # source moves a byte each time (misaligned bases too)
    la      a1, buf2
    vle8.v  v8, (a0)
    vse8.v  v8, (a1)
    li      t0, 32
    vsetvli t1, t0, e32, m8, ta, ma
    la      a0, buf0 + 512
    add     a0, a0, s4
    andi    a0, a0, -4
    li      a2, 8
    vlse32.v v16, (a0), a2
    la      a1, buf2 + 256
    vsse32.v v16, (a1), a2
    # check the byte copy
    la      a0, buf0
    add     a0, a0, s4
    la      a1, buf2
    li      a2, 32
    call    cmpw_u
    bnez    a0, fail
    addi    s4, s4, 1
    li      t0, 200
    bne     s4, t0, 2b
    call    irq_storm_stop
    la      t0, irqs                    # interrupts taken, and some in mid-instruction
    lw      t1, 0(t0)
    beqz    t1, fail
    lw      t1, 4(t0)
    beqz    t1, fail

    # ------------------------------------------------------------ 13: VS Off
    TEST 13
    li      t0, (3 << 9)
    csrc    mstatus, t0
    ARM     0
    vadd.vv v1, v2, v3
    EXPECT_COUNT 1
    EXPECT_CAUSE 2
    EXPECT_TVAL 0x022180d7              # vadd.vv v1, v2, v3
    ARM     0
    csrr    t1, vl
    EXPECT_COUNT 1
    EXPECT_CAUSE 2
    ARM     0
    csrwi   vxrm, 1
    EXPECT_COUNT 1
    li      t0, (1 << 9)                # Initial: usable again, not dirty
    csrs    mstatus, t0
    csrr    t1, mstatus
    bltz    t1, fail                    # SD
    vadd.vv v1, v2, v3
    csrr    t1, mstatus
    srli    t2, t1, 9
    andi    t2, t2, 3
    li      t0, 3
    bne     t2, t0, fail                # Dirty
    bgez    t1, fail                    # SD

    # ------------------------------------------------------------ 14: vstart != 0
    TEST 14
    li      t0, 4
    vsetvli t1, t0, e32, m1, ta, ma
    vmv.v.i v4, -1
    csrwi   vstart, 3
    ARM     0
    vadd.vv v4, v4, v4
    EXPECT_COUNT 1
    EXPECT_CAUSE 2
    EXPECT_VSTART 3
    csrwi   vstart, 2
    la      a0, buf0
    vle32.v v4, (a0)
    csrr    t1, vstart
    bnez    t1, fail
    la      t0, out
    vse32.v v4, (t0)
    la      t0, out
    lw      t1, 0(t0)
    li      t2, -1
    bne     t1, t2, fail
    lw      t1, 4(t0)
    bne     t1, t2, fail
    lw      t1, 8(t0)
    la      t3, buf0
    lw      t2, 8(t3)
    bne     t1, t2, fail
    lw      t1, 12(t0)
    lw      t2, 12(t3)
    bne     t1, t2, fail

    # ------------------------------------------------------------ 15: vill
    TEST 15
    li      t0, 8
    li      t2, 0x100                   # a reserved vtype bit
    vsetvl  t1, t0, t2
    bnez    t1, fail
    csrr    t1, vtype
    bgez    t1, fail                    # vill
    ARM     0
    vadd.vv v1, v2, v3
    EXPECT_COUNT 1
    EXPECT_CAUSE 2
    vsetvli t1, t0, e16, m1, ta, ma
    li      t2, 8
    bne     t1, t2, fail

    # ------------------------------------------------------------ 16: interrupts, S mode, paged
    TEST 16
    UNMAP
    ARM     1                           # page faults map page 1 and retry
    call    irq_storm_setup
    csrci   mstatus, 8                  # not in M (an interrupt inside RUN would undo its MPP);
    RUN     s_t16                       # in S they are taken anyway
    call    irq_storm_stop
    EXPECT_COUNT 1
    EXPECT_CAUSE 15                     # the first store into page 1
    la      t0, irqs
    lw      t1, 0(t0)
    beqz    t1, fail
    lw      t1, 4(t0)
    beqz    t1, fail
    # buf1 + 0x800 holds buf0[0..0x200) after the S code
    la      a0, buf0
    la      a1, buf1 + 0x800
    li      a2, 128
    call    cmpw
    bnez    a0, fail

    # ------------------------------------------------------------ 17: VS Dirty after a partial load
    # From VS = Clean, a strided load that writes element 0 and traps at element 1 has changed
    # the vector state: VS must be Dirty, or an OS that saves only Dirty state loses element 0
    TEST 17
    li      t0, 4
    vsetvli t1, t0, e32, m1, ta, ma
    li      t0, (3 << 9)
    csrc    mstatus, t0
    li      t0, (2 << 9)                # VS = Clean
    csrs    mstatus, t0
    ARM     0
    la      a0, buf0
    li      a1, 6
    vlse32.v v8, (a0), a1
    EXPECT_COUNT 1
    EXPECT_CAUSE 4
    EXPECT_VSTART 1
    EXPECT  24, 3                       # VS Dirty when the trap came in

    # ------------------------------------------------------------ pass
    fence.i
    li      t0, 1
    la      t1, tohost
    sw      t0, 0(t1)
1:  j       1b
fail:
    fence.i
    slli    t0, gp, 1
    ori     t0, t0, 1
    la      t1, tohost
    sw      t0, 0(t1)
1:  j       1b

# compare a2 words at a0, a1: a0 = 0 if equal
cmpw:
1:  lw      t4, 0(a0)
    lw      t5, 0(a1)
    bne     t4, t5, 2f
    addi    a0, a0, 4
    addi    a1, a1, 4
    addi    a2, a2, -1
    bnez    a2, 1b
    li      a0, 0
    ret
2:  li      a0, 1
    ret
# the same, a0 byte-aligned (lbu x4)
cmpw_u:
    slli    a2, a2, 2
1:  lbu     t4, 0(a0)
    lbu     t5, 0(a1)
    bne     t4, t5, 2f
    addi    a0, a0, 1
    addi    a1, a1, 1
    addi    a2, a2, -1
    bnez    a2, 1b
    li      a0, 0
    ret
2:  li      a0, 1
    ret

# the timer fires every IRQ_PERIOD cycles (mtime counts every clock in tb_sys)
#define IRQ_PERIOD 150
irq_storm_setup:
    la      t0, irqs
    sw      zero, 0(t0)
    sw      zero, 4(t0)
    li      t0, TIMER
    li      t1, 0x4000
    add     t1, t0, t1
    li      t2, 0xBFF8
    add     t2, t0, t2
    lw      t3, 0(t2)
    addi    t3, t3, IRQ_PERIOD
    sw      zero, 4(t1)
    sw      t3, 0(t1)
    li      t0, 1 << 7                  # MTIE
    csrs    mie, t0
    csrsi   mstatus, 8                  # MIE
    ret
irq_storm_stop:
    csrci   mstatus, 8
    li      t0, 1 << 7
    csrc    mie, t0
    li      t0, TIMER + 0x4000
    li      t1, -1
    sw      t1, 4(t0)
    sw      t1, 0(t0)
    ret

# ---------------------------------------------------------------- M-mode trap handler
    .align  4
mtrap:
    csrrw   sp, mscratch, sp            # (sp unused by the tests: a scratch slot)
    la      sp, hsave
    sw      t0, 0(sp)
    sw      t1, 4(sp)
    sw      t2, 8(sp)
    csrr    t0, mcause
    bltz    t0, irq
    li      t1, 9                       # ecall from S: back to M at `resume`
    bne     t0, t1, 1f
    la      t0, resume
    lw      t0, 0(t0)
    csrw    mepc, t0
    li      t0, (3 << 11)
    csrs    mstatus, t0
    j       hret
1:  la      t1, rec
    sw      t0, 0(t1)
    csrr    t0, mtval
    sw      t0, 4(t1)
    li      t0, 0                       # vstart (not while VS is Off: that traps)
    csrr    t2, mstatus
    srli    t2, t2, 9
    andi    t2, t2, 3
    sw      t2, 24(t1)                  # mstatus.VS as the trap came in
    beqz    t2, 5f
    csrr    t0, vstart
5:  sw      t0, 8(t1)
    csrr    t0, mepc
    sw      t0, 12(t1)
    la      t0, peek
    lw      t0, 0(t0)
    beqz    t0, 2f
    lw      t0, 0(t0)
    sw      t0, 16(t1)
2:  lw      t0, 20(t1)
    addi    t0, t0, 1
    sw      t0, 20(t1)
    la      t0, act
    lw      t0, 0(t0)
    bnez    t0, 3f
    beqz    t2, 6f                      # act 0: skip it (vstart = 0 unless VS is Off)
    csrw    vstart, zero
6:
    csrr    t0, mepc
    addi    t0, t0, 4
    csrw    mepc, t0
    j       hret
3:  li      t1, 2                       # act 2: corrupt the peek word
    bne     t0, t1, 4f
    la      t0, peek
    lw      t0, 0(t0)
    lw      t1, 0(t0)
    not     t1, t1
    sw      t1, 0(t0)
4:  la      t0, l0pte1                  # map page 1, retry
    lw      t1, 0(t0)
    la      t0, l0
    sw      t1, 4(t0)
    sfence.vma
    j       hret
irq:
    la      t0, irqs
    lw      t1, 0(t0)
    addi    t1, t1, 1
    sw      t1, 0(t0)
    csrr    t1, vstart
    beqz    t1, 1f
    lw      t1, 4(t0)
    addi    t1, t1, 1
    sw      t1, 4(t0)
1:  li      t0, TIMER + 0xBFF8          # next one IRQ_PERIOD from now
    lw      t1, 0(t0)
    addi    t1, t1, IRQ_PERIOD
    li      t0, TIMER + 0x4000
    sw      t1, 0(t0)
hret:
    lw      t0, 0(sp)
    lw      t1, 4(sp)
    lw      t2, 8(sp)
    csrrw   sp, mscratch, sp
    mret

# ---------------------------------------------------------------- S-mode pieces (translated)
s_t1:
    li      a0, VA0 + 0xFE0
    vle32.v v8, (a0)
    ecall
s_t2:
    li      a0, VA0 + 0xFE0
    vse32.v v8, (a0)
    ecall
s_t3:
    li      a0, VA0 + 0xC00
    li      a1, 0x100
    vlse32.v v8, (a0), a1
    ecall
s_t4:
    li      a0, VA0
    vluxei32.v v8, (a0), v16
    ecall
s_t5:
    li      a0, VA0
    vsoxei32.v v8, (a0), v16
    ecall
s_t6:
    li      a0, VA0 + 0xFF0
    vlseg3e8.v v4, (a0)
    ecall
s_t7:
    li      a0, VA0 + 0xFF0
    vle8ff.v v8, (a0)
    ecall
s_t8:
    li      a0, VA0 + 0x1000
    vle8ff.v v8, (a0)
    ecall
s_t11:
    li      a0, VA0 + 0xFFA
    vle8.v  v8, (a0)
    ecall
# 16: copy VA0 + [0, 0x200) to VA0 + 0x1800 in many pieces of each kind, under interrupts
s_t16:
    li      s5, 0
1:  li      t0, 128
    vsetvli t1, t0, e8, m8, ta, ma
    li      a0, VA0
    add     a0, a0, s5
    vle8.v  v8, (a0)
    li      a1, VA0 + 0x1800
    add     a1, a1, s5
    vse8.v  v8, (a1)
    li      t0, 32
    vsetvli t1, t0, e32, m8, ta, ma
    li      a2, 4
    vlse32.v v16, (a0), a2
    vsse32.v v16, (a1), a2
    vid.v   v24
    vsll.vi v24, v24, 2
    vluxei32.v v16, (a0), v24
    vsoxei32.v v16, (a1), v24
    addi    s5, s5, 128
    li      t0, 0x200
    bne     s5, t0, 1b
    ecall

    .section .tohost, "aw", @progbits
    .align  6
    .globl  tohost
tohost: .dword 0
    .align  6
    .globl  fromhost
fromhost: .dword 0

    .data
    .align  12
root:   .zero 4096
l0:     .zero 4096
buf0:   .zero 4096
buf1:   .zero 4096
buf2:   .zero 4096
    .align  4
idx4:   .word 0x0, 0x10, 0x20, 0x1008, 0x30, 0x2000, 0x40, 0x1010
exp:    .zero 128
out:    .zero 128
rec:    .zero 32
act:    .word 0
peek:   .word 0
resume: .word 0
irqs:   .word 0, 0
l0pte1: .word 0
hsave:  .zero 16
