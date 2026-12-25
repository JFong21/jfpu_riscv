# A debugger's satp write flushes the TLBs (MMU=1 DEBUG=1 core, tb_sys; make sys-dbg-test).
#
# Two page tables, root1 and root2, map the same virtual pages to different physical ones:
#   VA 0x4000_0000 (megapage, data)   root1 -> PA 0x8040_0000 (VAL_A)   root2 -> PA 0x8080_0000 (VAL_B)
#   VA 0x4040_0000 (megapage, code)   root1 -> PA 0x80C0_0000 (li a0,1) root2 -> PA 0x8100_0000 (li a0,2)
# and both map this program (VA = PA, 0x8000_0000) and the IO window (0x1000_0000).
#
# S mode runs on root1 and touches both pages, so the data TLB and the instruction TLB hold
# root1's translations. It then asks tb_sys's debugger (a store to DBGREQ) to halt the hart,
# write satp = root2 through an abstract command, and resume. Nothing in the program flushes
# the TLBs: if the debugger's write doesn't, the load and the call after it still go to
# root1's pages (VAL_A, a0 = 1). (Checked: with the flush removed, check 4 fails.)
#
# Result: EXIT = 1 on pass; 2-5 a failed check (below); 0x100 | mcause on an unexpected trap.

#define PTE_V 0x01
#define PTE_R 0x02
#define PTE_W 0x04
#define PTE_X 0x08
#define PTE_A 0x40
#define PTE_D 0x80
#define RWXAD (PTE_V|PTE_R|PTE_W|PTE_X|PTE_A|PTE_D)
#define RWAD  (PTE_V|PTE_R|PTE_W|PTE_A|PTE_D)

#define EXIT    0x10000044
#define DBGREQ  0x10000048      /* tb_sys: halt, write satp = the value stored, resume */
#define DBGDONE 0x10000034      /* scratch register 13: tb_sys sets it to 1 once resumed */
#define VA_D    0x40000000
#define VA_C    0x40400000
#define PA_DA   0x80400000
#define PA_DB   0x80800000
#define PA_CA   0x80C00000
#define PA_CB   0x81000000
#define VAL_A   0x11111111
#define VAL_B   0x22222222

#define MEGA(pa, flags) ((((pa) >> 12) << 10) | (flags))

    .section .text.init
    .globl _start
_start:
    la      t0, m_trap
    csrw    mtvec, t0

    # the two data words and the two functions (li a0, n; ret)
    li      t0, PA_DA
    li      t1, VAL_A
    sw      t1, 0(t0)
    li      t0, PA_DB
    li      t1, VAL_B
    sw      t1, 0(t0)
    li      t0, PA_CA
    li      t1, 0x00100513          # li a0, 1
    sw      t1, 0(t0)
    li      t1, 0x00008067          # ret
    sw      t1, 4(t0)
    li      t0, PA_CB
    li      t1, 0x00200513          # li a0, 2
    sw      t1, 0(t0)
    li      t1, 0x00008067
    sw      t1, 4(t0)
    fence.i

    # S mode on root1
    la      t0, root1
    srli    t0, t0, 12
    li      t1, 0x80000000
    or      t0, t0, t1
    csrw    satp, t0
    li      t0, (3 << 11)
    csrc    mstatus, t0
    li      t0, (1 << 11)
    csrs    mstatus, t0
    la      t0, s_main
    csrw    mepc, t0
    mret

s_main:
    li      s0, VA_D
    li      s1, VA_C
    li      s2, EXIT
    # root1's translations into the TLBs
    lw      t0, 0(s0)
    li      t1, VAL_A
    li      a1, 2
    bne     t0, t1, s_fail
    jalr    s1
    li      t1, 1
    li      a1, 3
    bne     a0, t1, s_fail

    # the debugger switches to root2 while the hart is halted. Wait for DBGDONE, not for satp
    # to change: any CSR instruction naming satp flushes the TLBs itself
    la      t0, root2
    srli    t0, t0, 12
    li      t1, 0x80000000
    or      t0, t0, t1
    li      t1, DBGREQ
    sw      t0, 0(t1)
    li      t1, DBGDONE
1:  lw      t2, 0(t1)
    beqz    t2, 1b

    # no sfence.vma: root2's pages now, or the TLBs kept root1's
    lw      t0, 0(s0)
    li      t1, VAL_B
    li      a1, 4
    bne     t0, t1, s_fail
    jalr    s1
    li      t1, 2
    li      a1, 5
    bne     a0, t1, s_fail
    li      t0, 1
    sw      t0, 0(s2)
1:  j       1b

s_fail:
    sw      a1, 0(s2)
1:  j       1b

    .balign 4
m_trap:
    csrr    t0, mcause
    ori     t0, t0, 0x100
    li      t1, EXIT
    sw      t0, 0(t1)
1:  j       1b

    .section .tohost, "aw", @progbits
    .globl tohost
tohost: .word 0

    .data
    .balign 4096
root1:
    .rept 0x040
    .word 0
    .endr
    .word MEGA(0x10000000, RWAD)            # 0x040: IO window
    .rept 0x100 - 0x041
    .word 0
    .endr
    .word MEGA(PA_DA, RWAD)                 # 0x100: VA 0x4000_0000
    .word MEGA(PA_CA, RWXAD)                # 0x101: VA 0x4040_0000
    .rept 0x200 - 0x102
    .word 0
    .endr
    .word MEGA(0x80000000, RWXAD)           # 0x200: this program
    .rept 0x400 - 0x201
    .word 0
    .endr

root2:
    .rept 0x040
    .word 0
    .endr
    .word MEGA(0x10000000, RWAD)
    .rept 0x100 - 0x041
    .word 0
    .endr
    .word MEGA(PA_DB, RWAD)
    .word MEGA(PA_CB, RWXAD)
    .rept 0x200 - 0x102
    .word 0
    .endr
    .word MEGA(0x80000000, RWXAD)
    .rept 0x400 - 0x201
    .word 0
    .endr
