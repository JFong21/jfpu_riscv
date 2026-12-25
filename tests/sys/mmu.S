# Directed MMU / privilege test for the MMU=1 A_EXT=1 core (tb_sys).
#
# riscv-tests covers the instructions and a U-mode program under Sv32. This file checks what
# they don't: megapages (and a misaligned one), SUM, MXR, MPRV, Svade A/D faults, sfence.vma,
# a satp switch in S mode, fetch faults (U/S page rules, A=0, a PA outside the cached region),
# delegated exceptions and interrupts, the S-mode privilege rules (TVM, TSR, TW, M CSRs, mret),
# LR/SC reservations and AMOs to the IO window; and timing corners (20-24): medeleg ignored in M,
# the walker sharing the data bus with MEM, a satp write while the walker reads the old root, an
# interrupt pending as an AMO starts; and (25-31) the fetch-fault memory, MPP/MPRV after xRET,
# MPRV on the next load, sc after sc, pointer-at-level-0 and past-4-GiB PTEs, SUM vs fetch,
# counter access from U. tests/sys/mutate.py checks each subtest catches its bug.
#
# Result: tohost = 1 on pass, (subtest << 1) | 1 on the first failure. gp holds the subtest.
#
# The M-mode handler records cause/tval/epc and a count in trap_info, then skips the faulting
# instruction. An ecall from S/U, or a fetch fault, returns to M at the address in `resume`
# (the RUN macro sets it): that's how a test switches to S or U and comes back.

#define PTE_V 0x01
#define PTE_R 0x02
#define PTE_W 0x04
#define PTE_X 0x08
#define PTE_U 0x10
#define PTE_A 0x40
#define PTE_D 0x80
#define RWXAD (PTE_V|PTE_R|PTE_W|PTE_X|PTE_A|PTE_D)

#define MSTATUS_SIE  (1 << 1)
#define MSTATUS_MPP  (3 << 11)
#define MSTATUS_MPRV (1 << 17)
#define MSTATUS_SUM  (1 << 18)
#define MSTATUS_MXR  (1 << 19)
#define MSTATUS_TVM  (1 << 20)
#define MSTATUS_TW   (1 << 21)
#define MSTATUS_TSR  (1 << 22)

#define VA_U    0x40000000      /* data_a, U page, RW            */
#define VA_XO   0x40001000      /* data_a, execute only          */
#define VA_NA   0x40002000      /* data_a, A = 0                 */
#define VA_ND   0x40003000      /* data_a, RW, A = 1, D = 0      */
#define VA_SW   0x40004000      /* data_b (later data_a), RW     */
#define VA_INV  0x40005000      /* invalid                       */
#define VA_UC   0x40006000      /* ucode, U page, RX             */
#define VA_IO   0x40007000      /* PA 0x1000_0000, RX            */
#define VA_XNA  0x40008000      /* ucode, X, A = 0               */
#define VA_C    0x40009000      /* code_1, later code_2, S RX    */
#define VA_MIS  0xC0400000      /* megapage with PPN[0] != 0     */
#define VA_W    0x40400000      /* wcode: 13 S code pages (l2c)  */
#define VA_WD   0x40800000      /* 12 data pages, all data_c (l2d) */
#define VA_SWP  0x40C00000      /* swp, then codeA (root) / codeB (root2) */
#define VA_KP   0x40C02000      /* kp, then codeA (root) / codeB (root2) */
#define VA_KP2  0x40C04000      /* kp2, an invalid page, codeC   */
#define VA_PTR  0x4000A000      /* a pointer PTE at level 0      */
#define VA_4G   0x4000B000      /* a leaf past 4 GiB             */
#define MEGA_OFF 0x40000000     /* VA 0xC000_0000 aliases PA 0x8000_0000 */

#define UC_SPAGE 64             /* entry offsets in the U page (.balign 64 each; the blocks are short) */
#define UC_WAIT  128
#define UC_SRET  192
#define UC_AMO   256
#define UC_CNT   320

#define VAL_A 0x11111111
#define VAL_B 0x22222222

    .macro TEST n
    li      gp, \n
    .endm

    .macro CLEAR                # no trap seen yet: cause 0 is never expected
    la      t0, trap_info
    sw      zero, 0(t0)
    li      t1, -1
    sw      t1, 4(t0)
    sw      zero, 12(t0)
    la      t0, s_info
    sw      zero, 0(t0)
    sw      t1, 4(t0)
    .endm

    .macro EXPECT_CAUSE c
    la      t0, trap_info
    lw      t1, 0(t0)
    li      t2, \c
    bne     t1, t2, fail
    .endm

    .macro EXPECT_TVAL v
    la      t0, trap_info
    lw      t1, 4(t0)
    li      t2, \v
    bne     t1, t2, fail
    .endm

    .macro EXPECT_COUNT n
    la      t0, trap_info
    lw      t1, 12(t0)
    li      t2, \n
    bne     t1, t2, fail
    .endm

    .macro EXPECT_NOTRAP
    la      t0, trap_info
    lw      t1, 0(t0)
    bnez    t1, fail
    .endm

    .macro EXPECT_S_CAUSE c
    la      t0, s_info
    lw      t1, 0(t0)
    li      t2, \c
    bne     t1, t2, fail
    .endm

    .macro EXPECT_REG r, v
    li      t2, \v
    bne     \r, t2, fail
    .endm

    .macro EXPECT_ECALL c
    la      t0, ecall_cause
    lw      t1, 0(t0)
    li      t2, \c
    bne     t1, t2, fail
    .endm

    # run code at `label` in mode 0 (U) or 1 (S); it ends with ecall, or a fetch fault
    .macro RUN mode, label
    la      t0, 1f
    la      t1, resume
    sw      t0, 0(t1)
    li      t0, MSTATUS_MPP
    csrc    mstatus, t0
    li      t0, (\mode << 11)
    csrs    mstatus, t0
    lui     t0, %hi(\label)
    addi    t0, t0, %lo(\label)
    csrw    mepc, t0
    mret
1:
    .endm

    # table[idx] = pte(pa, flags); pa from a symbol or a constant
    .macro PTE_SYM table, idx, sym, flags
    la      t0, \table
    li      t2, (\idx) * 4
    add     t0, t0, t2
    la      t1, \sym
    srli    t1, t1, 2
    ori     t1, t1, \flags
    sw      t1, 0(t0)
    .endm

    .macro PTE_PA table, idx, pa, flags
    la      t0, \table
    li      t2, (\idx) * 4
    add     t0, t0, t2
    li      t1, ((\pa) >> 2) | (\flags)
    sw      t1, 0(t0)
    .endm

    .option norelax             # label differences into the U page stay constants
    .section .text.init
    .globl  _start
_start:
    la      t0, m_trap
    csrw    mtvec, t0
    la      t0, s_trap
    csrw    stvec, t0
    csrw    medeleg, zero
    csrw    mideleg, zero
    csrw    mie, zero

    la      t0, data_a
    li      t1, VAL_A
    sw      t1, 0(t0)
    la      t0, data_b
    li      t1, VAL_B
    sw      t1, 0(t0)

    # root: identity megapage for the test's own RAM (S only), aliases, l2 for 0x4000_0000
    PTE_PA  root,  0x200, 0x80000000, RWXAD
    PTE_PA  root,  0x300, 0x80000000, RWXAD
    PTE_PA  root,  0x301, 0x80001000, RWXAD
    PTE_SYM root,  0x100, l2, PTE_V
    PTE_SYM l2,    0, data_a, PTE_V|PTE_R|PTE_W|PTE_U|PTE_A|PTE_D
    PTE_SYM l2,    1, data_a, PTE_V|PTE_X|PTE_A
    PTE_SYM l2,    2, data_a, PTE_V|PTE_R|PTE_W|PTE_D
    PTE_SYM l2,    3, data_a, PTE_V|PTE_R|PTE_W|PTE_A
    PTE_SYM l2,    4, data_b, PTE_V|PTE_R|PTE_W|PTE_A|PTE_D
    PTE_SYM l2,    6, ucode,  PTE_V|PTE_R|PTE_X|PTE_U|PTE_A
    PTE_PA  l2,    7, 0x10000000, PTE_V|PTE_R|PTE_X|PTE_A
    PTE_SYM l2,    8, ucode,  PTE_V|PTE_X
    PTE_SYM l2,    9, code_1, PTE_V|PTE_R|PTE_X|PTE_A
    # root2: same RAM megapage, its own l2 with VA_SW -> data_b
    PTE_PA  root2, 0x200, 0x80000000, RWXAD
    PTE_SYM root2, 0x100, l2b, PTE_V
    PTE_SYM l2b,   4, data_b, PTE_V|PTE_R|PTE_W|PTE_A|PTE_D

    la      t0, root
    srli    s4, t0, 12
    li      t1, 0x80000000
    or      s4, s4, t1              # s4 = satp(root)
    la      t0, root2
    srli    s5, t0, 12
    or      s5, s5, t1              # s5 = satp(root2)
    csrw    satp, s4                # M stays bare (MPRV = 0)
    sfence.vma

    #---- 1: megapage alias read in S; ecall from S is cause 9
    TEST 1
    CLEAR
    RUN 1, s_mega
    EXPECT_NOTRAP
    EXPECT_REG s1, VAL_A
    EXPECT_ECALL 9

    #---- 2: misaligned megapage -> load page fault
    TEST 2
    CLEAR
    RUN 1, s_mis
    EXPECT_CAUSE 13
    EXPECT_TVAL VA_MIS

    #---- 3: S load from a U page: fault with SUM = 0, ok with SUM = 1
    TEST 3
    CLEAR
    li      s1, 0
    RUN 1, s_ld_u
    EXPECT_CAUSE 13
    EXPECT_TVAL VA_U
    CLEAR
    li      t0, MSTATUS_SUM
    csrs    mstatus, t0
    RUN 1, s_ld_u
    li      t0, MSTATUS_SUM
    csrc    mstatus, t0
    EXPECT_NOTRAP
    EXPECT_REG s1, VAL_A

    #---- 4: load from an execute-only page: fault, ok with MXR
    TEST 4
    CLEAR
    RUN 1, s_ld_xo
    EXPECT_CAUSE 13
    EXPECT_TVAL VA_XO
    CLEAR
    li      s1, 0
    li      t0, MSTATUS_MXR
    csrs    mstatus, t0
    RUN 1, s_ld_xo
    li      t0, MSTATUS_MXR
    csrc    mstatus, t0
    EXPECT_NOTRAP
    EXPECT_REG s1, VAL_A

    #---- 5: Svade: A = 0 load faults; D = 0 load ok, store faults (no hardware A/D update)
    TEST 5
    CLEAR
    RUN 1, s_ld_na
    EXPECT_CAUSE 13
    EXPECT_TVAL VA_NA
    CLEAR
    li      s1, 0
    RUN 1, s_ld_nd
    EXPECT_NOTRAP
    EXPECT_REG s1, VAL_A
    CLEAR
    RUN 1, s_st_nd
    EXPECT_CAUSE 15
    EXPECT_TVAL VA_ND
    la      t0, l2                  # PTE untouched
    lw      t1, 12(t0)
    andi    t1, t1, PTE_D
    bnez    t1, fail
    la      t0, data_a
    lw      t1, 0(t0)
    EXPECT_REG t1, VAL_A

    #---- 6: invalid PTE: load 13, store 15; store to an execute-only page 15
    TEST 6
    CLEAR
    RUN 1, s_inv
    EXPECT_COUNT 3
    EXPECT_CAUSE 15
    EXPECT_TVAL VA_XO

    #---- 7: U mode: own page ok, S page load faults, ecall from U is cause 8
    TEST 7
    CLEAR
    li      s2, 0
    RUN 0, VA_UC
    EXPECT_NOTRAP
    EXPECT_REG s2, VAL_A
    EXPECT_ECALL 8
    CLEAR
    RUN 0, (VA_UC + UC_SPAGE)
    EXPECT_CAUSE 13
    EXPECT_TVAL 0x80000000

    #---- 8: fetch faults: U from an S page, S from a U page, A = 0, PA outside cached memory
    TEST 8
    CLEAR
    RUN 0, s_mega
    EXPECT_CAUSE 12
    la      t0, s_mega
    la      t1, trap_info
    lw      t1, 4(t1)
    bne     t0, t1, fail
    CLEAR
    RUN 1, VA_UC
    EXPECT_CAUSE 12
    EXPECT_TVAL VA_UC
    CLEAR
    RUN 1, VA_XNA
    EXPECT_CAUSE 12
    EXPECT_TVAL VA_XNA
    CLEAR
    RUN 1, VA_IO
    EXPECT_CAUSE 1
    EXPECT_TVAL VA_IO

    #---- 9: sfence.vma: a changed PTE is seen after the fence
    TEST 9
    CLEAR
    li      s1, 0
    RUN 1, s_ld_sw
    EXPECT_REG s1, VAL_B
    PTE_SYM l2, 4, data_a, PTE_V|PTE_R|PTE_W|PTE_A|PTE_D
    RUN 1, s_fence_ld_sw
    EXPECT_NOTRAP
    EXPECT_REG s1, VAL_A

    #---- 10: satp switch in S: the next load uses the new table at once
    TEST 10
    CLEAR
    li      s1, 0
    li      s2, 0
    RUN 1, s_satp
    EXPECT_NOTRAP
    EXPECT_REG s1, VAL_A
    EXPECT_REG s2, VAL_B
    csrr    t0, satp
    bne     t0, s4, fail

    #---- 11: MPRV: an M load translated as S
    TEST 11
    CLEAR
    li      t0, MSTATUS_MPP
    csrc    mstatus, t0
    li      t0, MSTATUS_MPRV | (1 << 11)
    csrs    mstatus, t0
    li      t0, VA_SW
    lw      s1, 0(t0)
    li      t0, MSTATUS_MPRV
    csrc    mstatus, t0
    EXPECT_NOTRAP
    EXPECT_REG s1, VAL_A

    #---- 12: LR/SC in M: success, a trap clears the reservation, SC without LR fails
    TEST 12
    CLEAR
    la      t0, data_b
    addi    t0, t0, 64
    li      t1, 5
    lr.w    t2, (t0)
    sc.w    s1, t1, (t0)
    EXPECT_REG s1, 0
    lw      t2, 0(t0)
    EXPECT_REG t2, 5
    lr.w    t2, (t0)
    ecall                           # M ecall: handler skips it, reservation gone
    li      t1, 6
    sc.w    s1, t1, (t0)
    EXPECT_REG s1, 1
    sc.w    s1, t1, (t0)
    EXPECT_REG s1, 1
    lw      t2, 0(t0)
    EXPECT_REG t2, 5
    EXPECT_CAUSE 11

    #---- 13: LR/SC and AMOs through the MMU in S
    TEST 13
    CLEAR
    li      s1, -1
    li      s2, 0
    li      s3, 0
    RUN 1, s_amo
    EXPECT_NOTRAP
    EXPECT_REG s1, 0                # sc succeeded
    EXPECT_REG s2, 7                # amoadd old value (sc wrote 7)
    EXPECT_REG s3, 10               # 7 + 3
    la      t0, data_a
    lw      t1, 128(t0)
    EXPECT_REG t1, 10

    #---- 14: AMO faults: execute-only page (store fault), D = 0 page (store fault)
    TEST 14
    CLEAR
    RUN 1, s_amo_xo
    EXPECT_COUNT 2
    EXPECT_CAUSE 15
    EXPECT_TVAL VA_ND

    #---- 15: LR/SC/AMO to the IO window: access faults (5 for lr, 7 for sc/amo)
    TEST 15
    CLEAR
    li      t0, 0x10000000
    lr.w    t1, (t0)
    EXPECT_CAUSE 5
    EXPECT_TVAL 0x10000000
    CLEAR
    li      t0, 0x10000004
    amoadd.w t1, t1, (t0)
    EXPECT_CAUSE 7
    EXPECT_TVAL 0x10000004
    CLEAR
    li      t0, 0x10000008
    sc.w    t1, t1, (t0)
    EXPECT_CAUSE 7
    EXPECT_TVAL 0x10000008

    #---- 16: delegated exception: load page fault goes to S
    TEST 16
    CLEAR
    li      t0, (1 << 13)
    csrw    medeleg, t0
    RUN 1, s_ld_inv
    csrw    medeleg, zero
    EXPECT_COUNT 0                  # only the ecall reached M (not counted)
    EXPECT_S_CAUSE 13
    la      t0, s_info
    lw      t1, 4(t0)
    EXPECT_REG t1, VA_INV

    #---- 17: delegated interrupts: SSIP not taken in M; taken in S when SIE; in U always
    TEST 17
    CLEAR
    li      t0, 0x222
    csrw    mideleg, t0
    csrr    t1, mideleg
    bne     t0, t1, fail
    li      t0, 2
    csrs    mie, t0                 # SSIE (sie is mie through mideleg)
    csrs    mip, t0                 # SSIP, set by M
    csrsi   mstatus, MSTATUS_SIE
    nop
    nop
    EXPECT_NOTRAP
    la      t0, s_info
    lw      t1, 0(t0)
    bnez    t1, fail
    csrci   mstatus, MSTATUS_SIE
    RUN 1, s_wait_irq
    EXPECT_S_CAUSE 0x80000001
    csrr    t1, mip
    andi    t1, t1, 2
    bnez    t1, fail
    # U mode with sstatus.SIE = 0: still taken
    CLEAR
    li      t0, 2
    csrs    mie, t0
    csrs    mip, t0
    csrci   mstatus, MSTATUS_SIE
    RUN 0, (VA_UC + UC_WAIT)
    EXPECT_S_CAUSE 0x80000001
    # STIP, set by M, taken in S
    CLEAR
    li      t0, 0x20
    csrs    mie, t0
    csrs    mip, t0
    RUN 1, s_wait_irq
    EXPECT_S_CAUSE 0x80000005
    li      t0, 0x20
    csrc    mip, t0
    csrw    mie, zero
    csrw    mideleg, zero

    #---- 18: S-mode privilege rules
    TEST 18
    CLEAR
    RUN 1, s_priv                   # mstatus read, mret: illegal
    EXPECT_COUNT 2
    EXPECT_CAUSE 2
    CLEAR
    li      t0, MSTATUS_TVM
    csrs    mstatus, t0
    RUN 1, s_tvm                    # satp read, sfence.vma: illegal
    li      t0, MSTATUS_TVM
    csrc    mstatus, t0
    EXPECT_COUNT 2
    EXPECT_CAUSE 2
    CLEAR
    li      t0, MSTATUS_TSR | MSTATUS_TW
    csrs    mstatus, t0
    RUN 1, s_tsr                    # sret, wfi: illegal
    li      t0, MSTATUS_TSR | MSTATUS_TW
    csrc    mstatus, t0
    EXPECT_COUNT 2
    EXPECT_CAUSE 2
    CLEAR
    RUN 0, (VA_UC + UC_SRET)   # sret, csrr sstatus in U: illegal
    EXPECT_COUNT 2
    EXPECT_CAUSE 2

    #---- 19: sfence.vma right before code on a remapped page: the instruction after the fence
    #     comes from the new page (the fetch after a flush can't use the old entry)
    TEST 19
    CLEAR
    li      s1, 0
    RUN 1, VA_C
    EXPECT_NOTRAP
    EXPECT_REG s1, 1
    PTE_SYM l2, 9, code_2, PTE_V|PTE_R|PTE_X|PTE_A
    li      s1, 0
    RUN 1, VA_C
    EXPECT_NOTRAP
    EXPECT_REG s1, 2

    #---- 20: medeleg doesn't apply in M: an exception raised in M traps to M even when delegated
    TEST 20
    CLEAR
    li      t0, (1 << 2)
    csrw    medeleg, t0
    .word   0                       # illegal instruction, in M
    csrw    medeleg, zero
    EXPECT_COUNT 1
    EXPECT_CAUSE 2
    la      t0, s_info
    lw      t1, 0(t0)
    bnez    t1, fail

    #---- 21: the walker's page-table reads share the data bus with MEM: an instruction TLB miss
    #     right behind loads and stores (13 code pages > 8 ITLB entries, so every page boundary
    #     misses, and 24 data pages > 8 DTLB entries, so data walks interleave). Each page ends
    #     with lw/sw on its own data pages (all aliases of data_c), the very last load the first
    #     touch of its page, so its data walk ends just as the ITLB walk for the next page wants
    #     the bus and the load commits. The next page's first instructions use what was loaded.
    #     A walker read that took MEM's slot loses a load or a store, or hands it a PTE
    TEST 21
    CLEAR
    la      t0, l2c                 # l2c[k] -> page k of wcode (S, RX), k = 0..12
    la      t1, wcode
    srli    t1, t1, 2
    ori     t1, t1, PTE_V|PTE_R|PTE_X|PTE_A
    li      t2, 13
    li      t3, 1024                # one page, in PTE units
1:  sw      t1, 0(t0)
    addi    t0, t0, 4
    add     t1, t1, t3
    addi    t2, t2, -1
    bnez    t2, 1b
    la      t0, l2d                 # l2d[i] -> data_c (RW), i = 0..11 and 16..27
    la      t1, data_c
    srli    t1, t1, 2
    ori     t1, t1, PTE_V|PTE_R|PTE_W|PTE_A|PTE_D
    li      t2, 12
1:  sw      t1, 0(t0)
    sw      t1, 64(t0)
    addi    t0, t0, 4
    addi    t2, t2, -1
    bnez    t2, 1b
    PTE_SYM root, 0x101, l2c, PTE_V
    PTE_SYM root, 0x102, l2d, PTE_V
    sfence.vma
    li      s6, 4096
    li      s7, 2                   # passes
    li      s8, VA_W
    li      s9, VA_WD
    li      s10, 0x10000            # VA_WD + 64 KiB: the same pages again, under other VAs
    sub     a0, s9, s6
    li      s2, 0
    li      s3, 0
    li      t2, 0
    li      t3, 0
    RUN 1, VA_W
    EXPECT_NOTRAP
    EXPECT_REG s2, 2900             # sum over j = 1..24 of j + j(j+1)/2
    la      t0, data_c
    lw      t1, 0(t0)
    EXPECT_REG t1, 24
    lw      t1, 4(t0)
    EXPECT_REG t1, 300

    #---- 22: a satp write retires while the walker reads with the old root: the instruction
    #     right behind it is on a page the ITLB doesn't have, mapped to different code in root
    #     and root2. The walk started for it under root must be thrown away
    TEST 22
    CLEAR
    PTE_SYM l2e, 0, swp,   PTE_V|PTE_R|PTE_X|PTE_A
    PTE_SYM l2e, 1, codeA, PTE_V|PTE_R|PTE_X|PTE_A
    PTE_SYM l2f, 0, swp,   PTE_V|PTE_R|PTE_X|PTE_A
    PTE_SYM l2f, 1, codeB, PTE_V|PTE_R|PTE_X|PTE_A
    PTE_SYM root,  0x103, l2e, PTE_V
    PTE_SYM root2, 0x103, l2f, PTE_V
    sfence.vma
    li      s1, 0
    RUN 1, VA_SWP
    csrw    satp, s4
    sfence.vma
    EXPECT_NOTRAP
    EXPECT_REG s1, 2

    #---- 23: an interrupt pending as an AMO starts waits until it has finished: its read
    #     micro-op writes rd before the store, so stopping it in between and running it again
    #     would read rd's new value (here rd = rs2)
    TEST 23
    CLEAR
    la      t0, data_a
    li      t1, 5
    sw      t1, 0x100(t0)
    li      t0, 0x222
    csrw    mideleg, t0
    li      t0, 2
    csrs    mie, t0                 # SSIE
    csrs    mip, t0                 # SSIP: in U it is taken at once
    li      a0, VA_U + 0x100
    li      a1, 9
    RUN 0, (VA_UC + UC_AMO)
    csrw    mie, zero
    csrw    mideleg, zero
    EXPECT_S_CAUSE 0x80000001
    EXPECT_REG a1, 5
    la      t0, data_a
    lw      t1, 0x100(t0)
    EXPECT_REG t1, 9

    #---- 24: a walk still running when a satp write retires is thrown away. A taken branch
    #     in a page's last word is predicted not taken, so the next page (codeA under root,
    #     codeB under root2) is fetched on the wrong path and the walker starts on it under
    #     root. The branch goes back to a satp write to root2 and a jump to that next page,
    #     which must then run codeB
    TEST 24
    CLEAR
    PTE_SYM l2e, 2, kp,    PTE_V|PTE_R|PTE_X|PTE_A
    PTE_SYM l2e, 3, codeA, PTE_V|PTE_R|PTE_X|PTE_A
    PTE_SYM l2f, 2, kp,    PTE_V|PTE_R|PTE_X|PTE_A
    PTE_SYM l2f, 3, codeB, PTE_V|PTE_R|PTE_X|PTE_A
    sfence.vma
    li      s1, 0
    li      s8, VA_KP + 4096
    RUN 1, VA_KP
    csrw    satp, s4
    sfence.vma
    EXPECT_NOTRAP
    EXPECT_REG s1, 2

    #---- 25: the remembered fetch fault is for its own page only. A taken branch in a page's
    #     last word is predicted not taken, so the invalid page after it is fetched on the
    #     wrong path and its walk faults (no trap: that path never runs). The branch goes back
    #     to a jump to a third page the ITLB doesn't have, which must run
    TEST 25
    CLEAR
    PTE_SYM l2e, 4, kp2,   PTE_V|PTE_R|PTE_X|PTE_A
    la      t0, l2e
    sw      zero, 5*4(t0)           # VA_KP2 + 4 KiB: invalid
    PTE_SYM l2e, 6, codeC, PTE_V|PTE_R|PTE_X|PTE_A
    sfence.vma
    li      s1, 0
    li      s8, VA_KP2 + 0x2000
    RUN 1, VA_KP2
    EXPECT_NOTRAP
    EXPECT_REG s1, 3

    #---- 26: mret leaves MPP = U (the lowest mode); sret clears MPRV
    TEST 26
    CLEAR
    li      t0, MSTATUS_MPP
    csrs    mstatus, t0
    la      t0, 1f
    csrw    mepc, t0
    mret                            # M to M
1:  csrr    t1, mstatus
    li      t0, MSTATUS_MPP
    and     t1, t1, t0
    bnez    t1, fail
    li      t0, MSTATUS_MPRV | MSTATUS_MPP  # MPP = M: M's own loads stay untranslated
    csrs    mstatus, t0
    li      t0, (1 << 8)            # SPP = S
    csrs    mstatus, t0
    la      t0, 2f
    la      t1, resume
    sw      t0, 0(t1)
    la      t0, s_ecall
    csrw    sepc, t0
    sret                            # from M, to S
2:  csrr    t1, mstatus
    li      t0, MSTATUS_MPRV
    and     t1, t1, t0
    bnez    t1, fail

    #---- 27: setting MPRV changes the very next load (the CSR write refetches): with MPP = S
    #     it goes through the page tables (VA_WD: data_c, which holds 24 since subtest 21)
    TEST 27
    CLEAR
    li      t2, VA_WD
    li      t0, MSTATUS_MPP
    csrc    mstatus, t0
    li      t0, (1 << 11) | MSTATUS_MPRV
    j       1f
    .balign 16                      # one cache line: nothing comes between the two fetches
1:  csrs    mstatus, t0
    lw      s1, 0(t2)
    li      t0, MSTATUS_MPRV
    csrc    mstatus, t0
    EXPECT_NOTRAP
    EXPECT_REG s1, 24

    #---- 28: an sc uses up the reservation: a second sc to the same word fails
    TEST 28
    la      t0, data_a + 0x180
    lr.w    t1, (t0)
    sc.w    t2, t1, (t0)
    bnez    t2, fail
    sc.w    t2, t1, (t0)
    EXPECT_REG t2, 1

    #---- 29: a pointer PTE at level 0 is a page fault; a leaf past 4 GiB an access fault
    TEST 29
    CLEAR
    PTE_SYM l2, 10, l2c, PTE_V      # VA_PTR: a pointer at the last level, to a table whose
                                    # entry 10 is a readable leaf (wcode page 10)
    la      t0, l2
    li      t1, (1 << 30) | RWXAD   # VA_4G: PPN[1] bit 10, physical address 0x1_0000_0000
    sw      t1, 11*4(t0)
    sfence.vma
    RUN 1, s_ld_ptr
    EXPECT_COUNT 1
    EXPECT_CAUSE 13
    EXPECT_TVAL VA_PTR
    CLEAR
    RUN 1, s_ld_4g
    EXPECT_COUNT 1
    EXPECT_CAUSE 5
    EXPECT_TVAL VA_4G

    #---- 30: S never runs code from a U page, even with SUM set
    TEST 30
    CLEAR
    li      t0, MSTATUS_SUM
    csrs    mstatus, t0
    RUN 1, VA_UC
    li      t0, MSTATUS_SUM
    csrc    mstatus, t0
    EXPECT_CAUSE 12
    EXPECT_TVAL VA_UC

    #---- 31: cycle/time/instret from U: illegal unless mcounteren and scounteren both allow
    TEST 31
    CLEAR
    csrw    mcounteren, zero
    csrw    scounteren, zero
    RUN 0, (VA_UC + UC_CNT)
    EXPECT_COUNT 3
    EXPECT_CAUSE 2
    CLEAR
    li      t0, 7
    csrw    mcounteren, t0
    RUN 0, (VA_UC + UC_CNT)         # scounteren still 0
    EXPECT_COUNT 3
    CLEAR
    li      t0, 7
    csrw    scounteren, t0
    RUN 0, (VA_UC + UC_CNT)
    EXPECT_NOTRAP
    csrw    mcounteren, zero
    csrw    scounteren, zero

pass:
    li      t0, 1
    la      t1, tohost
    sw      t0, 0(t1)
1:  j       1b

fail:
    slli    gp, gp, 1
    ori     gp, gp, 1
    la      t1, tohost
    sw      gp, 0(t1)
1:  j       1b

#---------------------------------------------------------------- M trap handler (t3-t6)
    .balign 4
m_trap:
    csrr    t5, mcause
    bltz    t5, fail                # no M interrupt is ever enabled
    li      t3, 8
    beq     t5, t3, m_ecall
    li      t3, 9
    beq     t5, t3, m_ecall
    la      t4, trap_info
    sw      t5, 0(t4)
    csrr    t6, mtval
    sw      t6, 4(t4)
    csrr    t3, mepc
    sw      t3, 8(t4)
    lw      t6, 12(t4)
    addi    t6, t6, 1
    sw      t6, 12(t4)
    li      t6, 1
    beq     t5, t6, m_resume        # fetch faults: go back to the test
    li      t6, 12
    beq     t5, t6, m_resume
    addi    t3, t3, 4
    csrw    mepc, t3
    mret
m_ecall:
    la      t4, ecall_cause
    sw      t5, 0(t4)
m_resume:
    la      t3, resume
    lw      t3, 0(t3)
    csrw    mepc, t3
    li      t3, MSTATUS_MPP
    csrs    mstatus, t3
    mret

#---------------------------------------------------------------- S trap handler
s_trap:
    csrr    t5, scause
    csrr    t6, stval
    la      t4, s_info
    sw      t5, 0(t4)
    sw      t6, 4(t4)
    bltz    t5, 1f
    csrr    t3, sepc
    addi    t3, t3, 4
    csrw    sepc, t3
    sret
1:  andi    t3, t5, 31              # interrupt: SSIP is S's to clear, STIE is masked
    li      t4, 1
    sll     t4, t4, t3
    csrc    sip, t4
    csrc    sie, t4
    sret

#---------------------------------------------------------------- S code
s_mega:
    la      t1, data_a
    li      t0, MEGA_OFF
    add     t1, t1, t0
    lw      s1, 0(t1)
    ecall
s_mis:
    li      t0, VA_MIS
    lw      s1, 0(t0)
    ecall
s_ld_u:
    li      t0, VA_U
    lw      s1, 0(t0)
    ecall
s_ld_xo:
    li      t0, VA_XO
    lw      s1, 0(t0)
    ecall
s_ld_na:
    li      t0, VA_NA
    lw      s1, 0(t0)
    ecall
s_ld_nd:
    li      t0, VA_ND
    lw      s1, 0(t0)
    ecall
s_st_nd:
    li      t0, VA_ND
    li      t1, 0x5a5a
    sw      t1, 0(t0)
    ecall
s_inv:
    li      t0, VA_INV
    lw      s1, 0(t0)
    sw      s1, 0(t0)
    li      t0, VA_XO
    sw      s1, 0(t0)
    ecall
s_ld_inv:
    li      t0, VA_INV
    lw      s1, 0(t0)
    ecall
s_ld_sw:
    li      t0, VA_SW
    lw      s1, 0(t0)
    ecall
s_fence_ld_sw:
    sfence.vma
    li      t0, VA_SW
    lw      s1, 0(t0)
    ecall
s_satp:
    li      t0, VA_SW
    lw      s1, 0(t0)               # fills the DTLB from root (data_a)
    csrw    satp, s5
    lw      s2, 0(t0)               # root2: data_b
    csrw    satp, s4
    ecall
s_amo:
    li      t0, VA_SW + 128         # VA_SW maps data_a now
    li      t1, 7
    lr.w    t2, (t0)
    sc.w    s1, t1, (t0)
    li      t1, 3
    amoadd.w s2, t1, (t0)
    lw      s3, 0(t0)
    ecall
s_amo_xo:
    li      t0, VA_XO
    amoor.w t1, zero, (t0)
    li      t0, VA_ND
    amoswap.w t1, zero, (t0)
    ecall
s_wait_irq:
    csrsi   sstatus, MSTATUS_SIE
    nop
    nop
    nop
    csrci   sstatus, MSTATUS_SIE
    ecall
s_priv:
    csrr    t1, mstatus
    mret
    ecall
s_tvm:
    csrr    t1, satp
    sfence.vma
    ecall
s_tsr:
    sret
    wfi
    ecall
s_ecall:
    ecall
s_ld_ptr:
    li      t0, VA_PTR
    lw      s1, 0(t0)
    ecall
s_ld_4g:
    li      t0, VA_4G
    lw      s1, 0(t0)
    ecall

#---------------------------------------------------------------- U code page (no la: pc-relative)
    .balign 4096
ucode:
    li      t0, VA_U
    lw      s2, 0(t0)
    ecall
    .balign 64
ucode_spage:
    li      t0, 0x80000000
    lw      s2, 0(t0)
    ecall
    .balign 64
ucode_wait:
    nop
    nop
    nop
    ecall
    .balign 64
ucode_sret:
    sret
    csrr    t1, sstatus
    ecall
    .balign 64
ucode_amo:                          # subtest 23
    amoswap.w a1, a1, (a0)
    ecall
    .balign 64
ucode_cnt:                          # subtest 31
    rdcycle t1
    rdtime  t1
    rdinstret t1
    ecall
    .balign 4096

#---------------------------------------------------------------- two S code pages (subtest 19)
code_1:                             # the same sfence at the same offset, then different code
    sfence.vma
    li      s1, 1
    ecall
    .balign 4096
code_2:
    sfence.vma
    li      s1, 2
    ecall
    .balign 4096

#---------------------------------------------------------------- 13 S code pages (subtest 21)
    # page k: use what the page before loaded, move to data page k, then (a few nops later,
    # so each boundary has its own timing) lw/sw on it, the last one in the page's last word
    .macro WPAGE k
wp\k:
    add     s2, s2, t2
    add     s2, s2, t3
    add     a0, a0, s6
    add     a5, a0, s10
    j       1f
    .org    wp\k + 4096 - 28 - 4 * (\k % 4)
1:
    .rept   \k % 4
    nop
    .endr
    lw      t1, 0(a0)
    addi    t1, t1, 1
    sw      t1, 0(a0)
    add     s3, s3, t1
    sw      s3, 4(a0)
    lw      t2, 0(a0)
    lw      t3, 4(a5)               # first touch of this VA page: a DTLB miss
    .endm

wcode:
    WPAGE 0
    WPAGE 1
    WPAGE 2
    WPAGE 3
    WPAGE 4
    WPAGE 5
    WPAGE 6
    WPAGE 7
    WPAGE 8
    WPAGE 9
    WPAGE 10
    WPAGE 11
wtail:
    add     s2, s2, t2
    add     s2, s2, t3
    li      t2, 0
    li      t3, 0
    sub     a0, s9, s6
    addi    s7, s7, -1
    beqz    s7, 1f
    jr      s8
1:  ecall
    .balign 4096

#---------------------------------------------------------------- satp switch (subtest 22)
swp:
    j       1f
    .org    swp + 4092
1:  csrw    satp, s5                # the next fetch (the next page) is under root2
kp:                                 # subtest 24
    j       3f
2:  csrw    satp, s5
    jr      s8                      # the next page, under root2
    .org    kp + 4092
3:  beq     zero, zero, 2b          # taken, predicted not: the next page is fetched first
    .balign 4096
kp2:                                # subtest 25
    j       3f
2:  jr      s8                      # a third page
    .org    kp2 + 4092
3:  beq     zero, zero, 2b          # taken, predicted not: the invalid next page is fetched
    .balign 4096
codeC:
    li      s1, 3
    ecall
    .balign 4096
codeA:
    li      s1, 1
    ecall
    .balign 4096
codeB:
    li      s1, 2
    ecall
    .balign 4096

    .section .tohost, "aw", @progbits
    .balign 64
    .globl  tohost
tohost: .word 0
    .balign 64
    .globl  fromhost
fromhost: .word 0

    .data
    .balign 4096
root:   .skip 4096
l2:     .skip 4096
root2:  .skip 4096
l2b:    .skip 4096
l2c:    .skip 4096
l2d:    .skip 4096
l2e:    .skip 4096
l2f:    .skip 4096
data_c: .skip 4096
data_a: .skip 4096
data_b: .skip 4096
trap_info:   .word 0, 0, 0, 0
s_info:      .word 0, 0
ecall_cause: .word 0
resume:      .word 0
