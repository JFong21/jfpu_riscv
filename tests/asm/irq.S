// interrupts: external (the testbench line), software (msip) and timer (mtime/mtimecmp),
// masking by mie and mstatus.MIE, priority, vectored mode, and the timer registers.
// The handler counts interrupts in s3, keeps mcause in s0 and mepc in s1, shifts each
// cause code into s5, and acknowledges the source
#include "test.h"

#define WAIT(n)  li t5, n; 99: addi t5, t5, -1; bnez t5, 99b

TEST_BEGIN
        la      t0, handler
        csrw    mtvec, t0
        li      s3, 0
        li      s5, 0
        li      s6, 0
        li      s7, 0                   // the timer handler reads it (registers needn't reset: RF_RESET=0)
        li      a5, IRQ_RAISE
        li      a6, MSIP
        li      a7, MTIMECMP
        li      a4, 1

        // pending but disabled in mstatus: nothing happens, mip shows it
        li      t0, 0x800
        csrw    mie, t0
        sw      a4, 0(a5)               // raise the external line
        nop
        nop
        csrr    t0, mip
        CHECK(1, t0, 0x800)
        CHECK(2, s3, 0)

        // enable: taken on the instruction right after the csrsi
        csrsi   mstatus, 8
1:      nop
        nop
        CHECK(3, s3, 1)
        CHECK(4, s0, 0x8000000b)
        la      t0, 1b
        CHECK_REG(5, s1, t0)
        csrr    t0, mip
        CHECK(6, t0, 0)                 // the handler acknowledged it

        // pending and MIE set, but masked in mie: nothing until mie allows it
        csrw    mie, x0
        sw      a4, 0(a5)
        WAIT(4)
        CHECK(7, s3, 1)
        li      t0, 0x800
        csrw    mie, t0
1:      nop
        CHECK(8, s3, 2)
        la      t0, 1b
        CHECK_REG(9, s1, t0)

        // software interrupt: msip bit 0
        li      t0, 0x8
        csrw    mie, t0
        sw      a4, 0(a6)
        nop
        nop
        CHECK(10, s0, 0x80000003)
        lw      t0, 0(a6)
        CHECK(11, t0, 0)                // cleared by the handler
        li      t0, -2                  // only bit 0 exists
        csrci   mstatus, 8
        sw      t0, 0(a6)
        lw      t0, 0(a6)
        CHECK(12, t0, 0)
        csrsi   mstatus, 8

        // timer: mtimecmp a little ahead of mtime, then wait for it
        li      t0, 0x80
        csrw    mie, t0
        li      s3, 0
        li      t2, MTIME
        lw      t0, 0(t2)
        addi    t0, t0, 40
        sw      x0, 4(a7)               // high word first
        sw      t0, 0(a7)
        lw      t1, 0(a7)
        CHECK_REG(13, t1, t0)
        CYCLE_CHECK(14, s3, 0)                // not due yet
        li      t5, 200
1:      bnez    s3, 2f
        addi    t5, t5, -1
        bnez    t5, 1b
        j       fail
2:      CHECK(15, s0, 0x80000007)
        WAIT(20)
        CHECK(16, s3, 1)                // the handler's mtimecmp write cleared it: once only
        lw      t1, 4(a7)
        CHECK(17, t1, 0xffffffff)

        // mtime is writable
        csrci   mstatus, 8
        li      t0, 1000
        sw      x0, 4(t2)
        sw      t0, 0(t2)
        lw      t1, 0(t2)
        addi    t1, t1, -1000
        sltiu   t1, t1, 4
        CYCLE_CHECK(18, t1, 1)
        lw      t1, 4(t2)
        CHECK(19, t1, 0)

        // all three pending at once: external, then software, then timer
        li      s5, 0
        li      s3, 0
        sw      a4, 0(a5)
        sw      a4, 0(a6)
        sw      x0, 0(a7)               // mtimecmp = 0: due now
        sw      x0, 4(a7)
        li      t0, 0x888
        csrw    mie, t0
        nop
        csrr    t0, mip
        CHECK(20, t0, 0x888)
        csrsi   mstatus, 8
        nop
        nop
        CHECK(21, s3, 3)
        CHECK(22, s5, 0xb37)

        // vectored: each cause to BASE + 4*cause
        la      t0, vtable
        ori     t0, t0, 1
        csrw    mtvec, t0
        // (each store is read back before the count: a core may still have a store on its
        // way to the device for a few cycles after the instruction retired; the read can't
        // pass it. The out-of-order core does that, docs/out_of_order.md)
        li      s6, 0
        sw      a4, 0(a6)               // software -> vtable + 12
        lw      t0, 0(a6)
        nop
        nop
        CHECK(23, s6, 3)
        sw      a4, 0(a5)               // external -> vtable + 44
        lw      t0, 0(a5)
        nop
        nop
        CHECK(24, s6, 11)
        sw      x0, 0(a7)               // timer -> vtable + 28
        sw      x0, 4(a7)
        lw      t0, 4(a7)
        nop
        nop
        CHECK(25, s6, 7)
        la      t0, handler
        csrw    mtvec, t0

        // interrupts in the middle of real work don't disturb it: sum 1..100 while
        // the timer fires every 20 ticks. With caches (SLOW_FLAG) a trip through the handler
        // can take more than 20 ticks, and it would never get back to the loop: there it is
        // 1..1000 with the timer every 500 ticks
        li      s3, 0
        li      a0, 0
        li      a1, 100
        li      a2, 20
        li      t0, SLOW_FLAG
        lw      t0, 0(t0)
        beqz    t0, 3f
        li      a1, 1000
        li      a2, 500
3:      mv      s7, a2                  // the handler re-arms from s7 when it is set
        lw      t0, 0(t2)
        add     t0, t0, a2
        sw      t0, 0(a7)
        sw      x0, 4(a7)
1:      add     a0, a0, a1
        addi    a1, a1, -1
        bnez    a1, 1b
        li      s7, 0
        csrci   mstatus, 8
        li      t0, -1                  // and disarm it
        sw      t0, 4(a7)
        li      t1, 5050
        li      t0, SLOW_FLAG
        lw      t0, 0(t0)
        beqz    t0, 3f
        li      t1, 500500
3:      CHECK_REG(26, a0, t1)
        sltiu   t0, s3, 3               // at least a few fired
        CHECK(27, t0, 0)

        // an interrupt right as mret re-enables them: taken on the first instruction back
        li      s3, 0
        sw      a4, 0(a5)               // pending, MIE = 0
        li      t0, 0x80
        csrs    mstatus, t0             // MPIE
        la      t0, 1f
        csrw    mepc, t0
        mret
        j       fail
1:      nop
        CHECK(28, s3, 1)
        la      t0, 1b
        CHECK_REG(29, s1, t0)

        // wfi with an interrupt pending runs straight on
        sw      a4, 0(a6)
        wfi
        CHECK(30, s3, 2)

        csrci   mstatus, 8
        csrw    mie, x0
        TEST_END

        .balign 4
vtable: j       fail                    // 0: no exceptions here
        j       fail
        j       fail
        li      s6, 3                   // 3: software
        j       handler
        j       fail
        j       fail
        li      s6, 7                   // 7: timer
        j       handler
        j       fail
        j       fail
        li      s6, 11                  // 11: external
        j       handler

handler:
        csrr    s0, mcause
        csrr    s1, mepc
        addi    s3, s3, 1
        slli    s5, s5, 4
        andi    t6, s0, 15
        or      s5, s5, t6
        addi    t6, t6, -11
        beqz    t6, ext
        addi    t6, t6, 8               // 3?
        beqz    t6, soft
        // timer: re-arm s7 ticks out when s7 is set, else push it to the far future
        beqz    s7, 1f
        li      t6, MTIME
        lw      t6, 0(t6)
        add     t6, t6, s7
        sw      t6, 0(a7)
        mret
1:      li      t6, -1
        sw      t6, 4(a7)
        mret
ext:    li      t6, IRQ_ACK
        sw      x0, 0(t6)
        mret
soft:   li      t6, MSIP
        sw      x0, 0(t6)
        mret
