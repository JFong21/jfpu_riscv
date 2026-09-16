// MMIO through cpu_top's Wishbone port, against tb_firmware's scratch registers at MMIO_BASE
// widths and extends, back-to-back requests overlapping their acks, load-use off an
// MMIO read, and the decode keeping RAM and MMIO apart in both directions

#include "test.h"

    TEST_BEGIN

    li      s0, MMIO_BASE

    li      t0, 0x12345678
    sw      t0, 0(s0)
    lw      t1, 0(s0)
    CHECK(1, t1, 0x12345678)

    // neighbouring registers don't alias
    li      t0, 0xcafef00d
    sw      t0, 4(s0)
    lw      t1, 0(s0)
    CHECK(2, t1, 0x12345678)
    lw      t1, 4(s0)
    CHECK(3, t1, 0xcafef00d)

    // a byte into each lane, the rest of the word has to survive each one
    li      t0, -1
    sw      t0, 8(s0)
    li      t0, 0x11
    sb      t0, 8(s0)
    li      t0, 0x22
    sb      t0, 9(s0)
    li      t0, 0x33
    sb      t0, 10(s0)
    li      t0, 0x44
    sb      t0, 11(s0)
    lw      t1, 8(s0)
    CHECK(4, t1, 0x44332211)

    // top half only
    li      t0, 0x11112222
    sw      t0, 12(s0)
    li      t0, 0xabcd
    sh      t0, 14(s0)
    lw      t1, 12(s0)
    CHECK(5, t1, 0xabcd2222)

    // extends come out of the CPU side, off the lanes the slave handed back
    li      t0, 0x8081f2f3
    sw      t0, 16(s0)
    lb      t1, 16(s0)
    CHECK(6, t1, 0xfffffff3)
    lbu     t1, 17(s0)
    CHECK(7, t1, 0xf2)
    lh      t1, 18(s0)
    CHECK(8, t1, 0xffff8081)
    lhu     t1, 16(s0)
    CHECK(9, t1, 0xf2f3)

    // store then load back to back - the load's stb lands in the same cycle as the store's ack
    li      t0, 0x5a5a
    sw      t0, 20(s0)
    lw      t1, 20(s0)
    CHECK(10, t1, 0x5a5a)

    // three loads in a row, cyc never drops
    lw      t1, 0(s0)
    lw      t2, 4(s0)
    lw      a1, 20(s0)
    CHECK(11, t1, 0x12345678)
    CHECK(12, t2, 0xcafef00d)
    CHECK(13, a1, 0x5a5a)

    // load-use off an MMIO read, into the ALU and into a branch
    lw      t1, 20(s0)
    addi    t2, t1, 1
    CHECK(14, t2, 0x5a5b)

    li      TESTNUM, 15
    li      t2, 0x5a5a
    lw      t1, 20(s0)
    beq     t1, t2, 1f
    j       fail
1:

    // base register built right before the store, so the MMIO address itself is forwarded
    lui     a2, 0x10000
    addi    a2, a2, 24
    li      t0, 77
    sw      t0, 0(a2)
    lw      t1, 24(s0)
    CHECK(16, t1, 77)

    // an MMIO store must not land in RAM too. data_mem aliases every address into its
    // 4 KiB, so MMIO_BASE+0 is RAM word 0 - which holds the first word of crt0
    lw      a3, 0(zero)
    li      t0, 0xdeadbeef
    sw      t0, 0(s0)
    lw      a4, 0(zero)
    CHECK_REG(17, a4, a3)
    lw      t1, 0(s0)
    CHECK(18, t1, 0xdeadbeef)

    // and a RAM store must not reach the bus
    la      a5, mbuf
    li      t0, 0x0bad
    sw      t0, 0(a5)
    lw      t1, 0(s0)
    CHECK(19, t1, 0xdeadbeef)

    // a taken branch with an MMIO store in its shadow - the flush has to kill the stb
    li      t0, 0x99
    li      t1, 1
    beq     t1, t1, 2f
    sw      t0, 28(s0)
    nop
2:  lw      t2, 28(s0)
    CHECK(20, t2, 0)

    // an MMIO load discarded into x0 doesn't forward anything
    lw      x0, 0(s0)
    add     t1, x0, x0
    CHECK(21, t1, 0)

    TEST_END

    .bss
    .align 2
mbuf:
    .space 4
