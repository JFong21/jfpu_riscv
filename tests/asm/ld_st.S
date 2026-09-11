// every load and store width, across every byte lane
// the byte-enable path in data_mem is the interesting bit - a partial store has to leave the rest of the word alone

#include "test.h"

    TEST_BEGIN

    la      s0, buf

    li      t0, 0x81
    sb      t0, 0(s0)
    li      t0, 0x72
    sb      t0, 1(s0)
    li      t0, 0x63
    sb      t0, 2(s0)
    li      t0, 0x54
    sb      t0, 3(s0)
    lw      t1, 0(s0)
    CHECK(1, t1, 0x54637281)

    lb      t1, 0(s0)
    CHECK(2, t1, 0xffffff81)
    lbu     t1, 0(s0)
    CHECK(3, t1, 0x81)
    lb      t1, 1(s0)
    CHECK(4, t1, 0x72)
    lb      t1, 2(s0)
    CHECK(5, t1, 0x63)
    lb      t1, 3(s0)
    CHECK(6, t1, 0x54)
    lbu     t1, 3(s0)
    CHECK(7, t1, 0x54)

    li      t0, 0x8001
    sh      t0, 4(s0)
    li      t0, 0x7002
    sh      t0, 6(s0)
    lw      t1, 4(s0)
    CHECK(8, t1, 0x70028001)
    lh      t1, 4(s0)
    CHECK(9, t1, 0xffff8001)
    lhu     t1, 4(s0)
    CHECK(10, t1, 0x8001)
    lh      t1, 6(s0)
    CHECK(11, t1, 0x7002)
    lhu     t1, 6(s0)
    CHECK(12, t1, 0x7002)

    li      t0, 0xdeadbeef
    sw      t0, 8(s0)
    lw      t1, 8(s0)
    CHECK(13, t1, 0xdeadbeef)

    // negative offset, reaching back from a base past the buffer
    addi    s1, s0, 16
    li      t0, 0x11223344
    sw      t0, -4(s1)
    lw      t1, 12(s0)
    CHECK(14, t1, 0x11223344)

    // a byte store must not touch the other three lanes
    li      t0, -1
    sw      t0, 8(s0)
    li      t0, 0
    sb      t0, 9(s0)
    lw      t1, 8(s0)
    CHECK(15, t1, 0xffff00ff)

    // and a halfword store must not touch the other half
    li      t0, -1
    sw      t0, 12(s0)
    li      t0, 0
    sh      t0, 14(s0)
    lw      t1, 12(s0)
    CHECK(16, t1, 0x0000ffff)

    // storing zero has to actually clear the lane
    li      t0, 0
    sw      t0, 0(s0)
    lw      t1, 0(s0)
    CHECK(17, t1, 0)

    TEST_END

    .bss
    .align 2
buf:
    .space 32
