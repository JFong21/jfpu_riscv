// Zicsr and the machine CSRs: each op's read-old/write-new, the WARL fields,
// the read-only ones, and the counters counting exactly
#include "test.h"

TEST_BEGIN
        // identity: RV32I, everything else zero. The M bit (12) depends on M_EXT, the X bit
        // (23) on NN_EXT and the F bit (5) on F_EXT: mext.S, nn.S and fpu.S check each agrees
        // with what its encodings do
        li      t4, ~0x801020
        csrr    t5, misa                // kept for 21
        and     t0, t5, t4
        CHECK(1, t0, 0x40000100)
        csrr    t0, mhartid
        CHECK(2, t0, 0)
        csrr    t0, mvendorid
        csrr    t1, marchid
        or      t0, t0, t1
        csrr    t1, mimpid
        or      t0, t0, t1
        csrr    t1, 0xf15               // mconfigptr
        or      t0, t0, t1
        csrr    t1, 0x310               // mstatush
        or      t0, t0, t1
        CHECK(3, t0, 0)

        // the six ops on mscratch, each returning the old value
        li      t1, 0x12345678
        csrrw   t0, mscratch, t1
        CHECK(4, t0, 0)
        li      t1, 0x0000ff00
        csrrs   t0, mscratch, t1
        CHECK(5, t0, 0x12345678)
        csrr    t0, mscratch
        CHECK(6, t0, 0x1234ff78)
        li      t1, 0x10000008
        csrrc   t0, mscratch, t1
        CHECK(7, t0, 0x1234ff78)
        csrr    t0, mscratch
        CHECK(8, t0, 0x0234ff70)
        csrrwi  t0, mscratch, 21
        CHECK(9, t0, 0x0234ff70)
        csrrsi  t0, mscratch, 10
        CHECK(10, t0, 21)
        csrrci  t0, mscratch, 1
        CHECK(11, t0, 31)
        csrr    t0, mscratch
        CHECK(12, t0, 30)

        // WARL fields
        li      t1, -1
        csrw    mepc, t1
        csrr    t0, mepc
        CHECK(13, t0, 0xfffffffc)       // IALIGN=32: bits 1:0 read 0
        csrw    mtvec, t1
        csrr    t0, mtvec
        CHECK(14, t0, 0xfffffffd)       // MODE keeps bit 0 only
        csrw    mtvec, x0
        csrw    mcause, t1
        csrr    t0, mcause
        CHECK(15, t0, 0x8000000f)
        csrw    mie, t1
        csrr    t0, mie
        CHECK(16, t0, 0x888)            // MSIE, MTIE, MEIE
        csrw    mie, x0
        csrw    mstatus, t1             // mie = 0: nothing can fire
        csrr    t0, mstatus
        li      t2, 0x1888              // MPP = 11, MPIE, MIE
        andi    t3, t5, 0x20            // and with F: FS = 11 (Dirty), so SD
        beqz    t3, 1f
        li      t3, 0x80006000
        or      t2, t2, t3
1:      CHECK_REG(17, t0, t2)
        csrw    mstatus, x0
        csrr    t0, mstatus
        CHECK(18, t0, 0x1800)
        csrr    t0, mip
        CHECK(19, t0, 0)
        csrw    mip, t1                 // read-only bits: the write goes nowhere
        csrr    t0, mip
        CHECK(20, t0, 0)
        csrw    misa, x0
        csrr    t0, misa
        CHECK_REG(21, t0, t5)           // unchanged
        csrw    mtval, t1
        csrr    t0, mtval
        CHECK(22, t0, 0xffffffff)

        // forwarding into and out of a CSR instruction
        li      t1, 0x55
        addi    t1, t1, 1               // EX/MEM -> csrrw's rs1
        csrrw   x0, mscratch, t1
        csrr    t2, mscratch
        addi    t2, t2, 1               // EX/MEM <- csrr's result
        CHECK(23, t2, 0x57)

        // minstret counts each instruction that retires, exactly
        csrr    t0, minstret
        csrr    t1, minstret
        sub     t2, t1, t0
        CHECK(24, t2, 1)
        csrr    t0, instret
        nop
        nop
        csrr    t1, instret
        sub     t2, t1, t0
        CHECK(25, t2, 3)
        li      t1, 1000                // a write beats that cycle's count
        csrw    minstret, t1
        csrr    t0, minstret
        CHECK(26, t0, 1000)
        li      t1, 5
        csrw    minstreth, t1
        csrr    t0, instreth
        CHECK(27, t0, 5)
        csrw    minstreth, x0
        li      t1, -1
        csrw    minstret, t1
        nop                             // the carry out of the low word
        csrr    t0, minstreth
        CHECK(28, t0, 1)

        // mcycle counts every clock; back to back reads are one apart
        csrr    t0, mcycle
        csrr    t1, mcycle
        sub     t2, t1, t0
        CHECK(29, t2, 1)
        csrr    t0, mcycle
        csrr    t1, cycle
        sub     t2, t1, t0
        CHECK(30, t2, 1)
        csrw    mcycle, x0
        csrr    t0, mcycle
        CYCLE_CHECK(31, t0, 0)
        li      t1, -1
        csrw    mcycle, t1
        csrw    mcycleh, x0             // a write replaces that cycle's count: no wrap yet
        nop                             // ...and this one carries into the high word
        csrr    t0, mcycleh
        csrr    t1, cycleh
        CYCLE_CHECK(32, t0, 1)
        CHECK_REG(33, t0, t1)

        // time is mtime
        csrr    t0, time
        li      t2, MTIME
        lw      t1, 0(t2)
        sub     t1, t1, t0
        sltiu   t1, t1, 8
        CYCLE_CHECK(34, t1, 1)
        csrr    t0, timeh
        lw      t1, 4(t2)
        CHECK_REG(35, t0, t1)

        // every bit of the 64-bit counters both ways: all ones, then the wrap to zero
        li      t1, -1
        li      t2, MTIME
        csrw    mcycleh, t1
        csrw    mcycle, t1              // all ones; the next clock wraps it
        csrw    minstreth, t1
        csrw    minstret, t1            // all ones; the next instruction wraps it
        sw      t1, 4(t2)
        sw      t1, 0(t2)               // mtime all ones (MTIE is off), then it wraps
        nop
        nop
        csrr    t0, mcycleh
        CHECK(36, t0, 0)
        csrr    t0, minstreth
        CHECK(37, t0, 0)
        csrr    t0, timeh
        CHECK(38, t0, 0)

        TEST_END
