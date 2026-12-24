// synchronous traps: ecall, ebreak and illegal instructions land in the handler with the
// right mcause/mepc/mtval, the trapping instruction has no effect, and mret comes back.
// The handler records mcause in s0, mepc in s1, mtval in s2, mstatus in s4, counts traps
// in s3, and steps mepc over the instruction
#include "test.h"

TEST_BEGIN
        la      t0, handler
        csrw    mtvec, t0
        li      s3, 0

        // ecall: cause 11, mtval 0
        li      s2, -1
1:      ecall
        CHECK(1, s0, 11)
        la      t0, 1b
        CHECK_REG(2, s1, t0)
        CHECK(3, s2, 0)
        CHECK(4, s3, 1)

        // ebreak: cause 3, mtval = its pc
1:      ebreak
        CHECK(5, s0, 3)
        la      t0, 1b
        CHECK_REG(6, s1, t0)
        CHECK_REG(7, s2, t0)

        // illegal: cause 2, mtval = the instruction word, and rd untouched
        li      a0, 77
        li      a1, 3
1:      .word   0x04b50533              // R-type with funct7 0000010: no such extension
        CHECK(8, s0, 2)
        la      t0, 1b
        CHECK_REG(9, s1, t0)
        CHECK(10, s2, 0x04b50533)
        CHECK(11, a0, 77)

        // an illegal store stores nothing (sd: funct3 011)
        li      t1, 0x5a5a5a5a
        la      t2, scratch
        sw      t1, 0(t2)
        .word   0x00b3b023              // sd a1, 0(t2)
        lw      t0, 0(t2)
        CHECK(12, t0, 0x5a5a5a5a)
        CHECK(13, s0, 2)

        // more illegal encodings, each one has to trap
        li      s3, 0
        .word   0x00000000              // all zeros
        .word   0xffffffff
        .word   0x0000200f              // MISC-MEM funct3 010: reserved (fence.i, 001, is legal with caches)
        .word   0xc0001073              // csrw cycle, x0: read-only
        .word   0x7c002573              // csrr a0, 0x7c0: no such CSR
        .word   0x10200073              // sret: no S-mode
        .word   0x40001013              // slli with funct7 0100000
        .word   0x00004073              // SYSTEM funct3 100
        CHECK(14, s3, 8)
        csrr    t0, mtval
        CHECK(15, t0, 0x00004073)

        // not traps: wfi and fence run as nops, csrrs on a read-only CSR with x0 just reads
        li      s3, 0
        wfi
        fence
        fence   rw, rw
        csrrs   t0, cycle, x0
        csrrsi  t0, instret, 0
        CHECK(16, s3, 0)

        // a trap in a branch shadow never happens
        beq     x0, x0, 1f
        ecall
        .word   0
1:      CHECK(17, s3, 0)

        // mstatus: MIE goes to MPIE on the way in, comes back on mret
        csrsi   mstatus, 8              // mie is 0, so no interrupt can fire
        ecall
        CHECK(18, s4, 0x1880)           // in the handler: MPIE=1, MIE=0
        csrr    t0, mstatus
        CHECK(19, t0, 0x1888)           // after mret: MIE=1, MPIE=1
        csrci   mstatus, 8
        ecall
        CHECK(20, s4, 0x1800)
        csrr    t0, mstatus
        CHECK(21, t0, 0x1880)           // mret sets MPIE

        // mret to an arbitrary place
        la      t0, 1f
        csrw    mepc, t0
        mret
        j       fail
1:
        // vectored mode: exceptions still go to BASE
        la      t0, vtable
        ori     t0, t0, 1
        csrw    mtvec, t0
        li      s3, 0
        ecall
        CHECK(22, s3, 1)
        CHECK(23, s0, 11)

        // a trap right behind a load-use stall and a taken branch
        la      t2, scratch
        lw      t1, 0(t2)
        addi    t1, t1, 1               // stalls on the load
        ecall
        CHECK(24, t1, 0x5a5a5a5b)
        CHECK(25, s3, 2)

        // a 16-bit-length encoding (bits 1:0 != 11): mtval holds only its 16 bits
        .word   0x12344501
        CHECK(26, s2, 0x4501)

        TEST_END

        .balign 4
vtable: j       handler                 // 0: exceptions
        j       fail                    // 1..11: interrupts, none enabled here
        j       fail
        j       fail
        j       fail
        j       fail
        j       fail
        j       fail
        j       fail
        j       fail
        j       fail
        j       fail

handler:
        csrr    s0, mcause
        csrr    s1, mepc
        csrr    s2, mtval
        csrr    s4, mstatus
        addi    s3, s3, 1
        addi    t6, s1, 4
        csrw    mepc, t6
        mret

        .data
        .balign 4
scratch: .word 0
