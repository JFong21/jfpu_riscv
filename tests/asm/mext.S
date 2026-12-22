// misa's M bit and the M encodings agree, whichever way the core was built (M_EXT).
// With M: all eight run and none traps. Without: all eight are illegal instructions
// (mcause 2, mtval = the word, rd untouched). `make test` runs this once with M_EXT=0, so the
// M_EXT=0 build is checked too. The rest of misa is csr.S's job.
// The handler records mcause in s0, mtval in s2, counts traps in s3 and steps over the word.
#include "test.h"

// op a0, a0, a1 with funct3 f3, funct7 0000001: .word, since this builds as rv32i
#define MOP(f3)     .word 0x02b50533 | ((f3) << 12)

// with M: a0 = 77 op 3, no trap
#define RUN_M(num, f3, expect)          \
        li      a0, 77;                 \
        li      a1, 3;                  \
        MOP(f3);                        \
        CHECK(num, a0, expect);         \
        CHECK(num, s3, 0)

// without M: a trap, cause 2, mtval the word, a0 untouched
#define RUN_NOM(num, f3)                \
        li      a0, 77;                 \
        li      a1, 3;                  \
        li      s3, 0;                  \
        MOP(f3);                        \
        CHECK(num, s3, 1);              \
        CHECK(num, s0, 2);              \
        CHECK(num, s2, 0x02b50533 | ((f3) << 12)); \
        CHECK(num, a0, 77)

TEST_BEGIN
        la      t0, handler
        csrw    mtvec, t0
        li      s3, 0

        csrr    t0, misa
        srli    t0, t0, 12
        andi    t0, t0, 1
        beqz    t0, no_m

        RUN_M(1, 0, 231)                // mul
        RUN_M(2, 1, 0)                  // mulh
        RUN_M(3, 2, 0)                  // mulhsu
        RUN_M(4, 3, 0)                  // mulhu
        RUN_M(5, 4, 25)                 // div
        RUN_M(6, 5, 25)                 // divu
        RUN_M(7, 6, 2)                  // rem
        RUN_M(8, 7, 2)                  // remu
        TEST_END

no_m:
        RUN_NOM(11, 0)
        RUN_NOM(12, 1)
        RUN_NOM(13, 2)
        RUN_NOM(14, 3)
        RUN_NOM(15, 4)
        RUN_NOM(16, 5)
        RUN_NOM(17, 6)
        RUN_NOM(18, 7)
        TEST_END

handler:
        csrr    s0, mcause
        csrr    s2, mtval
        addi    s3, s3, 1
        csrr    t6, mepc
        addi    t6, t6, 4
        csrw    mepc, t6
        mret
