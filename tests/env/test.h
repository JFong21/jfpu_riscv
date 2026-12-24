// shared definitions for the firmware tests
// a test signals its result through one word of data memory. the tb polls TOHOST every cycle and
// stops the moment it's non-zero: 1 is pass, any other odd value means subtest (v >> 1) failed
// same encoding riscv-tests uses, so the harness carries over if real compliance binaries show up

#ifndef TEST_H
#define TEST_H

#define TOHOST      0x00000ff8
// non-zero: exact cycle counts don't hold on this core (CYCLE_CHECK), set by the testbench
#define SLOW_FLAG   0x00000ff4

// cpu_top's default IO_BASE. tb_firmware hangs 16 plain rw scratch registers off the
// Wishbone port here (+0x00..+0x3c), reset to zero for every test
#define MMIO_BASE   0x10000000

// the testbench's external interrupt line: a write of 1 to MMIO register 14 raises it,
// any write to register 15 drops it (tb_firmware.cpp, dv/tb/env.py)
#define IRQ_RAISE   (MMIO_BASE + 0x38)
#define IRQ_ACK     (MMIO_BASE + 0x3c)

// rv32i_core's timer (rv32i_timer.sv), CLINT layout
#define TIMER_BASE  0x1f000000
#define MSIP        (TIMER_BASE + 0x0000)
#define MTIMECMP    (TIMER_BASE + 0x4000)
#define MTIME       (TIMER_BASE + 0xbff8)

#ifdef __ASSEMBLER__

// x27 carries the subtest number so a failure says which check broke;
// x28 is the compare scratch. Tests may use every other register.
#define TESTNUM     x27
#define TESTTMP     x28

#define CHECK(num, reg, expected)   \
        li    TESTNUM, num;         \
        li    TESTTMP, expected;    \
        bne   reg, TESTTMP, fail

// a check on an exact cycle count (mcycle deltas, a timer due in N ticks). The cached dv configs
// (make -C dv CACHE=1) put a non-zero word at SLOW_FLAG: there a cache miss may land between any
// two instructions and legitimately change the count, so these checks are skipped and the rest
// of the test still runs. Every other run (no caches) leaves the word 0 and checks them
#define CYCLE_CHECK(num, reg, expected) \
        li    TESTTMP, SLOW_FLAG;   \
        lw    TESTTMP, 0(TESTTMP);  \
        bnez  TESTTMP, 89f;         \
        CHECK(num, reg, expected);  \
89:

// same thing for a value already sitting in a register
#define CHECK_REG(num, reg, other)  \
        li    TESTNUM, num;         \
        bne   reg, other, fail

// leaves 1 in t2 if the branch was taken, 0 if it fell through
#define TEST_BR(num, inst, a, b, expect_taken)          li    t0, a;                                    li    t1, b;                                    li    t2, 1;                                    inst  t0, t1, 88f;                              li    t2, 0;                            88:     CHECK(num, t2, expect_taken)

#define TEST_BEGIN                  \
        .text;                      \
        .globl main;                \
main:

// jumps rather than returning, so a test is free to clobber ra
#define TEST_END    j pass

#else

// a test returns 0 to pass, or the number of the check that failed
#define CHECK(num, got, expected)                       do { if ((got) != (expected)) return (num); } while (0)

// hides a value from constant propagation, so the core does the work
// instead of gcc folding the whole test away at compile time


static inline int opaque(int v)
{
    __asm__ volatile("" : "+r"(v));
    return v;
}

static inline unsigned opaqueu(unsigned v)
{
    __asm__ volatile("" : "+r"(v));
    return v;
}

static inline void* opaquep(void* v)
{
    __asm__ volatile("" : "+r"(v));
    return v;
}

#endif
#endif
