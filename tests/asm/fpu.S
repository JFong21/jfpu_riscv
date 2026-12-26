// F extension (rv32i_fpu, docs/f_extension.md): the pipeline around the unit. riscv-tests'
// rv32uf (make sys-ftest) and tb_rv32i_fpu (SoftFloat) cover the arithmetic; this covers what
// they don't: mstatus.FS (Off traps every F instruction and fcsr access, any F state change
// makes it Dirty, SD), the dynamic rounding mode and frm = 5-7, the flw/fsw hazards (an F
// instruction waiting on an flw, with its integer operands still on the forwarding paths),
// load-use into the unit, integer results forwarded out of it, an interrupt taken on a
// waiting fdiv (killed: no flags, no register write; re-run after mret), misaligned flw/fsw,
// and the cycle counts. Built with F whatever the core is: with F_EXT=0 (`make test` runs
// that too) misa has no F and every F instruction is an illegal instruction.
// The handler records mcause in s0, mtval in s2, counts traps in s3 and steps over the
// instruction; for the external interrupt it acknowledges the line and returns to it.
#include "test.h"

#define FS_MASK     0x6000
#define FS_INITIAL  0x2000
#define FS_CLEAN    0x4000
#define FS_DIRTY    0x6000

#define ONE         0x3f800000
#define TWO         0x40000000
#define THREE       0x40400000
#define THIRD_RNE   0x3eaaaaab
#define THIRD_RTZ   0x3eaaaaaa
#define QNAN        0x7fc00000

// f = bits
#define FLI(f, bits)    li t0, bits; fmv.w.x f, t0
// expect the F register to hold bits
#define FCHK(num, f, bits)  fmv.x.w t1, f; CHECK(num, t1, bits)
// an instruction that must trap as illegal and change nothing visible here
#define ILL(num, insn...)   \
        li      s3, 0;      \
        insn;               \
        CHECK(num, s3, 1);  \
        CHECK(num, s0, 2)

TEST_BEGIN
        la      t0, handler
        csrw    mtvec, t0
        li      s3, 0

        csrr    t0, misa
        andi    t0, t0, 0x20
        beqz    t0, no_f

        // ---- reset: FS Off, so every F instruction and fcsr access is illegal
        csrr    t0, mstatus
        li      t1, FS_MASK | 0x80000000
        and     t0, t0, t1
        CHECK(1, t0, 0)
        ILL(2, fadd.s f1, f2, f3)
        la      t0, data
        ILL(3, flw f1, 0(t0))
        ILL(4, fsw f1, 0(t0))
        li      t1, 0x1f
        ILL(5, csrrw a0, fflags, t1)    // (no write either: FS would go Dirty, see 10)
        ILL(6, fmv.w.x f1, x0)
1:      ILL(7, fmadd.s f1, f2, f3, f4)
        la      t0, 1b + 4              // mtval: the instruction word
        lw      t0, 0(t0)
        CHECK_REG(8, s2, t0)

        // ---- FS Initial: the F instructions run; any of them makes FS Dirty, and SD reads 1
        li      t0, FS_INITIAL
        csrs    mstatus, t0
        csrr    t0, mstatus
        li      t1, FS_MASK | 0x80000000
        and     t0, t0, t1
        CHECK(10, t0, FS_INITIAL)
        csrw    fcsr, x0                // a write to fcsr dirties it too
        csrr    t0, mstatus
        and     t0, t0, t1
        CHECK(11, t0, FS_DIRTY | 0x80000000)
        li      t0, FS_MASK
        csrc    mstatus, t0
        li      t0, FS_CLEAN
        csrs    mstatus, t0
        csrr    t0, mstatus
        and     t0, t0, t1
        CHECK(12, t0, FS_CLEAN)
        FLI(f1, ONE)                    // fmv.w.x: Dirty
        csrr    t0, mstatus
        and     t0, t0, t1
        CHECK(13, t0, FS_DIRTY | 0x80000000)

        // ---- arithmetic through the pipeline, and fflags
        csrw    fflags, x0
        FLI(f2, TWO)
        FLI(f3, THREE)
        fadd.s  f4, f1, f2              // 3
        FCHK(20, f4, THREE)
        fmul.s  f5, f4, f2              // 6
        FCHK(21, f5, 0x40c00000)
        fmadd.s f6, f2, f3, f1          // 2*3+1 = 7
        FCHK(22, f6, 0x40e00000)
        fsqrt.s f7, f5                  // sqrt(6) = 2.4494898
        FCHK(23, f7, 0x401cc471)
        csrr    t0, fflags
        CHECK(24, t0, 1)                // NX from the square root
        fdiv.s  f8, f1, f3              // 1/3, rne
        FCHK(25, f8, THIRD_RNE)
        csrw    fflags, x0
        fmv.w.x f9, x0
        fdiv.s  f10, f9, f9             // 0/0: NV, canonical NaN
        FCHK(26, f10, QNAN)
        csrr    t0, fflags
        CHECK(27, t0, 0x10)
        fdiv.s  f10, f1, f9             // 1/0: DZ, accumulated
        csrr    t0, fflags
        CHECK(28, t0, 0x18)
        csrrw   t0, fcsr, x0            // swaps out, fcsr reads frm << 5 | fflags
        CHECK(29, t0, 0x18)

        // ---- rounding modes: static, dynamic through frm, and frm 5-7
        li      t0, 1                   // RTZ
        csrw    frm, t0
        fdiv.s  f8, f1, f3              // dyn: RTZ
        FCHK(30, f8, THIRD_RTZ)
        fdiv.s  f8, f1, f3, rne         // static wins
        FCHK(31, f8, THIRD_RNE)
        csrr    t0, fcsr
        CHECK(32, t0, 0x21)             // frm 1, NX
        li      t0, 5
        csrw    frm, t0
        fdiv.s  f8, f1, f3, rtz         // a static mode doesn't care about frm
        FCHK(33, f8, THIRD_RTZ)
        FLI(f8, 0)
        ILL(34, fdiv.s f8, f1, f3)      // dyn with frm 5: illegal, f8 untouched
        FCHK(35, f8, 0)
        fsgnj.s f8, f1, f3              // no rounding mode at all: runs
        FCHK(36, f8, ONE)
        ILL(37, .word 0x0030d453)       // fadd.s f8, f1, f3 with rm 101: illegal
        csrwi   frm, 0

        // ---- flw / fsw hazards
        la      a0, data
        flw     f11, 0(a0)              // 1.5
        fadd.s  f12, f11, f11           // right behind the flw: waits for it
        FCHK(40, f12, 0x40400000)
        flw     f13, 4(a0)              // 2.5
        fsw     f13, 8(a0)              // store data straight from the flw
        lw      t0, 8(a0)
        CHECK(41, t0, 0x40200000)
        flw     f14, 0(a0)
        fmv.w.x f14, x0                 // write after write: the flw must not land after it
        nop
        nop
        FCHK(42, f14, 0)
        li      a1, 0                   // integer operand on the forwarding path while it waits
        addi    a1, a1, 7
        flw     f15, 0(a0)
        fcvt.s.w f15, a1                // waits for the flw (same rd), a1 from WB meanwhile
        FCHK(43, f15, 0x40e00000)
        addi    a2, a0, 12              // fsw's address on the forwarding path while it waits
        flw     f16, 4(a0)
        fsw     f16, 0(a2)
        lw      t0, 12(a0)
        CHECK(44, t0, 0x40200000)
        lw      a3, 16(a0)              // load-use into the unit: 0xc0000000 = -2
        fmv.w.x f17, a3
        FCHK(45, f17, 0xc0000000)
        lw      a3, 20(a0)              // 9
        fcvt.s.w f17, a3
        FCHK(46, f17, 0x41100000)
        fadd.s  f18, f1, f2             // 3, then out to the integer side and forwarded on
        fcvt.w.s t0, f18
        addi    t0, t0, 1
        CHECK(47, t0, 4)
        flt.s   t0, f1, f2
        beqz    t0, fail_47
        FLI(f19, QNAN)
        feq.s   t1, f19, f19            // a NaN: never equal
        CHECK(48, t1, 0)
        fclass.s t1, f19
        CHECK(49, t1, 0x200)

        // ---- misaligned flw / fsw: the same traps as lw / sw
        addi    a4, a0, 2
        li      s3, 0
        flw     f19, 0(a4)
        CHECK(50, s3, 1)
        CHECK(51, s0, 4)
        CHECK_REG(52, s2, a4)
        fsw     f19, 0(a4)
        CHECK(53, s3, 2)
        CHECK(54, s0, 6)

        // ---- an interrupt taken on a waiting fdiv kills it: no register write, no flags,
        // FS stays Clean; it runs again after mret
        li      t0, FS_MASK
        csrc    mstatus, t0
        li      t0, FS_CLEAN
        csrs    mstatus, t0
        csrw    fflags, x0              // (this makes FS Dirty: set Clean after it)
        li      t0, FS_MASK
        csrc    mstatus, t0
        li      t0, FS_CLEAN
        csrs    mstatus, t0
        li      t0, 0x800
        csrw    mie, t0
        csrsi   mstatus, 8
        li      s3, 0
        li      s4, 0
        li      a5, IRQ_RAISE
        li      a6, 1
        FLI(f20, 0)
        li      t0, FS_MASK             // the FLI made it Dirty again
        csrc    mstatus, t0
        li      t0, FS_CLEAN
        csrs    mstatus, t0
        sw      a6, 0(a5)               // the line rises while the fdiv waits in EX
        fdiv.s  f20, f1, f3
        csrci   mstatus, 8
        CHECK(60, s3, 1)
        CHECK(61, s0, 0x8000000b)
        CHECK(62, s4, 0)                // the handler saw f20 still 0 ...
        CHECK(63, s5, 0)                // ... no flags ...
        CHECK(64, s6, FS_CLEAN)         // ... and FS still Clean
        FCHK(65, f20, THIRD_RNE)        // and after mret it ran
        csrr    t0, fflags
        CHECK(66, t0, 1)
        csrw    mie, x0

        // ---- cycle counts (mcycle around the instruction; csrr itself is 1)
        FLI(f21, ONE)
        csrr    t0, mcycle
        fadd.s  f22, f21, f21
        csrr    t1, mcycle
        sub     t0, t1, t0
        CYCLE_CHECK(70, t0, 9)          // 8 in EX (busy 7) + the csrr
        csrr    t0, mcycle
        fsgnjn.s f22, f21, f21
        csrr    t1, mcycle
        sub     t0, t1, t0
        CYCLE_CHECK(71, t0, 4)
        csrr    t0, mcycle
        fdiv.s  f22, f21, f3
        csrr    t1, mcycle
        sub     t0, t1, t0
        CYCLE_CHECK(72, t0, 20)
        csrr    t0, mcycle
        fmul.s  f22, f21, f9            // 1 * 0: settled in the unpack cycle
        csrr    t1, mcycle
        sub     t0, t1, t0
        CYCLE_CHECK(73, t0, 4)
        TEST_END

        // ---- no F: misa says so, and every F instruction is illegal
no_f:
        ILL(90, fadd.s f1, f2, f3)
        la      t0, data
        ILL(91, flw f1, 0(t0))
        ILL(92, csrr a0, fcsr)
        ILL(93, fmv.x.w a0, f1)
        csrr    t0, mstatus
        li      t1, FS_MASK
        csrs    mstatus, t1             // FS is read-only zero without F
        csrr    t0, mstatus
        and     t0, t0, t1
        CHECK(94, t0, 0)
        TEST_END

fail_47:
        li      TESTNUM, 47
        j       fail

handler:
        csrr    s0, mcause
        bltz    s0, 1f
        csrr    s2, mtval
        addi    s3, s3, 1
        csrr    t6, mepc
        addi    t6, t6, 4
        csrw    mepc, t6
        mret
1:      addi    s3, s3, 1               // the external interrupt: look, ack, return to it
        csrr    s6, mstatus
        li      t6, FS_MASK
        and     s6, s6, t6
        fmv.x.w s4, f20
        csrr    s5, fflags
        li      t6, IRQ_ACK
        sw      t6, 0(t6)
        mret

        .data
        .balign 4
data:
        .word   0x3fc00000              // 1.5
        .word   0x40200000              // 2.5
        .word   0
        .word   0
        .word   0xc0000000              // -2
        .word   9
