// rv32i_fpu tb - the F extension's arithmetic on its own, against Berkeley SoftFloat 3
//
// The reference is SoftFloat built with its RISC-V specialization (tools/softfloat.sh): every
// result and every flag must match bit for bit, in all five rounding modes. The operations
// SoftFloat has no function for (fmin/fmax, fclass, the sign injections, the moves) are
// written here from the spec, on top of SoftFloat's compares and NaN tests.
//
// Each operation goes through the unit the way rv32i_datapath drives it: req with the
// operands, sometimes a few cycles of `hold` first (which must delay the start), the operands
// scrambled every cycle after the start (they have to be latched), busy for exactly the
// documented number of cycles, the result held through more hold cycles, then advance. Every
// so often advance comes mid-operation (a flush) and the next operation must not see any of it.
//
// Operands:
//   1. corner values (zeros, subnormal and normal limits, ones, infinities, quiet and
//      signaling NaNs) crossed with every operation and rounding mode
//   2. random: raw random bits, and random sign/exponent/significand with the exponents
//      pulled together (so adds cancel and products land near the subnormal and overflow
//      edges), and fused multiply-adds whose addend nearly cancels the product
//   3. TestFloat's own case generator (testfloat_gen -level 1, its systematic edge cases) for
//      every function and rounding mode; -level 2 with +tflevel=2 (millions more, minutes)
//
// usage: rv32i_fpu_sim <vcd> [+random=N] [+tflevel=1|2|0] [+tfgen=<path to testfloat_gen>]

#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <string>
#include <random>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_fpu.h"
extern "C" {
#include "softfloat.h"
}

enum {
    ADD, SUB, MUL, MADD, MSUB, NMSUB, NMADD, DIV, SQRT, SGNJ, SGNJN, SGNJX, MIN, MAX,
    CVTWS, CVTWUS, CVTSW, CVTSWU, MVXW, MVWX, EQ, LT, LE, CLASS, NOPS
};
static const char* kOp[NOPS] = {
    "fadd", "fsub", "fmul", "fmadd", "fmsub", "fnmsub", "fnmadd", "fdiv", "fsqrt", "fsgnj",
    "fsgnjn", "fsgnjx", "fmin", "fmax", "fcvt.w.s", "fcvt.wu.s", "fcvt.s.w", "fcvt.s.wu",
    "fmv.x.w", "fmv.w.x", "feq", "flt", "fle", "fclass"};
static const char* kRm[5] = {"rne", "rtz", "rdn", "rup", "rmm"};

// cycles busy is high, from the request (no hold) to the result. A special case (a NaN, an
// infinity or a zero that decides the result) is settled in UNP: 2 cycles, whatever the op
static bool cls(uint32_t v, bool& nan, bool& inf, bool& zero) {
    uint32_t e = (v >> 23) & 0xFF, m = v & 0x7FFFFF;
    nan = e == 0xFF && m; inf = e == 0xFF && !m; zero = e == 0 && !m;
    return nan || inf || zero;
}
static int latency(int op, uint32_t a, uint32_t b, uint32_t c) {
    bool an, ai, az, bn, bi, bz, cn, ci, cz;
    cls(a, an, ai, az); cls(b, bn, bi, bz); cls(c, cn, ci, cz);
    bool special = false;
    switch (op) {
    case ADD: case SUB: special = an || ai || az || bn || bi; break;
    case MUL: special = an || ai || az || bn || bi || bz; break;
    case MADD: case MSUB: case NMSUB: case NMADD:
        special = an || ai || az || bn || bi || bz || cn || ci; break;
    case DIV: special = an || ai || az || bn || bi || bz; break;
    case SQRT: special = an || ai || az || (a >> 31); break;
    case CVTSW: case CVTSWU: special = a == 0; break;
    }
    if (special) return 2;
    switch (op) {
    case ADD: case SUB: case MUL: case MADD: case MSUB: case NMSUB: case NMADD: return 7;
    case DIV: case SQRT: return 18;
    case CVTWS: case CVTWUS: return 4;
    case CVTSW: case CVTSWU: return 5;
    default: return 2;
    }
}

static long pass_count = 0, fail_count = 0;
static long per_op[NOPS];
static vluint64_t sim_time = 0;
static Vrv32i_fpu* dut;
static VerilatedVcdC* tfp;
static bool tracing = false;
static std::mt19937 rng(20261225);

static void tick() {
    dut->clk = 0; dut->eval(); if (tracing) tfp->dump(sim_time); sim_time++;
    dut->clk = 1; dut->eval(); if (tracing) tfp->dump(sim_time); sim_time++;
}

// ---------------------------------------------------------------- reference
static inline float32_t F(uint32_t v) { float32_t f; f.v = v; return f; }
static inline uint32_t neg(uint32_t v) { return v ^ 0x80000000u; }
static bool is_nan(uint32_t v) { return (v & 0x7F800000u) == 0x7F800000u && (v & 0x7FFFFFu); }

static uint32_t fclass_ref(uint32_t v) {
    bool s = v >> 31; uint32_t e = (v >> 23) & 0xFF, m = v & 0x7FFFFF;
    if (e == 0xFF) {
        if (!m) return s ? 1u << 0 : 1u << 7;
        return (m & 0x400000) ? 1u << 9 : 1u << 8;
    }
    if (e == 0) {
        if (!m) return s ? 1u << 3 : 1u << 4;
        return s ? 1u << 2 : 1u << 5;
    }
    return s ? 1u << 1 : 1u << 6;
}

// result and flags (NV DZ OF UF NX = SoftFloat's invalid infinite overflow underflow inexact)
static void ref(int op, int rm, uint32_t a, uint32_t b, uint32_t c, uint32_t& r, uint32_t& fl) {
    softfloat_roundingMode = (uint_fast8_t)(rm == 0 ? softfloat_round_near_even :
                                            rm == 1 ? softfloat_round_minMag :
                                            rm == 2 ? softfloat_round_min :
                                            rm == 3 ? softfloat_round_max :
                                                      softfloat_round_near_maxMag);
    softfloat_exceptionFlags = 0;
    const uint_fast8_t sfrm = softfloat_roundingMode;
    switch (op) {
    case ADD:   r = f32_add(F(a), F(b)).v; break;
    case SUB:   r = f32_sub(F(a), F(b)).v; break;
    case MUL:   r = f32_mul(F(a), F(b)).v; break;
    case MADD:  r = f32_mulAdd(F(a), F(b), F(c)).v; break;
    case MSUB:  r = f32_mulAdd(F(a), F(b), F(neg(c))).v; break;
    case NMSUB: r = f32_mulAdd(F(neg(a)), F(b), F(c)).v; break;
    case NMADD: r = f32_mulAdd(F(neg(a)), F(b), F(neg(c))).v; break;
    case DIV:   r = f32_div(F(a), F(b)).v; break;
    case SQRT:  r = f32_sqrt(F(a)).v; break;
    case SGNJ:  r = (a & 0x7FFFFFFFu) | (b & 0x80000000u); break;
    case SGNJN: r = (a & 0x7FFFFFFFu) | (~b & 0x80000000u); break;
    case SGNJX: r = a ^ (b & 0x80000000u); break;
    case MIN: case MAX: {
        bool an = is_nan(a), bn = is_nan(b);
        if (f32_isSignalingNaN(F(a)) || f32_isSignalingNaN(F(b)))
            softfloat_raiseFlags(softfloat_flag_invalid);
        if (an && bn)  r = 0x7FC00000u;
        else if (an)   r = b;
        else if (bn)   r = a;
        else {
            uint_fast8_t save = softfloat_exceptionFlags;
            bool a_lt = f32_lt_quiet(F(a), F(b)) || (f32_eq(F(a), F(b)) && (a >> 31) && !(b >> 31));
            softfloat_exceptionFlags = save;
            r = (a_lt ^ (op == MAX)) ? a : b;
            if (a == b) r = a;
        }
        break;
    }
    case CVTWS:  r = (uint32_t)f32_to_i32(F(a), sfrm, true); break;
    case CVTWUS: r = f32_to_ui32(F(a), sfrm, true); break;
    case CVTSW:  r = i32_to_f32((int32_t)a).v; break;
    case CVTSWU: r = ui32_to_f32(a).v; break;
    case MVXW:   r = a; break;
    case MVWX:   r = a; break;      // ia: the tb passes the same bits as a
    case EQ:     r = f32_eq(F(a), F(b)); break;
    case LT:     r = f32_lt(F(a), F(b)); break;
    case LE:     r = f32_le(F(a), F(b)); break;
    case CLASS:  r = fclass_ref(a); break;
    }
    fl = softfloat_exceptionFlags & 0x1F;
}

// ---------------------------------------------------------------- one operation
static bool flush_next = false;

static void run(int op, int rm, uint32_t a, uint32_t b, uint32_t c) {
    uint32_t er, ef;
    ref(op, rm, a, b, c, er, ef);
    int pre_hold  = (rng() % 4 == 0) ? 1 + rng() % 3 : 0;
    int post_hold = (rng() % 8 == 0) ? 1 + rng() % 3 : 0;

    // now and then the instruction is flushed mid-operation: the unit must forget it
    if (rng() % 16 == 0) {
        int junk = (int)(rng() % NOPS);
        dut->req = 1; dut->op = junk; dut->rm = rng() % 5; dut->hold = 0; dut->advance = 0;
        dut->a = rng(); dut->b = rng(); dut->c = rng(); dut->ia = rng();
        int n = 1 + rng() % 6;
        for (int i = 0; i < n; i++) tick();
        dut->advance = 1; tick(); dut->advance = 0;
    }

    dut->req = 1; dut->op = op; dut->rm = rm; dut->a = a; dut->b = b; dut->c = c;
    dut->ia = a; dut->advance = 0;
    int busy = 0;
    for (int cyc = 0; ; cyc++) {
        dut->hold = cyc < pre_hold;
        if (cyc > pre_hold) { dut->a = rng(); dut->b = rng(); dut->c = rng(); dut->ia = rng();
                              dut->op = rng() % NOPS; dut->rm = rng() % 8; }
        dut->eval();
        if (!dut->busy) break;
        busy++;
        tick();
        if (busy > 100) break;
    }
    bool lat_ok = busy == latency(op, a, b, c) + pre_hold;
    for (int i = 0; i < post_hold; i++) { dut->hold = 1; tick(); }
    dut->hold = 0; dut->eval();
    uint32_t gr = dut->result, gf = dut->flags;
    bool ok = gr == er && gf == ef && lat_ok && !dut->busy;
    per_op[op]++;
    if (ok) pass_count++;
    else if (fail_count++ < 30)
        printf("FAIL %-9s %s a=%08x b=%08x c=%08x: got %08x/%02x expected %08x/%02x%s (busy %d)\n",
               kOp[op], kRm[rm], a, b, c, gr, gf, er, ef, lat_ok ? "" : " LATENCY", busy);
    dut->advance = 1; tick(); dut->advance = 0;
    dut->req = 0;
    if (rng() % 2) { dut->eval(); tick(); }       // sometimes a gap, sometimes back to back
}

static const uint32_t kCorner[] = {
    0x00000000, 0x80000000, 0x00000001, 0x80000001, 0x007FFFFF, 0x807FFFFF, 0x00400000,
    0x00800000, 0x80800000, 0x00800001, 0x3F800000, 0xBF800000, 0x3F800001, 0x3F7FFFFF,
    0x40000000, 0x40400000, 0x3F000000, 0x7F7FFFFF, 0xFF7FFFFF, 0x7F000000, 0x7F800000,
    0xFF800000, 0x7FC00000, 0xFFC00000, 0x7F800001, 0xFFBFFFFF, 0x7FA00000, 0x4B000000,
    0x4F000000, 0xCF000000, 0x4F800000, 0x34000000, 0x33800000, 0x0DA24260, 0x00000003,
    0xC9742400, 0x5F7FFFFF, 0x2F800000};

static uint32_t rnd_float(int ebias) {
    uint32_t s = rng() & 1, m = rng() & 0x7FFFFF;
    int e;
    switch (rng() % 8) {
    case 0: e = 0; break;                       // subnormal or zero
    case 1: e = 255; break;                     // inf / NaN
    case 2: e = 1 + rng() % 4; break;           // just above subnormal
    case 3: e = 250 + rng() % 5; break;         // near overflow
    default: e = ebias + (int)(rng() % 17) - 8; if (e < 0) e = 0; if (e > 255) e = 255;
    }
    if (rng() % 8 == 0) m = (rng() % 2) ? 0x7FFFFF : (rng() % 2 ? 0 : 1u << (rng() % 23));
    return (s << 31) | ((uint32_t)e << 23) | m;
}

// a run of testfloat_gen cases for one function and rounding mode
static long tf_run(const std::string& gen, int level, const char* fn, int op, int nin, int rm) {
    static const char* kTfRm[5] = {"-rnear_even", "-rminMag", "-rmin", "-rmax", "-rnear_maxMag"};
    char cmd[512];
    // -exact: the conversions to integer raise inexact (RISC-V's fcvt.w.s does)
    snprintf(cmd, sizeof cmd, "%s -level %d %s %s %s", gen.c_str(), level, kTfRm[rm],
             (op == CVTWS || op == CVTWUS) ? "-exact" : "", fn);
    FILE* p = popen(cmd, "r");
    if (!p) { printf("FAIL cannot run %s\n", cmd); fail_count++; return 0; }
    char line[256];
    long n = 0;
    long before = fail_count;
    while (fgets(line, sizeof line, p)) {
        uint32_t v[5] = {0, 0, 0, 0, 0};
        int got = sscanf(line, "%x %x %x %x %x", &v[0], &v[1], &v[2], &v[3], &v[4]);
        if (got < nin + 2) continue;
        uint32_t a = v[0], b = nin > 1 ? v[1] : 0, c = nin > 2 ? v[2] : 0;
        uint32_t tr = v[nin], tfl = v[nin + 1];
        // testfloat_gen's expected result comes from SoftFloat too; check it agrees with the
        // reference here before using the case (they must: same library, same build)
        uint32_t er, ef;
        ref(op, rm, a, b, c, er, ef);
        if ((op == EQ || op == LT || op == LE) ? (er != (tr & 1)) : (er != tr || ef != tfl)) {
            if (fail_count++ < 30) printf("FAIL reference mismatch %s %s\n", fn, line);
            continue;
        }
        run(op, rm, a, b, c);
        n++;
        if (fail_count - before > 10) break;
    }
    pclose(p);
    return n;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    dut = new Vrv32i_fpu;
    tfp = new VerilatedVcdC;
    const char* vcd = (argc > 1 && argv[1][0] != '+') ? argv[1] : nullptr;
    long nrand = 200000;
    int tflevel = 1;
    std::string gen = "tests/build/testfloat/build/Linux-x86_64-GCC/testfloat_gen";
    for (int i = 1; i < argc; i++) {
        if (!strncmp(argv[i], "+random=", 8)) nrand = atol(argv[i] + 8);
        if (!strncmp(argv[i], "+tflevel=", 9)) tflevel = atoi(argv[i] + 9);
        if (!strncmp(argv[i], "+tfgen=", 7)) gen = argv[i] + 7;
        if (!strcmp(argv[i], "+trace")) tracing = true;
    }
    if (tracing && vcd) { Verilated::traceEverOn(true); dut->trace(tfp, 99); tfp->open(vcd); }

    dut->rst_n = 0; dut->req = 0; dut->hold = 0; dut->advance = 0;
    tick(); tick();
    dut->rst_n = 1; tick();

    // 1. corners x corners x ops x modes (the three-operand ones: corners for a and b, c too)
    const int NC = sizeof kCorner / sizeof kCorner[0];
    for (int op = 0; op < NOPS; op++)
        for (int rm = 0; rm < 5; rm++)
            for (int i = 0; i < NC; i++)
                for (int j = 0; j < NC; j++) {
                    bool three = op >= MADD && op <= NMADD;
                    uint32_t c = three ? kCorner[(i * 7 + j * 3 + rm) % NC] : 0;
                    run(op, rm, kCorner[i], kCorner[j], c);
                }
    printf("corners done: %ld checks\n", pass_count + fail_count);

    // 2. random
    for (long n = 0; n < nrand; n++) {
        int op = (int)(rng() % NOPS);
        int rm = (int)(rng() % 5);
        int eb = (int)(rng() % 256);
        uint32_t a, b, c;
        switch (rng() % 3) {
        case 0: a = rng(); b = rng(); c = rng(); break;
        default: a = rnd_float(eb); b = rnd_float(eb); c = rnd_float(eb); break;
        }
        if (op == CVTWS || op == CVTWUS) a = rnd_float(127 + 20 + (int)(rng() % 16) - 24);
        if (op >= MADD && op <= NMADD && rng() % 2) {
            // an addend that nearly cancels the product
            softfloat_roundingMode = softfloat_round_near_even;
            uint32_t p = f32_mul(F(a), F(b)).v;
            int d = (int)(rng() % 64) - 32;
            c = ((op == MADD || op == NMADD) ? neg(p) : p) + d;
        }
        if ((op == ADD || op == SUB) && rng() % 2) b = (op == ADD ? neg(a) : a) + (int)(rng() % 64) - 32;
        run(op, rm, a, b, c);
    }
    printf("random done: %ld checks\n", pass_count + fail_count);

    // 3. TestFloat's generator
    if (tflevel > 0) {
        struct { const char* fn; int op; int nin; } fns[] = {
            {"f32_add", ADD, 2}, {"f32_sub", SUB, 2}, {"f32_mul", MUL, 2},
            {"f32_mulAdd", MADD, 3}, {"f32_div", DIV, 2}, {"f32_sqrt", SQRT, 1},
            {"f32_to_i32", CVTWS, 1}, {"f32_to_ui32", CVTWUS, 1},
            {"i32_to_f32", CVTSW, 1}, {"ui32_to_f32", CVTSWU, 1},
            {"f32_eq", EQ, 2}, {"f32_lt", LT, 2}, {"f32_le", LE, 2}};
        for (auto& f : fns) {
            int modes = (f.op == EQ || f.op == LT || f.op == LE) ? 1 : 5;
            long n = 0;
            for (int rm = 0; rm < modes; rm++) n += tf_run(gen, tflevel, f.fn, f.op, f.nin, rm);
            printf("testfloat level %d %-12s %ld cases\n", tflevel, f.fn, n);
        }
    }

    for (int op = 0; op < NOPS; op++) printf("  %-9s %ld\n", kOp[op], per_op[op]);
    printf("\n=== tb_rv32i_fpu results: %ld passed, %ld failed ===\n", pass_count, fail_count);
    if (tracing) tfp->close();
    delete dut;
    return fail_count ? 1 : 0;
}
