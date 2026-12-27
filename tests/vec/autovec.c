// Does a stock compiler's own vector code run right on this core? (docs/vector.md)
// Plain C loops, built with clang -O2 -march=rv32im_zve32x so its loop vectorizer turns them
// into RVV code by itself (no intrinsics), each checked against the same loop with the
// vectorizer switched off. tests/vec/autovec.sh builds and runs it on tb_sys (make sys-vtest).
// Result: tohost = 1 on pass, (check << 1) | 1 on the first failure.
#include <stdint.h>

#define N 203                    // not a multiple of any vector length: every loop has a tail

// tohost/fromhost: tb_sys and Spike (HTIF) both stop on tohost = 1 (pass) or odd (fail)
volatile uint64_t tohost __attribute__((section(".tohost"), aligned(64)));
volatile uint64_t fromhost __attribute__((section(".tohost"), aligned(64)));
static uint32_t stack[1024];

__attribute__((naked, section(".text.init"))) void _start(void) {
    __asm__ volatile(
        ".option push\n.option norelax\n"
        "la sp, %0 + 4096\n"
        ".option pop\n"
        "li t0, 0x200\n"            // mstatus.VS = Initial (vector instructions trap while Off)
        "csrs mstatus, t0\n"
        "call main\n"
        "slli a0, a0, 1\n"
        "ori a0, a0, 1\n"           // 1 = pass (main returns 0)
        "la t0, tohost\n"
        "sw a0, 0(t0)\n"
        "1: j 1b\n" : : "i"(stack));
}

static int8_t   a8[N], b8[N];
static int16_t  a16[N], b16[N];
static int32_t  a32[N], b32[N], c32[N], r32[N], s32[N];
static uint8_t  u8[N], v8[N], w8[N], x8[N];
static uint32_t seed = 12345;

static uint32_t rnd(void) { seed = seed * 1103515245u + 12345u; return seed >> 7; }

#define VEC   __attribute__((noinline))
#define NOVEC _Pragma("clang loop vectorize(disable) interleave(disable)")

VEC static void saxpy(int32_t *r, const int32_t *x, const int32_t *y, int32_t k, int n) {
    for (int i = 0; i < n; i++) r[i] = k * x[i] + y[i];
}
static void saxpy_ref(int32_t *r, const int32_t *x, const int32_t *y, int32_t k, int n) {
    NOVEC for (int i = 0; i < n; i++) r[i] = k * x[i] + y[i];
}
VEC static int32_t dot8(const int8_t *x, const int8_t *y, int n) {
    int32_t s = 0;
    for (int i = 0; i < n; i++) s += x[i] * y[i];
    return s;
}
static int32_t dot8_ref(const int8_t *x, const int8_t *y, int n) {
    int32_t s = 0;
    NOVEC for (int i = 0; i < n; i++) s += x[i] * y[i];
    return s;
}
VEC static int32_t dot16(const int16_t *x, const int16_t *y, int n) {
    int32_t s = 0;
    for (int i = 0; i < n; i++) s += x[i] * y[i];
    return s;
}
static int32_t dot16_ref(const int16_t *x, const int16_t *y, int n) {
    int32_t s = 0;
    NOVEC for (int i = 0; i < n; i++) s += x[i] * y[i];
    return s;
}
VEC static int32_t maxv(const int32_t *x, int n) {
    int32_t m = INT32_MIN;
    for (int i = 0; i < n; i++) m = x[i] > m ? x[i] : m;
    return m;
}
static int32_t maxv_ref(const int32_t *x, int n) {
    int32_t m = INT32_MIN;
    NOVEC for (int i = 0; i < n; i++) m = x[i] > m ? x[i] : m;
    return m;
}
// saturating add of bytes, the way image code writes it
VEC static void addsat(uint8_t *r, const uint8_t *x, const uint8_t *y, int n) {
    for (int i = 0; i < n; i++) { unsigned t = x[i] + y[i]; r[i] = t > 255 ? 255 : t; }
}
static void addsat_ref(uint8_t *r, const uint8_t *x, const uint8_t *y, int n) {
    NOVEC for (int i = 0; i < n; i++) { unsigned t = x[i] + y[i]; r[i] = t > 255 ? 255 : t; }
}
// a conditional store, a shift and a strided read (every second element)
VEC static void relu_pick(int32_t *r, const int32_t *x, int n) {
    for (int i = 0; i < n / 2; i++) { int32_t v = x[2 * i] >> 3; if (v > 0) r[i] = v; }
}
static void relu_pick_ref(int32_t *r, const int32_t *x, int n) {
    NOVEC for (int i = 0; i < n / 2; i++) { int32_t v = x[2 * i] >> 3; if (v > 0) r[i] = v; }
}
// division and remainder by a variable
VEC static void divmod(int32_t *r, const int32_t *x, const int32_t *y, int n) {
    for (int i = 0; i < n; i++) r[i] = x[i] / y[i] + x[i] % y[i];
}
static void divmod_ref(int32_t *r, const int32_t *x, const int32_t *y, int n) {
    NOVEC for (int i = 0; i < n; i++) r[i] = x[i] / y[i] + x[i] % y[i];
}

int main(void) {
    for (int i = 0; i < N; i++) {
        a8[i] = (int8_t)rnd(); b8[i] = (int8_t)rnd();
        a16[i] = (int16_t)rnd(); b16[i] = (int16_t)rnd();
        a32[i] = (int32_t)rnd() - (1 << 24); b32[i] = (int32_t)(rnd() | 1) >> (rnd() & 15);
        u8[i] = (uint8_t)rnd(); v8[i] = (uint8_t)rnd();
    }
    for (int n = 0; n <= N; n += (n < 40 ? 1 : 37)) {     // every short length, a few long ones
        saxpy(r32, a32, b32, -7, n); saxpy_ref(s32, a32, b32, -7, n);
        for (int i = 0; i < n; i++) if (r32[i] != s32[i]) return 1;
        if (dot8(a8, b8, n) != dot8_ref(a8, b8, n)) return 2;
        if (dot16(a16, b16, n) != dot16_ref(a16, b16, n)) return 3;
        if (maxv(a32, n) != maxv_ref(a32, n)) return 4;
        addsat(w8, u8, v8, n); addsat_ref(x8, u8, v8, n);
        for (int i = 0; i < n; i++) if (w8[i] != x8[i]) return 5;
        for (int i = 0; i < N; i++) r32[i] = s32[i] = c32[i] = (int32_t)i;
        relu_pick(r32, a32, n); relu_pick_ref(s32, a32, n);
        for (int i = 0; i < N; i++) if (r32[i] != s32[i]) return 6;
        divmod(r32, a32, b32, n); divmod_ref(s32, a32, b32, n);
        for (int i = 0; i < n; i++) if (r32[i] != s32[i]) return 7;
    }
    return 0;
}
