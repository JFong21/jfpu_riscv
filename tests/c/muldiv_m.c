// built for rv32im: the M instructions gcc emits for C's *, /, % and the high half of a 64-bit
// product, against references that use nothing but shifts, adds and compares. Forty
// pseudo-random operand pairs, with the signs and small/large magnitudes mixed

#include <stdint.h>
#include "test.h"

static uint32_t ref_mulhu(uint32_t a, uint32_t b, uint32_t* lo)
{
    uint32_t hi = 0, l = 0;
    for (int i = 0; i < 32; i++) {
        if ((b >> i) & 1) {
            uint32_t add_lo = a << i;
            uint32_t add_hi = i ? a >> (32 - i) : 0;
            uint32_t n = l + add_lo;
            hi += add_hi + (n < l);
            l = n;
        }
    }
    *lo = l;
    return hi;
}

static uint32_t ref_divu(uint32_t a, uint32_t b, uint32_t* rem)
{
    uint32_t q = 0, r = 0;
    if (b == 0) { *rem = a; return 0xffffffffu; }
    for (int i = 31; i >= 0; i--) {
        r = (r << 1) | ((a >> i) & 1);
        if (r >= b) { r -= b; q |= 1u << i; }
    }
    *rem = r;
    return q;
}

static uint32_t lcg = 12345;
static uint32_t next(void)
{
    lcg = (lcg << 13) ^ lcg;  lcg ^= lcg >> 17;  lcg ^= lcg << 5;   // xorshift, no multiply
    uint32_t v = lcg;
    switch (v & 3) {
    case 0:  return v >> 24;                    // small
    case 1:  return (uint32_t)-(int32_t)(v >> 24);
    default: return v;
    }
}

int main(void)
{
    for (int i = 0; i < 40; i++) {
        uint32_t a = opaqueu(next()), b = opaqueu(next());
        int32_t  sa = (int32_t)a, sb = (int32_t)b;
        uint32_t lo, hi, q, r;

        hi = ref_mulhu(a, b, &lo);
        CHECK(1, a * b, lo);                                             // mul
        CHECK(2, (uint32_t)(((uint64_t)a * b) >> 32), hi);               // mulhu
        // mulh: the unsigned high half, less b if a < 0 and less a if b < 0
        uint32_t hs = hi - (sa < 0 ? b : 0) - (sb < 0 ? a : 0);
        CHECK(3, (uint32_t)(((int64_t)sa * sb) >> 32), hs);              // mulh
        uint32_t hsu = hi - (sa < 0 ? b : 0);
        CHECK(4, (uint32_t)(((int64_t)sa * (uint64_t)b) >> 32), hsu);    // mulhsu

        if (b != 0) {
            q = ref_divu(a, b, &r);
            CHECK(5, a / b, q);                                          // divu
            CHECK(6, a % b, r);                                          // remu
            if (!(a == 0x80000000u && b == 0xffffffffu)) {
                uint32_t ua = sa < 0 ? -a : a, ub = sb < 0 ? -b : b;
                q = ref_divu(ua, ub, &r);
                if ((sa < 0) != (sb < 0)) q = -q;
                if (sa < 0) r = -r;
                CHECK(7, (uint32_t)(sa / sb), q);                        // div
                CHECK(8, (uint32_t)(sa % sb), r);                        // rem
            }
        }
    }
    return 0;
}
