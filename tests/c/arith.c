// integer arithmetic through the compiler
// rv32i has no mul or div, so anything past + and - turns into a libgcc call, and
// __mulsi3 / __divsi3 are shift-and-branch loops themselves
// opaque() keeps gcc from folding the work away at compile time

#include "test.h"

static int __attribute__((noinline)) mul(int a, int b) { return a * b; }
static int __attribute__((noinline)) divi(int a, int b) { return a / b; }
static int __attribute__((noinline)) mod(int a, int b) { return a % b; }

int main(void)
{
    CHECK(1, opaque(2) + opaque(3), 5);
    CHECK(2, mul(opaque(6), opaque(7)), 42);
    CHECK(3, mul(opaque(-6), opaque(7)), -42);
    CHECK(4, mul(opaque(0x1000), opaque(0x10)), 0x10000);
    CHECK(5, mul(opaque(-3), opaque(-4)), 12);

    CHECK(6, divi(opaque(84), opaque(7)), 12);
    CHECK(7, divi(opaque(-84), opaque(7)), -12);
    CHECK(8, divi(opaque(84), opaque(-7)), -12);
    CHECK(9, mod(opaque(85), opaque(7)), 1);
    CHECK(10, mod(opaque(-85), opaque(7)), -1);

    unsigned u = opaqueu(0xffffffffu);
    CHECK(11, u / opaqueu(3u), 0x55555555u);
    CHECK(12, u % opaqueu(7u), 3u);

    int x = opaque(7);
    x = mul(x, opaque(3)) + 1;
    CHECK(13, x, 22);
    x = x >> opaque(2);
    CHECK(14, x, 5);
    x = -x;
    CHECK(15, x >> opaque(1), -3);
    CHECK(16, ((unsigned)x) >> opaqueu(28), 0xfu);

    CHECK(17, opaque(1) << opaque(31), (int)0x80000000);
    CHECK(18, opaque((int)0x80000000) >> opaque(31), -1);
    CHECK(19, opaqueu(0x80000000u) >> opaqueu(31), 1u);

    // signed vs unsigned comparison, the classic pipeline-independent trap
    CHECK(20, opaque(-1) < opaque(1), 1);
    CHECK(21, opaqueu(0xffffffffu) < opaqueu(1u), 0u);

    return 0;
}
