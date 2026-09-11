// switch tables and calls through function pointers
// a dense switch compiles to a jump table in .rodata, so the target address is a data load
// and the jump itself is a jalr
// only place in the suite that fetches from an address the program computed out of memory

#include "test.h"

static int __attribute__((noinline)) classify(int v)
{
    switch (v) {
    case 0:  return 100;
    case 1:  return 101;
    case 2:  return 102;
    case 3:  return 103;
    case 4:  return 104;
    case 5:  return 105;
    case 6:  return 106;
    case 7:  return 107;
    default: return -1;
    }
}

static int __attribute__((noinline)) add1(int v) { return v + 1; }
static int __attribute__((noinline)) dbl(int v)  { return v + v; }
static int __attribute__((noinline)) neg(int v)  { return -v; }

static int (*const fns[3])(int) = { add1, dbl, neg };

int main(void)
{
    for (int i = 0; i < 8; i++)
        CHECK(1 + i, classify(opaque(i)), 100 + i);
    CHECK(9, classify(opaque(99)), -1);
    CHECK(10, classify(opaque(-1)), -1);

    CHECK(11, fns[0](opaque(10)), 11);
    CHECK(12, fns[1](opaque(10)), 20);
    CHECK(13, fns[2](opaque(10)), -10);

    int acc = opaque(3);
    for (int i = 0; i < 3; i++)
        acc = fns[i](acc);
    CHECK(14, acc, -8);

    // continue/break chains, so the branches are data dependent.
    // 1,2,4,5,7,8,10,11,13,14 survive both tests before i > 15 breaks out
    int hits = 0;
    for (int i = 0; i < 20; i++) {
        if (i % 3 == 0) continue;
        if (i > 15) break;
        hits++;
    }
    CHECK(15, hits, 10);

    return 0;
}
