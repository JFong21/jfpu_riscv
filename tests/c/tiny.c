// a starting point to copy - one call, one loop, one round trip through memory
// small enough to disassemble and read end to end

#include "test.h"

// volatile, or gcc proves nothing else reads it and drops the stores
static volatile int counter;

static int __attribute__((noinline)) add_them(int a, int b)
{
    return a + b;
}

int main(void)
{
    CHECK(1, add_them(opaque(2), opaque(3)), 5);
    CHECK(2, add_them(opaque(-4), opaque(4)), 0);

    // a backward branch, taken ten times
    int n = opaque(10);
    int sum = 0;
    for (int i = 1; i <= n; i++)
        sum += i;
    CHECK(3, sum, 55);

    // counter is a global, so this really does store and load in data_mem
    counter = opaque(7);
    counter = add_them(counter, opaque(1));
    CHECK(4, counter, 8);

    return 0;
}
