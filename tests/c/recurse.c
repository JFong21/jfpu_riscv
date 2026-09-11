// recursion, so ra and the stack get a real workout
// every call is a jalr through a saved link register, every return a load-use on the restored ra

#include "test.h"

static int __attribute__((noinline)) fib(int n)
{
    return n < 2 ? n : fib(n - 1) + fib(n - 2);
}

static int __attribute__((noinline)) fact(int n)
{
    return n <= 1 ? 1 : n * fact(n - 1);
}

static int __attribute__((noinline)) gcd(int a, int b)
{
    return b == 0 ? a : gcd(b, a % b);
}

// tail-recursive, so the stack stays shallow but the call count is high
static int __attribute__((noinline)) triangle(int n, int acc)
{
    return n == 0 ? acc : triangle(n - 1, acc + n);
}

static int __attribute__((noinline)) ackermann(int m, int n)
{
    if (m == 0) return n + 1;
    if (n == 0) return ackermann(m - 1, 1);
    return ackermann(m - 1, ackermann(m, n - 1));
}

int main(void)
{
    CHECK(1, fib(opaque(0)), 0);
    CHECK(2, fib(opaque(1)), 1);
    CHECK(3, fib(opaque(10)), 55);
    CHECK(4, fib(opaque(13)), 233);

    CHECK(5, fact(opaque(5)), 120);
    CHECK(6, fact(opaque(10)), 3628800);

    CHECK(7, gcd(opaque(1071), opaque(462)), 21);
    CHECK(8, gcd(opaque(17), opaque(5)), 1);
    CHECK(9, gcd(opaque(48), opaque(48)), 48);

    CHECK(10, triangle(opaque(50), 0), 1275);
    CHECK(11, ackermann(opaque(2), opaque(3)), 9);

    return 0;
}
