// The program tests/debug/run_gdb_test.sh debugs over JTAG (docs/debug.md). It never ends:
// main loops forever, so the debugger always has something running to halt.
#include <stdint.h>

volatile uint32_t counter;          // bumped every pass
volatile uint32_t watched;          // written every 8th pass: a watchpoint target
volatile uint32_t poked;            // the debugger writes this, the program copies it out
volatile uint32_t copy;
uint32_t table[8];

static volatile uint32_t *const MMIO = (volatile uint32_t *)0x10000000;

__attribute__((noinline)) uint32_t mix(uint32_t x)
{
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return x;
}

__attribute__((noinline)) void bump(uint32_t i)
{
    counter = counter + 1;
    table[i & 7] = mix(i);
    if ((i & 7) == 7)
        watched = i;
    copy = poked;
    MMIO[0] = i;
}

int main(void)
{
    for (uint32_t i = 0;; i++)
        bump(i);
}
