// first hardware bring-up: walk a single lit LED back and forth forever.
// not a test - never touches tohost, so it must stay out of tests/asm and
// tests/c or tb_firmware.cpp will time out waiting for a result on it.

#include "board.h"

static void delay(uint32_t n)
{
    for (volatile uint32_t i = 0; i < n; i++) {}
}

void main(void)
{
    uint32_t pattern = 0x01;
    int going_up = 1;

    for (;;) {
        GPIO_LEDS = pattern;
        delay(2000000);

        if (going_up) {
            pattern <<= 1;
            if (pattern == 0x80) going_up = 0;
        } else {
            pattern >>= 1;
            if (pattern == 0x01) going_up = 1;
        }
    }
}
