// register map for boards/nexys_a7 - has to agree with board_top's IO_BASE and gpio.sv

#ifndef BOARD_H
#define BOARD_H

#include <stdint.h>

#define IO_BASE     0x10000000u

#define GPIO_LEDS   (*(volatile uint32_t*)(IO_BASE + 0x00))

#endif
