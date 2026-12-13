#pragma once
#include <stdint.h>

void timebase_init(void);   /* call after clock_init() */
uint32_t timebase_us(void); /* TIM2 counter, 1 MHz, wraps at 2^32 */
