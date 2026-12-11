#pragma once
#include <stdint.h>

enum { CLOCK_SRC_HSI = 0, CLOCK_SRC_HSE = 1 };

typedef struct {
    uint8_t source;       /* CLOCK_SRC_HSE normally; CLOCK_SRC_HSI if the 25 MHz crystal failed */
    uint8_t hse_failed;
    uint32_t sysclk_hz;
    uint32_t hclk_hz;
    uint32_t pclk1_hz;
} clock_info_t;

extern clock_info_t g_clock;

int clock_init(void);   /* 0 = ok; <0 = error (code identifies the failing step) */
