/**
 * @file    clock.h
 * @brief   System clock (400 MHz from the 25 MHz crystal) and USB clock (HSI48 + CRS) set-up.
 */
#pragma once
#include <stdint.h>

/** Clock source of PLL1 (clock_info_t::source). */
enum {
    CLOCK_SRC_HSI = 0, /**< Internal 64 MHz oscillator (fallback). */
    CLOCK_SRC_HSE = 1  /**< External 25 MHz crystal (normal). */
};

/** Clock configuration actually reached by clock_init(). */
typedef struct {
    uint8_t source;     /**< ::CLOCK_SRC_HSE normally; ::CLOCK_SRC_HSI if the 25 MHz crystal failed to start. */
    uint8_t hse_failed; /**< 1 if the HSE did not start. */
    uint32_t sysclk_hz; /**< SYSCLK in Hz. */
    uint32_t hclk_hz;   /**< HCLK (AXI/AHB) in Hz. */
    uint32_t pclk1_hz;  /**< PCLK1 (APB1) in Hz. */
} clock_info_t;

/** Result of clock_init(). */
extern clock_info_t g_clock;

/**
 * @brief Configure the supply, voltage scale, PLL1, bus dividers, flash wait states and the USB clock.
 * @retval 0  Success.
 * @retval <0 Error; the value identifies the failing step (-1 supply, -2 no PLL source, -3 bus clocks,
 *            -4 USB clock, -5 diagnostic build HSI48 start).
 */
int clock_init(void);
