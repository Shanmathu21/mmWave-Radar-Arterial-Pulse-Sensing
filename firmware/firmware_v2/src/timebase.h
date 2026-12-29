/**
 * @file    timebase.h
 * @brief   Shared 1 MHz, 32-bit free-running timestamp (TIM2).
 *
 * Every data source (radar, PPG, IMU, logs) stamps its packets with this clock, so all streams share one time axis.
 * The counter wraps every 2^32 us (71.6 min); the host unwraps it.
 */
#pragma once
#include <stdint.h>

/**
 * @brief Start TIM2 as a 1 MHz free-running counter.
 * @note  Call after clock_init(): the prescaler is computed from the configured APB1 timer clock.
 */
void timebase_init(void);

/**
 * @brief Current timestamp.
 * @return TIM2 counter in microseconds (wraps at 2^32).
 */
uint32_t timebase_us(void);
