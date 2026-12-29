/**
 * @file    vmon.h
 * @brief   Supply monitor: the board's 3V3 rail (VDDA) measured with VREFINT on ADC3, plus the PVD comparator.
 *
 * See app_config.h ("supply monitor") for why the 3V3 rail stands in for the battery voltage and for the limits.
 * The PVD comparator watches VDD (the same rail) at 2.85 V as a hard backstop.
 */
#pragma once
#include <stdint.h>

/**
 * @brief Set up ADC3 (VREFINT channel) and the PVD. Safe to call again (returns at once when already set up).
 * @return 0 on success, -1 if the ADC could not be set up (logs "PWR monitor init failed").
 */
int vmon_init(void);

/** @return VDDA in mV (average of 4 conversions), or -1 if the monitor is unavailable. */
int vmon_read_mv(void);

/** @return 1 if VDD is below the PVD threshold (2.85 V) right now, else 0. */
int vmon_pvd_low(void);

/** @brief Switch the ADC off (before Stop mode). */
void vmon_deinit(void);
