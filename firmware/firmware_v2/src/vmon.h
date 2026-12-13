#pragma once
#include <stdint.h>
/* Supply monitor (see app_config.h "supply monitor"): VDDA = the board's 3V3 rail, measured with VREFINT on ADC3,
 * plus the PVD comparator on VDD (same rail) at 2.85 V as a hard backstop. */
int  vmon_init(void);        /* 0 = ok; logs "PWR ..." on failure. Safe to call again. */
int  vmon_read_mv(void);     /* VDDA in mV (average of 4 conversions), -1 if the monitor is unavailable */
int  vmon_pvd_low(void);     /* 1 = VDD below 2.85 V right now */
void vmon_deinit(void);      /* ADC off (before Stop mode) */
