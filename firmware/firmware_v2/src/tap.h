#pragma once
#include <stdint.h>
/* Tap-gesture detector on the raw accelerometer stream (settings: app_config.h "tap gesture").
 * Same algorithm as host/tapdetect.py, so thresholds can be tuned offline on recorded sessions. */

#define TAP_MAX_EVENTS 8u

typedef struct {
    uint32_t t_us;           /* TIM2 time of the first sample above the jerk threshold */
    uint16_t peak_mg;        /* largest jerk inside the tap window */
} tap_event_t;

typedef struct {
    uint32_t n;              /* taps in the burst that was just judged */
    tap_event_t ev[TAP_MAX_EVENTS];
    uint32_t quiet_before_ms;/* movement-free time before the first tap */
    const char *reason;      /* NULL = accepted, else why it was rejected */
} tap_result_t;

void tap_reset(uint32_t acc_range_code);          /* BMI270 ACC_RANGE code (0..3 = 2/4/8/16 g) */
/* feed one sample; returns 0 = nothing yet, 1 = a burst was judged (see *res: reason == NULL -> gesture) */
int  tap_feed(uint32_t t_us, const int16_t acc[3], tap_result_t *res);
