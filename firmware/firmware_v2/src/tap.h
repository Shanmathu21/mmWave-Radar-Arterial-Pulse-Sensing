/**
 * @file    tap.h
 * @brief   Tap-gesture detector on the raw accelerometer stream (settings: app_config.h, "tap gesture").
 *
 * Same algorithm as host/tapdetect.py, so the thresholds can be tuned offline on recorded sessions.
 */
#pragma once
#include <stdint.h>

#define TAP_MAX_EVENTS 8u /**< Taps stored per burst (more are counted but not stored). */

/** One detected tap. */
typedef struct {
    uint32_t t_us;    /**< TIM2 time of the first sample above the jerk threshold. */
    uint16_t peak_mg; /**< Largest jerk inside the tap window (milli-g). */
} tap_event_t;

/** Verdict on one burst of taps. */
typedef struct {
    uint32_t n;                     /**< Taps in the burst. */
    tap_event_t ev[TAP_MAX_EVENTS]; /**< First ::TAP_MAX_EVENTS taps. */
    uint32_t quiet_before_ms;       /**< Movement-free time before the first tap. */
    const char *reason;             /**< NULL = accepted as the gesture, else why it was rejected. */
} tap_result_t;

/**
 * @brief Reset the detector before a new wait for taps.
 * @param acc_range_code BMI270 ACC_RANGE code (0..3 = 2/4/8/16 g), used to convert samples to milli-g.
 */
void tap_reset(uint32_t acc_range_code);

/**
 * @brief Feed one accelerometer sample.
 * @param t_us  Sample time (data-ready edge, TIM2).
 * @param acc   Raw acc X, Y, Z.
 * @param res   Filled when a burst was judged.
 * @return 0 = nothing yet; 1 = a burst was judged (res->reason == NULL means the gesture was accepted).
 */
int tap_feed(uint32_t t_us, const int16_t acc[3], tap_result_t *res);
