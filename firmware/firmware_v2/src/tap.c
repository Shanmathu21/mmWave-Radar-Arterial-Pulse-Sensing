/**
 * @file    tap.c
 * @brief   Tap-gesture detector (see tap.h, app_config.h). Pure integer code, no HAL: one call per IMU sample.
 *
 * jerk(n) = |ax(n) - ax(n-1)| + |ay(n) - ay(n-1)| + |az(n) - az(n-1)| in milli-g. Gravity and wrist orientation
 * cancel in the difference, so no calibration is needed. A knock on a hard surface gives a short, large jerk peak;
 * arm swing while walking is a slow change with small sample-to-sample differences.
 * - Tap: jerk >= APP_TAP_JERK_MG. Samples within APP_TAP_GAP_MIN_MS of the tap start belong to the same tap
 *   (ringing); only its peak is kept.
 * - Movement: jerk >= APP_TAP_JERK_MG / 2 outside a tap window. Movement samples less than APP_TAP_LEAD_MS apart
 *   form one episode; the stillness before a tap is measured to the start of the episode the tap belongs to, so the
 *   tap's own rising edge (often one sample before the peak at 100 Hz) does not count as movement.
 * - A burst is judged once nothing moved for APP_TAP_AFTER_MS after its last tap. It is accepted only with exactly
 *   APP_TAP_COUNT taps, every gap <= APP_TAP_GAP_MAX_MS, and >= APP_TAP_QUIET_MS without movement before the first
 *   tap. Timing uses the TIM2 microsecond clock of each sample's data-ready edge.
 */
#include <string.h>
#include "tap.h"
#include "app_config.h"

_Static_assert(APP_TAP_AFTER_MS >= APP_TAP_GAP_MAX_MS, "APP_TAP_AFTER_MS must be >= APP_TAP_GAP_MAX_MS");

/** Detector state. */
static struct {
    int have_prev;                  /* a previous sample exists */
    int win_open;                   /* inside a tap window (ringing of the current tap) */
    int16_t prev[3];                /* previous sample */
    uint32_t range_g;               /* accelerometer range in g */
    uint32_t last_act;              /* time of the last movement or tap sample */
    uint32_t ep_start;              /* start of the current movement episode */
    uint32_t prev_act;              /* last activity before the current episode */
    uint32_t n;                     /* taps in the current burst */
    tap_event_t ev[TAP_MAX_EVENTS]; /* taps of the current burst */
    uint32_t quiet_before_ms;       /* stillness before the first tap of the burst */
} det;

static const uint32_t RANGE_G[4] = {2u, 4u, 8u, 16u}; /**< bmi2_defs.h ACC_RANGE codes */

void tap_reset(uint32_t acc_range_code)
{
    memset(&det, 0, sizeof det);
    det.range_g = RANGE_G[acc_range_code & 3u];
}

/** Milliseconds from @p then to @p now (TIM2 microseconds, wrap-safe). */
static uint32_t ms_since(uint32_t now, uint32_t then)
{
    return (now - then) / 1000u;
}

/** Record a movement or tap sample at time @p t; starts a new episode after APP_TAP_LEAD_MS of stillness. */
static void activity(uint32_t t)
{
    if (t - det.last_act > APP_TAP_LEAD_MS * 1000u) {
        /* new episode */
        det.prev_act = det.last_act;
        det.ep_start = t;
    }
    det.last_act = t;
}

int tap_feed(uint32_t t_us, const int16_t acc[3], tap_result_t *res)
{
    if (!det.have_prev) {
        /* first sample: counts as movement "now", so the full quiet time is needed before a tap */
        memcpy(det.prev, acc, sizeof det.prev);
        det.have_prev = 1;
        det.last_act = det.prev_act = det.ep_start = t_us;
        return 0;
    }
    uint32_t sum = 0;
    for (int i = 0; i < 3; i++) {
        int32_t d = (int32_t)acc[i] - det.prev[i];
        sum += (uint32_t)(d < 0 ? -d : d);
        det.prev[i] = acc[i];
    }
    uint32_t jerk = (uint32_t)(((uint64_t)sum * det.range_g * 1000u) >> 15); /* LSB -> mg: range / 32768 g */
    if (jerk > 0xFFFFu) {
        jerk = 0xFFFFu;
    }

    tap_event_t *cur = det.n ? &det.ev[(det.n - 1u < TAP_MAX_EVENTS ? det.n - 1u : TAP_MAX_EVENTS - 1u)] : 0;
    if (det.win_open && ms_since(t_us, cur->t_us) >= APP_TAP_GAP_MIN_MS) {
        det.win_open = 0;
    }

    if (jerk >= APP_TAP_JERK_MG) {
        if (det.win_open) {
            if (det.n <= TAP_MAX_EVENTS && jerk > cur->peak_mg) {
                cur->peak_mg = (uint16_t)jerk;
            }
        } else {
            /* a new tap */
            activity(t_us);
            if (det.n == 0u) {
                det.quiet_before_ms = ms_since(det.ep_start, det.prev_act);
            }
            if (det.n < TAP_MAX_EVENTS) {
                det.ev[det.n].t_us = t_us;
                det.ev[det.n].peak_mg = (uint16_t)jerk;
            }
            det.n++;
            det.win_open = 1;
        }
    } else if (jerk >= APP_TAP_JERK_MG / 2u && !det.win_open) {
        activity(t_us); /* movement */
    }
    if (ms_since(t_us, det.last_act) > 0x00100000u) {
        /* keep the ages bounded (no 71-min wrap) */
        det.last_act = det.prev_act = det.ep_start = t_us - 0x10000000u;
    }

    if (!det.n || det.win_open || ms_since(t_us, det.last_act) < APP_TAP_AFTER_MS) {
        return 0;
    }

    /* judge the burst */
    memset(res, 0, sizeof *res);
    res->n = det.n;
    memcpy(res->ev, det.ev, sizeof res->ev);
    res->quiet_before_ms = det.quiet_before_ms;
    res->reason = 0;
    if (det.n != APP_TAP_COUNT) {
        res->reason = "wrong number of taps";
    } else if (det.quiet_before_ms < APP_TAP_QUIET_MS) {
        res->reason = "movement just before the first tap";
    } else {
        for (uint32_t i = 1; i < det.n; i++) {
            if (ms_since(det.ev[i].t_us, det.ev[i - 1u].t_us) > APP_TAP_GAP_MAX_MS) {
                res->reason = "taps too far apart";
            }
        }
    }
    det.n = 0;
    return 1;
}
