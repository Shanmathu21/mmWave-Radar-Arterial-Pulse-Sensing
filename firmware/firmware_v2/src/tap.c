/* Tap-gesture detector (see tap.h, app_config.h). Pure integer code, no HAL: one call per IMU sample.
 *
 * jerk(n) = |ax(n)-ax(n-1)| + |ay(n)-ay(n-1)| + |az(n)-az(n-1)| in milli-g. Gravity and wrist orientation cancel
 * in the difference, so no calibration is needed. A knock on a hard surface gives a short, large jerk peak; arm
 * swing while walking is a slow change with small sample-to-sample differences.
 *   - tap: jerk >= APP_TAP_JERK_MG; samples within APP_TAP_GAP_MIN_MS of the tap start belong to the same tap
 *     (ringing), only its peak is kept.
 *   - movement: jerk >= APP_TAP_JERK_MG / 2 outside a tap window. Movement samples less than APP_TAP_LEAD_MS apart
 *     form one episode; the stillness before a tap is measured to the start of the episode the tap belongs to,
 *     so the tap's own rising edge (often one sample before the peak at 100 Hz) does not count as movement.
 *   - a burst is judged once nothing moved for APP_TAP_AFTER_MS after its last tap: accepted only with exactly
 *     APP_TAP_COUNT taps, every gap <= APP_TAP_GAP_MAX_MS, and >= APP_TAP_QUIET_MS without movement before the
 *     first tap. Timing is on the TIM2 microsecond clock of each sample's data-ready edge.
 */
#include <string.h>
#include "tap.h"
#include "app_config.h"

_Static_assert(APP_TAP_AFTER_MS >= APP_TAP_GAP_MAX_MS, "APP_TAP_AFTER_MS must be >= APP_TAP_GAP_MAX_MS");

static struct {
    int have_prev, win_open;
    int16_t prev[3];
    uint32_t range_g, last_act, ep_start, prev_act, n;
    tap_event_t ev[TAP_MAX_EVENTS];
    uint32_t quiet_before_ms;
} T;

static const uint32_t RANGE_G[4] = {2u, 4u, 8u, 16u};          /* bmi2_defs.h ACC_RANGE codes */

void tap_reset(uint32_t acc_range_code)
{
    memset(&T, 0, sizeof T);
    T.range_g = RANGE_G[acc_range_code & 3u];
}

static uint32_t ms_since(uint32_t now, uint32_t then) { return (now - then) / 1000u; }

static void activity(uint32_t t)                            /* movement or tap sample */
{
    if (t - T.last_act > APP_TAP_LEAD_MS * 1000u) { T.prev_act = T.last_act; T.ep_start = t; }   /* new episode */
    T.last_act = t;
}

int tap_feed(uint32_t t_us, const int16_t acc[3], tap_result_t *res)
{
    if (!T.have_prev) {                                       /* first sample: movement "now" -> 1 s quiet needed */
        memcpy(T.prev, acc, sizeof T.prev);
        T.have_prev = 1;
        T.last_act = T.prev_act = T.ep_start = t_us;
        return 0;
    }
    uint32_t sum = 0;
    for (int i = 0; i < 3; i++) {
        int32_t d = (int32_t)acc[i] - T.prev[i];
        sum += (uint32_t)(d < 0 ? -d : d);
        T.prev[i] = acc[i];
    }
    uint32_t jerk = (uint32_t)(((uint64_t)sum * T.range_g * 1000u) >> 15);   /* LSB -> mg: range / 32768 g */
    if (jerk > 0xFFFFu) jerk = 0xFFFFu;

    tap_event_t *cur = T.n ? &T.ev[(T.n - 1u < TAP_MAX_EVENTS ? T.n - 1u : TAP_MAX_EVENTS - 1u)] : 0;
    if (T.win_open && ms_since(t_us, cur->t_us) >= APP_TAP_GAP_MIN_MS) T.win_open = 0;

    if (jerk >= APP_TAP_JERK_MG) {
        if (T.win_open) {
            if (T.n <= TAP_MAX_EVENTS && jerk > cur->peak_mg) cur->peak_mg = (uint16_t)jerk;
        } else {                                              /* a new tap */
            activity(t_us);
            if (T.n == 0u) T.quiet_before_ms = ms_since(T.ep_start, T.prev_act);
            if (T.n < TAP_MAX_EVENTS) { T.ev[T.n].t_us = t_us; T.ev[T.n].peak_mg = (uint16_t)jerk; }
            T.n++;
            T.win_open = 1;
        }
    } else if (jerk >= APP_TAP_JERK_MG / 2u && !T.win_open) {
        activity(t_us);                                       /* movement */
    }
    if (ms_since(t_us, T.last_act) > 0x00100000u)            /* keep the ages bounded (no 71-min wrap) */
        T.last_act = T.prev_act = T.ep_start = t_us - 0x10000000u;

    if (!T.n || T.win_open || ms_since(t_us, T.last_act) < APP_TAP_AFTER_MS) return 0;

    /* judge the burst */
    memset(res, 0, sizeof *res);
    res->n = T.n;
    memcpy(res->ev, T.ev, sizeof res->ev);
    res->quiet_before_ms = T.quiet_before_ms;
    res->reason = 0;
    if (T.n != APP_TAP_COUNT) res->reason = "wrong number of taps";
    else if (T.quiet_before_ms < APP_TAP_QUIET_MS) res->reason = "movement just before the first tap";
    else {
        for (uint32_t i = 1; i < T.n; i++)
            if (ms_since(T.ev[i].t_us, T.ev[i - 1u].t_us) > APP_TAP_GAP_MAX_MS) res->reason = "taps too far apart";
    }
    T.n = 0;
    return 1;
}
