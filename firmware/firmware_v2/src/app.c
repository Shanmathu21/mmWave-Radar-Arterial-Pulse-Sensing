/**
 * @file    app.c
 * @brief   Firmware v2 recording controller (see app.h). All settings come from app_config.h (compile time).
 *
 * PC mode: "start" records radar + PPG + IMU for a set time into the NAND; "stop" ends it early.
 *
 * Battery TIMED recording (APP_FIELD_MODE 2, default), one flash recording per power-up:
 * - WAIT (APP_TIMED_WAIT_S): nothing recorded, sensors off; status light 1 blink / 2 s, 5 Hz in the last 10 s.
 * - PRE (APP_TIMED_PRE_S): IMU only (0 = skipped, the default); same light as WAIT.
 * - ROUND k=1 name=main: radar + PPG + IMU for SYNC + REC + SYNC s as one continuous recording (status light =
 *   PPG LED, steady), with "PHASE sync_start / activity / sync_end" lines at the boundaries.
 * - POST (APP_TIMED_POST_S): IMU only (0 = skipped); 2 blinks / 2 s.
 * - SESSION end -> flush -> Stop mode (LED off).
 * The host aligns the Polar H10 afterwards from the knocks in the two sync windows (host/sync_h10.py) or from the
 * footsteps of the activity (host/sync_motion.py).
 *
 * Battery TAP SESSION (APP_FIELD_MODE 1, or the "session" command as a bench test), one flash recording:
 * - SESSION started -> IMU on for the whole session (the taps and sync marks are in the data).
 * - ARMED k=1: status light shows k short blinks every 3 s; waiting for the tap gesture.
 * - SYNC k=1: gesture accepted (its tap times are logged) -> SETTLE (fast blink, APP_SETTLE_S).
 * - ROUND k=1: radar + PPG on for APP_ROUND_S[0] s (status light = PPG LED, steady) -> radar + PPG off.
 * - ... ARMED k=2 ... ROUND 3 ... ARMED k=4 ("end"): the closing gesture is the 4th sync mark.
 * - SESSION end -> IMU off -> flush -> Stop mode (LED off). On the host, fw2.py collect splits the rounds.
 *
 * Exceptions (ERROR lines, then the session is closed so all data so far is kept):
 * - Low battery (VDDA below the limits, or PVD) -> slow blink 1 s on / 1 s off.
 * - Sensor or flash failure -> fast blink 10 Hz.
 * Both blink for APP_ERROR_HOLD_S, then Stop mode. No gesture for APP_ARMED_TIMEOUT_S -> the session ends.
 * Every log line is recorded in the flash, so a session can be fully reconstructed on the host.
 *
 * Data-rate guard: the measured NAND write cost is ~1 ms per 2048-byte page (tPP ~336 us + 2048-byte load at
 * 25 MHz, bring-up notes, flash section), i.e. ~2 MB/s. A configuration that needs more than APP_FLASH_MAX_BPS
 * (half of that) is refused instead of silently dropping data.
 */
#include <stdio.h>
#include "stm32h7xx_hal.h"
#include "app.h"
#include "app_config.h"
#include "flashlog.h"
#include "log.h"
#include "radar.h"
#include "ppg.h"
#include "imu.h"
#include "tap.h"
#include "vmon.h"
#include "timebase.h"
#include "protocol.h"
#include "w25n.h"
#include "transport.h"
#include "usbd_cdc_if.h"
#include "usbd_core.h"

#define APP_FLASH_MAX_BPS  1000000u /**< Highest accepted data rate to the flash (bytes/s). */
#define PKT_OVERHEAD       (PKT_HDR_LEN + PKT_CRC_LEN)
/** Usable flash for the recording-size check (datasheet: >= 4016 good blocks; 4000 used as a margin). */
#define FLASH_USABLE_BYTES (4000ull * W25N_PAGES_PER_BLOCK * W25N_PAGE_SIZE)

/** Radar settings from app_config.h. */
static const radar_cfg_t APP_RADAR = {.start_frequency_Hz = APP_RADAR_START_HZ,
                                      .end_frequency_Hz = APP_RADAR_END_HZ,
                                      .sample_rate_Hz = APP_RADAR_SAMPLE_RATE_HZ,
                                      .chirp_repetition_time_s = APP_RADAR_CHIRP_TIME_S,
                                      .frame_repetition_time_s = APP_RADAR_FRAME_TIME_S,
                                      .num_samples_per_chirp = APP_RADAR_SAMPLES,
                                      .num_chirps_per_frame = APP_RADAR_CHIRPS,
                                      .rx_mask = APP_RADAR_RX_MASK,
                                      .tx_mask = 0x1,
                                      .tx_power_level = APP_RADAR_TX_POWER,
                                      .if_gain_dB = APP_RADAR_IF_GAIN_DB,
                                      .hp_cutoff_Hz = APP_RADAR_HP_CUTOFF_HZ,
                                      .aaf_cutoff_Hz = 500000};

static const uint32_t ROUND_S[] = APP_ROUND_S;
static const char *const ROUND_NAME[] = APP_ROUND_NAMES;
_Static_assert(sizeof ROUND_S / sizeof ROUND_S[0] == APP_SESSION_ROUNDS, "APP_ROUND_S needs APP_SESSION_ROUNDS values");
_Static_assert(sizeof ROUND_NAME / sizeof ROUND_NAME[0] == APP_SESSION_ROUNDS,
               "APP_ROUND_NAMES needs APP_SESSION_ROUNDS names");

/** Acquisition state: sensors of the current recording (PC recording or session round) and the live stream. */
static struct {
    int active, radar_on, ppg_on, imu_on;
    int stream; /* live radar stream to the PC (CMD_STREAM): nothing goes to the flash */
    uint32_t t0_ms, dur_ms, est_bps;
} acq;

/** BMI270 ODR code -> sample rate in Hz. */
static const uint32_t IMU_ODR_HZ[16] = {0, 1, 2, 3, 6, 12, 25, 50, 100, 200, 400, 800, 1600, 3200, 0, 0};

/* ---- Battery session state ---- */

/** Session states. */
enum {
    S_OFF,     /**< No session. */
    S_ARMED,   /**< Waiting for the tap gesture (tap session); also the first state of every session recording. */
    S_SETTLE,  /**< Tap session: gesture accepted, time to take position. */
    S_ROUND,   /**< Radar + PPG + IMU recording (tap round, or timed MAIN). */
    S_CLOSING, /**< Sensors off, waiting for the flash flush. */
    S_ERROR,   /**< Error blink before Stop mode. */
    S_PRE,     /**< Timed: IMU-only phase before MAIN. */
    S_POST,    /**< Timed: IMU-only phase after MAIN. */
    S_WAIT     /**< Timed: nothing recorded yet. */
};

static const char *const S_NAME[] = {"off", "armed", "settle", "round", "closing", "error", "pre", "post", "wait"};

/** Session error kinds. */
enum {
    E_NONE,  /**< No error. */
    E_FAULT, /**< Sensor or flash failure. */
    E_LOWBAT /**< Supply below the limits. */
};

/** Battery session state. */
static struct {
    int st, from_pc, err, led_ok, led_on, pc_mode, timed;
    uint32_t wait_s, pre_s, sync_s, rec_s, post_s; /* timed mode */
    uint32_t phase;            /* timed MAIN: next PHASE line to log (0 sync_start, 1 activity, 2 sync_end, 3 none) */
    uint32_t need_mb, free_mb; /* flash check at session start (logged when the recording begins) */
    uint32_t k;                /* 1..ROUNDS: next/current round; ROUNDS+1: waiting for the closing gesture */
    uint32_t t_state_ms, t_vlog_ms, rounds_done, sync_marks;
    int vdda_mv;
    int virtual_tap, tap_ready;
    tap_result_t tap;
} sess;

/** @return Rounds in this session (1 for the timed recording). */
static uint32_t n_rounds(void)
{
    return sess.timed ? 1u : APP_SESSION_ROUNDS;
}

/** @return Name of the current round. */
static const char *round_name(void)
{
    return sess.timed ? "main" : ROUND_NAME[sess.k - 1u];
}

/** @return Duration of the current round in seconds. */
static uint32_t round_s(void)
{
    return sess.timed ? 2u * sess.sync_s + sess.rec_s : ROUND_S[sess.k - 1u];
}

/** Log the firmware version and all compiled-in settings ("CFG ..." lines, parsed by the host). */
static void log_cfg(void)
{
    log_printf("APP %s %s build %s %s", FW_NAME, FW_VERSION, __DATE__, __TIME__);
    log_printf("CFG rec default_s=%lu max_s=%lu radar=%d ppg=%d imu=%d", (unsigned long)APP_REC_DEFAULT_S,
               (unsigned long)APP_REC_MAX_S, APP_RADAR_ENABLE, APP_PPG_ENABLE, APP_IMU_ENABLE);
    log_printf("CFG radar start_khz=%lu end_khz=%lu fs_hz=%lu chirp_ns=%lu frame_ns=%lu samples=%u chirps=%u "
               "rx_mask=%u tx_mask=%u tx_power=%u if_gain_db=%u hp_hz=%lu aaf_hz=%lu",
               (unsigned long)(APP_RADAR.start_frequency_Hz / 1e3 + 0.5),
               (unsigned long)(APP_RADAR.end_frequency_Hz / 1e3 + 0.5), (unsigned long)(APP_RADAR.sample_rate_Hz + 0.5),
               (unsigned long)(APP_RADAR.chirp_repetition_time_s * 1e9 + 0.5),
               (unsigned long)(APP_RADAR.frame_repetition_time_s * 1e9 + 0.5), APP_RADAR.num_samples_per_chirp,
               APP_RADAR.num_chirps_per_frame, APP_RADAR.rx_mask, APP_RADAR.tx_mask, APP_RADAR.tx_power_level,
               APP_RADAR.if_gain_dB, (unsigned long)APP_RADAR.hp_cutoff_Hz, (unsigned long)APP_RADAR.aaf_cutoff_Hz);
    char pb[176]; /* active PPG configuration (app_config.h or CMD_PPG_CFG) */
    ppg_cfg_format(pb, sizeof pb, &g_ppg_cfg);
    log_printf("CFG ppg %s spf=%d i2c_khz=%u", pb, ppg_samples_per_frame(&g_ppg_cfg), (unsigned)APP_PPG_I2C_KHZ);
    log_printf("CFG imu odr_code=%u odr_hz=%lu acc_range=%u gyr_range=%u", APP_IMU_ODR,
               (unsigned long)IMU_ODR_HZ[APP_IMU_ODR & 15u], APP_IMU_ACC_RANGE, APP_IMU_GYR_RANGE);
    log_printf("CFG field mode=%u (0 pc only, 1 tap session, 2 timed) timed_pre_s=%u timed_rec_s=%u timed_post_s=%u "
               "timed_wait_s=%u timed_sync_s=%u",
               APP_FIELD_MODE, APP_TIMED_PRE_S, APP_TIMED_REC_S, APP_TIMED_POST_S, APP_TIMED_WAIT_S, APP_TIMED_SYNC_S);
    log_printf("CFG session rounds=%u settle_s=%u armed_timeout_s=%u end_timeout_s=%u error_hold_s=%u",
               APP_SESSION_ROUNDS, APP_SETTLE_S, APP_ARMED_TIMEOUT_S, APP_END_TIMEOUT_S, APP_ERROR_HOLD_S);
    for (uint32_t i = 0; i < APP_SESSION_ROUNDS; i++) {
        log_printf("CFG round k=%lu name=%s dur_s=%lu", (unsigned long)(i + 1u), ROUND_NAME[i],
                   (unsigned long)ROUND_S[i]);
    }
    log_printf("CFG tap count=%u jerk_mg=%u gap_min_ms=%u gap_max_ms=%u quiet_ms=%u after_ms=%u lead_ms=%u",
               APP_TAP_COUNT, APP_TAP_JERK_MG, APP_TAP_GAP_MIN_MS, APP_TAP_GAP_MAX_MS, APP_TAP_QUIET_MS,
               APP_TAP_AFTER_MS, APP_TAP_LEAD_MS);
    log_printf("CFG vdda start_min_mv=%u stop_mv=%u log_ms=%u pvd_mv=2850", APP_VDDA_START_MIN_MV, APP_VDDA_STOP_MV,
               APP_VDDA_LOG_MS);
}

/**
 * @brief Estimate the data rate to the flash for a set of sensors (plus heartbeat and log lines).
 * @return Bytes per second, or 0 if the radar configuration is invalid.
 */
static uint32_t estimate_bps(int radar, int ppg, int imu)
{
    double bps = 10.0 * (sizeof(hb_payload_t) + PKT_OVERHEAD) + 2000.0; /* heartbeat 10 Hz + logs */
    if (radar) {
        uint32_t regs[BGT60_CFG_NREGS];
        radar_achieved_t ach;
        if (bgt60_cfg_generate(&APP_RADAR, 1, regs, &ach)) {
            return 0;
        }
        bps += (sizeof(radar_frame_hdr_t) + ach.words_per_frame * 3.0 + PKT_OVERHEAD) / ach.frame_repetition_time_s;
    }
    if (ppg) {
        /* typically one packet per frame: header + 2 (4 with the ambient slot) samples x 3 B */
        bps += (32768.0 / g_ppg_cfg.fr_clk_div) *
               (sizeof(ppg_pkt_hdr_t) + 3.0 * ppg_samples_per_frame(&g_ppg_cfg) + PKT_OVERHEAD);
    }
    if (imu) {
        bps += IMU_ODR_HZ[APP_IMU_ODR & 15u] * (double)(sizeof(imu_pkt_t) + PKT_OVERHEAD);
    }
    return (uint32_t)bps;
}

/** @return Estimated data rate with all sensors enabled in app_config.h. */
static uint32_t estimate_bps_all(void)
{
    return estimate_bps(APP_RADAR_ENABLE, APP_PPG_ENABLE, APP_IMU_ENABLE);
}

int app_recording(void)
{
    return acq.active || acq.stream || sess.st != S_OFF;
}

/* =================================================================================================================
 * PC-mode recording
 * ================================================================================================================= */

int app_rec_start(uint32_t seconds, uint32_t sensors)
{
    if (sess.st != S_OFF || acq.active || flashlog_recording()) {
        log_printf("REC refused: already recording");
        return -1;
    }
    if (acq.stream) {
        log_printf("REC refused: live stream running (stop it first)");
        return -1;
    }
    if (sensors == 0u) {
        sensors =
            (APP_RADAR_ENABLE ? REC_RADAR : 0u) | (APP_PPG_ENABLE ? REC_PPG : 0u) | (APP_IMU_ENABLE ? REC_IMU : 0u);
    }
    const int want_radar = (sensors & REC_RADAR) != 0, want_ppg = (sensors & REC_PPG) != 0,
              want_imu = (sensors & REC_IMU) != 0;
    if (!(want_radar || want_ppg || want_imu)) {
        log_printf("REC refused: sensor mask 0x%lX selects none", (unsigned long)sensors);
        return -2;
    }
    if (seconds == 0) {
        seconds = APP_REC_DEFAULT_S;
    }
    if (seconds > APP_REC_MAX_S) {
        log_printf("REC refused: %lu s > APP_REC_MAX_S %lu s", (unsigned long)seconds, (unsigned long)APP_REC_MAX_S);
        return -2;
    }
    uint32_t bps = estimate_bps(want_radar, want_ppg, want_imu);
    if (bps == 0) {
        log_printf("REC refused: radar settings invalid (see CFG radar)");
        log_cfg();
        return -3;
    }
    if (bps > APP_FLASH_MAX_BPS) {
        log_printf("REC refused: settings need ~%lu B/s, flash limit %lu B/s (lower radar frame rate/size)",
                   (unsigned long)bps, (unsigned long)APP_FLASH_MAX_BPS);
        return -4;
    }
    if ((uint64_t)bps * seconds > FLASH_USABLE_BYTES) {
        log_printf("REC refused: %lu s x %lu B/s does not fit the flash (%lu MB)", (unsigned long)seconds,
                   (unsigned long)bps, (unsigned long)(FLASH_USABLE_BYTES >> 20));
        return -5;
    }
    if (flashlog_rec_start(0)) {
        return -6; /* on success it logs "REC started" (the first recorded line) */
    }
    acq.active = 1;
    acq.t0_ms = HAL_GetTick();
    acq.dur_ms = seconds * 1000u;
    acq.est_bps = bps;
    log_printf("REC duration %lu s, estimated %lu B/s (%lu kB total)", (unsigned long)seconds, (unsigned long)bps,
               (unsigned long)((uint64_t)bps * seconds / 1024u));
    log_cfg();
    log_printf("REC sensors radar=%d ppg=%d imu=%d (mask 0x%lX)", want_radar, want_ppg, want_imu,
               (unsigned long)sensors);

    /* PPG first, but only configured (chip in shutdown): the ~100 library I2C transfers (~35 ms at 100 kHz) block the
       main loop, so they run before the IMU is started; frames start after the IMU (ppg_run). Any I2C error or
       register read-back mismatch fails the start ("PPG config problem" names the first bad register). */
    int fail = 0;
    if (want_ppg) {
        acq.ppg_on = ppg_probe() == 0; /* from here on ppg_stop() resets the AFE on the way out */
        if (!acq.ppg_on || ppg_configure(&g_ppg_cfg)) {
            log_printf("REC PPG failed to start");
            fail = 1;
        }
    }
    if (want_imu && !fail) {
        acq.imu_on = imu_probe() == 0 && imu_start(APP_IMU_ODR, APP_IMU_ACC_RANGE, APP_IMU_GYR_RANGE) == 0;
        if (!acq.imu_on) {
            log_printf("REC IMU failed to start");
            fail = 1;
        }
    }
    if (want_ppg && !fail && ppg_run()) {
        log_printf("REC PPG failed to start");
        fail = 1;
    }
    if (want_radar && !fail) {
        acq.radar_on = radar_start(&APP_RADAR) == 0;
        if (!acq.radar_on) {
            log_printf("REC RADAR failed to start");
            fail = 1;
        }
    }
    if (fail) {
        app_rec_stop("sensor start failed");
        return -7;
    }
    acq.t0_ms = HAL_GetTick(); /* the duration counts from when all sensors run */
    return 0;
}

/** Switch off every sensor of the current recording. */
static void sensors_off(void)
{
    if (acq.radar_on) {
        radar_stop(); /* TX off */
    }
    if (acq.ppg_on) {
        ppg_stop(); /* LED off */
    }
    if (acq.imu_on) {
        imu_set_sink(0);
        imu_stop();
    }
    acq.radar_on = acq.ppg_on = acq.imu_on = 0;
}

static void session_close(const char *reason);

void app_rec_stop(const char *reason)
{
    if (acq.stream) {
        app_stream_stop(reason);
        return;
    }
    if (sess.st != S_OFF && sess.st != S_CLOSING && sess.st != S_ERROR) {
        session_close(reason);
        return;
    }
    if (!acq.active) {
        return;
    }
    log_printf("REC stopping (%s) after %lu ms", reason, (unsigned long)(HAL_GetTick() - acq.t0_ms));
    sensors_off(); /* their "stopped" lines are still recorded */
    acq.active = 0;
    flashlog_rec_stop(); /* flush; "REC stopped" follows when done */
}

/* =================================================================================================================
 * Live radar stream to the PC (placement tool)
 *
 * Radar only, every frame straight to USB (transport ring), nothing to the flash. Only APP_STREAM_CHIRPS chirps of
 * each frame are sent so the stream fits full-speed USB (1 of 4 chirps: ~240 kB/s). Runs until CMD_STREAM 0,
 * CMD_REC_STOP or the PC closing the port (main.c), so the radar never stays on unattended.
 * ================================================================================================================= */

int app_stream_start(void)
{
    if (sess.st != S_OFF || acq.active || acq.stream || flashlog_recording()) {
        log_printf("STREAM refused: busy (recording, session or stream running)");
        return -1;
    }
    g_radar.send_chirps = APP_STREAM_CHIRPS;
    acq.radar_on = radar_start(&APP_RADAR) == 0;
    if (!acq.radar_on) {
        radar_stop();
        g_radar.send_chirps = 0;
        log_printf("STREAM radar failed to start");
        return -2;
    }
    acq.stream = 1;
    acq.t0_ms = HAL_GetTick();
    log_printf("STREAM started: radar only, %u of %u chirp(s) per frame to USB, nothing written to the flash",
               (unsigned)APP_STREAM_CHIRPS, (unsigned)APP_RADAR.num_chirps_per_frame);
    return 0;
}

void app_stream_stop(const char *reason)
{
    if (!acq.stream) {
        return;
    }
    sensors_off();
    acq.stream = 0;
    log_printf("STREAM stopped (%s) after %lu ms, frames sent %lu, USB drops %lu", reason,
               (unsigned long)(HAL_GetTick() - acq.t0_ms), (unsigned long)g_radar.frames_sent,
               (unsigned long)g_tx_dropped[PKT_RADAR]);
}

/* =================================================================================================================
 * Status light (green PPG LED)
 * ================================================================================================================= */

/** Switch the status light (only when it changes and the light is available). */
static void led(int on)
{
    if (!sess.led_ok || sess.led_on == on) {
        return;
    }
    sess.led_on = on;
    ppg_light(on);
}

/** Prepare the status light (after ppg_stop(), which resets the chip, or at session start). */
static void led_ready(void)
{
    sess.led_ok = ppg_light_init(APP_STATUS_LED_PA) == 0;
    sess.led_on = 0;
}

/** Drive the status-light blink pattern of the current session state. */
static void led_pattern(uint32_t now)
{
    uint32_t t = now - sess.t_state_ms;
    switch (sess.st) {
    case S_ARMED: {
        /* k short blinks every 3 s (k = 4: closing gesture) */
        uint32_t ph = t % 3000u, i = ph / 400u;
        led(i < sess.k && ph % 400u < 150u);
        break;
    }
    case S_SETTLE:
        led(t % 200u < 100u); /* 5 Hz: gesture accepted, take position */
        break;
    case S_WAIT:
    case S_PRE:
        /* 1 blink / 2 s; last 10 s: 5 Hz = recording starts soon */
        if (t + 10000u >= (sess.st == S_WAIT ? sess.wait_s : sess.pre_s) * 1000u) {
            led(t % 200u < 100u);
        } else {
            led(t % 2000u < 150u);
        }
        break;
    case S_POST: {
        /* 2 blinks / 2 s: main recording done (POST phase) */
        uint32_t ph = t % 2000u;
        led(ph < 150u || (ph >= 400u && ph < 550u));
        break;
    }
    case S_ERROR:
        if (sess.err == E_LOWBAT) {
            led(t % 2000u < 1000u); /* slow: low battery */
        } else {
            led(t % 100u < 50u); /* 10 Hz: sensor / flash fault */
        }
        break;
    default:
        break; /* S_ROUND: the PPG measurement owns the LED */
    }
}

/* =================================================================================================================
 * Battery session
 * ================================================================================================================= */

static void enter_low_power(void);

/** Enter a session state and restart its timer. */
static void set_state(int st)
{
    sess.st = st;
    sess.t_state_ms = HAL_GetTick();
}

/** IMU sample callback while waiting for taps: feeds the tap detector. */
static void tap_sink(uint32_t t_us, const int16_t d[6])
{
    if (sess.st != S_ARMED || sess.tap_ready) {
        return;
    }
    if (tap_feed(t_us, d, &sess.tap)) {
        sess.tap_ready = 1;
    }
}

/** Start waiting for the tap gesture of round k (or for the closing gesture). */
static void arm(void)
{
    tap_reset(APP_IMU_ACC_RANGE);
    sess.tap_ready = 0;
    sess.virtual_tap = 0;
    set_state(S_ARMED);
    if (sess.k <= APP_SESSION_ROUNDS) {
        log_printf("ARMED k=%lu next=round name=%s - waiting for %u taps", (unsigned long)sess.k,
                   ROUND_NAME[sess.k - 1u], APP_TAP_COUNT);
    } else {
        log_printf("ARMED k=%lu next=end - waiting for %u closing taps", (unsigned long)sess.k, APP_TAP_COUNT);
    }
}

/** End the current round: radar + PPG off (the IMU keeps running), status light back. */
static void round_stop(const char *reason)
{
    if (sess.st != S_ROUND) {
        return;
    }
    if (acq.radar_on) {
        radar_stop();
    }
    if (acq.ppg_on) {
        ppg_stop();
    }
    acq.radar_on = acq.ppg_on = 0;
    log_printf("ROUND k=%lu end reason=%s elapsed_ms=%lu", (unsigned long)sess.k, reason,
               (unsigned long)(HAL_GetTick() - sess.t_state_ms));
    sess.rounds_done++;
    led_ready();
}

/** Close the session: sensors off, the recorder flushes; S_CLOSING waits for the flush. */
static void session_close(const char *reason)
{
    if (sess.st == S_OFF || sess.st == S_CLOSING || sess.st == S_ERROR) {
        return;
    }
    if (sess.st == S_ROUND) {
        round_stop(reason);
    }
    log_printf("SESSION end reason=%s rounds_done=%lu/%lu sync_marks=%lu", reason, (unsigned long)sess.rounds_done,
               (unsigned long)n_rounds(), (unsigned long)sess.sync_marks);
    if (acq.imu_on) {
        imu_set_sink(0);
        imu_stop();
        acq.imu_on = 0;
    }
    flashlog_rec_stop();
    led(0);
    set_state(S_CLOSING);
}

/** Log an error and close the session (the data so far is kept); the error blink follows the flush. */
static void session_fail(int err, const char *what)
{
    log_printf("ERROR %s (%s)", what, err == E_LOWBAT ? "low battery" : "fault");
    sess.err = err;
    if (sess.st == S_OFF || sess.st == S_WAIT) {
        set_state(S_CLOSING); /* nothing was recorded yet */
    } else {
        session_close(what);
    }
}

static int session_rec_begin(void);

int app_session_start(int from_pc, uint32_t pre_s, uint32_t rec_s, uint32_t post_s)
{
    if (sess.st != S_OFF || acq.active || acq.stream || flashlog_recording()) {
        log_printf("SESSION refused: busy");
        return -1;
    }
    sess.from_pc = from_pc;
    sess.timed = APP_FIELD_MODE != 1;            /* bench command with field mode 0 -> timed too */
    sess.wait_s = rec_s ? 0u : APP_TIMED_WAIT_S; /* bench override (rec_s > 0): no WAIT; else app_config.h */
    sess.pre_s = rec_s ? pre_s : APP_TIMED_PRE_S;
    sess.sync_s = APP_TIMED_SYNC_S;
    sess.rec_s = rec_s ? rec_s : APP_TIMED_REC_S;
    sess.post_s = rec_s ? post_s : APP_TIMED_POST_S;
    if (2u * sess.sync_s + sess.rec_s > APP_REC_MAX_S || sess.pre_s > 600u || sess.post_s > 600u) {
        log_printf("SESSION refused: bad times");
        return -1;
    }
    sess.err = E_NONE;
    sess.k = 1;
    sess.rounds_done = 0;
    sess.sync_marks = 0;
    sess.t_vlog_ms = HAL_GetTick();
    sess.led_ok = ppg_probe() == 0; /* I2C + AFE check; also needed for the PPG later */
    if (sess.led_ok) {
        led_ready();
    }

    /* Supply check */
    vmon_init();
    sess.vdda_mv = vmon_read_mv();
    if (sess.vdda_mv > 0 && (sess.vdda_mv < (int)APP_VDDA_START_MIN_MV || vmon_pvd_low())) {
        log_printf("PWR vdda_mv=%d pvd_low=%d", sess.vdda_mv, vmon_pvd_low());
        session_fail(E_LOWBAT, "battery too low to start a session");
        return -2;
    }

    /* Data rate and flash space */
    uint32_t bps = estimate_bps_all(), idle_bps = estimate_bps(0, 0, 1), secs = 0;
    for (uint32_t i = 0; i < APP_SESSION_ROUNDS && !sess.timed; i++) {
        if (ROUND_S[i] == 0u || ROUND_S[i] > APP_REC_MAX_S) {
            session_fail(E_FAULT, "APP_ROUND_S value out of range");
            return -3;
        }
        secs += ROUND_S[i];
    }
    if (sess.timed) {
        secs = 2u * sess.sync_s + sess.rec_s;
    }
    if (bps == 0 || bps > APP_FLASH_MAX_BPS) {
        session_fail(E_FAULT, "radar settings invalid or too fast for the flash");
        return -3;
    }
    uint64_t idle_s = sess.timed ? sess.pre_s + sess.post_s : 300u * (APP_SESSION_ROUNDS + 1u); /* ~5 min per wait */
    uint64_t need = (uint64_t)bps * secs + (uint64_t)idle_bps * idle_s;
    uint64_t free_b = flashlog_free_bytes();
    if (need > free_b) {
        log_printf("SESSION needs ~%lu MB, flash has %lu MB free - run fw2.py collect", (unsigned long)(need >> 20),
                   (unsigned long)(free_b >> 20));
        session_fail(E_FAULT, "flash full");
        return -4;
    }
    sess.need_mb = (uint32_t)(need >> 20);
    sess.free_mb = (uint32_t)(free_b >> 20);
    if (sess.timed && sess.wait_s) {
        /* every check is done first, so a problem shows at power-up */
        set_state(S_WAIT);
        log_printf("WAIT %lu s: nothing recorded - put the board on, start the H10 log", (unsigned long)sess.wait_s);
        return 0;
    }
    return session_rec_begin();
}

static void round_start(void);

/** Start the session's flash recording: from here on every log line and sample is in the flash. */
static int session_rec_begin(void)
{
    if (flashlog_rec_start(0)) {
        session_fail(E_FAULT, "flash recorder did not start");
        return -5;
    }
    set_state(S_ARMED); /* recording from here on */
    log_printf(
        "SESSION started from=%s mode=%s rounds=%lu total_round_s=%lu pre_s=%lu post_s=%lu est_mb=%lu free_mb=%lu "
        "vdda_mv=%d",
        sess.from_pc ? "pc" : "battery", sess.timed ? "timed" : "taps", (unsigned long)n_rounds(),
        (unsigned long)(sess.timed ? round_s() : 0u), (unsigned long)(sess.timed ? sess.pre_s : 0u),
        (unsigned long)(sess.timed ? sess.post_s : 0u), (unsigned long)sess.need_mb, (unsigned long)sess.free_mb,
        sess.vdda_mv);
    if (sess.timed) {
        log_printf(
            "SESSION timed wait_s=%lu sync_s=%lu rec_s=%lu: MAIN = sync_start + activity + sync_end, all sensors",
            (unsigned long)sess.wait_s, (unsigned long)sess.sync_s, (unsigned long)sess.rec_s);
    }
    log_cfg();
    acq.imu_on = imu_probe() == 0 && imu_start(APP_IMU_ODR, APP_IMU_ACC_RANGE, APP_IMU_GYR_RANGE) == 0;
    if (!acq.imu_on) {
        session_fail(E_FAULT, "IMU failed to start");
        return -6;
    }
    if (sess.timed && sess.pre_s) {
        set_state(S_PRE);
        log_printf("PRE %lu s: IMU only - sync walk (~1 min) now, then still in the start position",
                   (unsigned long)sess.pre_s);
    } else if (sess.timed) {
        round_start();
    } else {
        imu_set_sink(tap_sink);
        arm();
    }
    return 0;
}

/** Start a round: the status light is released and PPG + radar start (the IMU already runs). */
static void round_start(void)
{
    log_printf("ROUND k=%lu start name=%s dur_s=%lu", (unsigned long)sess.k, round_name(), (unsigned long)round_s());
    led(0);
    sess.led_ok = 0; /* the PPG measurement owns the LED now */
    set_state(S_ROUND);
    int fail = 0;
    if (APP_PPG_ENABLE) {
        acq.ppg_on = ppg_start(&g_ppg_cfg) == 0;
        fail |= !acq.ppg_on;
    }
    if (APP_RADAR_ENABLE && !fail) {
        acq.radar_on = radar_start(&APP_RADAR) == 0;
        fail |= !acq.radar_on;
    }
    if (fail) {
        session_fail(E_FAULT, APP_PPG_ENABLE && !acq.ppg_on ? "PPG failed to start" : "radar failed to start");
        return;
    }
    sess.t_state_ms = HAL_GetTick(); /* the duration counts from when the sensors run */
    sess.phase = 0;
}

/** Timed MAIN: log each phase boundary once (the sensors keep running; the host splits on these lines). */
static void phase_poll(uint32_t elapsed_ms)
{
    static const char *const NAME[] = {"sync_start", "activity", "sync_end"};
    const uint32_t start_s[] = {0u, sess.sync_s, sess.sync_s + sess.rec_s};
    const uint32_t dur_s[] = {sess.sync_s, sess.rec_s, sess.sync_s};
    while (sess.phase < 3u && elapsed_ms >= start_s[sess.phase] * 1000u) {
        if (dur_s[sess.phase]) {
            log_printf("PHASE %s start_s=%lu dur_s=%lu", NAME[sess.phase], (unsigned long)start_s[sess.phase],
                       (unsigned long)dur_s[sess.phase]);
        }
        sess.phase++;
    }
}

/** Log a judged tap burst ("TAP burst ..." with the tap times, peaks and the verdict). */
static void log_burst(const tap_result_t *r)
{
    char b[180];
    int n = snprintf(b, sizeof b, "TAP burst k=%lu n=%lu quiet_ms=%lu t_us=", (unsigned long)sess.k,
                     (unsigned long)r->n, (unsigned long)r->quiet_before_ms);
    uint32_t m = r->n < TAP_MAX_EVENTS ? r->n : TAP_MAX_EVENTS;
    for (uint32_t i = 0; i < m && n < (int)sizeof b - 12; i++) {
        n += snprintf(b + n, sizeof b - n, i ? ",%lu" : "%lu", (unsigned long)r->ev[i].t_us);
    }
    n += snprintf(b + n, sizeof b - n, " mg=");
    for (uint32_t i = 0; i < m && n < (int)sizeof b - 8; i++) {
        n += snprintf(b + n, sizeof b - n, i ? ",%u" : "%u", r->ev[i].peak_mg);
    }
    log_printf("%s result=%s", b, r->reason ? r->reason : "accepted");
}

/** Session state machine (called from app_poll() while a session runs). */
static void session_poll(void)
{
    uint32_t now = HAL_GetTick();

    /* Supply check + log, once per APP_VDDA_LOG_MS */
    if (sess.st != S_CLOSING && sess.st != S_ERROR && now - sess.t_vlog_ms >= APP_VDDA_LOG_MS) {
        sess.t_vlog_ms = now;
        sess.vdda_mv = vmon_read_mv();
        int pvd = vmon_pvd_low();
        log_printf("PWR vdda_mv=%d pvd_low=%d", sess.vdda_mv, pvd);
        int stop = pvd || (sess.vdda_mv > 0 && sess.vdda_mv < (int)APP_VDDA_STOP_MV);
        int no_start = sess.vdda_mv > 0 && sess.vdda_mv < (int)APP_VDDA_START_MIN_MV;
        if (stop ||
            (no_start && (sess.st == S_ARMED || sess.st == S_SETTLE || sess.st == S_PRE || sess.st == S_WAIT))) {
            session_fail(E_LOWBAT, "supply below limit");
            return;
        }
    }
    /* The flash recorder must be running in every recording state */
    if ((sess.st == S_ARMED || sess.st == S_SETTLE || sess.st == S_ROUND || sess.st == S_PRE || sess.st == S_POST) &&
        !flashlog_recording()) {
        session_fail(E_FAULT, "flash recorder stopped (flash full?)");
        return;
    }

    switch (sess.st) {
    case S_ARMED: {
        int accepted = 0;
        if (sess.virtual_tap) {
            sess.virtual_tap = 0;
            uint32_t t = timebase_us();
            log_printf("TAP virtual k=%lu t_us=%lu (bench command, NOT a usable sync mark)", (unsigned long)sess.k,
                       (unsigned long)t);
            log_printf("SYNC k=%lu virtual=1 t_us=%lu", (unsigned long)sess.k, (unsigned long)t);
            accepted = 1;
        } else if (sess.tap_ready) {
            tap_result_t r = sess.tap;
            sess.tap_ready = 0;
            log_burst(&r);
            if (!r.reason) {
                log_printf("SYNC k=%lu virtual=0 t_us=%lu,%lu,%lu", (unsigned long)sess.k, (unsigned long)r.ev[0].t_us,
                           (unsigned long)r.ev[r.n > 1u ? 1 : 0].t_us, (unsigned long)r.ev[r.n - 1u].t_us);
                accepted = 1;
            }
        }
        if (accepted) {
            sess.sync_marks++;
            if (sess.k <= APP_SESSION_ROUNDS) {
                set_state(S_SETTLE);
                log_printf("SETTLE k=%lu %u s before round name=%s", (unsigned long)sess.k, APP_SETTLE_S,
                           ROUND_NAME[sess.k - 1u]);
            } else {
                sess.k++;
                session_close("closing taps");
            }
            break;
        }
        uint32_t limit = sess.k <= APP_SESSION_ROUNDS ? APP_ARMED_TIMEOUT_S : APP_END_TIMEOUT_S;
        if (now - sess.t_state_ms >= limit * 1000u) {
            session_close("timeout waiting for taps");
        }
        break;
    }
    case S_SETTLE:
        if (now - sess.t_state_ms >= APP_SETTLE_S * 1000u) {
            round_start();
        }
        break;
    case S_WAIT:
        if (now - sess.t_state_ms >= sess.wait_s * 1000u) {
            session_rec_begin();
        }
        break;
    case S_PRE:
        if (now - sess.t_state_ms >= sess.pre_s * 1000u) {
            round_start();
        }
        break;
    case S_ROUND:
        if (sess.timed) {
            phase_poll(now - sess.t_state_ms);
        }
        if (now - sess.t_state_ms >= round_s() * 1000u) {
            if (sess.timed && !sess.post_s) {
                session_close("time"); /* session_close() also stops the round */
                break;
            }
            round_stop("time");
            if (sess.timed) {
                set_state(S_POST);
                log_printf("POST %lu s: IMU only - Omron reading, then sync walk (~1 min)", (unsigned long)sess.post_s);
            } else {
                sess.k++;
                arm();
            }
        }
        break;
    case S_POST:
        if (now - sess.t_state_ms >= sess.post_s * 1000u) {
            session_close("time");
        }
        break;
    case S_CLOSING:
        if (flashlog_recording()) {
            break; /* wait until the RAM ring is in the NAND */
        }
        if (sess.err != E_NONE) {
            set_state(S_ERROR);
            break;
        }
        log_printf("SESSION closed: all data in the flash");
        if (sess.from_pc) {
            led(0);
            set_state(S_OFF);
        } else {
            enter_low_power();
        }
        break;
    case S_ERROR: {
        uint32_t hold = sess.from_pc ? 10u : APP_ERROR_HOLD_S;
        if (now - sess.t_state_ms >= hold * 1000u) {
            if (sess.from_pc) {
                led(0);
                log_printf("SESSION error state left (bench test)");
                set_state(S_OFF);
            } else {
                enter_low_power();
            }
        }
        break;
    }
    default:
        break;
    }
    led_pattern(HAL_GetTick());
}

void app_session_virtual_tap(void)
{
    if (sess.st != S_ARMED) {
        log_printf("TAP virtual refused: not waiting for taps (state %s)", S_NAME[sess.st]);
        return;
    }
    sess.virtual_tap = 1;
}

/* =================================================================================================================
 * Main-loop hooks, status
 * ================================================================================================================= */

void app_poll(void)
{
    if (sess.st != S_OFF) {
        session_poll();
        return;
    }
    if (!acq.active) {
        return;
    }
    if (HAL_GetTick() - acq.t0_ms >= acq.dur_ms) {
        app_rec_stop("time");
    } else if (!flashlog_recording()) {
        /* the recorder ended on its own (flash full) */
        log_printf("REC recorder ended (flash full?)");
        sensors_off();
        acq.active = 0;
    }
}

void app_status(void)
{
    const char *st = acq.active ? "recording" : acq.stream ? "streaming" : flashlog_recording() ? "flushing" : "idle";
    log_printf("STATUS mode=%s session=%s k=%lu rounds_done=%lu in_state_ms=%lu vdda_mv=%d",
               sess.pc_mode ? "pc" : "battery", S_NAME[sess.st], (unsigned long)sess.k, (unsigned long)sess.rounds_done,
               (unsigned long)(HAL_GetTick() - sess.t_state_ms), vmon_read_mv());
    uint32_t el = acq.active ? HAL_GetTick() - acq.t0_ms : 0;
    log_printf("STATUS %s elapsed_ms=%lu duration_ms=%lu radar=%d ppg=%d imu=%d est_bps=%lu", st, (unsigned long)el,
               (unsigned long)(acq.active ? acq.dur_ms : 0), acq.radar_on, acq.ppg_on, acq.imu_on,
               (unsigned long)acq.est_bps);
    flashlog_info();
}

void app_info(void)
{
    log_cfg();
    log_printf("INFO estimated %lu B/s with these settings (%lu B/s between rounds), flash limit %lu B/s, vdda_mv=%d",
               (unsigned long)estimate_bps_all(), (unsigned long)estimate_bps(0, 0, 1),
               (unsigned long)APP_FLASH_MAX_BPS, vmon_read_mv());
}

void app_shutdown(void)
{
    if (sess.st != S_OFF) {
        session_close("shutdown");
    }
    if (acq.stream) {
        app_stream_stop("shutdown");
    }
    if (acq.active) {
        app_rec_stop("shutdown");
    } else {
        flashlog_rec_stop();
    }
    radar_stop();
    ppg_stop();
    imu_stop();
}

/* PC or battery? A PC enumerates the device within ~1 s of power-up (USB state CONFIGURED); a battery or a charger
   never does. VBUS cannot be used: PA9 (VBUS sense) is not connected on this board. */
void app_boot(void)
{
    vmon_init();
    uint32_t t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < APP_USB_DETECT_MS && g_usbd.dev_state != USBD_STATE_CONFIGURED) {
        /* busy wait: no sleep while USB enumerates */
    }
    int pc = g_usbd.dev_state == USBD_STATE_CONFIGURED;
    if (pc || !APP_FIELD_MODE) {
        sess.pc_mode = 1;
        log_printf("APP %s %s: PC mode (USB enumerated after %lu ms) - no automatic recording, vdda_mv=%d", FW_NAME,
                   FW_VERSION, (unsigned long)(HAL_GetTick() - t0), vmon_read_mv());
        return;
    }
    sess.pc_mode = 0;
    app_session_start(0, 0, 0, 0);
}

/**
 * @brief Everything off, then Stop mode for good.
 *
 * No interrupt is left enabled, so nothing wakes the MCU; the next session starts with a power-up. Stop (not
 * Standby) keeps every GPIO as it is (radar level shifters disabled, chip selects high), RM0433 "Stop mode"; SRAM
 * and registers are kept, clocks stopped.
 */
static void enter_low_power(void)
{
    led(0);
    ppg_stop(); /* PPG AFE reset: LED current 0 */
    log_printf("APP done: sensors off, MCU entering Stop mode - unplug the battery");
    uint32_t t = HAL_GetTick();
    while (HAL_GetTick() - t < 50u) {
        transport_poll();
    }
    vmon_deinit();
    USBD_Stop(&g_usbd);
    SysTick->CTRL = 0;
    __disable_irq();
    for (int i = 0; i < 8; i++) {
        NVIC->ICER[i] = 0xFFFFFFFFu;
        NVIC->ICPR[i] = 0xFFFFFFFFu;
    }
    __enable_irq();
    for (;;) {
        HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);
    }
}

void app_idle(void)
{
    /* Sleep until the next interrupt (SysTick 1 ms, IMU data-ready, USB) while only the IMU is recorded */
    if (sess.st == S_ARMED || sess.st == S_SETTLE || sess.st == S_ERROR || sess.st == S_PRE || sess.st == S_POST ||
        sess.st == S_WAIT) {
        __WFI();
    }
}
