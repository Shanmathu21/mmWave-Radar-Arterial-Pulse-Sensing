/**
 * @file    app.h
 * @brief   Firmware v2 recording controller: PC recordings, the live radar stream and the battery recording.
 *
 * - PC mode: the sensors are off until "start"; a recording runs for the requested time (default
 *   APP_REC_DEFAULT_S) or until "stop", writing every packet to the W25N04KV NAND (flashlog.c).
 * - Live stream: radar only, sent over USB for the placement tool; nothing is written to the flash.
 * - Battery mode: the timed recording (default: 2 min wait, then 30 s sync + 8 min activity + 30 s sync with all
 *   sensors) or tap-started rounds, selected by APP_FIELD_MODE (see app.c and app_config.h).
 */
#pragma once
#include <stdint.h>

#define FW_NAME    "firmware_v2" /**< Firmware name in log lines. */
#define FW_VERSION "2.4.0"       /**< Firmware version in log lines. */

/* Sensor mask for app_rec_start() */
#define REC_RADAR 0x1u /**< Record the radar. */
#define REC_PPG   0x2u /**< Record the PPG. */
#define REC_IMU   0x4u /**< Record the IMU. */

/**
 * @brief Start a PC recording to the flash. Logs "REC ..." / "CFG ..." lines.
 *
 * The PPG runs with ::g_ppg_cfg (app_config.h defaults or CMD_PPG_CFG). The duration counts from when all sensors
 * run.
 *
 * @param seconds Duration; 0 = APP_REC_DEFAULT_S.
 * @param sensors REC_RADAR | REC_PPG | REC_IMU; 0 = the app_config.h APP_*_ENABLE set.
 * @retval 0  Recording.
 * @retval -1 Busy (recording, session or live stream running).
 * @retval -2 No sensor selected or duration above APP_REC_MAX_S.
 * @retval -3 Radar settings invalid.
 * @retval -4 Data rate above the flash limit.
 * @retval -5 Does not fit the flash.
 * @retval -6 Flash recorder did not start.
 * @retval -7 A sensor failed to start (the recording is stopped again).
 */
int app_rec_start(uint32_t seconds, uint32_t sensors);

/**
 * @brief Stop whatever runs: the live stream, the session (closed cleanly) or the PC recording (sensors off, flush).
 * @param reason Text for the log line.
 */
void app_rec_stop(const char *reason);

/** @return 1 while a PC recording, a live stream or a session is in progress. */
int app_recording(void);

/**
 * @brief Start the live radar stream to the PC (CMD_STREAM, placement tool).
 *
 * Radar only, APP_STREAM_CHIRPS chirps per frame over USB, nothing written to the flash. Stops on CMD_STREAM 0,
 * CMD_REC_STOP, or when the PC closes the port.
 *
 * @return 0 if streaming, -1 if busy, -2 if the radar failed to start.
 */
int app_stream_start(void);

/** @brief Stop the live radar stream (no effect if it is not running). @param reason Text for the log line. */
void app_stream_stop(const char *reason);

/** @brief Main-loop task: time limits, battery-session state machine, flash-full handling. */
void app_poll(void);

/** @brief Log "STATUS ..." lines (mode, session state, recording state, flash counters). */
void app_status(void);

/** @brief Log the firmware version, the "CFG ..." lines and the estimated data rate. */
void app_info(void);

/** @brief Switch everything off (before bootloader entry). */
void app_shutdown(void);

/** @brief After USB initialisation: wait for enumeration, then enter PC mode or start the battery recording. */
void app_boot(void);

/**
 * @brief Start the battery recording selected by APP_FIELD_MODE (timed or tap session).
 * @param from_pc 1 = bench test from the PC: ends back in PC mode instead of Stop mode.
 * @param pre_s   Timed bench test: IMU-only time before MAIN (used only when rec_s > 0).
 * @param rec_s   Timed bench test: activity time; > 0 overrides the app_config.h times (and skips WAIT),
 *                0 = use app_config.h.
 * @param post_s  Timed bench test: IMU-only time after MAIN (used only when rec_s > 0).
 * @retval 0  Started (or waiting in WAIT).
 * @retval -1 Busy or bad times.
 * @retval -2 Battery too low.
 * @retval -3 Invalid settings.
 * @retval -4 Flash too full for the session.
 * @retval -5 Flash recorder did not start.
 * @retval -6 IMU failed to start.
 */
int app_session_start(int from_pc, uint32_t pre_s, uint32_t rec_s, uint32_t post_s);

/** @brief Bench test: act as if the tap gesture was made (logged as virtual, not a usable sync mark). */
void app_session_virtual_tap(void);

/** @brief End of the main loop: sleep until the next interrupt while only the IMU is recorded (or nothing). */
void app_idle(void);
