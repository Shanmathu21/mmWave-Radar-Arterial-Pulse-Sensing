/* ======================================================================================================
 * FIRMWARE v1 - USER SETTINGS
 * Change values here, rebuild (cmake --build build), flash (python host/flash.py --dfu). Every recording stores these values in its
 * "CFG ..." log lines, so the host decodes each recording with the settings that were actually used.
 * Values are checked: at compile time (_Static_assert below) and again when a sensor starts (datasheet
 * limits); a rejected setting is reported over USB as "... rejected" and that sensor is not started.
 * ====================================================================================================== */
#pragma once

/* ---------------- recording ---------------- */
#define APP_REC_DEFAULT_S        30u     /* "start" without a time records this long; "stop" ends it earlier */
#define APP_REC_MAX_S            1800u   /* longest accepted recording (flash holds ~30 min at the defaults) */

/* ---------------- battery (field) mode ----------------
 * At power-up the board waits APP_USB_DETECT_MS for a PC to set up the USB connection (enumeration).
 *   PC found      -> PC mode: nothing is recorded automatically; use host/fw1.py (collect / start / stop ...).
 *   no PC (battery or charger) -> battery mode: APP_FIELD_SETUP_S wait (green LED blinks every 2 s),
 *                    then APP_FIELD_REC_S recording (LED steady = PPG measuring), then everything off and the MCU
 *                    in Stop mode (LED off = done, unplug the battery). Fast blinking = error (flash full / sensor).
 * Recordings are appended in the flash; nothing is overwritten. Erasing happens only from "fw1.py collect". */
#define APP_FIELD_MODE           1       /* 0 = never record on its own (PC mode only) */
#define APP_USB_DETECT_MS        5000u
#define APP_FIELD_SETUP_S        60u
#define APP_FIELD_REC_S          120u
#define APP_STATUS_LED_PA        128u    /* status-light current, x 0.125 mA (128 = 16 mA pulses, as in recordings) */

#define APP_RADAR_ENABLE         1       /* 1 = record this sensor, 0 = leave it off */
#define APP_PPG_ENABLE           1
#define APP_IMU_ENABLE           1

/* ---------------- radar: BGT60TR13C (same meaning as the Infineon Radar Fusion GUI "fmcw_single_shape") -------
 * Defaults = GUI reference capture (ref/Sm_data). Limits (bgt60_cfg.c, BGT60TR13C DS v2.4.9):
 *   58e9 <= start < end <= 63.5e9 Hz, slope <= 400 MHz/us, sample rate = 80 MHz / ADC_DIV (20..1023),
 *   samples*chirps*n_rx/2 <= 8192 FIFO words per frame, TX power 0..31, IF gain 18, 23, 28 or 30..60 dB in 5 dB steps,
 *   HP cut-off 20000 / 45000 / 70000 / 80000 Hz. */
#define APP_RADAR_START_HZ       58.0e9
#define APP_RADAR_END_HZ         63.5e9
#define APP_RADAR_SAMPLE_RATE_HZ 2.0e6
#define APP_RADAR_CHIRP_TIME_S   0.001          /* chirp repetition time */
#define APP_RADAR_FRAME_TIME_S   (1.0 / 30.0)   /* frame repetition time (30 frames/s) */
#define APP_RADAR_SAMPLES        256u           /* samples per chirp */
#define APP_RADAR_CHIRPS         8u             /* chirps per frame */
#define APP_RADAR_RX_MASK        0x7u           /* bit0 RX1, bit1 RX2, bit2 RX3 */
#define APP_RADAR_TX_POWER       10u            /* 0..31 */
#define APP_RADAR_IF_GAIN_DB     18u
#define APP_RADAR_HP_CUTOFF_HZ   20000u

/* ---------------- PPG: MAX86174A (DS 19-100999 Rev 1) ----------------
 * Frame rate = 32768 / FR_CLK_DIV (DS p.22): 512 -> 64 Hz, 256 -> 128 Hz, 1024 -> 32 Hz (16..32766).
 * LED1 (green) current = LED_PA x 0.125 mA (0..255 -> 0..31.875 mA, 32 mA range, DS p.66). 128 = 16 mA.
 * ADC full scale: ADC_RGE 0/1/2/3 = 4/8/16/32 uA (DS p.64). Integration: TINT 0/1/2/3 = 14.6/29.2/58.6/117.1 us.
 * Wrist settings that worked in test2: LED 16 mA, ADC 8 uA, TINT 117.1 us. */
#define APP_PPG_FR_CLK_DIV       512u
#define APP_PPG_LED_PA           128u
#define APP_PPG_ADC_RGE          1u
#define APP_PPG_TINT             3u

/* ---------------- IMU: BMI270 (codes from Bosch bmi2_defs.h, BMI270_SensorAPI 41129fc) ----------------
 * ODR code (acc + gyro): 0x06 25 Hz, 0x07 50, 0x08 100, 0x09 200, 0x0A 400 Hz.
 *   Only 100 Hz has been tested on this board; above 200 Hz the 100 kHz I2C bus is the limit.
 * Accelerometer range: 0 = +-2 g, 1 = +-4 g, 2 = +-8 g, 3 = +-16 g.
 * Gyro range: 0 = +-2000, 1 = +-1000, 2 = +-500, 3 = +-250, 4 = +-125 deg/s.
 * Both run in performance mode with normal filter bandwidth (ACC_CONF/GYR_CONF = 0x80 | 0x20 | ODR). */
#define APP_IMU_ODR              0x08u
#define APP_IMU_ACC_RANGE        1u
#define APP_IMU_GYR_RANGE        2u

/* ---------------- compile-time checks ---------------- */
_Static_assert(APP_REC_DEFAULT_S >= 1u && APP_REC_DEFAULT_S <= APP_REC_MAX_S, "APP_REC_DEFAULT_S out of range");
_Static_assert(APP_FIELD_REC_S >= 1u && APP_FIELD_REC_S <= APP_REC_MAX_S, "APP_FIELD_REC_S out of range");
_Static_assert(APP_USB_DETECT_MS >= 1000u && APP_USB_DETECT_MS <= 20000u, "APP_USB_DETECT_MS must be 1000..20000");
_Static_assert(APP_STATUS_LED_PA <= 255u, "APP_STATUS_LED_PA must be 0..255");
_Static_assert(APP_RADAR_ENABLE || APP_PPG_ENABLE || APP_IMU_ENABLE, "enable at least one sensor");
_Static_assert(APP_RADAR_RX_MASK >= 1u && APP_RADAR_RX_MASK <= 7u, "APP_RADAR_RX_MASK must be 1..7");
_Static_assert(APP_RADAR_TX_POWER <= 31u, "APP_RADAR_TX_POWER must be 0..31");
_Static_assert(APP_RADAR_SAMPLES >= 1u && APP_RADAR_CHIRPS >= 1u, "radar samples/chirps must be >= 1");
_Static_assert(APP_PPG_FR_CLK_DIV >= 16u && APP_PPG_FR_CLK_DIV <= 32766u, "APP_PPG_FR_CLK_DIV must be 16..32766");
_Static_assert(APP_PPG_LED_PA <= 255u, "APP_PPG_LED_PA must be 0..255");
_Static_assert(APP_PPG_ADC_RGE <= 3u && APP_PPG_TINT <= 3u, "APP_PPG_ADC_RGE / APP_PPG_TINT must be 0..3");
_Static_assert(APP_IMU_ODR >= 0x06u && APP_IMU_ODR <= 0x0Au, "APP_IMU_ODR must be 0x06 (25 Hz) .. 0x0A (400 Hz)");
_Static_assert(APP_IMU_ACC_RANGE <= 3u, "APP_IMU_ACC_RANGE must be 0..3");
_Static_assert(APP_IMU_GYR_RANGE <= 4u, "APP_IMU_GYR_RANGE must be 0..4");
