/* ======================================================================================================
 * FIRMWARE v2 - USER SETTINGS
 * Change values here, rebuild, flash (host/flash.py --dfu). Every recording stores these values in its
 * "CFG ..." log lines, so the host decodes each recording with the settings that were actually used.
 * Values are checked: at compile time (_Static_assert below) and again when a sensor starts (datasheet
 * limits); a rejected setting is reported over USB as "... rejected" and that sensor is not started.
 * ====================================================================================================== */
#pragma once

/* ---------------- recording from the PC ---------------- */
#define APP_REC_DEFAULT_S        30u     /* "start" without a time records this long; "stop" ends it earlier */
#define APP_REC_MAX_S            1800u   /* longest accepted recording (flash holds ~30 min at the defaults) */

/* ---------------- battery recording (field mode) ----------------
 * At power-up the board waits APP_USB_DETECT_MS for a PC to set up the USB connection (enumeration).
 *   PC found -> PC mode: nothing is recorded automatically; use host/fw2.py (collect / start / session ...).
 *   no PC    -> APP_FIELD_MODE:
 *   2 = TIMED (default since 2026-11-24): one flash recording per power-up, no taps needed by the firmware:
 *       PRE  APP_TIMED_PRE_S  : IMU only - ~1 min sync walk, then still in the start position
 *       MAIN APP_TIMED_REC_S  : radar + PPG + IMU (the activity: static, walk or run)
 *       POST APP_TIMED_POST_S : IMU only - Omron reading, ~1 min sync walk
 *       then everything off, MCU in Stop mode. The host aligns the Polar H10 afterwards by matching the footsteps of
 *       the sync walks / the activity in the wrist IMU and the H10 accelerometer (host/sync_motion.py), so nothing
 *       touches the device. (Knocks against the H10 in PRE/POST still work too: sync_h10.py.)
 *   1 = TAP SESSION: APP_SESSION_ROUNDS rounds, each started by a triple tap the firmware detects:
 *       ARMED 1 --3 taps--> SETTLE (APP_SETTLE_S) --> ROUND 1 --> ARMED 2 ... ROUND 3 --> ARMED end --3 taps--> off.
 *       The IMU is recorded for the whole session; the taps (knocked against the H10) are the sync marks.
 *   0 = never record on its own (PC mode only).
 * Recordings are appended in the flash; nothing is overwritten. Erasing happens only from "fw2.py collect". */
#define APP_FIELD_MODE           2
#define APP_USB_DETECT_MS        5000u
#define APP_TIMED_PRE_S          120u    /* 2026-12-11 field protocol (static / walk / run, 8 min each): 2 + 8 + 2 min;
                                            PRE and POST hold the sync walks and the end Omron reading (docs/
                                            field_protocol.md). Earlier: 60 + 120 + 20 (walk tests 2026-12-11),
                                            20 + 120 + 20 (2026-12-10), 20 + 60 + 20 (trial 2026-11-24) */
#define APP_TIMED_REC_S          480u
#define APP_TIMED_POST_S         120u
#define APP_SESSION_ROUNDS       3u
#define APP_ROUND_S              {120u, 120u, 120u}            /* radar+PPG+IMU recording time of each round */
#define APP_ROUND_NAMES          {"static", "walk", "dynamic"}  /* labels written into the data (one per round) */
#define APP_SETTLE_S             10u     /* after the taps: time to take position before radar + PPG start */
#define APP_ARMED_TIMEOUT_S      1800u   /* no gesture this long while waiting for a round -> session ends */
#define APP_END_TIMEOUT_S        600u    /* after the last round: wait this long for the closing gesture */
#define APP_ERROR_HOLD_S         600u    /* error / low battery: blink this long, then Stop mode (saves battery) */
#define APP_STATUS_LED_PA        128u    /* status-light current, x 0.125 mA (128 = 16 mA pulses, as in recordings) */

/* ---------------- tap gesture (src/tap.c; host/tapdetect.py is the same algorithm for offline tuning) ----------
 * A tap is a peak of "jerk" = |a(n) - a(n-1)| summed over x, y, z (milli-g between two IMU samples).
 * Gesture = exactly APP_TAP_COUNT taps, APP_TAP_GAP_MIN_MS..APP_TAP_GAP_MAX_MS apart, with no movement above
 * half the threshold for APP_TAP_QUIET_MS before the first tap and APP_TAP_AFTER_MS after the last one
 * (rejects walking / shaking, and a 4th tap cancels the gesture). Movement within APP_TAP_LEAD_MS before a tap
 * is that tap's own rising edge (at 100 Hz the impact often starts one sample before its peak).
 * Bench test 2026-11-24: desk knocks gave 660-1590 mg peaks; people knocked ~1 s apart -> gap max 1.2 s. */
#define APP_TAP_COUNT            3u
#define APP_TAP_JERK_MG          600u
#define APP_TAP_GAP_MIN_MS       120u
#define APP_TAP_GAP_MAX_MS       1200u
#define APP_TAP_QUIET_MS         1500u
#define APP_TAP_AFTER_MS         1200u
#define APP_TAP_LEAD_MS          100u

/* ---------------- supply monitor (src/vmon.c) ----------------
 * There is no battery-voltage pin. The 3V3 rail comes from an NCP161 3.3 V LDO fed by the battery (power.SchDoc
 * U3), so it follows the battery once the LDO is in dropout. The MCU measures that rail (VDDA, via FB8) with its
 * internal reference VREFINT. Rail users with limits: W25N04KV NAND (2.7 V min) and BGT60TR13C VDDLF
 * (5.5 GHz chirp bandwidth needs VDDLF >= 3.3 V, DS v2.4.9 Table 54). A round is not started below
 * APP_VDDA_START_MIN_MV and is ended cleanly below APP_VDDA_STOP_MV; PVD (2.85 V) is the hard backstop.
 * Every APP_VDDA_LOG_MS a "PWR vdda_mv=..." line is recorded so the host can flag affected data. */
#define APP_VDDA_START_MIN_MV    3150u
#define APP_VDDA_STOP_MV         3050u
#define APP_VDDA_LOG_MS          1000u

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
/* 2026-12-11: 200 frames/s x 1 chirp (was 30 frames/s x 8 chirps, the GUI reference). The radar frame rate (= pulse
 * sampling rate) matches Bahmani et al. (BGT60TR13C, "frame rate of the radar to 200 Hz", arXiv 2505.13663 Sec. 3);
 * that paper does not state its chirps per frame. Same chirp (58-63.5 GHz, 256 samples at 2 MHz) and about the same
 * radar samples per second (51 200 vs 61 440), spread evenly instead of in 8 ms bursts. Achieved: 5.000775 ms
 * (199.97 frames/s), 384 FIFO words, about 241 kB/s.
 * 2026-12-11 (later): more chirps per frame, every other radar setting unchanged (host/bgt60_config.py, same
 * generator as bgt60_cfg.c). 4 chirps (frame 5.001512 ms, 1536 FIFO words, all sensors ~0.95 MB/s) FAILED on the
 * board: only 45 % of the radar frames reached the flash (captures/chirp4_2min_01_20261211-182736, dropped 61 MB),
 * because the sustained write rate with PPG + IMU at 200 Hz is ~0.44 MB/s, not the ~2 MB/s behind
 * APP_FLASH_MAX_BPS. Now 3 chirps: chirp period 999.725 us, frame 5.003413 ms (199.86 frames/s), the 3 chirps
 * (with the 1 ms wake-up) take 3.186 ms of each frame, 1152 FIFO words, radar ~691 kB/s (all sensors ~0.72 MB/s),
 * still above ~0.44 MB/s: expect drops until the flash writer is faster - check the 2-min test.
 * 3 chirps on the faster writer (400 kHz I2C, multi-step flashlog, radar IRQ queue) recorded 2 min twice with
 * 0 gaps and 0 dropped (captures/fastw2_3ch_01_20261211-185555, fastw2b_3ch_02_20261211-190040; ~353 pages/s).
 * 2026-12-12: 4 chirps again on the faster writer (frame 5.001512 ms, 4.185 ms chirping, 1536 FIFO words,
 * all sensors ~0.95 MB/s) - check the 2-min test. */
#define APP_RADAR_CHIRP_TIME_S   0.001          /* chirp repetition time: 4 chirps 1 ms apart in each 5 ms frame */
#define APP_RADAR_FRAME_TIME_S   (1.0 / 200.0)  /* frame repetition time (200 frames/s; was 1/30) */
#define APP_RADAR_SAMPLES        256u           /* samples per chirp */
#define APP_RADAR_CHIRPS         4u             /* chirps per frame (was 1, then 4, then 3; 8 in the GUI reference) */
#define APP_RADAR_RX_MASK        0x7u           /* bit0 RX1, bit1 RX2, bit2 RX3 */
#define APP_RADAR_TX_POWER       10u            /* 0..31 */
#define APP_STREAM_CHIRPS        1u             /* live USB stream (CMD_STREAM): chirps sent per frame. All 4 would be
                                                   ~0.93 MB/s, too close to full-speed USB; 1 is ~240 kB/s */
#define APP_RADAR_IF_GAIN_DB     18u
#define APP_RADAR_HP_CUTOFF_HZ   20000u

/* ---------------- PPG: MAX86174A (DS 19-100999 Rev 1) ----------------
 * Frame rate = 32768 / FR_CLK_DIV (DS p.22): 512 -> 64 Hz, 256 -> 128 Hz, 1024 -> 32 Hz (16..32766).
 * LED1 (green) current = LED_PA x 0.125 mA (0..255 -> 0..31.875 mA, 32 mA range, DS p.66). 128 = 16 mA.
 * ADC full scale: ADC_RGE 0/1/2/3 = 4/8/16/32 uA (DS p.64). Integration: TINT 0/1/2/3 = 14.6/29.2/58.6/117.1 us.
 * Wrist settings that worked in test2: LED 16 mA, ADC 8 uA, TINT 117.1 us. */
/* 2026-12-11: 164 -> 199.8 fps nominal (32768 Hz has no exact 200 Hz divider; was 512 = 64 fps). The chip's own
 * oscillator ran 0.4 % fast on 2026-12-10 (64.25 fps measured), so expect about 200.6 fps. */
#define APP_PPG_FR_CLK_DIV       164u
#define APP_PPG_LED_PA           128u
#define APP_PPG_ADC_RGE          1u      /* PD1 (PPG1) */
#define APP_PPG_TINT             3u
/* 2026-12-11 PPG test tooling (docs/ppg_test_plan.md). These defaults give exactly the registers used before, and the
 * host can change every field at run time with CMD_PPG_CFG (host/ppg_sweep.py, fw2.py ppgcfg); a reboot restores
 * the values here. Field positions are from the 19-FYP-2023/max86174-stm32 library (lib/max86174-stm32). Code
 * meanings beyond ADC range / TINT / LED current are in the datasheet tables (MEASx Configuration 1-4). */
#define APP_PPG_ADC_RGE2         APP_PPG_ADC_RGE  /* PD2 (PPG2) ADC range 0..3 (0x22[3:2]) */
#define APP_PPG_LED_RGE          0u      /* LED full-scale range code 0..3 (0x22[5:4]); 0 = 32 mA (0.125 mA/LSB) */
#define APP_PPG_NEXP             0u      /* exposures averaged per sample, code 0..7 (0x21[2:0]); 0 = one */
#define APP_PPG_DAC1             0u      /* PD1 DC offset DAC code 0..7 (0x24[2:0]) */
#define APP_PPG_DAC2             0u      /* PD2 DC offset DAC code 0..7 (0x24[6:4]) */
#define APP_PPG_ALC_DIS          0u      /* 1 = analog ambient light cancellation off (0x13 bit 4) */
#define APP_PPG_FDM              0u      /* ambient method (0x22 bit 6): 0 = central difference, 1 = forward */
#define APP_PPG_LED_SETTLE       1u      /* LED settling code 0..3 (0x23[4:3]); 1 = power-on default */
#define APP_PPG_PD_SETTLE        1u      /* PD settling code 0..7 (0x23[7:5]); 1 = power-on default */
#define APP_PPG_FILT             0x00u   /* PPG filter setup register 0x14, raw (0 = digital filter off) */
#define APP_PPG_SINC3            0u      /* 0x22 bit 7 (needs a decimation filter in 0x14) */
#define APP_PPG_AMB              0u      /* 1 = add MEAS2: direct ambient (LED off) every frame, 4 FIFO samples/frame */
/* I2C2 clock to the MAX86174 (through the TXS0104E shifter): 100 kHz tested; 400 kHz allowed by the chip
 * (DS p.11) but not yet checked on this board - try it on the bench and watch "i2c_errors" before using it.
 * 2026-12-11: 400 kHz for the faster-writer test. PERF at 100 kHz: PPG reads took ~385 ms of CPU per second at 200 fps
 * (blocking I2C), the largest single cost. Check i2c_errors in fyp_capture_info.json after each test. */
#define APP_PPG_I2C_KHZ          400u

/* ---------------- IMU: BMI270 (codes from Bosch bmi2_defs.h, BMI270_SensorAPI 41129fc) ----------------
 * ODR code (acc + gyro): 0x06 25 Hz, 0x07 50, 0x08 100, 0x09 200, 0x0A 400 Hz.
 *   Only 100 Hz has been tested on this board; above 200 Hz the 100 kHz I2C bus is the limit.
 * Accelerometer range: 0 = +-2 g, 1 = +-4 g, 2 = +-8 g, 3 = +-16 g.
 * Gyro range: 0 = +-2000, 1 = +-1000, 2 = +-500, 3 = +-250, 4 = +-125 deg/s.
 * Both run in performance mode with normal filter bandwidth (ACC_CONF/GYR_CONF = 0x80 | 0x20 | ODR). */
#define APP_IMU_ODR              0x09u   /* 2026-12-11: 200 Hz (was 0x08 = 100 Hz); first use of 200 Hz on this board */
#define APP_IMU_ACC_RANGE        1u
#define APP_IMU_GYR_RANGE        2u
/* I2C1 clock to the BMI270 (R7/R8 4.7k pull-ups): 100 kHz tested before 2026-12-11; 400 kHz (fast mode) for the
 * faster-writer test - PERF at 100 kHz: IMU reads took ~350 ms of CPU per second at 200 Hz. Watch i2c_errors. */
#define APP_IMU_I2C_KHZ          400u

/* ---------------- compile-time checks ---------------- */
_Static_assert(APP_REC_DEFAULT_S >= 1u && APP_REC_DEFAULT_S <= APP_REC_MAX_S, "APP_REC_DEFAULT_S out of range");
_Static_assert(APP_USB_DETECT_MS >= 1000u && APP_USB_DETECT_MS <= 20000u, "APP_USB_DETECT_MS must be 1000..20000");
_Static_assert(APP_SESSION_ROUNDS >= 1u && APP_SESSION_ROUNDS <= 9u, "APP_SESSION_ROUNDS must be 1..9");
_Static_assert(APP_SETTLE_S <= 120u, "APP_SETTLE_S must be 0..120");
_Static_assert(!APP_FIELD_MODE || APP_IMU_ENABLE, "battery recordings need the IMU (H10 sync)");
_Static_assert(APP_FIELD_MODE <= 2u, "APP_FIELD_MODE must be 0, 1 or 2");
_Static_assert(APP_TIMED_REC_S >= 1u && APP_TIMED_REC_S <= APP_REC_MAX_S, "APP_TIMED_REC_S out of range");
_Static_assert(APP_TIMED_PRE_S <= 600u && APP_TIMED_POST_S <= 600u, "APP_TIMED_PRE_S / APP_TIMED_POST_S must be 0..600");
_Static_assert(APP_TAP_COUNT >= 2u && APP_TAP_COUNT <= 5u, "APP_TAP_COUNT must be 2..5");
_Static_assert(APP_TAP_GAP_MIN_MS >= 50u && APP_TAP_GAP_MIN_MS < APP_TAP_GAP_MAX_MS, "tap gap limits inconsistent");
_Static_assert(APP_TAP_GAP_MAX_MS <= APP_TAP_QUIET_MS, "APP_TAP_QUIET_MS must be >= APP_TAP_GAP_MAX_MS");
_Static_assert(APP_TAP_LEAD_MS >= 20u && APP_TAP_LEAD_MS <= 300u, "APP_TAP_LEAD_MS must be 20..300");
_Static_assert(APP_TAP_JERK_MG >= 100u && APP_TAP_JERK_MG <= 8000u, "APP_TAP_JERK_MG must be 100..8000");
_Static_assert(APP_VDDA_STOP_MV >= 2900u && APP_VDDA_STOP_MV < APP_VDDA_START_MIN_MV && APP_VDDA_START_MIN_MV <= 3300u,
               "need 2900 <= APP_VDDA_STOP_MV < APP_VDDA_START_MIN_MV <= 3300");
_Static_assert(APP_STATUS_LED_PA <= 255u, "APP_STATUS_LED_PA must be 0..255");
_Static_assert(APP_RADAR_ENABLE || APP_PPG_ENABLE || APP_IMU_ENABLE, "enable at least one sensor");
_Static_assert(APP_RADAR_RX_MASK >= 1u && APP_RADAR_RX_MASK <= 7u, "APP_RADAR_RX_MASK must be 1..7");
_Static_assert(APP_RADAR_TX_POWER <= 31u, "APP_RADAR_TX_POWER must be 0..31");
_Static_assert(APP_RADAR_SAMPLES >= 1u && APP_RADAR_CHIRPS >= 1u, "radar samples/chirps must be >= 1");
_Static_assert(APP_PPG_FR_CLK_DIV >= 16u && APP_PPG_FR_CLK_DIV <= 32766u, "APP_PPG_FR_CLK_DIV must be 16..32766");
_Static_assert(APP_PPG_LED_PA <= 255u, "APP_PPG_LED_PA must be 0..255");
_Static_assert(APP_PPG_ADC_RGE <= 3u && APP_PPG_TINT <= 3u, "APP_PPG_ADC_RGE / APP_PPG_TINT must be 0..3");
_Static_assert(APP_PPG_ADC_RGE2 <= 3u && APP_PPG_LED_RGE <= 3u && APP_PPG_LED_SETTLE <= 3u, "PPG 2-bit field out of range");
_Static_assert(APP_PPG_NEXP <= 7u && APP_PPG_DAC1 <= 7u && APP_PPG_DAC2 <= 7u && APP_PPG_PD_SETTLE <= 7u,
               "PPG 3-bit field out of range");
_Static_assert(APP_PPG_ALC_DIS <= 1u && APP_PPG_FDM <= 1u && APP_PPG_SINC3 <= 1u && APP_PPG_AMB <= 1u, "PPG flag must be 0/1");
_Static_assert((APP_PPG_FILT & 0x40u) == 0u, "APP_PPG_FILT bit 6 is not defined");
_Static_assert(APP_PPG_I2C_KHZ == 100u || APP_PPG_I2C_KHZ == 400u, "APP_PPG_I2C_KHZ must be 100 or 400");
_Static_assert(APP_IMU_I2C_KHZ == 100u || APP_IMU_I2C_KHZ == 400u, "APP_IMU_I2C_KHZ must be 100 or 400");
_Static_assert(APP_IMU_ODR >= 0x06u && APP_IMU_ODR <= 0x0Au, "APP_IMU_ODR must be 0x06 (25 Hz) .. 0x0A (400 Hz)");
_Static_assert(APP_IMU_ACC_RANGE <= 3u, "APP_IMU_ACC_RANGE must be 0..3");
_Static_assert(APP_IMU_GYR_RANGE <= 4u, "APP_IMU_GYR_RANGE must be 0..4");
