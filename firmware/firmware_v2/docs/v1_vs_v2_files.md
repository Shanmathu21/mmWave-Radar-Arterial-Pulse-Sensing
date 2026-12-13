# Firmware v1 vs v2: file-by-file differences

Compared:
- **v1**: `firmware/firmware_v1`. This is the same as the main repo's `main` branch, except for one header comment in `src/app_config.h` (the flash instructions).
- **v2**: `firmware/firmware_v2` at commit 86f3c24 (version 2.1.1). This is the same as the main repo's `firmware-v2` branch.
- Not included: the prebuilt `fw_backup_*` binaries, and the 2.2.0 PPG work that is not committed yet.

Line counts come from `git diff --numstat`.

## Summary

| | Files |
|---|---|
| Identical in v1 and v2 | 32 |
| Changed | 18 |
| Renamed and changed (`fw1.py` → `fw2.py`) | 1 |
| New in v2 | 12 |
| **Total** | v1: 51, v2: 63 |

## PPG

- **Unchanged:** the PPG measurement code (the register setup in `ppg_start` and the FIFO read in `ppg_poll`) is the same in v1 and v2. The PPG settings (LED, ADC range, integration time) are also the same.
- **What v2 changes in `ppg.c`:**
  - The new status-light functions, `ppg_light_init` and `ppg_light`.
  - On 2026-12-11, the frame rate went from 64 to 200 frames/s, set in `app_config.h`.
- **Known v2-only fault:** in 5 recordings, the PPG failed to start in the second session after power-up. The log shows `PPG started rc=-1 readback-mismatch=17`, and the I2C bus was stuck busy. Workaround: power-cycle the board between sessions.

## Changed files

| File | Lines +/− | What changed in v2 |
|---|---|---|
| `.gitignore` | +1 −0 | Also ignores `third_party/`. |
| `CMakeLists.txt` | +15 −11 | Target renamed `fw_v1` → `fw_v2` (`.elf/.bin/.hex/.map`). Adds `src/tap.c`, `src/vmon.c` and the HAL ADC drivers (`stm32h7xx_hal_adc.c`, `_adc_ex.c`). |
| `README.md` | +245 −89 | Rewritten for v2. Covers: timed battery recording procedure, LED meanings, what to do on errors, optional tap-session mode, Polar H10 / Omron reference devices, PC steps after a session, supply monitor, test status. |
| `cmake/arm-none-eabi.cmake` | +2 −1 | `TOOLCHAIN_DIR` is now a cache variable, so it can be overridden with `-DTOOLCHAIN_DIR=...`. |
| `host/capture_lib.py` | +4 −3 | `build()` takes an optional exact output folder (`cap_dir`). Used by `session_lib.py` (one folder per round) and `pc_sync_record.py`. |
| `host/flash.py` | +2 −2 | Default image `fw_v1.bin` → `fw_v2.bin`. |
| `host/fyp_proto.py` | +2 −1 | Command `0x4A` `CMD_FIELD_TEST` → `CMD_SESSION`. New command `0x4B` `CMD_TAP`. |
| `src/app.c` | +380 −91 | **The main change.** v1's battery mode (setup wait → one recording → Stop mode) is replaced by a session state machine with two modes:<br>• **Timed** (default, `APP_FIELD_MODE 2`): PRE (IMU only) → MAIN (radar + PPG + IMU) → POST (IMU only) → Stop mode.<br>• **Tap session** (`APP_FIELD_MODE 1`): 3 rounds, each started by a triple tap, with the IMU recorded throughout.<br>Also new:<br>• status-light patterns for each state;<br>• error and low-battery states;<br>• a `PWR vdda_mv=` log line every 1 s;<br>• a flash-space check before a session;<br>• `STATUS` / `INFO` show the session state and supply voltage.<br>PC-mode `start` / `stop` work as in v1, but `start` is refused while a session runs. |
| `src/app.h` | +14 −9 | `firmware_v1 1.0.0` → `firmware_v2 2.1.1`. `app_field_test()` is replaced by `app_session_start(from_pc, pre_s, rec_s, post_s)` and `app_session_virtual_tap()`. |
| `src/app_config.h` | +81 −18 | **Battery:** `APP_FIELD_SETUP_S 60` / `APP_FIELD_REC_S 120` are replaced by `APP_FIELD_MODE 2` with `APP_TIMED_PRE_S 60` / `REC_S 120` / `POST_S 20`.<br>**New settings:** tap session (rounds, round times and names, settle time, timeouts); tap-detector thresholds; supply limits (start ≥ 3150 mV, stop < 3050 mV).<br>**Sensor rates (2026-12-11):**<br>• radar 30 frames/s × 8 chirps → 200 × 1 (same chirp);<br>• PPG `FR_CLK_DIV` 512 (64 fps) → 164 (199.8 fps);<br>• IMU ODR `0x08` (100 Hz) → `0x09` (200 Hz).<br>PPG LED, ADC range and integration time are unchanged.<br>New compile-time checks for all of the above. |
| `src/cmd.c` | +10 −5 | Command `0x4A` now starts a session (optional pre/rec/post seconds). New `0x4B` sends a virtual tap. |
| `src/cmd.h` | +3 −2 | Command list: `CMD_FIELD_TEST` → `CMD_SESSION`, new `CMD_TAP`. |
| `src/imu.c` | +9 −0 | Optional per-sample callback (`imu_set_sink`) that feeds the tap detector, plus `imu_running_now()`. IMU packets are unchanged. |
| `src/imu.h` | +5 −0 | Declarations for the above. |
| `src/main.c` | +5 −5 | Comments. Heartbeat stage 101 → 102. The hello line lists the `session` and `tap` commands. |
| `src/ppg.c` | +31 −0 | Measurement code unchanged. Adds `ppg_light_init()` / `ppg_light()`: the chip is configured once, then the status light is switched by toggling SHDN (1–2 register writes). v1's `ppg_led()` re-ran the whole start sequence each time. `ppg_start` / `ppg_stop` clear the light-ready flag. |
| `src/ppg.h` | +2 −0 | Declarations for the above. |
| `src/stm32h7xx_hal_conf.h` | +1 −1 | HAL ADC module enabled (for `vmon.c`). |

## Renamed

| v1 file | v2 file | Lines +/− | What changed |
|---|---|---|---|
| `host/fw1.py` | `host/fw2.py` | +164 −117 | Same `start`, `stop`, `status`, `info`, `dump` and `collect` commands. `fieldtest` is replaced by `session` (bench test of the battery recording, shown live). New `tap` command (virtual tap). Splits session recordings into rounds. |

## New in v2

| File | Lines | Purpose |
|---|---|---|
| `src/tap.c` | 97 | Tap-gesture detector running on the accelerometer stream. |
| `src/tap.h` | 22 | Tap detector interface. |
| `src/vmon.c` | 96 | Supply monitor: measures the 3V3 rail with VREFINT on ADC3; the PVD comparator at 2.85 V is the hard backstop. |
| `src/vmon.h` | 8 | Supply monitor interface. |
| `host/session_lib.py` | 163 | Splits a battery recording into one folder per round plus `session.json`, and finds the sync knocks offline. |
| `host/tapdetect.py` | 149 | Host copy of the tap detector (same algorithm as `src/tap.c`), for offline tuning. |
| `host/h10_logger.py` | 322 | Logs Polar H10 heart rate, ECG and accelerometer from the PC over Bluetooth LE. |
| `host/pc_sync_record.py` | 769 | Records the board (USB) and the H10 (Bluetooth) together and aligns them through the PC clock (no knocks). |
| `host/sync_h10.py` | 203 | Aligns H10 ECG and accelerometer data to the board clock using the tap sync marks. |
| `host/sync_motion.py` | 186 | Aligns a battery session with an H10 log by matching footsteps (no knocks, no USB). |
| `host/align_streams.py` | 162 | Puts every stream of one capture on the radar-frame timeline (one row per radar frame). |
| `host/enter_dfu.py` | 27 | Asks the running firmware to enter the USB DFU bootloader, for flashing with `dfu-util`. |

## Identical in v1 and v2 (32 files)

| Folder | Files |
|---|---|
| (top) | `STM32H743VITx_FLASH.ld` |
| `src/` radar | `bgt60.c`, `bgt60.h`, `bgt60_cfg.c`, `bgt60_cfg.h`, `radar.c`, `radar.h` |
| `src/` IMU config | `bmi270_config.c` |
| `src/` flash storage | `w25n.c`, `w25n.h`, `flashlog.c`, `flashlog.h` |
| `src/` core | `board.h`, `clock.c`, `clock.h`, `timebase.c`, `timebase.h`, `fault.h`, `log.c`, `log.h`, `protocol.h`, `transport.c`, `transport.h`, `stm32h7xx_it.c` |
| `usb/` | `usbd_cdc_if.c`, `usbd_cdc_if.h`, `usbd_conf.c`, `usbd_conf.h`, `usbd_desc.c`, `usbd_desc.h` |
| `host/` | `bgt60_config.py`, `stlink.py` |
