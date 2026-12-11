# Firmware v2: battery recording with Polar H10 sync

Records **raw radar (BGT60TR13C) + PPG (MAX86174A) + IMU (BMI270)** to the board's **W25N04KV flash** on one shared
microsecond clock, like v1. New in v2:

- **Timed battery recording (default, `APP_FIELD_MODE 2`):** each power-up gives **1 min IMU only → 8 min radar +
  PPG + IMU → 1 min IMU only → off** (10 min on the battery). The H10 sync knocks are made in the two IMU-only
  minutes, so they never fall inside the radar recording, and the host finds them afterwards.
- **Tap session (optional, `APP_FIELD_MODE 1`):** 3 tap-started rounds per power-up (see the end of this file).
- **Supply monitor:** the 3V3 rail is measured every second (VREFINT) and logged. Recording does not start on a
  low battery, and it is ended cleanly before the flash or radar fall out of spec.
- **Host:** `fw2.py collect` builds the recording folder (same layout as before, so the pulse pipeline runs
  unchanged) plus `session.json` (phases, sync knocks, supply log, errors); `sync_h10.py` aligns the H10.

Firmware v1 (`../firmware_v1`) is unchanged and stays the reference.

## Field procedure: timed recording (one subject = one power-up)

Before you start: battery charged, flash has room (`fw2.py status` shows free MB; one recording ≈ 140 MB, so
~3 fit in an empty flash), Polar H10 logging (below), Omron ready on the **other** wrist.

| Time | What you do | Board (green LED) |
|---|---|---|
| 0:00 | Polar Sensor Logger already recording. Fit the band, plug in the battery. | off for 5 s (checks for a PC), then **1 short blink every 2 s** |
| 0:05–0:50 | Omron reading (rest, wrist at heart level), note the phone time. Then the **start sync knock**, early in the minute (before the LED starts flickering): hold still ~2 s, **knock the wristband 2–4 times against the H10 on the chest** (firm, about one per second), hold still ~2 s. Sit in position. | 1 blink / 2 s |
| 0:50–1:00 | Keep still: the radar is about to start | **fast flicker** (last 10 s) |
| 1:00–9:00 | **8 min recording** (radar + PPG + IMU): the activity of this recording | **steady** |
| 9:00–10:00 | Recording done. **End sync knock** (as at the start), then Omron reading | **2 short blinks every 2 s** |
| 10:00 | Board saves and switches off | **off** → unplug the battery, stop the H10 logging |

The exact number of knocks does not matter in this mode (any cluster of 2 or more counts; bench test 2026-11-24: 3 and 6 knocks both found). A knock that is missed only removes one H10 sync mark; it never affects the recording itself. With
only one mark, the H10 is aligned by offset alone without drift correction (fine for HR; for beat-to-beat
comparisons, try to have both).

### LED meanings (timed mode)

| Green LED | Meaning |
|---|---|
| off, first 5 s after power-up | checking for a PC (normal) |
| 1 short blink every 2 s | first minute: IMU only, make the start knock |
| fast flicker (5 Hz) | last 10 s before the 8-min recording starts: keep still |
| steady | 8-min recording (radar + PPG + IMU) |
| 2 short blinks every 2 s | last minute: IMU only, make the end knock |
| off after ~10 min | recording finished and saved; MCU asleep: **unplug the battery** |
| very fast flicker (10 Hz), continuing | **fault** (sensor did not start, flash full or flash error) |
| slow blink, 1 s on / 1 s off | **low battery** |

### When something goes wrong (timed mode)

Everything recorded up to the problem is kept (at most the last ~0.5 s is lost on a power cut). Every power-up is a
new recording; recordings are appended, nothing is overwritten.

| Situation | What you see | What to do |
|---|---|---|
| Low battery | Slow blink 1 s on / 1 s off | Recording already ended and saved. Unplug, charge or swap the battery, then start a new recording. After 10 min of blinking the board turns off by itself. |
| Fault | 10 Hz flicker | Saved up to that point. Unplug, wait 5 s, plug in again. If it happens again: USB-C to the PC, run `python host/fw2.py status` and `collect`, and send the output. Right after power-up it usually means the **flash is full** → `collect`. |
| Battery unplugged / power cut | LED off | Plug in again → a new 10-min recording. `collect` marks the first one "no SESSION end"; its data up to the cut is usable. |
| Knock forgotten or not found | (after `collect`: note "no triple knock found in the PRE/POST minute") | Nothing to redo; that recording has one H10 sync mark less. |
| Bumped / knocked during the 8 min | (after `collect`: note with the time) | Check the radar data around that time. |
| H10 lost connection | (phone app) | The board keeps recording. The H10 sync needs the knocks recorded by the H10 too. |

## Optional: tap session mode (`APP_FIELD_MODE 1`)

Set `#define APP_FIELD_MODE 1` in `src/app_config.h`, rebuild and flash. One power-up then gives 3 tap-started rounds:

Before you start: battery charged, flash has room (one session ≈ 110 MB), Polar H10
logging (below), Omron ready on the **other** wrist.

| Step | What you do | Board (green LED) |
|---|---|---|
| 1 | Fit the wristband, plug in the battery. **Keep the wrist still for 5 s.** | off for 5 s (checks for a PC), then **1 short blink every 3 s** = waiting for round 1 |
| 2 | Omron reading (rest, wrist at heart level). Note the phone time. | 1 blink / 3 s |
| 3 | Hold still 1.5 s, then **knock the wristband 3 times against the H10 on the chest** (firm, about one knock per second, at most 1.2 s apart), then **hold still until the LED flickers** (~1.5 s; a 4th knock cancels) | **fast flicker for 10 s** = accepted, take position |
| 4 | Round 1 (static): stay seated/still | **steady** for 2 min (PPG measuring) |
| 5 | Rest / Omron reading / walk to the start point | **2 short blinks every 3 s** = waiting for round 2 |
| 6 | Triple knock as in step 3, then walk when the LED goes steady | flicker 10 s → steady 2 min |
| 7 | Rest, Omron reading right after; then triple knock for round 3 (dynamic) | 3 blinks → flicker → steady 2 min |
| 8 | Omron reading right after round 3. Then **triple knock to close** (4th sync mark) | **4 short blinks** → LED off = done |
| 9 | Unplug the battery. Stop the H10 logging. | |

The time spent recording is about 7 min (3 × (10 s + 2 min)). With 2–3 min rests and the Omron readings, plan
**about 20 min per subject**, plus fitting the devices.

Write down the round order and anything unusual on the session sheet, for example "round 2 redone in the next session".

### LED meanings (tap session)

| Green LED | Meaning |
|---|---|
| off, first 5 s after power-up | checking for a PC (normal) |
| *k* short blinks every 3 s (*k* = 1, 2, 3) | waiting for the triple tap that starts round *k* |
| 4 short blinks every 3 s | all rounds done: waiting for the closing triple tap |
| fast flicker (5 Hz) for 10 s | taps accepted: take position, the round starts after the flicker |
| steady | round recording (radar + PPG + IMU) |
| off after the closing taps | session finished and saved; MCU asleep: **unplug the battery** |
| very fast flicker (10 Hz), continuing | **fault** (sensor did not start, flash full or flash error) |
| slow blink, 1 s on / 1 s off | **low battery** |

### When something goes wrong (tap session)

The data recorded up to the problem is always kept (at most the last ~0.5 s is lost on a power cut). A new
power-up always starts a **new session from round 1**; recordings are appended, nothing is overwritten.

| Situation | What you see | What to do |
|---|---|---|
| Taps not accepted | LED keeps showing *k* blinks | Hold still ≥ 1.5 s, knock **exactly 3** times, firmly, about one per second (at most 1.2 s apart), then hold still until the LED flickers. 2 or 4 knocks, or moving just before, is rejected on purpose. Repeat. (The reason is saved in `session.json` → `tap_bursts`.) |
| Round started by accident | Flicker/steady without you tapping | Let it run (2 min); note it on the sheet. Redo the activity in a new session afterwards if needed. |
| Low battery | Slow blink 1 s on / 1 s off | Session already closed and saved. Unplug, charge or swap the battery, power up again (new session) and redo the missing rounds. After 10 min of blinking the board turns off by itself. |
| Fault | 10 Hz flicker | Session closed and saved. Unplug, wait 5 s, plug in again (new session). If it happens again: connect USB-C, run `python host/fw2.py status` and `collect`, and send the output. Right after power-up it usually means the **flash is full** → `collect`. |
| Battery unplugged / power cut mid-session | LED off | Plug in again → new session from round 1. `collect` reports the first session as "no SESSION end"; its rounds up to the cut are usable. |
| Forgot the closing taps | LED turns off by itself 10 min after round 3 | Nothing to do; the session has 3 sync marks instead of 4 (enough for the H10 fit). |
| No taps for 30 min while waiting | LED off | Session ended by itself (battery saver). Power up again for a new session. |
| H10 lost connection during a round | (phone app) | The board keeps recording. The H10 sync needs ≥ 2 sync marks that the H10 also recorded. |

## Polar H10 and Omron (reference devices)

**H10:** use the **Polar Sensor Logger** app (Android). Enable **ECG** and **ACC** (accelerometer, 200 Hz). Start
logging **before** plugging in the board's battery, stop after the board has switched off, and export the
files.

Or log the H10 on the **PC** over Bluetooth (no phone needed; `pip install bleak`; phone Bluetooth off so the
phone app does not take the H10):

```
python host/h10_logger.py                 # finds "Polar H10", logs HR/RR + ECG 130 Hz + ACC 200 Hz until Ctrl+C
python host/h10_logger.py -t 900          # stop by itself after 15 min
```

It writes `captures/h10_<time>/H10_<time>_{ECG,ACC,HR}.txt` in the Polar Sensor Logger columns ("Phone timestamp"
is then the PC clock: note the PC time for the Omron readings). On Windows the H10 streams ECG/ACC only on a
freshly paired link, so the script removes the old pairing and pairs again on every run (Just Works, no prompt).
Tested 2026-12-10 (H10 1D605F39, Windows 11, bleak 3.1): ECG 130.2 Hz and ACC 201 Hz without gaps, R-R from the
ECG matches the strap's RR.

**Without sync knocks (board on USB):** `python host/pc_sync_record.py [--seconds 120]` records the board and the H10
together and aligns both through the PC clock (board: STATUS round trips, ~1 ms; H10: fastest Bluetooth delivery).
Output `captures/pcsync_<time>/` = the usual recording + `PolarH10/ecg.npy, ecg_timestamps_us.npy, acc...` on the
board clock + `sync_pc.json`. Not observable: the H10's fastest Bluetooth delivery latency (H10 placed that much
late, order 10 ms) - fine for HR/HRV, calibrate against a knock session before PTT/BP work. First run 2026-12-10
(120 s): radar/PPG/IMU 0 gaps; HR 88.7 (H10 ECG) / 87.0 (PPG) / 86.9 bpm (radar); PPG upstroke 171-187 ms after
the R-peak. That run's H10 alignment used only the seconds before/after the recording (a bug, since fixed, held
the H10 packets back during it).

**One 200 Hz table (since 2026-12-11):** the sensors now run at about 200 samples/s each - radar 200 frames/s
(1 chirp x 256 samples per frame, 5.000775 ms), PPG FR_CLK_DIV 164 (199.8 fps nominal), IMU 200 Hz, H10 ACC 200 Hz;
the H10 ECG is fixed at 130 Hz. Each chip keeps its own clock, so the streams are put on one timeline afterwards:
`python host/align_streams.py captures/<folder>` (run by `pc_sync_record.py` itself) writes `aligned/aligned.npz`
+ `aligned.csv`, one row per radar frame with PPG, IMU, H10 ECG and H10 ACC interpolated at that frame's time
(linear; cubic for the 130 Hz ECG; NaN in gaps). Beat timing should still come from the native files.
Firmware with the previous rates (30 frames/s x 8 chirps, PPG 64, IMU 100 Hz): `fw_backup_2.1.1_build20261210_walk120/`.
First 200 Hz run 2026-12-11 (`pcsync_20261211-103930`, 120 s, worn, on USB): radar 23996 frames (199.96 Hz), PPG 24072
(200.6 Hz, all valid), IMU 24153 (201.3 Hz), 0 gaps; HR 80.1 (H10 ECG) / 81.1, 80.2 (PPG) / 80.1 bpm (radar);
PPG upstroke 170-179 ms after the R-peak. On a desk (no skin) every PPG sample is tag 14 (light overflow) - expected.
IMU margin is thin: 0.55 % of reads end 5-6.6 ms after their sample (no lost or repeated samples so far); a faster
I2C bus or the BMI270 FIFO would remove that risk.

**Battery, without knocks or USB:** keep the H10 logging (PC `h10_logger.py` or phone) for the whole session, walk
for at least about a minute during it, then
`python host/sync_motion.py captures/<session folder> --acc <..._ACC.txt> --ecg <..._ECG.txt> [--hr <..._HR.txt>]`.
It matches the footsteps that the wrist IMU and the chest ACC both feel (|a| band-passed 0.8-6 Hz, normalised
cross-correlation), writes `PolarH10/` on the board clock + `sync_motion.json` (peak, next-best peak, lag of each 20 s
piece) and runs `align_streams.py`. First use 2026-12-10 (battery walk, flash recording #15, read 2026-12-11 as
`rec_15_session_20261211-095902`): peak r 0.62 vs 0.36 one step away; the 20 s walking pieces agree within +-16 ms
(8 ms std). Sitting still gives no usable peak. Accuracy tens of ms: HR/HRV yes, PTT/BP no.

With knocks (battery or USB), the H10 files from either logger go to:

```
python host/sync_h10.py captures/<session folder> --acc <..._ACC.txt> --ecg <..._ECG.txt>
```

This finds the sync knocks (timed mode: start + end; tap session: 4) in the H10 accelerometer, aligns them to the board's taps, fits offset + clock drift
(prints residuals in ms), and writes the ECG on the board clock into `h10/` and `roundN_*/PolarH10/`. The
column names follow the Polar Sensor Logger export; the script has only been tested on synthetic files so far,
so send one real export once the H10 is set up.

Don't align with ECG-to-pulse cross-correlation: the pulse arrives at the wrist one pulse-transit-time after the
R-peak, so that would bias the offset by exactly the quantity of interest.

**Omron (BP4350, other wrist):** readings only at rest, wrist at heart level: in the first minute and in the
last minute (timed mode; also during the 8 min if the activity is static, since the cuff is on the other wrist). Write down the reading and the **phone time** (same phone as the
H10 logger), so each reading can be placed on the H10 time axis and from there on the board's.

## After the session: PC

USB-C to the PC (battery may stay connected; the Q1/D1 power path keeps it isolated).

| Command | What it does |
|---|---|
| `python host/fw2.py collect` | read everything, verify (pages, CRC, ECC), build the folders, then **ask** before erasing |
| `python host/fw2.py dump` | same without erasing |
| `python host/fw2.py status` | mode, session state, free flash, supply voltage |
| `python host/fw2.py info` | firmware version and compiled-in settings |
| `python host/fw2.py session --pre 10 --rec 60 --post 10` | **bench test** of the timed recording over USB with a live log (short times; without the options it uses `app_config.h`, i.e. 1 + 8 + 1 min). Tap session mode: knock the board on the desk, or type `t` + Enter |
| `python host/fw2.py tap` | one virtual tap for a session waiting for taps (logged as virtual, not a sync mark) |
| `python host/fw2.py start [--seconds 60]` / `stop` | PC recording, as in v1 |
| `python host/tapdetect.py captures/<session>` | replay the tap detector on a recorded session (try other thresholds with `--jerk-mg` etc.) |

A timed recording becomes `rec_NN_session_<date-time>/` with `session.json`, `session_imu/` and `round1_main/`
(the 8-min radar + PPG + IMU, pipeline layout). A tap session becomes:

```
captures/rec_NN_session_<date-time>/
  session.json        rounds, sync marks (tap times), tap decisions, supply log, errors - MCU clock (µs)
  session_imu/        IMU for the whole session + every firmware log line
  round1_static/      RadarIfxAvian_00/radar.npy (frames, 3, 8, 256) uint16 + config.json, Max86174_00/, Bmi270_00/,
  round2_walk/        *_timestamps_us.npy  -> point pulse_rss_extraction.py at a round folder as before
  round3_dynamic/
  h10/                (after sync_h10.py) H10 ACC + ECG on the board clock
```

For HRV, use `radar_timestamps_us.npy` (real frame times) instead of a nominal `fs` from config.json.

**Flash and time budget:** recording runs at ≈ 290 kB/s: an 8-min timed recording is ≈ 140 MB, so about **3
recordings** fit before a `collect` (tap session: ≈ 110 MB, about 4). The board refuses to start a session that would not fit (fault blink right after power-up).
USB reads back at ~1.07 MB/s (measured 2026-11-24), so `collect` takes **~2.2 min per 10-min recording**.

## Supply monitor

The board has no battery-voltage pin. The 3V3 rail comes from a linear 3.3 V regulator fed by the battery, so it
drops when the battery runs low. That rail feeds the NAND (2.7 V min) and the radar's VDDLF, which needs ≥ 3.3 V
for the full 5.5 GHz chirp (BGT60TR13C datasheet, Table 54). The MCU measures it every second:

- `PWR vdda_mv=... pvd_low=...` is recorded every second; `collect` notes rounds where the rail fell below 3.2 V.
- No new session or round below `APP_VDDA_START_MIN_MV` (3150 mV); a running round ends below `APP_VDDA_STOP_MV`
  (3050 mV) or when the PVD trips (2.85 V).

## Settings

All settings are in [`src/app_config.h`](src/app_config.h), with the allowed range next to each:
`APP_ROUND_S`, `APP_ROUND_NAMES`, `APP_SETTLE_S`, the timeouts, the tap thresholds (`APP_TAP_*`), the supply
limits (`APP_VDDA_*`), and the radar/PPG/IMU settings as in v1. Out-of-range values stop the build.

## Build and flash

```
cmake -S . -B build -G Ninja -DCMAKE_TOOLCHAIN_FILE=<abs path>/cmake/arm-none-eabi.cmake \
      -DFYP_THIRD_PARTY=<path>/third_party [-DTOOLCHAIN_DIR=<folder with arm-none-eabi-gcc>]
cmake --build build
python host/flash.py --dfu          # build/fw_v2.bin, no button needed while v1/v2 runs
```

Without STM32CubeProgrammer (`flash.py` needs its API DLL), use dfu-util 0.11 (official Windows release), in
PowerShell from `firmware/firmware_v2`, as one line so the board is still in DFU mode when dfu-util starts:

```
python host\enter_dfu.py; & <dfu-util folder>\dfu-util.exe -d 0483:df11 -a 0 -s 0x08000000:leave -D build\fw_v2.bin
```

Then check `python host/fw2.py info` (build time, CFG lines). Used 2026-12-11 (build Dec 11 10:11:44).

Third-party libraries and commits are the same as v1 (`cmsis-core` 01d1814, `cmsis-device-h7` 277b283,
`stm32h7xx-hal-driver` 65e5c7e, `stm32-mw-usb-device` 6ca0212, `bmi270-api` 41129fc). v2 also compiles the HAL ADC
driver (in the same HAL clone).

## Test status

| What | Status |
|---|---|
| Firmware builds (GCC 13.3.1, the pinned libraries), no new warnings | done |
| Host: session split, pipeline-compatible round folders, 32-bit clock wrap, low-battery notes | passed on a synthetic session stream |
| Host: tap replay (accepts 3-tap gestures, rejects 4 taps, ignores walking-like motion) | passed on synthetic IMU data |
| Host: H10 sync (finds the marks, ignores a decoy burst, < 1 ms mapping error) | passed on synthetic H10 files |
| Board bench session, 2.0.0 (2026-11-24, USB power) | 3/3 rounds × 120 s, 0 gaps in radar / PPG / IMU, 0 dropped bytes, radar registers match, VDDA 3294–3301 mV, closing gesture ended the session. Desk knocks: 660–2545 mg peaks. Two tap-rule problems found and fixed in 2.0.1 (rising edge counted as movement; 0.7 s gap limit too short for ~1 s knocks); replaying that session with the 2.0.1 rules accepts 3 of the 3-knock groups and rejects the 4- and 5-knock groups |
| **Still to do on the board** | flash 2.0.1 and repeat the bench session, VDDA vs a multimeter, knocks against the H10 on the chest, a walking round on the wrist, battery run |
