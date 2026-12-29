# Firmware v2: battery recording with Polar H10 sync

Records **raw radar (BGT60TR13C) + PPG (MAX86174A) + IMU (BMI270)** to the board's **W25N04KV flash** on one shared
microsecond clock, like v1. New in v2:

- **Timed battery recording (default, `APP_FIELD_MODE 2`):** each power-up gives **2 min IMU only → 8 min radar +
  PPG + IMU → 2 min IMU only → off** (12 min on the battery). The Polar H10 is aligned afterwards by matching
  footsteps (`sync_motion.py`): a ~1 min sync walk in each IMU-only phase, plus the steps of a walk / run itself.
  Nothing touches the device.
- **Tap session (optional, `APP_FIELD_MODE 1`):** 3 tap-started rounds per power-up (see the end of this file).
- **Supply monitor:** the 3V3 rail is measured every second (VREFINT) and logged. Recording does not start on a
  low battery, and it is ended cleanly before the flash or radar fall out of spec.
- **Host:** `fw2.py collect` builds the recording folder (same layout as before, so the pulse pipeline runs
  unchanged) plus `session.json` (phases, supply log, errors); `sync_motion.py` aligns the H10 from the footsteps
  (`sync_h10.py` if knocks were made instead).

Firmware v1 (`../firmware_v1`) is unchanged and stays the reference.

## Source code and documentation

| Document | Contents |
|---|---|
| [docs/firmware_architecture.md](docs/firmware_architecture.md) | Modules, data path, main loop, interrupts, memory, operating modes |
| [docs/CODING_STYLE.md](docs/CODING_STYLE.md) | Coding rules for the C firmware and the host scripts, and how to check that a cleanup changes nothing |
| [docs/CHANGELOG.md](docs/CHANGELOG.md) | Version history, with the reasons and test results behind the current settings |
| [src/app_config.h](src/app_config.h) | All compile-time settings with their allowed ranges |

Every source file starts with a Doxygen header comment, and every public function is documented in its header.
`doxygen Doxyfile` builds the HTML API documentation into `build/doxygen/html`. Formatting: `clang-format`
(`.clang-format`) for C, `black` (`pyproject.toml`) for Python.

## Field procedure: timed recording (one activity = one power-up)

The study protocol (static / walk / run, 8 min each, per subject; session sheet) is in
[docs/field_protocol.md](docs/field_protocol.md). Every battery plug-in gives one recording, always the same:

Before each recording: battery charged; flash has room (`fw2.py status` shows free MB; one recording is about
125 MB at the 200 Hz settings, so `collect` after every 3); a **new** Polar Sensor Logger file running (ECG + ACC);
Omron ready on the **other** wrist.

| Time | What you do | Board (green LED) |
|---|---|---|
| before | New H10 log running. **Omron reading 1** (seated, wrist at heart level); note the phone time. | — |
| 0:00 | Plug in the battery. | off for 5 s (checks for a PC), then **1 short blink every 2 s** |
| 0:10–1:10 | **Sync walk**: about 1 min of normal walking (around the room, or to the route start) | 1 blink / 2 s |
| 1:10–2:00 | Start position, still (static: seated, forearm on the table; walk / run: standing at the start) | 1 blink / 2 s, **fast flicker** in the last 10 s |
| 2:00–10:00 | **8 min recording** (radar + PPG + IMU): the activity. Start when the LED goes steady. | **steady** |
| 10:00–12:00 | Static: **Omron reading 2** right away (seated), then a 1 min **sync walk**. Walk / run: walk back to the base, sit, **Omron reading 2** right away. Note the phone time. | **2 short blinks every 2 s** |
| 12:00 | Board saves and switches off | **off** → unplug the battery, then stop the H10 log |

Nothing touches the device: `sync_motion.py` aligns the H10 afterwards by matching the footsteps that the wrist IMU
and the chest H10 both feel (see "Polar H10 and Omron" below). The two sync walks give it the offset and the clock
drift; walk and run recordings also sync on their own steps. A static recording with one sync walk missed is still
aligned, by offset only (fine for HR). Knocks against the H10 in the IMU-only phases still work (`sync_h10.py`) but
are no longer needed.

### LED meanings (timed mode)

| Green LED | Meaning |
|---|---|
| off, first 5 s after power-up | checking for a PC (normal) |
| 1 short blink every 2 s | first 2 min: IMU only - sync walk, then start position |
| fast flicker (5 Hz) | last 10 s before the 8-min recording starts: keep still |
| steady | 8-min recording (radar + PPG + IMU): the activity |
| 2 short blinks every 2 s | last 2 min: IMU only - Omron reading 2, sync walk |
| off after ~12 min | recording finished and saved; MCU asleep: **unplug the battery** |
| very fast flicker (10 Hz), continuing | **fault** (sensor did not start, flash full or flash error) |
| slow blink, 1 s on / 1 s off | **low battery** |

### When something goes wrong (timed mode)

Everything recorded up to the problem is kept (at most the last ~0.5 s is lost on a power cut). Every power-up is a
new recording; recordings are appended, nothing is overwritten.

| Situation | What you see | What to do |
|---|---|---|
| Low battery | Slow blink 1 s on / 1 s off | Recording already ended and saved. Unplug, charge or swap the battery, then start a new recording. After 10 min of blinking the board turns off by itself. |
| Fault | 10 Hz flicker | Saved up to that point. Unplug, wait 5 s, start a new H10 log, plug in again and redo the activity. Around 2:00 it means a sensor (PPG or radar) did not start. If it happens again: USB-C to the PC, run `python host/fw2.py status` and `collect`, and send the output. Right after power-up it usually means the **flash is full** → `collect`. |
| Battery unplugged / power cut | LED off | Plug in again → a new 12-min recording. `collect` marks the first one "no SESSION end"; its data up to the cut is usable. |
| One sync walk forgotten | (`sync_motion.py`: "clock: offset only - drift not corrected") | Nothing to redo for HR; note it on the session sheet. |
| Both sync walks forgotten in a **static** recording | (`sync_motion.py`: "NOT RELIABLE") | The H10 cannot be aligned (nobody moved): redo that recording. |
| Bumped during the 8 min | (note it on the session sheet) | Check the radar data around that time. |
| H10 lost connection / log stopped | (phone app) | The board keeps recording, but `sync_motion.py` needs an H10 log that covers the whole 12 min: redo the recording. |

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
Fallback for the field protocol if 2.2.0 misbehaves on the board: `fw_backup_2.1.1_build20261211_field_2_8_2/` (2.1.1 with the 200 Hz rates and the 2 + 8 + 2 min timing only; its PRE / POST log lines still say "knock").
First 200 Hz run 2026-12-11 (`pcsync_20261211-103930`, 120 s, worn, on USB): radar 23996 frames (199.96 Hz), PPG 24072
(200.6 Hz, all valid), IMU 24153 (201.3 Hz), 0 gaps; HR 80.1 (H10 ECG) / 81.1, 80.2 (PPG) / 80.1 bpm (radar);
PPG upstroke 170-179 ms after the R-peak. On a desk (no skin) every PPG sample is tag 14 (light overflow) - expected.
IMU margin is thin: 0.55 % of reads end 5-6.6 ms after their sample (no lost or repeated samples so far); a faster
I2C bus or the BMI270 FIFO would remove that risk.

**Battery, without knocks or USB (the field protocol):** keep the H10 logging (phone or PC `h10_logger.py`) for the
whole recording, with a ~1 min sync walk at its start and at its end (the IMU-only phases), then
`python host/sync_motion.py captures/<session folder> --acc <..._ACC.txt> --ecg <..._ECG.txt> [--hr <..._HR.txt>]`.
It matches the footsteps that the wrist IMU and the chest ACC both feel (|a| band-passed 0.8-6 Hz, normalised
cross-correlation), then fits **offset + clock drift** through the lags of the moving 20 s pieces (used when at least
3 pieces span at least 120 s, i.e. walking at both ends or throughout; otherwise offset only, and it says why). It
writes `PolarH10/` on the board clock + `sync_motion.json` (peak, next-best peak, lag of each piece, drift fit) and
runs `align_streams.py`. Check that it prints **USABLE** and a `clock: offset + drift` line.
First use 2026-12-10 (battery walk, flash recording #15, read 2026-12-11 as `rec_15_session_20261211-095902`): peak
r 0.62 vs 0.36 one step away; the 20 s walking pieces agree within +-16 ms (8 ms std). Drift fit (2026-12-11):
synthetic 12-min recordings with an 80 ppm clock difference, sync walks at both ends: drift found within 1 ppm, H10
time error < 1 ms (offset only: up to 55 ms); on `rec_15` (walking pieces span 80 s) it keeps the offset-only result,
byte-identical. Sitting still gives no usable peak. Accuracy tens of ms: HR/HRV yes, ECG-to-pulse timing no
(radar-to-PPG timing is on the board clock and does not depend on this).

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

**Omron (BP4350, other wrist):** readings seated, wrist at heart level: reading 1 just before plugging in the
battery, reading 2 right after the 8 min (in the 2-min end phase). Set the Omron clock to the phone's time once.
Write down each reading and its **phone time** (same phone as the H10 logger), so each reading can be placed on the
H10 time axis and from there on the board's.

## After the session: PC

USB-C to the PC (battery may stay connected; the Q1/D1 power path keeps it isolated).

| Command | What it does |
|---|---|
| `python host/fw2.py collect` | read everything, verify (pages, CRC, ECC), build the folders, then **ask** before erasing |
| `python host/fw2.py dump` | same without erasing |
| `python host/fw2.py status` | mode, session state, free flash, supply voltage |
| `python host/fw2.py info` | firmware version and compiled-in settings |
| `python host/fw2.py session --pre 10 --rec 60 --post 10` | **bench test** of the timed recording over USB with a live log (short times; without the options it uses `app_config.h`, i.e. 2 + 8 + 2 min). Tap session mode: knock the board on the desk, or type `t` + Enter |
| `python host/fw2.py tap` | one virtual tap for a session waiting for taps (logged as virtual, not a sync mark) |
| `python host/fw2.py start [--seconds 60] [--sensors ppg+imu]` / `stop` | PC recording, as in v1; `--sensors` records only those sensors (2.2.0) |
| `python host/fw2.py ppgcfg led_pa=64 tint=2` | PPG settings for the next recordings (2.2.0): the named fields, all others the `app_config.h` defaults; `--defaults` goes back to `app_config.h`. Held in RAM until the board resets |
| `python host/ppg_sweep.py docs/sweeps/<plan>.csv [--h10] [--repeat 2]` | PPG test sweep (2.2.0): one recording per CSV row, then reads the flash, builds `captures/ppgsweep_*/runNN_*` and scores every run (`ppg_quality.csv`). `--dry-run` checks a plan. See [docs/ppg_test_plan.md](docs/ppg_test_plan.md) |
| `python host/beamform_live.py --stream` | live placement view (2.3.0): radar streamed over USB to the PC (1 of 4 chirps, nothing to the flash), page at http://127.0.0.1:8765, positions ranked by beat regularity. Add `--h10` for the Polar H10 as the reference (heart rate must agree; ECG and heart-rate plots). See [docs/beamforming_test.md](docs/beamforming_test.md) |
| `python host/ppg_quality.py captures/<folder>` | PPG quality metrics (DC, noise, SNR, SQI, HR error vs H10, ambient) for every recording below a folder |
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

**PPG (2.2.0).** The MAX86174A is configured through the
[19-FYP-2023/max86174-stm32](https://github.com/19-FYP-2023/max86174-stm32) library (MIT, vendored in
[`lib/max86174-stm32`](lib/max86174-stm32), changes in its `FYP_CHANGES.md`) on our I2C transport
([`src/max86174_port.c`](src/max86174_port.c): every write is read back and checked). `APP_PPG_*` are the boot
defaults: frame rate, LED current and range, ADC range per photodiode, integration time, exposures, DC-offset DACs,
ambient cancellation and method, settling times, filter register, SINC3, and an optional ambient-only MEAS2 slot
(`APP_PPG_AMB`, 4 FIFO samples per frame). `fw2.py ppgcfg` / `ppg_sweep.py` change them at run time
(`CMD_PPG_CFG`, refused while recording). With the defaults the chip gets the same registers as before 2.2.0.
Every recording logs `PPG config <all fields>` and `PPG started ... spf= i2c_khz=`; `config.json` in `Max86174_00/`
carries the settings, and `ppg_status.npy` the status registers of every FIFO read. `APP_PPG_I2C_KHZ 400` selects
400 kHz I2C2 (not yet tried on the board: check SCL/SDA through the TXS0104E on a scope first).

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
driver (in the same HAL clone). 2.2.0 adds `lib/max86174-stm32` (19-FYP-2023/max86174-stm32 at e4049b00, MIT;
only the SPI transport is compiled out, see its `FYP_CHANGES.md`) and enables the HAL UART *header* for the library's
types (the UART driver is not built).

## Test status

| What | Status |
|---|---|
| Firmware builds (GCC 13.3.1, the pinned libraries), no new warnings | done |
| Host: session split, pipeline-compatible round folders, 32-bit clock wrap, low-battery notes | passed on a synthetic session stream |
| Host: tap replay (accepts 3-tap gestures, rejects 4 taps, ignores walking-like motion) | passed on synthetic IMU data |
| Host: H10 sync (finds the marks, ignores a decoy burst, < 1 ms mapping error) | passed on synthetic H10 files |
| Board bench session, 2.0.0 (2026-11-24, USB power) | 3/3 rounds × 120 s, 0 gaps in radar / PPG / IMU, 0 dropped bytes, radar registers match, VDDA 3294–3301 mV, closing gesture ended the session. Desk knocks: 660–2545 mg peaks. Two tap-rule problems found and fixed in 2.0.1 (rising edge counted as movement; 0.7 s gap limit too short for ~1 s knocks); replaying that session with the 2.0.1 rules accepts 3 of the 3-knock groups and rejects the 4- and 5-knock groups |
| 2.2.0 PPG tooling (2026-12-11): firmware build (GCC 12.2.1), no warnings with `-Wall -Wextra` in the changed files | done |
| 2.2.0: library configuration sequence vs the bring-up register table | same registers for the default and the 64 Hz bring-up settings; every new field lands in its bits, MEAS2 ambient slot included (library setters interpreted on a simulated register file - not on the chip yet) |
| 2.2.0 host: `capture_lib` on 24 earlier recordings (6 flash dumps) | `ppg.npy`, tags, timestamps and `ppg.csv` identical to the previous version; 4-sample ambient frames parsed in both FIFO orders (synthetic) |
| 2.2.0 host: `ppg_sweep.py` | plan checks and run order; per-run loop on a simulated board (normal, refused settings, failed start); read-back + H10 crop + scoring on a saved dump (`pcsync_20261211-103930`: same metrics as before) |
| Field timing 2 + 8 + 2 min, sync walks instead of knocks (2026-12-11): firmware build | done |
| `sync_motion.py` offset + drift fit | synthetic 12-min recordings (80 ppm): static with walks at both ends and a full walk find the drift within 1 ppm, H10 error < 1 ms; one walk only falls back to offset only and says why; `rec_15` output byte-identical to before |
| 2.3.0 live radar stream (`CMD_STREAM`, 2026-12-13) | flashed; 200 frames/s, 0 gaps over USB; radar off on stop and when the PC closes the port (status idle, radar=0); recording, sessions unchanged. 2.2.0 binary kept in `fw_backup_2.2.0_build20261213_before_stream/` |
| **Still to do (field protocol)** | full rehearsal on a team member (device check, not study data): static, walk, run as in [docs/field_protocol.md](docs/field_protocol.md); `collect`; `sync_motion.py` USABLE with `offset + drift` on all 3; PPG saturation while running |
| **Still to do on the board (2.2.0)** | flash 2.2.0; `fw2.py info` shows `CFG ppg ...`; run `docs/sweeps/p1_exit_check.csv` (6 runs, right settings in each `config.json`, 0 gaps, 0 I2C errors, no `PPG config problem`); check whether MEAS2 uses tags 1/7 (`frame_tag_order` in `config.json`) |
| **Still to do on the board** | flash 2.0.1 and repeat the bench session, VDDA vs a multimeter, knocks against the H10 on the chest, a walking round on the wrist, battery run |
