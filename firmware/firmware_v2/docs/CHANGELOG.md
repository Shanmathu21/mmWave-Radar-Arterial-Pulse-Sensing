# Changelog: firmware_v2

Version numbers are `FW_VERSION` in `src/app.h`. Dates come from the code comments and the commit history. The
dated notes that used to sit in the source comments (what a setting was before, and why it changed) are collected
here, so the code only describes what it does now.

## Code cleanup (2026-12-29): no functional change

- C sources (`src/`, `usb/`): Doxygen comments on every file and public function, named constants instead of raw
  register numbers and opcodes, descriptive names for file-local state (`A`/`SS` in `app.c`, `R`/`D`/`S` in
  `flashlog.c`, `T` in `tap.c`), one statement per line, braces on every block, `#include`s moved to the top of
  `ppg.c` and `imu.c`, stale comments corrected. Formatted with `clang-format` (`.clang-format`).
- Host scripts (`host/`): formatted with `black` (`pyproject.toml`), docstrings added or corrected, comments
  reworded. No code, string literal or import changed.
- New: `docs/CODING_STYLE.md`, `docs/firmware_architecture.md`, `Doxyfile`, this changelog.
- Check: a reproducible build (fixed `SOURCE_DATE_EPOCH`) gives a byte-identical `fw_v2.bin` before and after
  (SHA-256 `f1f928ef9028ac132ef6452dea38f3cf1d05315946ac012b51f62ddda549c918`). Every host script has the same
  Python AST (docstrings excluded) as before. See `docs/CODING_STYLE.md`, "Checking that a cleanup changes nothing".

## 2.4.0 (2026-12-16)

New timed field protocol: **2 min wait + 30 s sync + 8 min activity + 30 s sync**, all sensors throughout.

- New `WAIT` state (`APP_TIMED_WAIT_S` = 120 s): nothing is recorded and the sensors are off, so there is time to
  put the board on and start the H10 log. All session checks (battery, flash space) still run at power-up, so a
  problem shows at once.
- `MAIN` is one continuous radar + PPG + IMU recording of `APP_TIMED_SYNC_S` + `APP_TIMED_REC_S` +
  `APP_TIMED_SYNC_S` (30 + 480 + 30 s). Each boundary gets a `PHASE sync_start / activity / sync_end` log line; the
  sensors keep running across the boundaries.
- `PRE` / `POST` (IMU-only phases of the 2.3.0 protocol) default to 0 (skipped).
- `MAIN` is ~516 MB at ~0.95 MB/s, which fits only an empty flash (537 MB): run `fw2.py collect` after every
  session.
- The H10 is aligned from knocks in the two sync windows (`host/sync_h10.py`) or from the footsteps of the activity
  (`host/sync_motion.py`).
- New `CFG field ... timed_wait_s= timed_sync_s=` fields and a `SESSION timed ...` log line.

## 2.3.0 (2026-12-13): live radar stream

- `CMD_STREAM` (0x4C): the radar is streamed over USB to the PC and nothing is written to the flash. Only
  `APP_STREAM_CHIRPS` (1 of 4) chirps per frame are sent, about 240 kB/s; all 4 would be ~0.93 MB/s, too close to
  full-speed USB. The radar switches off on `CMD_STREAM 0`, `CMD_REC_STOP`, or when the PC closes the port.
- Recording and sessions unchanged. Board test: 200 frames/s with 0 gaps over USB; radar off on stop and on port
  close. The 2.2.0 binary is kept in `fw_backup_2.2.0_build20261213_before_stream/`.
- Host: `beamform_live.py --stream` (beamforming v1); `--h10` Polar H10 reference (beamforming v2).

## 2.2.0 (committed 2026-12-13; firmware work 2026-12-11 to 2026-12-12)

PPG through a library:
- The MAX86174A is configured through the vendored 19-FYP-2023/max86174-stm32 library (MIT, at e4049b00) on our
  I2C transport (`max86174_port.c`), which reads back every write. With the defaults the chip gets the same
  registers as with the bring-up driver.
- `CMD_PPG_CFG` (0x41): every PPG field can be set at run time (18-byte version-2 payload), including an optional
  ambient-only MEAS2 slot (`APP_PPG_AMB`). `fw2.py ppgcfg`, `host/ppg_sweep.py`, `host/ppg_quality.py`.
- `CMD_REC_START` takes a sensor mask (`fw2.py start --sensors`).

Faster flash writer (2026-12-11):
- With PPG and IMU at 200 Hz the sustained flash write rate was only ~0.44 MB/s, not the ~2 MB/s the NAND allows.
  The blocking I2C reads made each main-loop pass ~2 ms long, and the recorder ran one state step per pass (2+
  passes per page), which capped it at ~0.45 MB/s.
- The recorder now runs for up to 1 ms per pass (`REC_BUDGET_US`). The guard-block erase is non-blocking, and a
  block already erased as the guard is not erased again (`eskip` in PERF).
- I2C1 (IMU) and I2C2 (PPG) at 400 kHz instead of 100 kHz. Measured at 100 kHz (PERF): PPG reads ~385 ms and IMU
  reads ~350 ms of CPU per second at 200 Hz.
- Radar IRQ edges go into a queue. Before, one "pending" slot was overwritten when two edges came while the SPI was
  busy; the unread frame then kept the IRQ line high (no new rising edge) and the radar stopped for the rest of the
  recording (3-chirp test at 18:44, radar silent after 8.7 s). A missed edge is now recovered from the line level
  (`RADAR_FLAG_LATE_TS`).
- New `PERF` log line: CPU time per main-loop task, loop passes and flash recorder counters, once per second while
  recording.

Radar chirps per frame (frame rate stayed 200 frames/s):
- 1 chirp (from 2026-12-11, see 2.1.1) -> 4 chirps (frame 5.001512 ms, 1536 FIFO words, all sensors ~0.95 MB/s):
  failed on the old writer, only 45 % of the radar frames reached the flash
  (`captures/chirp4_2min_01_20261211-182736`, 61 MB dropped).
- -> 3 chirps (chirp period 999.725 us, frame 5.003413 ms, 199.86 frames/s, 3.186 ms of chirping including the 1 ms
  wake-up, 1152 FIFO words, radar ~691 kB/s, all sensors ~0.72 MB/s). On the faster writer: 2 min twice with 0 gaps
  and 0 dropped (`captures/fastw2_3ch_01_20261211-185555`, `fastw2b_3ch_02_20261211-190040`; ~353 pages/s).
- -> 2026-12-12: 4 chirps again on the faster writer (frame 5.001512 ms, 4.185 ms of chirping, 1536 FIFO words, all
  sensors ~0.95 MB/s). The code comment at the time asked for a 2-min check; its result is not recorded in the code.

Field protocol:
- 2026-12-11: timed mode 2 + 8 + 2 min (`APP_TIMED_PRE_S` / `REC_S` / `POST_S` = 120 / 480 / 120 s), with a ~1 min
  sync walk in each IMU-only phase instead of knocks. 2 + 2 + 1 min was used for the walk/run tests of 2026-12-13.
  Fallback build: `fw_backup_2.1.1_build20261211_field_2_8_2/`.

## 2.1.1 (build of 2026-11-24, then changes on 2026-12-10 and 2026-12-11 without a version bump)

- 2026-12-10: Polar H10 sync through the PC clock (`host/pc_sync_record.py`); H10 logger for Windows
  (`host/h10_logger.py`); timed mode 20 + 120 + 20 s for the walk test. The build that was on the board before is in
  `fw_backup_2.1.1_build20261124/`.
- 2026-12-11: all sensors at about 200 Hz:
  - radar 200 frames/s x 1 chirp x 256 samples (was 30 frames/s x 8 chirps, the GUI reference). The frame rate
    matches Bahmani et al. (BGT60TR13C, arXiv 2505.13663 Sec. 3). Same chirp, about the same radar samples per second
    (51 200 vs 61 440), spread evenly instead of in 8 ms bursts. Achieved frame 5.000775 ms (199.97 frames/s),
    384 FIFO words, about 241 kB/s.
  - PPG `FR_CLK_DIV` 164 = 199.8 fps nominal (was 512 = 64 fps). The chip's oscillator ran 0.4 % fast on 2026-12-10
    (64.25 fps measured), so about 200.6 fps is expected.
  - IMU 200 Hz (was 100 Hz), its first use on this board.
  - `host/align_streams.py`. Build with the previous rates: `fw_backup_2.1.1_build20261210_walk120/`.
- 2026-12-11: timed mode 60 + 120 + 20 s (time to close the enclosure after plugging in the battery);
  `host/sync_motion.py` (footstep sync); `host/enter_dfu.py`.

## 2.0.0 / 2.0.1 (2026-11-24): first firmware_v2

- Timed battery recording (`APP_FIELD_MODE 2`, the default since then): IMU-only phase, radar + PPG + IMU
  recording, IMU-only phase, then Stop mode.
- Optional tap-session mode (`APP_FIELD_MODE 1`): 3 tap-started rounds per power-up, IMU recorded throughout.
- 3V3 supply monitor (VREFINT) logged every second; no start and a clean stop on a low battery.
- Host: `fw2.py`, `capture_lib`, `session_lib`, `sync_h10.py`, `tapdetect.py`.
- Bench session with 2.0.0 (2026-11-24, USB power): 3/3 rounds x 120 s, 0 gaps in radar / PPG / IMU. Desk knocks
  gave 660-2545 mg peaks. 2.0.1 fixed two tap-rule problems found there: the rising edge of a tap counted as
  movement (fixed with `APP_TAP_LEAD_MS`), and the 0.7 s gap limit was too short for knocks ~1 s apart (now
  `APP_TAP_GAP_MAX_MS` = 1.2 s).
