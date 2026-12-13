# PPG signal-quality master plan (MAX86174A, Group 27 PCB)

Draft, 11 Dec 2026.

**Ethics.** Every on-body run in this plan is a **device check** on team members. None of it is study data, and it must
not be reported as results. Human data collection needs ethics approval; the second review is still pending.
Questions about skin tone stay a hypothesis, to be tested only in the approved study.

## 1. Goal

The wrist PPG was clean on the first day (24 Nov, recording `rec_01`) and is noisy in the recent recordings. This plan:

1. finds the cause, and
2. measures which AFE settings, fitting and conditions give the best PPG,

so that one PPG configuration and one fitting procedure can be frozen in `app_config.h`.

## 2. What the existing recordings already show

Measured with `host/ppg_quality.py` on still 10 s windows (wrist gyro < 3 dps). Every recording below used the same
AFE settings: green LED1 16 mA, ADC 8 uA full scale, TINT 117 us, 1 exposure per sample.

| Recording | Date | Rate | DC PD1 / PD2 (% FS) | Noise 6-30 Hz PD1 / PD2 (ppm of DC) | Pulse SNR PD1 / PD2 (dB) | Spectral SQI PD1 / PD2 | PD1-PD2 noise corr. |
|---|---|---|---|---|---|---|---|
| `rec_01_20261124-170240` (good) | 24 Nov | 64 Hz | 8.6 / 12.3 | 243 / 201 | 28.5 / 28.9 | 0.86 / 0.85 | 0.52 |
| `rec_09 .../round1_static` | 24 Nov | 64 Hz | 3.3 / 4.3 | 579 / 442 | 25.7 / 24.9 | 0.42 / 0.41 | 0.62 |
| `rec_08 .../round1_static` | 24 Nov | 64 Hz | 34.5 / 50.8 | 6119 / 3826 | 18.9 / 18.9 | 0.33 / 0.41 | 0.99 |
| `rec_07_20261124-170240` (firmware v1) | 23-24 Nov | 64 Hz | 3.6 / 4.5 | 19486 / 18174 | 20.8 / 21.9 | 0.26 / 0.42 | 0.98, **LED compliance flag in 2637 packets** |
| `pcsync_20261210-171228` | 10 Dec | 64 Hz | 8.8 / 6.9 | 760 / 1206 | 16.3 / 10.8 | 0.58 / 0.64 | 0.86 |
| `pcsync_20261210-171931` | 10 Dec | 64 Hz | 10.8 / 7.0 | 1221 / 1033 | 19.8 / 15.5 | 0.47 / 0.51 | 0.57 |
| `pcsync_20261211-103930` | 11 Dec | 200 Hz | 4.3 / **39.7** | 2393 / 3241 | 15.9 / 20.1 | 0.44 / 0.54 | 0.66 |

What this tells us:

1. **The change to 200 Hz did not cause it.** On 10 Dec the firmware build and PPG settings were the same as on
   24 Nov, still at 64 Hz. Noise relative to DC was already 3-6× higher and the pulse SNR about 10 dB lower.
2. **Quality varied a lot on 24 Nov too.** One static round that day (`rec_08`) was worse than anything since. That
   points at how the board sits on the wrist and at the light around it, not at a gradual hardware fault.
3. **In the bad recordings the noise is the same on both photodiodes** (correlation up to 0.99). ADC noise would be
   independent on each channel. So the noise is in the light reaching the photodiodes (LED intensity, ambient light,
   skin contact) or in a supply both channels share.
4. **High DC goes with high noise.** Still windows above 120k counts (23 % FS) have about 4× the relative noise of
   windows below 60k. On 11 Dec PD2 read 40 % FS while PD1 read 4 %; on 10 Dec they were about equal. Something
   changed in the light path, for example LED light leaking directly into PD2 through a gap, tilt or the enclosure.
5. **The LED driver can run out of voltage headroom.** The one recording with LED compliance flags (`rec_07`, firmware
   v1) is also one of the noisiest, with 0.98 noise correlation. The schematic supplies VLED from the 3V3 LDO, which
   also feeds the radar. The green LED's forward voltage leaves little margin at 16 mA. No compliance flags were seen
   on 10 or 11 Dec.
6. **No light-flicker lines and no radar-locked pattern found yet.** Ambient light was never measured, though. At
   200.6 Hz PPG and 200.0 Hz radar, the radar beat would fall at 0.6 Hz, and the 200 Hz harmonic of mains flicker at
   0.57 Hz. Both are inside the pulse band, so both get a bench test.
7. **Walking saturates the ADC** (exposure overflow: 320 events on the 11 Dec walk, 1846 on 10 Dec rec_17). The fixed
   gain has no margin for movement.

Hardware facts from `FYP_RADAR.pdf` (PPG sheet) that limit the tests:

- Only the **green** emitter is wired to LED1_DRV. Red and IR are not connected, so wavelength cannot be a test
  factor on this PCB.
- Two VEMD8080 photodiodes, PD1 and PD2.
- VLED = 3V3 LDO (NCP161), shared with the radar VDD_LF and the level shifters.
- LED4_DRV/TRIG is tied to ground, so there is **no hardware frame sync** to the MCU or radar.
- I2C mode (CSB/I2C_SEL = 1V8). The MAX86174 runs on its own internal 32.768 kHz oscillator (about 0.4 % fast).

## 3. Hypotheses and the test that decides each

| # | Hypothesis | Evidence so far | Deciding test |
|---|---|---|---|
| H1 | **Optical coupling.** A gap, tilt, loose strap or the enclosure lets LED light reach the photodiodes without passing through skin, and micro-movement modulates it. | Common-mode noise; PD2 DC jump on 11 Dec; high DC goes with high noise | Q2, Q4, B5, W2 |
| H2 | **Ambient light** leaks in. Daylight adds shot noise; LED/fluorescent flicker at 100 Hz aliases into the band. | Not measured yet | Q3, B4, W4 |
| H3 | **Radar interference** through the shared 3V3 rail. At 200/200 Hz the beat (0.6 Hz) lands in the pulse band. | Small 29.97 Hz line on 24 Nov; nothing consistent on 11 Dec | B3, W5 |
| H4 | **AFE settings don't suit the signal.** Fixed 16 mA and 8 uA, no exposure averaging, no DC offset. PD1 uses 4 % of the ADC range while PD2 overflows when walking. | DC 4-50 % FS; overflow on walks | B1, B2, W3 |
| H5 | **LED driver headroom.** VLED 3.3 V minus the green LED's forward voltage is small, and worse on battery or under radar load. | `rec_07` compliance flags with 0.98 common-mode noise | B2 (current sweep, USB vs battery), C3 |
| H6 | **USB/PC ground or supply noise** vs battery. | Unknown | B2, W5 |
| H7 | **Wearer and physiology** (perfusion, cold hands, arm height, caffeine, time of day). A confounder, not a fault. | Pulse amplitude 0.5-1.5 % varies by session | Record it in every run (section 6); block by wearer |

## 4. Factors and levels

### 4.1 AFE settings (firmware; register fields from the 19-FYP-2023/max86174-stm32 library and our `ppg.c`)

| Factor | Register | Levels to test | Now |
|---|---|---|---|
| Frame rate | 0x1B/0x1C FR_CLK_DIV | 512 (64 Hz), 328 (100 Hz), 164 (200.6 Hz), 156 (about 210 Hz: the radar beat and the 200 Hz flicker alias move to about 10-11 Hz, outside the pulse band) | 164 |
| LED1 current | 0x25 LED_PA, 0x22 LED_RGE | 4, 8, 12, 16, 24, 32 mA | 16 mA |
| ADC full scale (per PD) | 0x22 [1:0] PPG1, [3:2] PPG2 | 4, 8, 16, 32 uA; pick so DC sits at 10-70 % FS | 8 uA both |
| Integration time | 0x21 [4:3] | 14.6, 29.2, 58.6, 117.1 us | 117.1 |
| Exposures averaged per sample | 0x21 [2:0] (library `set_num_exposures_per_measurement`) | codes 0-3 (check the count per code in the datasheet) | code 0 |
| DC offset DAC (per PD) | 0x24 [2:0] PPG1, [6:4] PPG2 | 0, then just enough to bring DC to about 30 % FS at a smaller ADC range | 0 |
| Ambient cancellation | 0x13 bit 4 ALC_DIS; 0x22 bit 6 CDM/FDM | ALC on + CDM; ALC on + FDM; ALC off (diagnosis only) | ALC on, CDM |
| LED / PD settling | 0x23 | default, longest | default |
| Digital filter | 0x14 | off; IIR; decimation | off |
| Ambient-only channel | MEAS2 0x28 bit 6 AMB, 0x12 bit 1 | on during every test (instrument, not a factor) | off |

### 4.2 Fitting and environment

| Factor | Levels |
|---|---|
| Ambient light (log the lux from a phone light meter) | dark (opaque cloth over the wrist); room ceiling lights; near a window in daylight; desk lamp; outdoor shade |
| Strap tension | snug (one finger fits under) vs firm (no finger); note the strap hole |
| Light shield | none vs black foam or tape ring around the sensor window |
| Housing | bare PCB vs enclosure (note the version and whether it has a window or cover) |
| Wrist position | dorsal (current) vs ventral over the radial artery; 1-2 cm vs 3-4 cm from the wrist crease |
| Arm posture | supported at heart level (standard); hanging; raised |
| Power | USB to PC vs battery (log the battery voltage before and after) |
| Radar | off / 30 fps × 8 chirps / 200 fps × 1 chirp |
| Motion | still; finger tapping; walking (only in phase 3) |

## 5. Metrics (computed by `host/ppg_quality.py`)

| Metric | Definition | Target for "good" |
|---|---|---|
| DC % FS | median DC / 524287 | 10-70 % (`rec_01`: 9-12 %); headroom matters for walking |
| Perfusion index | pulse band 0.6-4 Hz, 5-95 % peak-to-peak / DC | report it (mostly physiology) |
| Relative noise | 6-30 Hz RMS / DC (ppm) | < 500 ppm at rest (`rec_01`: 200-250) |
| Pulse SNR | 20 log10(pulse p2p / 6-30 Hz RMS) | ≥ 25 dB at rest (`rec_01`: 28.5) |
| Spectral SQI | share of 0.5-5 Hz power at the pulse peak and its 2nd harmonic | ≥ 0.7 median, ≥ 90 % of windows > 0.5 |
| Common-mode index | PD1-PD2 correlation of 6-30 Hz noise | report it (high = light path) |
| HR error vs H10 | mean absolute error of 10 s windows vs ECG HR | ≤ 2 bpm at rest |
| Beat detection | share of H10 R-peaks with a PPG upstroke 120-300 ms later | ≥ 95 % at rest |
| Chip flags | exposure overflow, ALC overflow, LED compliance, INVALID_CFG, bad FIFO tags | 0 |
| Ambient level | MEAS2 counts and their spectrum | report it; lines at aliases of 100 Hz |
| Motion | wrist gyro RMS | used to keep only still windows |

Added with the Phase 1 tooling (2026-12-11): HR error vs H10 (`pdN_hr_err`), the ambient channel (`pdN_amb_dc%fs`,
`pdN_amb_noise_ppm`), and every setting as a column. Still to add:
- beat detection
- a radar-fold check (PPG averaged by radar frame phase, consistent across quarters of the run)

## 6. Rules for every run

- **Settle:** 60 s after fitting before the recorded part starts; record at least 60 s (Phase 1) or 90 s (Phase 2).
- **Reference:** Polar H10 on the chest for every on-body run (`pc_sync_record.py`), wrist supported at heart level.
- **Order:** randomise the order of settings inside a block, then repeat the block in reverse order. Block by wearer
  and day, and never compare settings across different fittings unless the fitting is the factor under test.
- **Conditions log** (`captures/ppg_tests/conditions.csv`), one row per run. Use the wearer's code letter, not their name:

  `run_id, date_time, phase, test, wearer_code, wrist, position_cm, strap_hole, housing, shield, lux, light_source,
  power, battery_v, radar_mode, fw_build, ppg_cfg_id, room_temp, notes`
- **Folder names:** `captures/ppg_tests/<phase>_<test>_<run_id>/`.
- Photograph the fitting once per block, with the sensor side visible before it goes on.

## 7. Phases

### Phase 0: quick checks with the current firmware (half a day, no code changes)

| Test | How | What it decides |
|---|---|---|
| Q1 What changed since 24 Nov | Write down the housing/enclosure, strap, wearer, wrist position, room and time of day for `rec_01` and for the 10-11 Dec recordings | Narrows H1/H2/H7 before any measurement |
| Q2 Open-air crosstalk | Board face-up, nothing above it, dark room, 30 s; then the same in the enclosure | Any DC here is LED light reaching the photodiodes without skin (H1). Compare PD1 vs PD2 |
| Q3 Covered vs uncovered | Worn at rest, 2 min with an opaque cloth over the wrist, 2 min without, same fitting | Ambient share of the noise (H2) |
| Q4 Refit | Same wearer, 3 refits (firm strap, sensor flat, light shield), 2 min each | How much of the 24 Nov vs 10 Dec gap is fitting (H1) |

### Phase 1: tooling (1-2 days)

1. **Library port.** Use the 19-FYP-2023/max86174-stm32 library (MIT) for register-level configuration:
   - It is **SPI only**, but our board uses I2C. Re-implement its 5 transport functions (`max86174_spi_write_byte`,
     `_read_byte`, `_read_bytes`, `_write_byte_with_feedback`, `_update_*`) on `HAL_I2C_Mem_Write/Read` at address
     0x6A.
   - Keep our interrupt, FIFO and timestamp path in `ppg.c`. It is tested with 0 gaps; the library's FIFO path is
     built for SPI and UART.
   - Its error branches call `HAL_UART_Transmit(uart_ptr, …)` even when the feedback flag is 0. Never pass
     out-of-range values, or patch those branches; with a NULL UART they crash.
   - `max86174_set_frame_rate` truncates the divider (200 Hz → 163 → 201.0 Hz). Write FR_CLK_DIV directly.
2. **USB command** `CMD_PPG_CFG = 0x41`. The number is already in `fyp_proto.py`; firmware_v2 has `ppg_set_cfg()` but
   no command reaches it. It carries every factor in section 4.1, is validated, and is logged as a `PPG started …`
   line and in `config.json`.
3. **Ambient channel.** MEAS2 runs as ambient-only every frame. Two changes follow:
   - `ppg_poll` must read whole frames of 4 samples, not 2.
   - `capture_lib` must accept the MEAS2 tags.
4. **I2C2 speed.** The ambient channel doubles the FIFO bytes per frame. Move I2C2 from 100 kHz to 400 kHz (the
   MAX86174 allows 400 kHz, DS p.11; check the TXS0104E shifter on a scope) so PPG reads don't eat into the IMU's
   5 ms margin.
5. **Save the chip flags per sample block:** status1/status2 are already in every PPG packet header; write them to
   `ppg_status.npy`.
6. **Sweep runner** `host/ppg_sweep.py`. It reads a CSV of settings and, for each row, sends `CMD_PPG_CFG`, records N
   seconds as its own recording, and moves to the next row. At the end it dumps the flash and runs `ppg_quality.py`,
   with the H10 logged alongside.

**Exit:** a 6-row sweep on the bench produces 6 recordings with the right settings in each `config.json`, 0 gaps
and 0 I2C errors.

**Status (2026-12-11): implemented in firmware_v2 2.2.0, not yet run on the board.**

| Step | Where | Notes |
|---|---|---|
| 1 Library port | `lib/max86174-stm32` (vendored, `FYP_CHANGES.md`), `src/max86174_port.c`, `src/ppg.c` `ppg_configure()` | I2C transport; every write read back on the defined bits, the first mismatch logged (`PPG config problem: ... reg 0x.. wrote .. read ..`). `HAL_UART_Transmit` is a stub, so the library's error branches cannot crash; the firmware also range-checks every field first. FR_CLK_DIV written directly. Same register image as before with the defaults (checked in simulation) |
| 2 `CMD_PPG_CFG` | `src/cmd.c`, `fw2.py ppgcfg`, `fyp_proto.ppg_cfg_v2_payload()` | 18-byte version-2 payload with all 16 fields; refused while recording; logged as `PPG cfg set ...`, `PPG config ...`, `CFG ppg ...` |
| 3 Ambient channel | `amb=1`: MEAS2 = ambient (LED off), same timing/ranges as MEAS1 | `ppg_poll` reads whole 4-sample frames; `capture_lib` finds the frame layout from the tags and writes `ppg_ambient.npy`. The MEAS2 tags (expected 1 and 7) are still to be confirmed on the chip: see `frame_tag_order` in `config.json` |
| 4 I2C2 speed | `APP_PPG_I2C_KHZ` (100 default, 400 option) | 400 kHz is compiled in only on request: check the TXS0104E edges on a scope first. FIFO read timeout now grows with the burst length |
| 5 Chip flags | `Max86174_00/ppg_status.npy` (+ columns in `config.json`) | one row per FIFO read: time, status1, status2, FIFO count, overflow, flags, read latency |
| 6 Sweep runner | `host/ppg_sweep.py`, plans in `docs/sweeps/` | per row: settings → recording → wait; then one flash read, `runNN_<name>/` folders, H10 cropped per run (`--h10`), `ppg_quality.csv`. `--repeat` reverses every second pass; `--shuffle --seed`; rows with a `prompt` wait for Enter |

Also new: `CMD_REC_START` takes an optional sensor mask (`fw2.py start --sensors ppg+imu`, plan column `sensors`), so
PPG-only and radar-on/off runs need no rebuild. The radar's own settings are still compiled in.

### Phase 2: bench characterisation (1 day, no person needed)

Use a dark box (cardboard box lined with black cloth) and a static target: grey card or white paper, held 2-3 mm
above the sensor by a spacer.

| Test | Settings | Measures | Decides |
|---|---|---|---|
| B1 Electronic floor | LED off; TINT 4 levels × ADC range 4 levels × exposures 1/4 | Noise counts with no light | Floor of each setting (H4) |
| B2 LED and supply | Static target; LED 4-32 mA (ADC range adjusted); USB vs battery | DC vs current, noise vs DC, compliance flags | Noise ∝ √DC means shot noise (fine); noise ∝ DC or compliance flags mean LED driver or VLED (H5, H6) |
| B3 Radar | Static target; radar off / 30 fps / 200 fps; PPG 64 / 200.6 / 210 Hz | Lines at radar-PPG beat frequencies; radar-fold pattern | H3, and whether to move the PPG to 210 Hz |
| B4 Ambient | Static target; dark / ceiling light / lamp / torch / daylight; ALC+CDM vs ALC+FDM; 200.6 vs 210 Hz | Ambient channel, alias lines, noise vs lux | H2, best ambient method and frame rate |
| B5 Crosstalk | No target, open air; bare / enclosure / enclosure + shield | DC with nothing to reflect | H1; whether the enclosure needs an optical barrier |

**Exit:** a table of noise floor per setting and pass/fail for H3, H5 and H6. Settings limited by electronics are
dropped before phase 3.

### Phase 3: on-body screening (2 days, team members, device checks)

| Test | Design | Runs |
|---|---|---|
| W1 Reproduce the good day | `rec_01` settings (64 Hz, 16 mA, 8 uA, TINT 117), careful fitting, same wearer and wrist position | 2 × 2 min |
| W2 Fitting factorial | Strap (snug/firm) × shield (no/yes) × housing (bare/enclosure), full 2³, at current settings | 8 × 90 s, plus repeats of the best and worst |
| W3 AFE factorial | At the best fitting, 200 Hz: LED current 8/16/24 mA (ADC range chosen for DC 10-70 %) × exposures 1/4 × TINT 58.6/117.1 | 12 × 45 s, repeated in reverse order |
| W4 Ambient on body | Best fitting + best settings: cloth / room light / window / outdoor shade | 4 × 90 s |
| W5 Power and radar | Best combination: USB vs battery; radar off vs 200 fps | 4 × 90 s |
| W6 Frame rate | 64 / 100 / 200.6 / 210 Hz at the best settings | 4 × 90 s |
| W7 Position | Dorsal vs ventral; near vs far from the crease | 4 × 90 s |

**Choosing the best setting:** rank by median pulse SNR at rest. Disqualify any setting with:
- chip flags
- DC outside 10-70 % FS
- HR error vs H10 above 2 bpm
- spectral SQI below 0.7

Among settings within 1 dB of the top, take the lowest LED current (battery, heat). Judge by the worse of the two
repeats, not the better.

**Exit:** a frozen "PPG config v1" plus a written fitting procedure, both reaching the section 5 targets at rest on at
least 2 of 3 fittings.

### Phase 4: confirmation and movement (after the mid-evaluation)

- C1 Repeatability: best config on 3 different days, 2-3 team members (device checks).
- C2 Movement: finger tapping, arm raise, walking on battery in the enclosure. Measure overflow and SQI against wrist
  motion, and test whether a lower gain or a DC offset avoids overflow while walking.
- C3 Battery discharge: full to low; watch the LED compliance flag and noise.
- C4 Put the result into `app_config.h` and the README; then repeat the 2 min H10 sync check (HR, PPG upstroke
  timing) to confirm nothing else changed.

## 8. Order of work

| Step | Work | Needs |
|---|---|---|
| 1 | Phase 0 quick checks | current firmware, dark room, cloth, phone light meter |
| 2 | Phase 1 tooling | firmware + host changes, one DFU flash |
| 3 | Phase 2 bench | dark box, grey card, spacer, battery |
| 4 | Phase 3 on body | H10, conditions log; before the mid-evaluation: tests W1-W3 at least |
| 5 | Phase 4 | after the mid-evaluation |

## 9. Risks

- **Fitting dominates everything.** Inside a block, change only the factor under test; when the fitting changes,
  start a new block and refit with the written procedure.
- **Too many combinations.** Use the factorials above, not every combination; drop factors already decided on the
  bench.
- **Internal oscillator drift** (the PPG clock runs about 0.4 % fast and drifts with temperature). Always use the
  timestamps. Register 0x1A can trim it if needed.
- **Calling device checks results.** Label every folder and slide "device check".
