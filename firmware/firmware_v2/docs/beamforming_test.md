# Beamforming and placement test (radar)

**Status (2026-12-12):**

- Both tools are written and pass their self-tests:
  - the analysis tool for recordings;
  - a live view for wearing the Infineon eval kit and adjusting it (see *Live view* below).
- Both have been run on the rehearsal recordings, and the live view on the eval kit (results below).
- The reflector calibration (step 0) and the wrist scan (step 2) on our board have not been done yet.

- **Ethics:** the wrist scan is a device check on a team member, not study data. No subject data before the ethics approval.
- **Tools** (numpy only):
  - `host/beamform_test.py`, for recordings. Self-test: `python host/beamform_test.py --selftest` (18 checks, a few seconds).
  - `host/beamform_live.py` with `host/beamform_live.html`, the live view. Self-test: `python host/beamform_live.py --selftest` (25 checks).

**v1 (2026-12-13): live placement on our board.** See *Live view on our board (v1)* below: firmware 2.3.0 streams the radar
over USB to the PC, and positions are ranked by the beat regularity of our phase pipeline.

## What the test answers

| Question | Where in the report |
|---|---|
| Which range bin carries the pulse? | Best range bin; *Pulse-band SNR by range bin* |
| Which antenna is best, and does combining RX1–RX3 help? | Per-bin table; *Max-SNR beam (cross-validated)* and its gain over the best antenna |
| From which direction does the pulse arrive on each antenna pair? | *Angle, pulse band*; spatial spectra; angle per window |
| Is the board centred? (the paper's ±10° rule) | *Angle, paper's method* and *Angle, pulse band*, only after step 0 |
| Do more chirps per frame help? | *Chirp averaging*; *Noise in bin 1* |
| Heart rate from the best beam (a cross-check) | *Pulse, beam / RX3 (no circle fit)* |

**Pulse-band SNR** is the tool's own simple score: the mean power spectral density at 0.75–5 Hz divided by the mean at 20–90 Hz, in dB. Use it to compare antennas, beams and positions. It is not an absolute SNR (see *Noise* below).

**Antenna pairs:** pair A = RX1 vs RX3, pair B = RX2 vs RX3.

- The layout is from Vysotskaya et al. 2023 (Sensors 23, 4111), Fig. 13: TX upper-left, RX1 upper-right, RX2 lower-left, RX3 lower-right.
- The paper assumes the RX spacing is λ/2.
- Step 0 shows which board edge each pair runs along on our PCB, and the sign of the angle.

## What the rehearsal recordings already show (2026-12-11, uncalibrated)

Device checks on team members, 1–3 chirps, still arm. Moving windows and settling were left out by the tool.

| Recording | Best antenna (bin 1) | Beam, cross-validated | Beam gain | Pulse angle A / B | Beam HR | RX3 HR |
|---|---|---|---|---|---|---|
| `pcsync_20261211-103930` | RX2 22.8 dB | 25.4 dB | +2.6 dB | −8.7° / −25.4° | 79.0 bpm | 79.3 bpm |
| `rehearsal_mathu_2nd_2min` | RX3 18.7 dB | 21.6 dB | +2.9 dB | −4.2° / −15.6° | 62.6 bpm | 62.6 bpm |
| `rehearsal_mathu_sitting`, round 1 | RX1 24.6 dB | 27.5 dB | +2.9 dB | −8.6° / −27.7° | 67.0 bpm | 67.0 bpm |
| `fastw2b_3ch_02` | RX3 17.1 dB | 20.1 dB | +3.1 dB | −9.0° / −16.0° | 83.2 bpm | 83.2 bpm |
| `mathu_static20261212-111754` (eval kit, Radar Fusion GUI, 4 chirps) | RX2 17.3 dB | 18.6 dB | +1.3 dB | −19.5° / −43.7° | 58.9 bpm | 58.3 bpm |

- **Bin 1** (the first range bin after DC, as in the paper) is the best bin in every worn recording.
- **Combining the three antennas gains about +2.6 to +3.1 dB on our board** (+1.3 dB on the kit). The best single antenna changes between recordings: RX1, RX2 or RX3.
- **Heart rate:** beam and RX3 agree within 0.6 bpm in every recording.
  - `pcsync`: 79 bpm, close to the ~80 bpm that ECG, PPG and radar agreed on in the earlier check of this recording.
  - `fastw2b`: 83.2 bpm against 82.3 bpm from PPG PD1 (SQI 0.70; PD2 gave 64.6 bpm at SQI 0.54).
  - Correction: an earlier version of this table took the HR from the paper's circle fit. It showed RX3 failing (45.8 bpm on `pcsync`), but that was the fit, not the antenna (see *Caveats*).
- **The pulse angle is stable within a recording.** The interquartile range over 5-s windows is 1–4° on pair A. It is similar across recordings, but these are uncalibrated values. The kit's angles are from a different board and do not compare with ours.
- **The paper's raw-snapshot angle is not stable:** +8° to +73° on pair A. All slow-time samples go into it, so the static returns dominate: the board's own TX→RX leakage and the skin surface.
- **Noise:**
  - On our board, in bins 1–3, the 20–90 Hz band sits about 9 dB above the receiver (chirp-to-chirp) noise on RX1 and RX3, even on the table with no wrist (`chirp4ri_06`, which shows no pulse at all).
  - This part is the same in every chirp of a frame, so averaging the chirps of a frame gained only +0.2 to +0.5 dB at the wrist. On the kit's wrist recording the same averaging gained +5.3 dB.
  - In an empty bin (bin 40, about 1.1 m), averaging lowers the noise as expected: 4.6 dB with 3 chirps, 5.9 dB with 4.
  - The cause is the radar's power setting in our firmware; see the next section.

## Frame-level noise: cause found with the eval kit (2026-12-12)

The kit was lying still on the table, with our board's chirp settings: 4 chirps 1 ms apart, 200 frames/s, IF gain 18 dB, high-pass 20 kHz, TX power 10. Each run lasted 20 s. Between runs only the chip's power mode changed:

- between chirps (register PLL1_7);
- after each frame (register CCR1).

The kit's register list otherwise matched our firmware's, except the FIFO threshold and one bit of the unused sensor ADC.

| Setting on the kit (in run order) | Frame-level excess, bin 1, RX1/2/3 | Gain from averaging 4 chirps, bin 1 | Noise after averaging, bin 1 (dB re LSB²/Hz) |
|---|---|---|---|
| Kit default (SDK): idle between chirps, deep sleep after each frame | +0.2 / −0.1 / −0.1 dB | 6.1 / 5.8 / 6.1 dB | −35.6 / −35.8 / −35.9 |
| **Our firmware:** on between chirps, deep sleep after each frame | +7.2 / +6.2 / +7.7 dB | 0.8 / 0.8 / 0.7 dB | −30.7 / −30.5 / −30.5 |
| Kit default again | +0.4 / −0.1 / +0.0 dB | 5.4 / 5.4 / 5.7 dB | −35.6 / −35.2 / −35.8 |
| Always on (one run only; something moved near the kit) | +1.2 / +0.1 / +0.7 dB | 4.9 / 4.4 / 4.8 dB | −40.9 / −41.1 / −41.4 |
| *Our board (`chirp4ri_06`), our firmware, for comparison* | +9.3 / +0.3 / +8.8 dB | 0.4 / 5.2 / 0.6 dB | −29.0 / −43.3 / −30.5 |

White noise would give 0 dB excess and a 6.0 dB averaging gain. Recordings: `captures/evk_ab_sdk1_*`, `evk_ab_ours_*`, `evk_ab_sdk2_*`, `evk_ab_allon_*` and `evk_ab_sdk3_*`; the last two show motion at 10–30 cm.

- **Our firmware's setting reproduces our board's problem on the kit, and the kit's default removes it.** So the problem comes from the setting, not from our board's hardware.
- **Likely explanation** (from these numbers, not from Infineon documentation): each time the chip powers its PLL down and wakes up, the IF output gets a random offset that lasts until the next wake-up.
  - Our firmware wakes once per frame, so all 4 chirps share the offset and averaging cannot remove it.
  - The kit's default wakes before every chirp. The offsets are then independent and averaging removes them, but each single chirp is noisier in bins 1–3 (chirp-to-chirp noise −30 dB instead of −37 dB).
  - Always on has no wake-ups. One run gave a further 5 dB less noise in bins 1–2. Repeats were spoiled by movement near the kit, so this is unconfirmed.
- **For our board:** RX2 is already clean with the current setting (−43.3 dB). The kit's default might make RX2 worse while it fixes RX1 and RX3. Always on should help all three if the explanation is right.
  - Test both on our board before choosing: 20 s on the table each, with the same analysis.
  - That needs a firmware switch for the power mode, plus the matching change in `host/bgt60_config.py`, which checks the firmware's registers word by word. The switch is not written yet.

## Live view on our board (v1)

**Goal:** find, approximately, the place on the wrist where the radar gives the best pulse. Watch the pulse live, move
the board, compare, keep the best spot. A device check on a team member, not study data.

**Start** (board on USB, firmware_v2 2.3.0 or newer):

```
cd C:\Users\UNIWO\Firmware_test\firmware\firmware_v2
python host\beamform_live.py --stream
```

Open http://127.0.0.1:8765. Ctrl+C stops it; the board switches the radar off when the program closes the port.

- **Stream (firmware 2.3.0, `CMD_STREAM`):** radar only, straight to the PC over USB, nothing written to the flash. The
  radar runs the recording settings (4 chirps, 200 frames/s); 1 chirp of each frame is sent (~240 kB/s), because all 4
  (~0.93 MB/s) is too close to the limit of full-speed USB. Checked on the board: 200 frames/s, 0 gaps.
- **Per position:** move, hold still ~2 s, press **R** (restart window: the movement is thrown away), hold still until
  the pulse card shows **✓ clean** for a few seconds, type a name, press **M** (save position). **P** pauses the display.
  **Record** saves raw data on the PC (`captures/`).

**Processing.** Two waveforms side by side:

1. *Beam* (left from the paper's steps): band-pass 0.75–5 Hz, max-SNR combination of RX1–RX3, projected on the main
   I/Q axis, in LSB. Its score (pulse-band power over 20–90 Hz) is shown but **not used for ranking**: on 2026-12-13 it
   ranked the opposite side of the wrist best (largest swing, heart rate 63 against 82–88 everywhere else = movement).
2. *Basic processing* (our offline pipeline): Hann window + FFT per chirp, chirps averaged, unwrapped phase of one bin
   per RX, Butterworth band-pass (order 4, 0.75–5 Hz, zero-phase; numpy, same design as scipy's), in radians. Checked
   against the offline code on a kit recording: correlation 1.0000. Options: `--basic-bin` (fixed bin, default the
   best bin), `--basic-rx`, `--basic-band LO HI`, `--basic-order`.

**Ranking: beat regularity** of the basic-processing phase = autocorrelation peak at 45–180 bpm (1 = identical beats),
best RX. A reading is **clean** when the regularity is at least 0.5 over the 12-s window and in each half, both halves
give the same heart rate (±6 bpm), and no 1-s swing is over 3× the others. ★ = the most regular clean position;
readings that are not clean are saved but never ranked.

| Check of the ranking metric (12-s windows) | Regularity (median) | Clean windows | Heart rate |
|---|---|---|---|
| Our board, 200 frames/s, 1 chirp, H10 on the chest (`pcsync_20261211-103930`) | 0.63 | 47 % | clean windows vs H10: median error 1.1 bpm, all within 5 bpm |
| No wrist in front (3 eval-kit recordings) | 0.21–0.31 | 0 % | – |
| Eval kit on the wrist (`mathu_static`) | 0.83 | 100 % | – |
| Walking (`rehearsal_siva_walk`, round 1) | 0.67 | 57 % | steps repeat like beats |

**First use on the board (2026-12-13, 12 positions):** clean: P11 0.84 (★), P1 0.83 (the known good spot), P9 0.72;
the other 9 were not clean (mostly irregular); the opposite side was no longer ranked.

**Limits:** repeating movement (walking, tremor) can pass as clean, so place the board sitting still; readings near
0.5 flicker; 9 of 12 positions failed, either weak spots or a threshold too strict for our board (not settled). The
filter settings are assumed until they are matched to the offline `butterworth_filter`.

### v2 (2026-12-13): Polar H10 as the reference

```
python host\beamform_live.py --stream --h10
```

Wear the H10 (wet electrodes) and close the Polar apps on the phone. The laptop connects to it by itself and reconnects
if the link drops.

- **Heart-rate check:** the H10's heart rate over the same 12 s (mean of its R-R intervals) is compared with the radar
  heart rate. A reading is **clean only if they agree within ±5 bpm**, on top of the regularity rules. This rejects
  repeating movement (walking passed the regularity check alone). An RX that agrees with the H10 is preferred as the
  best RX. Saved positions get an H10 column.
- **Plots:** the H10 ECG over the last 8 s, on the same time axis as the radar waveforms (placed by the PC clock,
  about ±0.1 s: compare the rhythm, not exact timing); heart rate, radar vs H10, over the last 2 minutes.
- **Files** (`captures/beamform_live/`): `h10_rr_<session>.csv` (PC time, HR, R-R) and `h10_ecg_<session>.txt`
  (Polar Sensor Logger columns).
- The ECG needs a fresh Bluetooth pairing on every start (done by the script, as `h10_logger.py`; about 15 s).
  `--h10-no-ecg` uses the standard heart-rate service only (no pairing, no ECG plot).
- Checks: the laptop receives the H10 accelerometer at 201 Hz without gaps (`h10_logger.py`, 20 s) and ECG at
  130 Hz; live on the board, radar 59.8 vs H10 61.9 bpm (clean); self-test: a 75-bpm radar pulse is clean with H10 76
  and rejected with H10 95.

## Live view: find the position by wearing the eval kit

`host/beamform_live.py` updates a browser page every 0.5 s, using the last 12 s. The page shows:

- the pulse score of the best beam;
- the pulse direction on both antenna pairs;
- the beam's pulse waveform and heart rate;
- the static level by range bin.

It runs with the Infineon eval kit or replays a recording. The kit has the same chip as our board. The antennas are inside the chip package, so the antenna layout is the same too.

**Once per laptop:**

- Install the Python wheel from the Infineon Radar SDK download (`radar_sdk/python_wheels/`):
  `python -m pip install --no-deps --no-index <path to>\ifxradarsdk-3.6.4+4b4a6245-py3-none-win_amd64.whl`
- `python host/beamform_live.py --find-sdk` lists the wheels it finds on the laptop.

**Steps:**

1. Close the Radar Fusion GUI, which holds the kit's port, and plug in the kit.
2. Run `python host/beamform_live.py --check`.
   - Expect about 200 frames/s and `check: OK`.
   - If the kit is not found, add `--com COM6`, with the port number from Device Manager.
3. Run `python host/beamform_live.py`. The page opens at http://127.0.0.1:8765.
   - The default settings are our board's.
   - `--preset gui` uses the Radar Fusion GUI recording's settings instead: IF gain 23 dB, high-pass 80 kHz.
4. **Table check:** kit on the table with nothing in front. Expect a score of about 0–3 dB and the "weak or no pulse" warning.
5. **Optional, for absolute angles on the kit:**
   - Switch to *Reflector* mode and hold the plate 35 cm above the kit, as in step 0.
   - When the page no longer warns that the return is not steady, press *Save as 0° calibration*.
   - It is saved in `host/beamform_cal_evalkit.json`. It is valid only for the kit and these settings.
6. **Wrist** (a device check on a team member):
   - Seated, with the left forearm on the table, palm up.
   - The kit sits over the radial artery where the pulse is felt, antennas toward the skin, strapped. The paper used a 3 mm standoff.
   - Keep the arm still and don't talk.
   1. Type a label such as `P1` in the label box. Wait about 12 s for the window to fill, then press **M** (or Enter while in the label box) to mark the position. The label counts up after each mark: P2, P3, …
   2. Move the kit 2–3 mm and press **R**, which restarts the window so the movement is left out. Wait 12 s, then press **M**.
   3. Repeat around the pulse point, and once with the kit turned 90°.
   4. Mark the first position again at the end. The change shows how much the score moves when nothing changes; ignore smaller differences between positions.
7. **At the best position:** record 60 s with the page's *Record* button.
   - The recording goes to `captures/<name>_<date-time>/` in our capture format.
   - Run `python host/beamform_test.py captures/<name>_<date-time>` for the full report.
   - The marks are saved in `captures/beamform_live/`; the page also has a *Marks CSV* link.
8. Write down where the best position is on the wrist, measured from the wrist crease and from the edge of the radius bone, and which way the kit faced. Then confirm it on our board with step 2.

**Reading the page:**

- Higher score is better.
- Below 6 dB the page warns that there is little or no pulse. Below 0.5 coherence it warns that the direction means little.
- Without a calibration, compare directions between positions only.
- `python host/beamform_live.py --replay captures/<recording>` plays back any recording, from our board or from the kit, at real speed.

## Equipment

For the steps with our board (0–2):

- [ ] Board with the current firmware (`python host/fw2.py info`: write down the build and the chirps per frame), USB-C cable, laptop with this repository
- [ ] Flat metal plate, about 10 × 10 cm or larger (an aluminium sheet or a baking tray). A corner reflector is better if you have one.
- [ ] Something non-metal to hold the plate 30–40 cm above the board (a cardboard box, books), and a tape measure
- [ ] A marker for the board, and a sheet to note recording number → position

**Recording commands for all steps:** `--sensors radar+imu`, because the PPG is faulty (no ACK at 0x6A, 2026-12-12). Use `--no-wait`, because at 4 chirps live USB streaming stops the USB link. Collect after each step, so the recording numbers start at 01 again.

## Step 0: reflector calibration (once per board, again after any radar setting change)

1. Put the board flat on a wooden or plastic table, antennas up, with nothing else within about 1 m above it.
2. **0°:**
   - Hold the plate flat and centred over the radar chip, 35 cm above it, facing it. Keep hands away.
   - Run `python host/fw2.py start --seconds 20 --sensors radar+imu --no-wait`, then wait 25 s.
3. **±30°:**
   - Make four more 20-s recordings, keeping the 35 cm height. Shift the plate 20 cm sideways and tilt it to face the chip (tan 30° × 35 cm ≈ 20 cm).
   - The four positions: along the board's long edge one way, then the other; along the short edge one way, then the other.
   - Write the order down.
4. Run `python host/fw2.py collect --name bfcal_` and answer `y` to erase once the checks pass. Recording 01 is the 0° one.
5. Save the calibration:
   - Run `python host/beamform_test.py --reflector "captures/bfcal_01_*" --save-cal`.
   - Check the output:
     - The *strongest bin* should match the plate distance: bin 11 = 30 cm, 13 = 35 cm, 15 = 41 cm.
     - It should be at least 15 dB over the median.
     - The 1-s phase spread should be under about 2°, and the static fraction above 0.9.
   - Otherwise fix the setup and repeat. The calibration is saved in `host/beamform_cal.json`.
6. Read the ±30° recordings:
   - Run `python host/beamform_test.py --reflector "captures/bfcal_0[2-5]_*"`.
   - Each one should read about ±30° on one pair and about 0° on the other. This shows which board edge pair A and pair B run along, and which direction is +.
   - Mark the axes on the board and write them in this file.
   - If the readings are clearly larger or smaller than 30°, the RX spacing is not λ/2. Note the ratio.

## Step 1: noise floor (table)

1. Put the board flat on the table, antennas up, nothing above it, and nobody touching the table.
2. Run `python host/fw2.py start --seconds 60 --sensors radar+imu --no-wait`. Wait 65 s, then run `python host/fw2.py collect --name bfnoise_`.
3. Run `python host/beamform_test.py "captures/bfnoise_01_*"`.
   - Expect a pulse-band SNR of about 0–1 dB and a pulse coherence under 0.1: there is no pulse.
   - This is the baseline for step 2. It also gives the frame-level noise on the table.

## Step 2: wrist scan (device check on a team member)

Left wrist, palm up, forearm resting on the table. Fit the board over the radial artery where the pulse is felt, with the strap on the same hole each time. Keep the arm still and don't talk.

| Rec | Position |
|---|---|
| 01 | P1: centred on the pulse point |
| 02 | P2: 3 mm toward the thumb |
| 03 | P3: 3 mm toward the little finger |
| 04 | P4: 5 mm toward the hand |
| 05 | P5: 5 mm toward the elbow |
| 06 | P6: centred, board turned 90° |
| 07 | P7: centred again (repeatability) |

1. For each position:
   - Run `python host/fw2.py start --seconds 40 --sensors radar+imu --no-wait`.
   - Wait 45 s; `python host/fw2.py status` shows whether it has finished.
   - Move the board to the next position.
2. Run `python host/fw2.py collect --name bfwrist_`. Recordings 01–07 are P1–P7.
3. Run `python host/beamform_test.py "captures/bfwrist_*"`.
   - The reports are in `captures/beamform/` as `.html` (open in a browser) and `.json` files.

## Reading the results

- **Placement score:** use *Max-SNR beam (cross-validated)*; higher is better.
  - P1 vs P7 shows how much the score changes when nothing changes. Treat smaller differences between positions as no difference.
- **Best range bin:** expect bin 1. If a position gives bin 2 or 3, the board sits higher above the skin.
- **Pulse angle:**
  - Look at how it moves between P1–P5. A consistent shift with position makes it a usable placement indicator.
  - P6 should swap or mirror the pair A and pair B angles.
  - After step 0 the tool also applies the paper's ±10° rule. Read it with the caveats below.
- **Coherence** (per-bin table) near 1 means one pulsing source dominates the pair. Below about 0.5 the angle means little.
- **Notes:** check them for motion, settling segments left out, and missing calibration.
- **Heart rate:** a cross-check, not the target of this test. It comes from the pulse waveform without a circle fit; beam and RX3 agree in every rehearsal recording (see the table above).

## Caveats

- **The wrist angle is a placement indicator, not a geometric angle:**
  - The wrist is a few millimetres from the antennas, in the near field of the array.
  - Its return lies inside bin 0. The chip's IF is real-valued, so the mirror frequency mixes into bin 1 and shifts the pair phase.
  - In the tool's self-test example (a target 3 mm away), the error reaches about 27°, depending on the target's phase.
  - Compare angles between positions of the same board. Use the ±10° rule only with care.
- **Before step 0 the angles include the RX phase offsets.** The calibration is valid only for that board and those radar settings (frequency range, IF gain, high-pass).
- **About the paper:**
  - Its Eq. 18, as printed (denominator a_projᴴR⁻¹a_proj), has its *minimum* at the source; the self-test shows this.
  - The tool uses the weight from its Algorithm 2: w = R⁻¹a_proj / (aᴴR⁻¹a).
  - With two antennas and one dominant return, Bartlett, MVDR and ESBM peak at the same angle. ESBM only narrows the peak.
- **The paper's circle-fit displacement (µm) is unreliable at the wrist:**
  - The 1-s Taubin fits wander. Their centres spread 4 to 2190 times the fitted radius in every recording, so the reports mark the µm values as unreliable.
  - The tool takes the pulse waveform and heart rate without a circle fit: band-pass 0.75–5 Hz, then project the I/Q samples onto their main axis. 91–99 % of the pulse lies on that one axis.
  - The waveform is in ADC units (LSB), not µm.
  - The circle fit is kept for comparison, with three deviations from the paper:
    - the median of the last 30 fits instead of the mean;
    - a zero-phase FFT band-pass instead of the Butterworth;
    - segments with motion or settling are left out of the spectra.
- **All results here are device checks on one board and a few recordings.**
