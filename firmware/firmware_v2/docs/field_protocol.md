# Field protocol: static, walk and run recordings

**Status (2026-12-11):** this is a draft protocol, not yet rehearsed.

- **Ethics:** no subject data may be collected before the ethics approval arrives (second review pending). The approved protocol must cover the walking route, running, the Omron readings and the 12-minute recordings.
- **Rehearsals:** a rehearsal on a team member is a device check, not study data.

## Design

| | |
|---|---|
| Subjects | 4, with IDs S01–S04 (no names in any file or folder) |
| Activities | static → walk → run, 8 min each, **in this order for every subject** |
| Device | board on the wrist: radar + PPG + IMU, battery powered |
| Reference | Polar H10 chest strap (ECG + accelerometer + HR), logged with Polar Sensor Logger on the phone |
| Blood pressure | Omron BP4350 on the **other** wrist, before and right after every activity |
| Control | the battery plug only: **one plug-in = one recording = one activity** |
| Sync | footsteps: a ~1 min sync walk in the IMU-only phases, plus the steps of walk / run (`host/sync_motion.py`). Nothing touches the device. |

**Firmware:** v2 timed mode, **2 + 8 + 2 min** (`APP_TIMED_PRE_S 120`, `APP_TIMED_REC_S 480`, `APP_TIMED_POST_S 120`). Use one build for all 4 subjects, and write its version on every sheet.

## Equipment

- [ ] Board in its enclosure and strap, with the firmware above (check with `python host/fw2.py info`)
- [ ] Charged battery (plus a spare if you have one)
- [ ] Polar H10 with strap; water to wet the electrodes
- [ ] Android phone with Polar Sensor Logger:
  - ECG and ACC (200 Hz) on, plus HR;
  - battery optimisation off for the app;
  - an armband or pocket, so the phone can go with the subject.
- [ ] Omron BP4350, its clock set to the phone's time
- [ ] Laptop with this repository, and a USB-C cable
- [ ] Printed session sheets (end of this file), a pen and a stopwatch
- [ ] Route: a loop passing a **base** with a chair and a table.
  - Measure the length once; the same loop is used for every subject.
  - A short loop (1–2 min of walking) keeps the walk back to the base short.

## One recording (12 min, the same for every activity)

| Board time | Green LED | Static | Walk / run |
|---|---|---|---|
| before | — | Seated at the base. **New H10 log.** **Omron 1** (seated, wrist at heart level). Note the phone time. | At the base. **New H10 log.** **Omron 1** (seated). Note the phone time. |
| 0:00 | off for 5 s, then 1 blink every 2 s | Plug in the battery. Note the phone time. | Plug in the battery. Note the phone time. |
| 0:10–1:10 | 1 blink every 2 s | **Sync walk**: about 1 min of normal walking, then sit down | **Sync walk**: about 1 min, ending at the route start |
| 1:10–2:00 | fast flicker in the last 10 s | Seated, forearm resting on the table, still, no talking | Standing still at the start |
| 2:00–10:00 | **steady** | **8 min static**, as above | **8 min walking / running** on the loop at a steady pace. Count the laps. |
| 10:00–12:00 | 2 blinks every 2 s | **Omron 2** right away (seated), then a 1-min **sync walk** | Stop, walk back to the base, sit, **Omron 2** right away. Note the phone time. |
| 12:00 | **off** | Unplug the battery, **then** stop the H10 log | Unplug the battery, **then** stop the H10 log |

- The activity starts when the LED goes **steady** and ends when it changes to **2 blinks**. A stopwatch started at the plug-in helps: steady at 2:00, end at 10:00, off at 12:00.
- The H10 log must run **before** the plug-in and **until after** the LED goes off. `sync_motion.py` needs it to cover the whole recording.
- The sync walks give `sync_motion.py` the clock offset and drift. Without any movement, a static recording cannot be aligned to the H10.
- Walking and running pace: proposed as a comfortable walk and an easy steady jog, chosen by the subject and kept for all 8 min. Use the pace stated in the ethics application if it gives one. Laps × loop length gives the speed.

## One subject (about 1 h 15 min)

1. **Setup (15 min):**
   - Note the ID, date and wrist on the sheet. The wrist and strap hole are the same for every subject.
   - Wet the H10 electrodes and fit the H10.
   - Fit the wristband and photograph its position.
   - The subject sits for at least 5 min.
2. **Recording 1: static.** Follow the table above.
3. **Recording 2: walk.** Wait for the LED to go off, unplug, and wait 5 s. Start a new H10 log, take Omron 1, plug in.
4. **Recording 3: run.** Same as recording 2.
5. **Don't refit the wristband** between a subject's recordings. If it has to be refitted, note it.
6. **After the subject:** see [Data](#data-after-every-subject).

**If something goes wrong:** see "When something goes wrong (timed mode)" in [../README.md](../README.md). The common cases:

| What you see | What to do |
|---|---|
| 10 Hz flicker around 2:00 (PPG or radar did not start) | Unplug, wait 5 s, start a new H10 log, redo the activity |
| Slow blink (low battery) | The recording was ended and saved. Charge or swap the battery, then redo the activity. |
| 10 Hz flicker right after plug-in | The flash is probably full: run `collect` |
| H10 log stopped during a recording | Redo the recording |

Mark every redo on the sheet. Redone recordings stay in the flash and are not deleted.

## Data (after every subject)

1. Connect USB-C to the laptop (the battery may stay connected). Run `python host/fw2.py collect --name S01_`.
   - It reads, verifies and builds `captures/S01_NN_session_<time>/` for each recording, then **asks** before erasing.
   - Erase only after the summary shows every recording without problems.
   - 3 recordings are about 375 MB of the 512 MB flash, so collect after every subject.
2. Copy the H10 files (ECG, ACC, HR for each recording) from the phone to the laptop. Match them to the recordings by the plug-in phone time.
3. For each recording:
   `python host/sync_motion.py captures/<S01 recording folder> --acc <ACC file> --ecg <ECG file> --hr <HR file>`
   - It must print **USABLE** and `clock: offset + drift`.
   - `offset only` means one sync walk was missed (fine for HR): note it.
   - `NOT RELIABLE` means redo the recording while the subject is still there.
4. Optional PPG check: `python host/ppg_quality.py captures/<S01 recording folder>`.

## Rehearsal (before the first subject)

Run the whole protocol once on a team member (a device check, not study data), then do the Data steps. Check:

- 3 recordings, each with an 8-min main part. The `collect` summary shows `rounds 1/1` and `end: time` for each, with no problems listed.
- `sync_motion.py`: USABLE and `offset + drift` on all 3; drift within ±300 ppm; residual a few tens of ms at most.
- The PPG during walking and running: the share of saturated samples (FIFO tag 14) in `ppg_quality.py`. If running saturates badly, settle the PPG settings now, not between subjects.
- The battery voltage (`PWR vdda_mv` in `session.json`) at the end of the third recording.
- How long one subject really takes.

---

## Session sheet

**Subject ID:** ______  **Date:** __________  **Experimenter(s):** ______________________

**Wrist:** L / R  **Strap hole:** ____  **Photo taken:** ☐  **Firmware (`fw2.py info`):** __________

**Loop length:** ______ m  **Phone:** ______________  **Omron clock set to phone:** ☐

| # | Activity | H10 log started (phone time) | Omron 1 (sys/dia/pulse, phone time) | Plug-in (phone time) | LED steady at 2:00 ☐ | Laps | Omron 2 (sys/dia/pulse, phone time) | Sync walks start / end ☐ ☐ | LED off, unplugged ☐ | H10 log stopped (phone time) | Notes / redo |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | static | | | | | — | | | | | |
| 2 | walk | | | | | | | | | | |
| 3 | run | | | | | | | | | | |
| | (redo) | | | | | | | | | | |

**After the subject:** `collect --name ____` done ☐  Recordings found: ____  Erased ☐  H10 files copied ☐

| # | Capture folder | `sync_motion.py` (USABLE? clock? drift ppm) | Notes |
|---|---|---|---|
| 1 | | | |
| 2 | | | |
| 3 | | | |
