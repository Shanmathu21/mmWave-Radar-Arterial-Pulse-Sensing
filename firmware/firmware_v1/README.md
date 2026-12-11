# Firmware v1

Records **raw radar (BGT60TR13C) + PPG (MAX86174A) + IMU (BMI270)** with one shared microsecond timestamp
into the board's **W25N04KV flash**, and reads it back to the laptop over **USB**.

- Sensors are **off** after power-up (radar TX off, PPG LED off).
- `start` records for **30 s** by default (or the time you give); `stop` ends it earlier.
- All data goes to the flash; `dump` reads it back and builds `.npy` / `.csv` files.
- Settings are fixed in the firmware: edit [`src/app_config.h`](src/app_config.h), rebuild, flash.

## Battery recording (field use)

> **Never connect USB-C and the battery at the same time.** The board has no charger or power-path circuit
> (3.7 V 380 mAh LiPo). Always unplug one before plugging the other.

1. Flash the firmware over USB-C (below), then unplug USB-C.
2. Plug in the battery. The board starts by itself:

   | Green LED | Meaning |
   |---|---|
   | short blink every 2 s | setup time (60 s): put the board on the wrist, settle |
   | steady | recording (120 s): radar + PPG + IMU, keep still |
   | off | done: everything is off and the MCU sleeps (Stop mode) - **unplug the battery** |
   | fast blinking | error (flash full or a sensor did not start) - unplug, then check with `fw1.py collect` |

   Total ~3 min 10 s from plugging in. Unplugging early only shortens the recording; the data written so far
   is kept (at most the last ~0.5 s is lost).
3. Later: plug in USB-C (battery unplugged) and run `python host/fw1.py collect`. It reads every recording on
   the flash, checks it (all pages, CRC, ECC, saved file re-read), builds one folder per recording, and then
   **asks** before erasing the flash.

How the board decides: if a PC sets up the USB connection within 5 s of power-up it is in **PC mode** and never
records on its own; otherwise (battery, or a phone charger) it runs the battery sequence. Recordings are
**appended** - a new one never overwrites an older one; about 14 two-minute recordings fit. Times are set in
`src/app_config.h` (`APP_FIELD_SETUP_S`, `APP_FIELD_REC_S`).

## PC commands

From this folder (`firmware/firmware_v1`), board on USB-C (battery unplugged):

| Command | What it does |
|---|---|
| `python host/fw1.py collect` | read all recordings, verify, save, then ask to erase the flash |
| `python host/fw1.py dump` | read all recordings (no erase) |
| `python host/fw1.py status` | mode, recording state, recordings stored, free space |
| `python host/fw1.py info` | firmware version and the compiled-in settings |
| `python host/fw1.py start [--seconds 60]` | record from the PC (default 30 s; Ctrl+C stops early); appended |
| `python host/fw1.py stop` | end a PC-started recording early |
| `python host/fw1.py fieldtest --setup 10 --seconds 20` | bench test of the battery sequence over USB; the board ends asleep (USB disappears) - replug |

Output: `captures/rec_<date-time>/`
- `RadarIfxAvian_00/radar.npy` (frames, RX, chirps, samples; Infineon Radar Fusion GUI layout) + `config.json`
- `Max86174_00/ppg.npy`, `ppg.csv` (PD1, PD2 raw counts) + `config.json`
- `Bmi270_00/imu.npy` (raw) + `imu.csv` (g, deg/s, degC) + `config.json`
- `*_timestamps_us.npy`: same MCU 1 MHz clock for all three sensors
- `fyp_capture_info.json`: integrity counters (gaps, FIFO errors, CRC) and all firmware log lines

Erasing: only `collect` erases, only after you confirm, and only the blocks it has just read and verified
(the board refuses if anything was recorded after that read). Factory-bad blocks are never erased.

## Changing settings

1. Edit `src/app_config.h` (every value has its allowed range written next to it).
2. Build:
   ```
   cmake -S . -B build -G Ninja -DCMAKE_TOOLCHAIN_FILE=<abs path>/cmake/arm-none-eabi.cmake -DFYP_THIRD_PARTY=<path>/third_party
   cmake --build build
   ```
3. Flash over USB (no button needed while v1 or the bring-up firmware is running):
   `python host/flash.py --dfu`
4. `python host/fw1.py info` shows the settings now in the board.

Out-of-range values stop the build (`_Static_assert`). Values that are only checkable at run time (radar timing,
FIFO size, flash data rate, recording length vs flash size) make `start` answer `REC refused: ...` with the reason.

## Third-party libraries

Not stored here. `FYP_THIRD_PARTY` must point at a folder with these clones (the tested commits):
`cmsis-core` 01d1814, `cmsis-device-h7` 277b283, `stm32h7xx-hal-driver` 65e5c7e, `stm32-mw-usb-device` 6ca0212
(github.com/STMicroelectronics), `bmi270-api` 41129fc (github.com/boschsensortec/BMI270_SensorAPI).

## How it works

```
 Radar --IRQ--+
 PPG   --IRQ--+--> timestamp (TIM2, 1 MHz) --> packet (type, seq, t_us, data, CRC32) --> 128 kB RAM ring --> NAND
 IMU   --IRQ--+                                         |
                                                        +--> USB (live copy, dropped if nobody reads)
```

- `src/app.c`: start/stop, time limit, data-rate and flash-size checks, writes the `CFG` lines into each recording.
- `src/flashlog.c`: NAND recorder (erase ahead, page programming, bad-block skip, P-/E-FAIL handling) and dump.
- `src/radar.c`, `ppg.c`, `imu.c`: sensor drivers from the bring-up firmware (repository root), unchanged except
  that the IMU rate/ranges are now parameters.
- `src/cmd.c`: USB commands (start, stop, status, info, dump, flash_info, bootloader).

## Board test results (2026-11-23)

| Test | Result |
|---|---|
| PC mode detection after flashing / replug | PASS (after the USB fix: no WFI during detection, ULPI sleep clock off) |
| 10 s recording from the PC | PASS: radar 300 frames (30 fps), PPG 645 (64.3 Hz), IMU 1008 (100.6 Hz), 0 gaps |
| Battery sequence on USB power (`fieldtest`, 10 s + 20 s) | PASS: radar 599, PPG 1287, IMU 2014, 0 gaps, 0 dropped bytes; Stop mode entered (USB gone) |
| Append-only flash, `collect` read-back | PASS: 7 recordings kept in order, 20914 pages read, 0 lost on USB |
| Real battery run (3.7 V 380 mAh LiPo) | PARTIAL: first ~99 s perfect; last ~13 s had 1592 pages with uncorrectable ECC errors (blocks 553-577, getting worse toward the end); battery unplugged at ~113 s |

Open issue: the late ECC errors in the battery run are most likely the supply sagging below what the NAND needs
(W25N04KV 2.7 V min) while the MCU kept running. Planned: supply monitor (PVD) to stop the recording cleanly
and refuse to start on a low battery. Until then: use a fully charged battery and wait ~3.5 min before unplugging.
