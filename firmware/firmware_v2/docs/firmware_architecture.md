# Firmware v2 architecture

Overview of how the firmware in `src/` and `usb/` is organised. Each source file has a header comment with the
details and the datasheet references; `doxygen Doxyfile` builds the API documentation from them.

## Hardware

STM32H743VIT6 (Cortex-M7, 400 MHz) on the FYP_RADAR board:

| Device | Part | Bus | Driver |
|---|---|---|---|
| 60 GHz FMCW radar | Infineon BGT60TR13C | SPI1, 25 MHz, DMA (through level shifters U5/U6) | `bgt60.c`, `bgt60_cfg.c`, `radar.c` |
| PPG front end | Maxim MAX86174A | I2C2, 400 kHz (through TXS0104E) | `ppg.c`, `max86174_port.c`, `lib/max86174-stm32` |
| IMU | Bosch BMI270 | I2C1, 400 kHz | `imu.c`, `bmi270_config.c` |
| NAND flash, 512 MB | Winbond W25N04KV | SPI2, 25 MHz, polled | `w25n.c`, `flashlog.c` |
| USB device | OTG2_FS (CDC-ACM virtual COM port) | PA11/PA12 | `usb/` |
| Supply monitor | ADC3 VREFINT + PVD | internal | `vmon.c` |

## Modules

| File | Role |
|---|---|
| `main.c` | Start-up, 10 Hz heartbeat, cooperative main loop, PERF report |
| `app.c` / `app.h` | Recording controller: PC recording, live stream, battery session state machine, status light |
| `app_config.h` | All compile-time settings, checked with `_Static_assert` |
| `cmd.c` / `cmd.h` | Host -> device commands; system-bootloader entry |
| `transport.c` / `protocol.h` | Packet framing, CRC-32, 64 kB USB TX ring |
| `log.c` | `log_printf()` -> PKT_LOG packets |
| `flashlog.c` | Flash recorder (RAM ring -> NAND), stored-data scan, dump, erase |
| `w25n.c` | W25N04KV commands |
| `radar.c` | Radar frame acquisition (IRQ queue, DMA double buffer, PKT_RADAR) |
| `bgt60.c` | BGT60TR13C register access, run control, DMA burst read |
| `bgt60_cfg.c` | Radar settings -> register list (C twin of `host/bgt60_config.py`) |
| `ppg.c` | PPG probe, configuration, FIFO streaming (PKT_PPG), status light |
| `max86174_port.c` | I2C transport for the MAX86174 library, with read-back check |
| `imu.c` | IMU probe, config-file load, streaming (PKT_IMU) |
| `tap.c` | Tap-gesture detector (C twin of `host/tapdetect.py`) |
| `vmon.c` | 3V3 rail measurement and PVD |
| `clock.c` | 400 MHz system clock from the 25 MHz crystal, HSI48 + CRS for USB |
| `timebase.c` | TIM2: shared 1 MHz timestamp |
| `stm32h7xx_it.c` / `fault.h` | Interrupt handlers, fault capture |
| `usb/usbd_cdc_if.c` | CDC interface: TX for the transport, RX for the commands |
| `usb/usbd_conf.c` | USB library <-> HAL PCD glue, FIFO sizes |

## Data path

```
 sensor IRQ ──> EXTI handler: TIM2 timestamp, flag / queue entry (radar: start the SPI DMA burst)
                     │
                     v
 main loop: radar_poll / ppg_poll / imu_poll  ── read the data, build the packet payload
                     │
                     v
            transport_send(type, t_us, payload)  ── header + payload + CRC-32
                │                          │
                v                          v
   USB TX ring (64 kB, AXI SRAM)   flash ring (128 kB, AXI SRAM, only while recording)
                │                          │
   transport_poll -> CDC -> PC     flashlog_poll -> W25N04KV pages (erased guard block ahead)
```

- All packets carry the TIM2 time of the moment the data was captured, so every stream shares one clock.
- The flash holds exactly the bytes sent over USB, so a flash dump (`PKT_FLASH`) is decoded by the same parser
  (`host/fyp_proto.py`) as a live capture.
- A full ring drops the packet and counts it; the per-type sequence number still advances, so the host sees the gap.

## Main loop

The firmware has no RTOS. `main()` calls every module's non-blocking poll function once per pass:

1. heartbeat packet every 100 ms
2. `transport_poll()` (USB), then the port open/close events
3. `radar_poll()`, `ppg_poll()`, `imu_poll()`
4. `flashlog_poll()`: the recorder runs for at most 1 ms per pass
5. `app_poll()`, `cmd_poll()`, `app_idle()` (WFI while only the IMU is recorded)
6. PERF report once per second while recording

## Interrupts

| Interrupt | Priority | Handler work |
|---|---|---|
| DMA1 stream 0/1, SPI1 | 2 | radar burst complete -> mark the buffer ready, start the next queued read |
| EXTI0 (PB0, radar IRQ) | 3 | queue the edge time, start a read if the SPI is free |
| EXTI9_5 (PB7, IMU INT1) | 4 | store the data-ready time |
| EXTI15_10 (PE15, PPG INTB) | 4 | store the frame-ready time |
| OTG_FS (USB) | 5 | USB stack; TX complete -> `transport_tx_done()`, RX -> `cmd_rx()` |
| SysTick | 15 (`TICK_INT_PRIORITY`) | 1 ms HAL tick |

HardFault, MemManage, BusFault and UsageFault store the faulting PC/LR and the fault status registers in `g_fault`
and halt (the board has no UART or debug LED).

## Memory

| Region | Contents |
|---|---|
| Flash (2 MB) | code, constants, `.data` initial values |
| DTCM (128 kB) | `.data`, `.bss`, stack, `.noinit` (bootloader request flag) |
| AXI SRAM (512 kB), `.dma_buffers` | radar frame buffers (2 x 24 604 B) and burst command (24 580 B), USB TX ring (64 kB), flash ring (128 kB) |

The D-cache stays off, so the DMA buffers need no cache maintenance.

## Operating modes

At power-up, `app_boot()` waits up to `APP_USB_DETECT_MS` (5 s) for USB enumeration:

- **PC mode** (enumerated): the sensors stay off until a command arrives. `start` / `stop` make a flash recording,
  `stream` starts the live radar view, `dump` / `erase` read and clear the flash, `session` / `tap` run a battery
  session as a bench test.
- **Battery mode** (no PC, `APP_FIELD_MODE` != 0): one session per power-up, then Stop mode.

Timed session (`APP_FIELD_MODE 2`, default):

```
WAIT (120 s, sensors off) -> MAIN = sync_start (30 s) + activity (480 s) + sync_end (30 s), all sensors,
PHASE log lines at the boundaries -> CLOSING (flush) -> Stop mode
```

Tap session (`APP_FIELD_MODE 1`):

```
ARMED k -> (3 taps) -> SETTLE (10 s) -> ROUND k (radar + PPG, 120 s) -> ARMED k+1 ... ARMED end -> (3 taps) -> CLOSING
```

Errors (sensor or flash fault, low supply) close the session first, so the data so far is kept; the status light
then blinks the error for `APP_ERROR_HOLD_S` before Stop mode.

## Packets and commands

Device -> host (`protocol.h`): `PKT_HEARTBEAT` 1, `PKT_LOG` 2, `PKT_RADAR` 3, `PKT_PPG` 4, `PKT_IMU` 5, `PKT_FLASH` 6.

Host -> device (`cmd.h`): `CMD_INFO` 0x40, `CMD_PPG_CFG` 0x41, `CMD_BOOTLOADER` 0x42, `CMD_FLASH_INFO` 0x43,
`CMD_REC_START` 0x45, `CMD_REC_STOP` 0x46, `CMD_FLASH_DUMP` 0x47, `CMD_STATUS` 0x48, `CMD_FLASH_ERASE` 0x49,
`CMD_SESSION` 0x4A, `CMD_TAP` 0x4B, `CMD_STREAM` 0x4C.
