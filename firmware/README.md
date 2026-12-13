# Firmware design

Working area for the application firmware design (STM32H743VIT6 + BGT60TR13C radar, MAX86174A PPG,
BMI270 IMU, W25N04KV SPI NAND).

The bring-up firmware at the repository root (`src/`, `usb/`, `CMakeLists.txt`) is the verified
reference for drivers, pin map and timings; reuse it from here rather than re-deriving register values.

| Folder | What |
|---|---|
| [`firmware_v1/`](firmware_v1/) | record radar + PPG + IMU to the flash; one timed battery recording per power-up (tested 2026-11-23) |
| [`firmware_v2/`](firmware_v2/) | 3 tap-started rounds per power-up, IMU recorded throughout, Polar H10 tap sync, supply monitor |

