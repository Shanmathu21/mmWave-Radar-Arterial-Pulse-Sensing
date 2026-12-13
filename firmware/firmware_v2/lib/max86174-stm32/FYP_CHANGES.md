# max86174-stm32 in firmware_v2

Upstream: https://github.com/19-FYP-2023/max86174-stm32, commit `e4049b00a66949896ed1bdd23631504b37e447db`
(8 Nov 2026), MIT licence (`LICENSE`, kept unchanged). Authors: Supun Kuruppu and Dakshina Tharindu (19-FYP-2023).

## Changes to the upstream files

The only change is in `Src/max86174.c`: the six SPI transport functions at the end of the file are wrapped in
`#ifndef MAX86174_EXTERNAL_TRANSPORT ... #endif`:
- `max86174_spi_update_zeros_of_byte_with_feedback`
- `..._update_ones_...`
- `..._write_byte_with_feedback`
- `..._write_byte`
- `..._read_byte`
- `..._read_bytes`

Everything else is byte-for-byte upstream, including the CRLF line endings.

## How firmware_v2 uses it

- **Transport.** The board wires the MAX86174A for **I2C** (CSB/I2C_SEL = 1V8, address 0x6A), and the library only
  speaks SPI. `src/max86174_port.c` defines `MAX86174_EXTERNAL_TRANSPORT` and implements the six functions on I2C2
  (`HAL_I2C_Mem_Write/Read`). The function names still say `spi`. `write_byte_with_feedback` always reads the register
  back and compares the defined bits; `ppg_start()` reports the count as `readback-mismatch=N`.
- **Debug UART.** The library's debug messages go to a UART; this board has no debug UART. The HAL UART *header* is
  enabled for the `UART_HandleTypeDef` type only. `max86174_port.c` defines a do-nothing `HAL_UART_Transmit()`, so a
  NULL UART handle is safe. If the HAL UART driver (`stm32h7xx_hal_uart.c`) is ever added to the build, remove that stub.
- **Compile definitions** (CMakeLists.txt): `MAX86174_HAL_HEADER="stm32h7xx_hal.h"` and `MAX86174_EXTERNAL_TRANSPORT`.
- **Functions used.** `src/ppg.c` configures the chip with the library's register functions (MEASx fields, system
  configuration, PD bias, pin configuration). It keeps its own interrupt / FIFO / timestamp path, which is tested with
  0 gaps; the library's FIFO functions are not used.

## Things to know when calling the library

- **LED names.** The `..._to_ir / _to_green / _to_red` helpers name the LED *driver pins* after the upstream board:
  `to_ir` = LED1_DRV, `to_green` = LED2_DRV, `to_red` = LED3_DRV. On **our** board only the green emitter is wired,
  and it is on **LED1_DRV**, so green on our board is selected with `..._to_ir`.
- **Frame rate.** `max86174_set_frame_rate()` truncates `32768 / rate` (200 Hz -> divider 163 -> 201.0 Hz). `ppg.c`
  writes FR_CLK_DIV directly instead.
- **Decimation helpers.** `max86174_meas_set_sinc3_decimation_filter()` / `..._second_order_...` also force TINT = 3.
  `ppg.c` sets the SINC3 bit on its own.
- **Unchecked input.** Some error branches call `HAL_UART_Transmit(uart_ptr, ...)` without checking the feedback flag;
  with our stub that is harmless. `ppg_set_cfg()` range-checks every field before the library sees it anyway.
