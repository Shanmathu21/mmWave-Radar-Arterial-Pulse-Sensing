# Coding style: firmware_v2

These rules apply to our own code: the firmware in `src/` and `usb/`, and the host scripts in `host/`. Vendor and
generated files keep their original layout (see the end of this file).

## C firmware

### Formatting

Formatting is done by `clang-format` with the repository's `.clang-format` file. Do not format by hand.

```
clang-format -i src/<file>.c src/<file>.h                  # format files in place
clang-format --dry-run --Werror src/*.c src/*.h usb/*.c usb/*.h   # check only
```

The configuration gives:
- 4-space indentation, no tabs, at most 120 columns.
- Function bodies open on their own line; `if` / `for` / `while` / `switch` open on the same line (K&R).
- Braces on every block, including one-line `if` bodies.
- One statement per line.
- Includes are not re-sorted (with the HAL headers, include order can matter).
- Comments and string literals are not re-wrapped: long log formats are split by hand into adjacent literals.

`clang-format` 18 or newer reads `.clang-format-ignore`. It can be installed with `pip install clang-format`.

### Naming

| Item | Rule | Example |
|---|---|---|
| Public function | `module_verb[_object]`, lower case | `radar_start()`, `flashlog_rec_stop()` |
| File-local function | `static`, lower case, no module prefix needed | `kick()`, `rec_poll()` |
| Global variable (external linkage) | `g_` prefix | `g_radar`, `g_ppg_cfg` |
| File-local variable | `static`, descriptive lower case | `frame_buf`, `rec`, `sess` |
| Macro, enum constant | upper case with a module prefix | `W25N_PAGE_SIZE`, `PKT_RADAR`, `CMD_STREAM` |
| Type | lower case, `_t` suffix | `radar_cfg_t`, `pkt_hdr_t` |
| Compile-time setting | `APP_` prefix, in `app_config.h` only | `APP_RADAR_CHIRPS` |

Register addresses, opcodes and bit fields get named constants (`BMI270_REG_PWR_CTRL`, `OP_BLOCK_ERASE`,
`BGT60_GSR0_FOU_ERR`) instead of raw numbers in the code. The name follows the datasheet or the vendor header.

### Files and headers

- Every header starts with `#pragma once` and includes what it needs, so it compiles on its own.
- One module = one `.c` file + one `.h` file with the public interface. Anything not used outside the module is
  `static`.
- Board pins are defined in `board.h` (radar) or at the top of the driver that owns them.
- Every compile-time setting lives in `app_config.h`, with its allowed range in a `_Static_assert`.

### Documentation (Doxygen)

- Every file starts with a `/** @file ... @brief ... */` block. It says what the module does and lists its sources
  (datasheet sections and tables, application notes, schematic sheets).
- Every public function is documented in its header: `@brief`, then `@param` / `@return` / `@retval` wherever they
  add information, and `@note` for context rules ("call from the main loop only", "interrupt context").
- Struct fields and enum values have trailing `/**< ... */` comments with units.
- A `static` function gets a one-line `/** ... */` when its purpose is not obvious from its name.
- Comments explain why, not what. Cite the source of every hardware fact ("DS v2.4.9 Table 54", "RM0433 §8.5.11").
- Keep measured evidence that justifies a value next to the value ("PERF at 100 kHz: ~350 ms of CPU per second").
  The history of a value (what it was before, when it changed) goes in `docs/CHANGELOG.md`, not in the code.

`doxygen Doxyfile` (from `firmware/firmware_v2`) writes the HTML API documentation to `build/doxygen/html`.

### Behaviour conventions

- Return codes: `0` = success, negative = error. Each function documents its codes.
- Log lines start with an upper-case tag naming the module or event (`RADAR`, `PPG`, `REC`, `CFG`, `PHASE`,
  `PWR` ...). The host tools parse many of these lines, so treat their format as an interface.
- Interrupt handlers stay short: take the timestamp, set a flag or queue an entry, start the next DMA. Bus traffic
  that blocks (I2C, register reads) runs in the main loop's `*_poll()` functions.
- Data shared with an interrupt is `volatile`. Critical sections save and restore PRIMASK
  (`__get_PRIMASK()` / `__disable_irq()` / `__set_PRIMASK()`).
- `transport_send()` is called from the main loop only (single producer).
- DMA buffers go in the `.dma_buffers` section (AXI SRAM, 32-byte aligned): DMA1 cannot reach the DTCM.

## Python host scripts

- Formatted with `black`, line length 120 (configured in `pyproject.toml`): `python -m black host/`.
- Every module starts with a docstring giving its purpose and the command lines to run it (the user-facing help;
  some scripts also use it as the `argparse` description).
- Classes and public functions have Google-style docstrings: a summary line, then `Args:` / `Returns:` /
  `Raises:` wherever they add information.
- Packet layouts in `fyp_proto.py` must match the C structs (`protocol.h`, `radar.h`, `ppg.h`, `imu.h`,
  `flashlog.h`); `bgt60_config.py` must match `bgt60_cfg.c`; `tapdetect.py` must match `tap.c`.

## Checking that a cleanup changes nothing

Firmware: build the old and new sources with a fixed build date and compare the images. `app.c` logs
`__DATE__` / `__TIME__`, and GCC takes them from `SOURCE_DATE_EPOCH` when it is set:

```
export SOURCE_DATE_EPOCH=1767000000
cmake -S . -B build_check -G Ninja -DCMAKE_TOOLCHAIN_FILE=$PWD/cmake/arm-none-eabi.cmake \
      -DFYP_THIRD_PARTY=<path>/third_party -DTOOLCHAIN_DIR=<folder with arm-none-eabi-gcc>
cmake --build build_check
sha256sum build_check/fw_v2.bin            # must equal the hash of the old sources built the same way
```

Comments, formatting, names of `static` symbols and named constants with the same values give the same
`fw_v2.bin`. Moving functions, or adding `static` or `const`, can change the image without changing the behaviour;
in that case review the change by hand.

Host scripts: compare the Python AST of the old and new file with the docstrings removed
(`ast.dump(ast.parse(src))`). Formatting, comments and docstrings do not change the AST; any code change does.

## Third-party and generated code (not reformatted)

| Path | Origin |
|---|---|
| `third_party/` (not in git) | ST CMSIS, HAL, USB device library (commits in `CMakeLists.txt`) |
| `lib/max86174-stm32/` | 19-FYP-2023/max86174-stm32 (MIT); our change is in its `FYP_CHANGES.md` |
| `src/bmi270_config.c` | generated from the Bosch BMI270_SensorAPI config file (BSD-3-Clause) |
| `src/stm32h7xx_hal_conf.h` | ST HAL configuration template, with only the needed modules enabled |
| `usb/usbd_desc.c`, `usb/usbd_desc.h` | ST USB device descriptor template, adapted |
