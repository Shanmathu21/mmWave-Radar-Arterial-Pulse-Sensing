/**
 * @file    w25n.h
 * @brief   Winbond W25N04KV SPI NAND driver (IC1) on SPI2.
 *
 * Pins: PB12 CS (GPIO), PB13 SCK, PB14 MISO, PB15 MOSI (AF5).
 * Datasheet W25N04KVxxIR/U Rev C (2022-02-07): 262,144 pages x 2,048 B (+128 B spare), 64 pages per block,
 * 4096 blocks. The driver uses polled SPI; operations that take long (erase, program, page read) are split into a
 * *_start() call and a status poll (w25n_wait() or w25n_get_sr(W25N_SR3)).
 */
#pragma once
#include <stdint.h>

#define W25N_PAGE_SIZE        2048u     /**< Main-area bytes per page. */
#define W25N_PAGES_PER_BLOCK  64u       /**< Pages per erase block. */
#define W25N_BLOCKS           4096u     /**< Erase blocks in the device. */
#define W25N_MIN_VALID_BLOCKS 4016u     /**< Guaranteed good blocks (datasheet). */
#define W25N_JEDEC_ID         0xEFAA23u /**< Manufacturer EFh, device AA23h. */

/* Status register addresses */
#define W25N_SR1 0xA0u /**< Protection register. */
#define W25N_SR2 0xB0u /**< Configuration register (read only here: holds OTP lock bits, never written). */
#define W25N_SR3 0xC0u /**< Status: S0 BUSY, S1 WEL, S2 E-FAIL, S3 P-FAIL, S5:S4 ECC-1:0. */

/* SR-3 bits */
#define W25N_BUSY  0x01u /**< Operation in progress. */
#define W25N_WEL   0x02u /**< Write enable latch. */
#define W25N_EFAIL 0x04u /**< Erase failure. */
#define W25N_PFAIL 0x08u /**< Program failure. */

/**
 * ECC status bits ECC-1:0 of an SR-3 value (S5:S4, datasheet Fig. 4c). 0 = no error; the flash dump counts 2 as
 * uncorrectable and 1 or 3 as corrected.
 */
#define W25N_SR3_ECC(sr3) (((sr3) >> 4) & 3u)

/** SPI2 clock in Hz (set by w25n_init()). */
extern uint32_t g_w25n_spi_hz;

/** @brief Configure SPI2 and its pins, then reset the device. */
void w25n_init(void);

/** @return JEDEC ID (manufacturer << 16 | device); ::W25N_JEDEC_ID expected. */
uint32_t w25n_jedec(void);

/**
 * @brief Read a status register.
 * @param addr ::W25N_SR1, ::W25N_SR2 or ::W25N_SR3.
 * @return Register value.
 */
uint8_t w25n_get_sr(uint8_t addr);

/** @brief Write SR-1 (protection, volatile). SR-2 is never written by this driver. */
void w25n_set_sr1(uint8_t v);

/**
 * @brief Poll SR-3 until BUSY clears.
 * @param timeout_us Longest wait in microseconds.
 * @param[out] sr3   Last SR-3 value (may be NULL).
 * @retval 0  Ready.
 * @retval -1 Timeout.
 */
int w25n_wait(uint32_t timeout_us, uint8_t *sr3);

/** @brief Write Enable (06h); required before every load, program and erase. */
void w25n_write_enable(void);

/** @brief WREN + Block Erase (D8h). Poll with w25n_wait() / w25n_get_sr(W25N_SR3). */
void w25n_block_erase_start(uint32_t block);

/** @brief Page Data Read (13h): array -> data buffer (tRD). Poll before reading the buffer. */
void w25n_page_read_start(uint32_t page);

/**
 * @brief Read from the data buffer (03h + column address + dummy byte).
 * @param col Column (byte offset in the page; 0x800 = spare area).
 * @param dst Destination.
 * @param n   Number of bytes.
 */
void w25n_read_buf(uint16_t col, uint8_t *dst, uint32_t n);

/**
 * @brief WREN + Load Program Data (02h); resets the rest of the data buffer to FFh.
 * @param col Column to start at.
 * @param src Data.
 * @param n   Number of bytes.
 */
void w25n_load(uint16_t col, const uint8_t *src, uint32_t n);

/** @brief WREN + Program Execute (10h): data buffer -> page. Poll for completion. */
void w25n_program_start(uint32_t page);

/** @return 1 if the block carries a factory bad-block mark (spare byte 0 of page 0 != FFh, DS 10.2), else 0. */
int w25n_block_is_bad(uint32_t block);
