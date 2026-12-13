#pragma once
#include <stdint.h>
/* Winbond W25N04KV SPI NAND (IC1) on SPI2: PB12 CS (GPIO), PB13 SCK, PB14 MISO, PB15 MOSI (AF5).
 * Datasheet W25N04KVxxIR/U Rev C (2022-02-07). 262,144 pages x 2,048 B (+128 spare), 64 pages/block, 4096 blocks. */
#define W25N_PAGE_SIZE       2048u
#define W25N_PAGES_PER_BLOCK 64u
#define W25N_BLOCKS          4096u

#define W25N_SR1 0xA0u   /* Protection register */
#define W25N_SR2 0xB0u   /* Configuration register (read only here: holds OTP lock bits - never written) */
#define W25N_SR3 0xC0u   /* Status: S0 BUSY, S1 WEL, S2 E-FAIL, S3 P-FAIL, S5:S4 ECC-1:0 */
#define W25N_BUSY   0x01u
#define W25N_WEL    0x02u
#define W25N_EFAIL  0x04u
#define W25N_PFAIL  0x08u

extern uint32_t g_w25n_spi_hz;
void     w25n_init(void);                          /* SPI2 + pins; device reset */
uint32_t w25n_jedec(void);                         /* EF AA 23 expected */
uint8_t  w25n_get_sr(uint8_t addr);
void     w25n_set_sr1(uint8_t v);                  /* SR-1 only (volatile) */
int      w25n_wait(uint32_t timeout_us, uint8_t *sr3);   /* 0 ready, -1 timeout */
void     w25n_write_enable(void);
void     w25n_block_erase_start(uint32_t block);   /* WREN + D8h; poll with w25n_wait / w25n_get_sr(SR3) */
void     w25n_page_read_start(uint32_t page);      /* 13h: array -> data buffer (tRD) */
void     w25n_read_buf(uint16_t col, uint8_t *dst, uint32_t n);   /* 03h + CA + dummy */
void     w25n_load(uint16_t col, const uint8_t *src, uint32_t n); /* WREN + 02h (resets buffer to FFh) */
void     w25n_program_start(uint32_t page);        /* WREN + 10h */
int      w25n_block_is_bad(uint32_t block);        /* factory mark: spare byte 0 of page 0 != FFh (DS 10.2) */
