/**
 * @file    w25n.c
 * @brief   W25N04KV SPI NAND driver, polled SPI2 (see w25n.h).
 *
 * Source: Winbond W25N04KVxxIR/U datasheet Rev C (2022-02-07):
 * - Instruction set, Table 1 (BUF = 1): FFh reset; 9Fh + dummy -> EFh AAh 23h; 0Fh/05h + SR address read; 1Fh/01h +
 *   SR address write; 06h WREN; D8h + 24-bit page address (block erase); 02h + 16-bit column + data (load, resets
 *   the buffer); 10h + 24-bit page address (program execute); 13h + 24-bit page address (page data read); 03h +
 *   16-bit column + dummy (read buffer).
 * - PA[17:6] = block (4096), PA[5:0] = page in block (note 3 under the table). SPI mode 0/3, MSB first, <= 104 MHz.
 * - WREN is required before every Load Program Data, Program Execute and Block Erase (8.2.5).
 * - SR-1 (Axh) BP[3:0], TB = 1 after power-up: whole array protected (7.1.1, Fig. 5c); writing SR-1 = 00h
 *   unprotects (volatile). SR-2 holds OTP-L / SR1-L (permanent), so this driver never writes SR-2.
 * - SR-3: BUSY S0, WEL S1 (7.3.4/7.3.5). E-FAIL/P-FAIL/ECC bit positions per Fig. 4c (S2/S3, S5:S4); the E-FAIL and
 *   P-FAIL positions were also checked on hardware by a deliberate erase/program on the still-protected array.
 * - tRST 5/10/500 us, tRD2 60 us (ECC on), tPP 250/700 us, tBE 2/10 ms.
 * - Bad block: non-FFh at byte 0 of the main array and byte 0 of the spare area of page 0 (10.2). Spare = column
 *   0x800.
 */
#include "stm32h7xx_hal.h"
#include "w25n.h"
#include "timebase.h"

#define CS_PORT GPIOB
#define CS_PIN  GPIO_PIN_12

/* Instruction opcodes (datasheet Table 1, BUF = 1) */
#define OP_RESET           0xFFu
#define OP_JEDEC_ID        0x9Fu
#define OP_READ_SR         0x0Fu
#define OP_WRITE_SR        0x1Fu
#define OP_WRITE_ENABLE    0x06u
#define OP_BLOCK_ERASE     0xD8u
#define OP_LOAD_PROGRAM    0x02u
#define OP_PROGRAM_EXECUTE 0x10u
#define OP_PAGE_DATA_READ  0x13u
#define OP_READ_DATA       0x03u

#define SPARE_COLUMN 0x800u /**< First column of the spare area. */

static SPI_HandleTypeDef hspi2;
uint32_t g_w25n_spi_hz;
static uint8_t dummy_ff[256]; /**< 0xFF bytes clocked out while reading */
static uint8_t sink[256];     /**< bytes received while writing (discarded) */

/** Drive the NAND chip select (1 = high = inactive). */
static inline void cs(int high)
{
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/** Send @p n bytes (in chunks of up to 256), discarding what comes back. */
static void tx(const uint8_t *p, uint32_t n)
{
    while (n) {
        uint16_t k = n > 256u ? 256u : (uint16_t)n;
        HAL_SPI_TransmitReceive(&hspi2, (uint8_t *)p, sink, k, 10);
        p += k;
        n -= k;
    }
}

/** Receive @p n bytes (in chunks of up to 256) while sending 0xFF. */
static void rx(uint8_t *p, uint32_t n)
{
    while (n) {
        uint16_t k = n > 256u ? 256u : (uint16_t)n;
        HAL_SPI_TransmitReceive(&hspi2, dummy_ff, p, k, 10);
        p += k;
        n -= k;
    }
}

/** Send a complete command (chip select around it). */
static void cmd(const uint8_t *c, uint32_t n)
{
    cs(0);
    tx(c, n);
    cs(1);
}

void w25n_init(void)
{
    for (unsigned i = 0; i < sizeof dummy_ff; i++) {
        dummy_ff[i] = 0xFF;
    }
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SPI2_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);
    g.Pin = CS_PIN;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(CS_PORT, &g);
    /* PB13 SCK, PB14 MISO, PB15 MOSI, AF5 (Zephyr stm32h743vitx-pinctrl.dtsi) */
    g.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    g.Mode = GPIO_MODE_AF_PP;
    g.Alternate = GPIO_AF5_SPI2;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
    hspi2.Instance = SPI2;
    hspi2.Init.Mode = SPI_MODE_MASTER;
    hspi2.Init.Direction = SPI_DIRECTION_2LINES;
    hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi2.Init.NSS = SPI_NSS_SOFT;
    hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8; /* 200 MHz SPI123 kernel clock / 8 = 25 MHz */
    hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi2.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    hspi2.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;
    hspi2.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
    HAL_SPI_Init(&hspi2);
    g_w25n_spi_hz = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI123) / 8u;
    const uint8_t rst = OP_RESET;
    cmd(&rst, 1);
    uint32_t t = timebase_us();
    while (timebase_us() - t < 1000u) {
        /* tRST <= 500 us */
    }
}

uint32_t w25n_jedec(void)
{
    uint8_t c[2] = {OP_JEDEC_ID, 0x00}, id[3];
    cs(0);
    tx(c, 2);
    rx(id, 3);
    cs(1);
    return ((uint32_t)id[0] << 16) | ((uint32_t)id[1] << 8) | id[2];
}

uint8_t w25n_get_sr(uint8_t addr)
{
    uint8_t c[2] = {OP_READ_SR, addr}, v = 0;
    cs(0);
    tx(c, 2);
    rx(&v, 1);
    cs(1);
    return v;
}

void w25n_set_sr1(uint8_t v)
{
    uint8_t c[3] = {OP_WRITE_SR, W25N_SR1, v};
    cmd(c, 3);
}

int w25n_wait(uint32_t timeout_us, uint8_t *sr3)
{
    uint32_t t = timebase_us();
    uint8_t s;
    do {
        s = w25n_get_sr(W25N_SR3);
        if (!(s & W25N_BUSY)) {
            if (sr3) {
                *sr3 = s;
            }
            return 0;
        }
    } while (timebase_us() - t < timeout_us);
    if (sr3) {
        *sr3 = s;
    }
    return -1;
}

void w25n_write_enable(void)
{
    const uint8_t c = OP_WRITE_ENABLE;
    cmd(&c, 1);
}

/** Send an opcode followed by a 24-bit page address. */
static void cmd_pa(uint8_t op, uint32_t page)
{
    uint8_t c[4] = {op, (uint8_t)(page >> 16), (uint8_t)(page >> 8), (uint8_t)page};
    cmd(c, 4);
}

void w25n_block_erase_start(uint32_t block)
{
    w25n_write_enable();
    cmd_pa(OP_BLOCK_ERASE, block * W25N_PAGES_PER_BLOCK);
}

void w25n_page_read_start(uint32_t page)
{
    cmd_pa(OP_PAGE_DATA_READ, page);
}

void w25n_program_start(uint32_t page)
{
    w25n_write_enable();
    cmd_pa(OP_PROGRAM_EXECUTE, page);
}

void w25n_read_buf(uint16_t col, uint8_t *dst, uint32_t n)
{
    uint8_t c[4] = {OP_READ_DATA, (uint8_t)(col >> 8), (uint8_t)col, 0x00};
    cs(0);
    tx(c, 4);
    rx(dst, n);
    cs(1);
}

void w25n_load(uint16_t col, const uint8_t *src, uint32_t n)
{
    w25n_write_enable();
    uint8_t c[3] = {OP_LOAD_PROGRAM, (uint8_t)(col >> 8), (uint8_t)col};
    cs(0);
    tx(c, 3);
    tx(src, n);
    cs(1);
}

int w25n_block_is_bad(uint32_t block)
{
    w25n_page_read_start(block * W25N_PAGES_PER_BLOCK);
    if (w25n_wait(1000, 0)) {
        return 1;
    }
    uint8_t m = 0;
    w25n_read_buf(SPARE_COLUMN, &m, 1);
    return m != 0xFF;
}
