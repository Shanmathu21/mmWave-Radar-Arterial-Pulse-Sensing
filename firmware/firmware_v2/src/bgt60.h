/**
 * @file    bgt60.h
 * @brief   Thin driver for the Infineon BGT60TR13C 60 GHz radar: SPI register access, run control, FIFO DMA burst.
 *
 * Register protocol from the BGT60TR13C datasheet v2.4.9 §5.6/§5.7 and the Infineon open-source driver
 * github.com/Infineon/sensor-xensiv-bgt60trxx (Apache-2.0), xensiv_bgt60trxx.c.
 *
 * SPI word format (§5.6): 32 bits = ADDR[31:25] | RW[24] | DATA[23:0]. During the first 8 bits the chip shifts out
 * the global status register GSR0, then the 24-bit register content.
 */
#pragma once
#include <stdint.h>

/* Register addresses (DS Table 20; xensiv_bgt60trxx_regs.h) */
#define BGT60_REG_MAIN    0x00u
#define BGT60_REG_ADC0    0x01u
#define BGT60_REG_CHIP_ID 0x02u
#define BGT60_REG_STAT1   0x03u
#define BGT60_REG_PACR1   0x04u
#define BGT60_REG_PACR2   0x05u
#define BGT60_REG_SFCTL   0x06u
#define BGT60_REG_PLL1_0  0x30u
#define BGT60_REG_STAT0   0x5Du
#define BGT60_REG_FSTAT   0x5Fu
#define BGT60_REG_FIFO    0x60u

/* MAIN register bits */
#define BGT60_MAIN_FRAME_START (1u << 0)
#define BGT60_MAIN_SW_RESET    (1u << 1) /**< RESET field bits 3:1 (xensiv: RESET_SW = 0x1 << 1). */
#define BGT60_MAIN_FSM_RESET   (1u << 2)
#define BGT60_MAIN_FIFO_RESET  (1u << 3)
#define BGT60_SFCTL_MISO_HS_RD (1u << 16)

/* SPI word fields (DS §5.6) */
#define BGT60_SPI_ADDR_POS 25u        /**< Register address position in the 32-bit SPI word. */
#define BGT60_SPI_WRITE    (1u << 24) /**< RW bit: 1 = write. */
#define BGT60_DATA_MASK    0xFFFFFFu  /**< 24-bit register data. */

/* GSR0 status byte, shifted out first in every SPI transfer (DS Table 44) */
#define BGT60_GSR0_FOU_ERR       (1u << 3) /**< FIFO overflow / underflow error. */
#define BGT60_GSR0_BURST_ERROR   (1u << 1) /**< SPI burst error. */
#define BGT60_GSR0_CLK_NUM_ERROR (1u << 0) /**< SPI clock-number error. */

/* FSTAT register (DS Table 43): FILL_STATUS[13:0] .. FOF_ERR[23] */
#define BGT60_FSTAT_FOF_ERR (1u << 23) /**< FIFO overflow error. */

/** CHIP_ID: DIGITAL_ID bits 23:8, RF_ID bits 7:0; BGT60TR13C = digital 3, RF 3
    (DS Table 23, xensiv detect_device_type). */
#define BGT60TR13C_CHIP_ID 0x000303u

/** FIFO burst read command: 0x7F << 25 | 1 << 24 | 0x60 << 17 | RWB = 0 | NBURSTS = 0 (unbounded). */
#define BGT60_BURST_FIFO_CMD 0xFFC00000u

/** Driver statistics. */
typedef struct {
    uint32_t spi_hz;   /**< Current SPI clock in Hz. */
    uint8_t gsr0_last; /**< GSR0 byte of the last register transfer. */
    uint32_t xfers;    /**< Register transfers since start-up. */
} bgt60_t;

/** Driver statistics. */
extern bgt60_t g_bgt60;

/* ---- Register access ---- */

/**
 * @brief Configure the GPIOs, SPI1 (mode 0, MSB first, 8-bit frames), its DMA streams and the IRQ line.
 *        The level shifters stay off.
 */
void bgt60_port_init(void);

/**
 * @brief Enable or disable the radar level shifters (drives RADAR_OE, PB2, low to enable).
 * @param enable 1 = enable, 0 = disable (radar isolated from the MCU).
 */
void bgt60_shifters(int enable);

/**
 * @brief Change the SPI clock prescaler.
 * @param presc_log2 1..8 for /2 .. /256 of the SPI123 kernel clock.
 * @return The new SCK frequency in Hz, or 0 if @p presc_log2 is out of range.
 */
uint32_t bgt60_set_spi_prescaler(uint32_t presc_log2);

/** @brief Hardware reset (DS §5.9): with CS high, DIO3 1 -> 0 -> 1, 1 ms per phase. */
void bgt60_hard_reset(void);

/**
 * @brief Write a 24-bit register.
 * @return 0 on success, -1 on an SPI error.
 */
int bgt60_write(uint8_t addr, uint32_t data);

/**
 * @brief Read a 24-bit register.
 * @param addr Register address.
 * @param[out] data Register value (24 bits).
 * @return 0 on success, -1 on an SPI error.
 */
int bgt60_read(uint8_t addr, uint32_t *data);

/**
 * @brief Set reset bits in MAIN and poll until the chip clears them, then wait 10 ms.
 * @param reset_bits BGT60_MAIN_*_RESET bits.
 * @retval 0  Reset completed.
 * @retval -1 SPI error.
 * @retval -2 Bits did not clear within 1000 polls.
 */
int bgt60_soft_reset(uint32_t reset_bits);

/** @return 1 while the radar IRQ line is high (FIFO filled to its threshold). */
int bgt60_irq_level(void);

/* ---- Configuration, run control, FIFO burst read ---- */

/** DMA completion callback, called from interrupt context with 0 (success) or -1 (error). */
typedef void (*bgt60_dma_done_cb_t)(int status);

/**
 * @brief Soft-reset the chip, write a register list in order and read it back.
 * @param addrs Register addresses.
 * @param vals  24-bit values.
 * @param n     Number of registers.
 * @return Number of read-back mismatches (>= 0), -100 if the reset failed, or -200 - i if writing register i failed.
 */
int bgt60_apply_config(const uint8_t *addrs, const uint32_t *vals, int n);

/** @brief Reset the FIFO and start frame generation. @return 0 on success, <0 on an SPI error. */
int bgt60_start(void);

/** @brief Stop frame generation (FSM reset: PA off, chip back to deep sleep). @return bgt60_soft_reset() result. */
int bgt60_stop(void);

/**
 * @brief Start a DMA FIFO burst read.
 * @param tx     Burst command (::BGT60_BURST_FIFO_CMD, MSB first) followed by don't-care bytes.
 * @param rx     Receives GSR0 + 3 padding bytes, then the FIFO words (3 bytes each, MSB first).
 * @param nbytes Transfer length in bytes.
 * @param cb     Called from interrupt context when the transfer completes or fails.
 * @retval 0  Transfer started.
 * @retval -1 HAL error (chip select released).
 * @retval -2 SPI busy; nothing was touched, try again later.
 */
int bgt60_fifo_read_dma(const uint8_t *tx, uint8_t *rx, uint32_t nbytes, bgt60_dma_done_cb_t cb);

/** @return 1 while a DMA burst read is in progress. */
int bgt60_dma_busy(void);

/** @brief SPI1 interrupt handler hook. */
void bgt60_spi_irq(void);
/** @brief DMA1 stream 0 (SPI1 RX) interrupt handler hook. */
void bgt60_dma_rx_irq(void);
/** @brief DMA1 stream 1 (SPI1 TX) interrupt handler hook. */
void bgt60_dma_tx_irq(void);
