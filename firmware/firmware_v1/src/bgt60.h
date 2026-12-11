/* Thin BGT60TR13C driver. Register protocol from the BGT60TR13C datasheet v2.4.9 §5.6/5.7 and the
 * Infineon open-source driver github.com/Infineon/sensor-xensiv-bgt60trxx (Apache-2.0), xensiv_bgt60trxx.c.
 */
#pragma once
#include <stdint.h>

/* Register addresses (DS Table 20; xensiv_bgt60trxx_regs.h) */
#define BGT60_REG_MAIN      0x00u
#define BGT60_REG_ADC0      0x01u
#define BGT60_REG_CHIP_ID   0x02u
#define BGT60_REG_STAT1     0x03u
#define BGT60_REG_PACR1     0x04u
#define BGT60_REG_PACR2     0x05u
#define BGT60_REG_SFCTL     0x06u
#define BGT60_REG_PLL1_0    0x30u
#define BGT60_REG_STAT0     0x5Du
#define BGT60_REG_FSTAT     0x5Fu
#define BGT60_REG_FIFO      0x60u

#define BGT60_MAIN_FRAME_START   (1u << 0)
#define BGT60_MAIN_SW_RESET      (1u << 1)   /* RESET field bits 3:1 (xensiv: RESET_SW = 0x1<<1) */
#define BGT60_MAIN_FSM_RESET     (1u << 2)
#define BGT60_MAIN_FIFO_RESET    (1u << 3)
#define BGT60_SFCTL_MISO_HS_RD   (1u << 16)

/* CHIP_ID: DIGITAL_ID bits 23:8, RF_ID bits 7:0; BGT60TR13C = digital 3, RF 3 (DS Table 23, xensiv detect_device_type) */
#define BGT60TR13C_CHIP_ID       0x000303u

typedef struct {
    uint32_t spi_hz;
    uint8_t  gsr0_last;
    uint32_t xfers;
} bgt60_t;

extern bgt60_t g_bgt60;

void     bgt60_port_init(void);                 /* GPIO + SPI1 (mode 0, MSB first, 8-bit frames), shifters OFF */
void     bgt60_shifters(int enable);            /* drives RADAR_OE (PB2) low to enable */
uint32_t bgt60_set_spi_prescaler(uint32_t presc_log2); /* 1..8 -> /2../256; returns SCK in Hz */
void     bgt60_hard_reset(void);                /* DS §5.9: CS high, DIO3 1->0->1 */
int      bgt60_write(uint8_t addr, uint32_t data);
int      bgt60_read(uint8_t addr, uint32_t *data);
int      bgt60_soft_reset(uint32_t reset_bits); /* MAIN reset bits, polls until self-cleared */
int      bgt60_irq_level(void);

/* Stage 3: configuration, run control, FIFO burst read */
typedef void (*bgt60_dma_done_cb_t)(int status);          /* called from ISR context */
int  bgt60_apply_config(const uint8_t *addrs, const uint32_t *vals, int n);  /* >=0: read-back mismatches */
int  bgt60_start(void);
int  bgt60_stop(void);
int  bgt60_fifo_read_dma(const uint8_t *tx, uint8_t *rx, uint32_t nbytes, bgt60_dma_done_cb_t cb);
int  bgt60_dma_busy(void);
void bgt60_spi_irq(void);
void bgt60_dma_rx_irq(void);
void bgt60_dma_tx_irq(void);
#define BGT60_BURST_FIFO_CMD 0xFFC00000u   /* 0x7F<<25 | 1<<24 | 0x60<<17 | RWB=0 | NBURSTS=0 */
