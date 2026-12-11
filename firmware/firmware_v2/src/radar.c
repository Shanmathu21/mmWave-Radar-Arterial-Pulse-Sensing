/* Radar acquisition: IRQ (FIFO >= one frame) -> SPI1 DMA burst read into a double buffer -> main loop
 * wraps the raw FIFO bytes in a PKT_RADAR packet. Acquisition (ISR) and transport (main loop) are decoupled,
 * so later on-MCU processing (e.g. CSNIR reward) can consume frames from the same buffers.
 *
 * Payload (PKT_RADAR v1): radar_frame_hdr_t (24 B) | burst response (4 B: GSR0 + 3 pad) | FIFO bytes (3 per word,
 * MSB first, two 12-bit samples per word, DS §5.2 Fig. 42 mode 3 order). The host de-interleaves.
 */
#include <stdio.h>
#include <string.h>
#include "radar.h"
#include "ppg.h"
#include "imu.h"
#include "bgt60.h"
#include "board.h"
#include "log.h"
#include "timebase.h"
#include "transport.h"
#include "stm32h7xx_hal.h"

#define MAX_WORDS   8192u                       /* FIFO depth (DS §5.2) */
#define HDR_ROOM    sizeof(radar_frame_hdr_t)
#define BUF_BYTES   (HDR_ROOM + 4u + MAX_WORDS * 3u)

typedef struct {
    volatile uint8_t state;                     /* 0 free, 1 DMA in progress, 2 ready for transport */
    uint32_t t_irq_us, t_done_us, frame_idx;
    uint8_t *mem;                               /* [hdr][4 B burst response][FIFO bytes] */
} fbuf_t;

__attribute__((section(".dma_buffers"), aligned(32))) static uint8_t buf_mem[2][BUF_BYTES];
__attribute__((section(".dma_buffers"), aligned(32))) static uint8_t tx_cmd[4u + MAX_WORDS * 3u];
static fbuf_t fb[2] = {{0, 0, 0, 0, buf_mem[0]}, {0, 0, 0, 0, buf_mem[1]}};
static volatile int w_idx;                      /* buffer the next DMA goes into */
static volatile int pending_irq;
static volatile uint32_t pending_t_us;

radar_state_t g_radar;
static uint32_t regs[BGT60_CFG_NREGS];

static void dma_done(int status)
{
    fbuf_t *b = &fb[w_idx];
    b->t_done_us = timebase_us();
    if (status == 0) {
        b->state = 2;
        w_idx ^= 1;
    } else {
        b->state = 0;
        g_radar.dma_errors++;
    }
}

static void start_read(uint32_t t_irq)
{
    fbuf_t *b = &fb[w_idx];
    if (b->state != 0) {                        /* both buffers still owned by transport: drop this frame */
        g_radar.frames_dropped_mcu++;
        return;
    }
    b->state = 1;
    b->t_irq_us = t_irq;
    b->frame_idx = g_radar.frame_idx++;
    if (bgt60_fifo_read_dma(tx_cmd, b->mem + HDR_ROOM, 4u + g_radar.words * 3u, dma_done)) {
        b->state = 0;
        g_radar.dma_errors++;
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (pin == PPG_INT_PIN_MASK) { ppg_exti(); return; }      /* PE15 MAX86174 INTB (Stage 6) */
    if (pin == IMU_INT_PIN_MASK) { imu_exti(); return; }      /* PB7 BMI270 INT1 */
    if (pin != RADAR_IRQ_PIN || !g_radar.running) return;
    uint32_t t = timebase_us();
    if (bgt60_dma_busy() || g_radar.spi_owner_main) {   /* SPI in use: defer to radar_poll */
        pending_irq = 1;
        pending_t_us = t;
        return;
    }
    start_read(t);
}

int radar_start(const radar_cfg_t *cfg)
{
    int rc = bgt60_cfg_generate(cfg, 1, regs, &g_radar.ach);
    if (rc) { log_printf("RADAR config rejected rc=%d", rc); return rc; }
    if (g_radar.ach.words_per_frame > MAX_WORDS) {   /* v1 reads one whole frame per burst: must fit the FIFO */
        log_printf("RADAR config rejected: %lu words/frame > FIFO %lu (samples*chirps*n_rx/2)",
                   (unsigned long)g_radar.ach.words_per_frame, (unsigned long)MAX_WORDS);
        return -12;
    }
    g_radar.cfg = *cfg;
    g_radar.words = g_radar.ach.words_per_frame;
    g_radar.cfg_id++;
    g_radar.frame_idx = 0;
    g_radar.spi_owner_main = 1;
    bgt60_port_init();
    bgt60_shifters(1);
    bgt60_hard_reset();
    bgt60_set_spi_prescaler(3);                 /* 200 MHz / 8 = 25 MHz, MISO_HS_RD=1 (Stage 2 result) */
    uint32_t id = 0;
    bgt60_read(BGT60_REG_CHIP_ID, &id);
    int bad = bgt60_apply_config(bgt60_cfg_addrs, regs, BGT60_CFG_NREGS);
    memset(tx_cmd, 0, sizeof tx_cmd);
    tx_cmd[0] = (uint8_t)(BGT60_BURST_FIFO_CMD >> 24);
    tx_cmd[1] = (uint8_t)(BGT60_BURST_FIFO_CMD >> 16);
    tx_cmd[2] = (uint8_t)(BGT60_BURST_FIFO_CMD >> 8);
    tx_cmd[3] = (uint8_t)BGT60_BURST_FIFO_CMD;
    fb[0].state = fb[1].state = 0;
    w_idx = 0;
    pending_irq = 0;
    log_printf("RADAR chip 0x%06lX, cfg_id %u, %d regs written, read-back mismatches %d, SPI %lu Hz",
               (unsigned long)id, g_radar.cfg_id, BGT60_CFG_NREGS, bad, (unsigned long)g_bgt60.spi_hz);
    for (int part = 0; part < 2; part++) {      /* full register list, for host-side comparison with Python */
        char line[200];
        int n = snprintf(line, sizeof line, "RADAR regs%d", part);
        for (int i = part * 19; i < part * 19 + 19; i++)
            n += snprintf(line + n, sizeof line - (size_t)n, " %08lX",
                          (unsigned long)(((uint32_t)bgt60_cfg_addrs[i] << 25) | (1u << 24) | regs[i]));
        log_printf("%s", line);
    }
    log_printf("RADAR achieved fs=%lu Hz f=%lu..%lu kHz chirp=%lu ns frame=%lu ns words=%lu gain=%u dB",
               (unsigned long)g_radar.ach.sample_rate_Hz, (unsigned long)(g_radar.ach.start_frequency_Hz / 1e3),
               (unsigned long)(g_radar.ach.end_frequency_Hz / 1e3),
               (unsigned long)(g_radar.ach.chirp_repetition_time_s * 1e9),
               (unsigned long)(g_radar.ach.frame_repetition_time_s * 1e9), (unsigned long)g_radar.words,
               g_radar.ach.if_gain_dB);
    if (id != 0x000303u || bad) { g_radar.spi_owner_main = 0; return -20; }
    g_radar.running = 1;
    rc = bgt60_start();
    g_radar.spi_owner_main = 0;
    log_printf("RADAR started rc=%d (TX power %u)", rc, cfg->tx_power_level);
    return rc;
}

void radar_stop(void)
{
    if (!g_radar.running) return;
    g_radar.running = 0;
    uint32_t t0 = HAL_GetTick();
    while (bgt60_dma_busy() && HAL_GetTick() - t0 < 50) { }
    g_radar.spi_owner_main = 1;
    int rc = bgt60_stop();
    g_radar.spi_owner_main = 0;
    bgt60_shifters(0);
    g_radar.stop_rc = rc;
}

void radar_poll(void)
{
    if (!g_radar.running) return;
    if (pending_irq && !bgt60_dma_busy()) {
        __disable_irq();
        pending_irq = 0;
        uint32_t t = pending_t_us;
        __enable_irq();
        start_read(t);
    }
    for (int k = 0; k < 2; k++) {
        fbuf_t *b = &fb[k];
        if (b->state != 2) continue;
        radar_frame_hdr_t *h = (radar_frame_hdr_t *)b->mem;
        uint8_t gsr0 = b->mem[HDR_ROOM];
        h->frame_idx = b->frame_idx;
        h->cfg_id = g_radar.cfg_id;
        h->n_samples = g_radar.cfg.num_samples_per_chirp;
        h->n_chirps = g_radar.cfg.num_chirps_per_frame;
        h->rx_mask = g_radar.cfg.rx_mask;
        h->flags = 0;
        h->words = g_radar.words;
        h->fstat = 0;
        h->read_latency_us = b->t_done_us - b->t_irq_us;
        /* GSR0 error bits (DS Table 44): FOU_ERR bit3, SPI_BURST_ERR bit1, CLK_NUM_ERR bit0 */
        if (gsr0 & 0x08u) { h->flags |= RADAR_FLAG_FIFO_OU_ERR; g_radar.fifo_errors++; }
        if (gsr0 & 0x03u) { h->flags |= RADAR_FLAG_SPI_ERR; g_radar.spi_errors++; }
        /* FIFO status after the read: fill should be 0, FOF/FUF clear (DS Table 43) */
        if (!bgt60_dma_busy()) {
            uint32_t fs = 0;
            g_radar.spi_owner_main = 1;
            bgt60_read(BGT60_REG_FSTAT, &fs);
            g_radar.spi_owner_main = 0;
            h->fstat = fs;
            if (fs & (1u << 23)) { h->flags |= RADAR_FLAG_FIFO_OU_ERR; g_radar.fifo_errors++; }
        }
        if (transport_send(PKT_RADAR, b->t_irq_us, b->mem, HDR_ROOM + 4u + g_radar.words * 3u) == 0)
            g_radar.frames_sent++;
        b->state = 0;
    }
}
