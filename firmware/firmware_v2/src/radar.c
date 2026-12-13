/* Radar acquisition: IRQ (FIFO >= one frame) -> SPI1 DMA burst read into a double buffer -> main loop
 * wraps the raw FIFO bytes in a PKT_RADAR packet. Acquisition (ISR) and transport (main loop) are decoupled,
 * so later on-MCU processing (e.g. CSNIR reward) can consume frames from the same buffers.
 *
 * 2026-12-11: every IRQ edge time goes into a queue, and a read is started whenever the SPI and a buffer are free
 * (IRQ, DMA-complete IRQ or main loop). Before, one "pending" slot was overwritten when two edges came while the
 * SPI was busy; the unread frame then kept the IRQ line high (no new rising edge) and the radar stopped for the rest
 * of the recording (3-chirp test at 18:44, radar silent after 8.7 s). A frame that waits stays in the chip FIFO
 * (8192 words = 7 frames at 3 chirps). If the line is high with nothing queued (an edge was missed anyway) the
 * main loop reads the frame and marks its timestamp late (RADAR_FLAG_LATE_TS).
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

#define NBUF        2u                          /* frame buffers between DMA and transport (ring) */
#define QLEN        8u                          /* IRQ edge times waiting for a read (power of two) */

typedef struct {
    volatile uint8_t state;                     /* 0 free, 1 DMA in progress, 2 ready for transport */
    uint8_t late;                               /* timestamp taken late (missed edge), see RADAR_FLAG_LATE_TS */
    uint32_t t_irq_us, t_done_us, frame_idx;
    uint8_t *mem;                               /* [hdr][4 B burst response][FIFO bytes] */
} fbuf_t;

__attribute__((section(".dma_buffers"), aligned(32))) static uint8_t buf_mem[NBUF][BUF_BYTES];
__attribute__((section(".dma_buffers"), aligned(32))) static uint8_t tx_cmd[4u + MAX_WORDS * 3u];
static fbuf_t fb[NBUF] = {{0, 0, 0, 0, 0, buf_mem[0]}, {0, 0, 0, 0, 0, buf_mem[1]}};
static volatile uint32_t w_idx, r_idx;          /* next buffer for the DMA / for transport (free-running) */
static volatile uint32_t q_t[QLEN];             /* queued IRQ edge times (free-running head/tail) */
static volatile uint8_t q_late[QLEN];
static volatile uint32_t q_head, q_tail;

radar_state_t g_radar;
static uint32_t regs[BGT60_CFG_NREGS];

static void dma_done(int status);

/* queue an edge time; caller has interrupts disabled or is the EXTI ISR */
static void q_push(uint32_t t, uint8_t late)
{
    uint32_t n = q_head - q_tail;
    if (n >= QLEN) { g_radar.frames_dropped_mcu++; return; }     /* FIFO is overflowing anyway */
    q_t[q_head % QLEN] = t;
    q_late[q_head % QLEN] = late;
    q_head++;
    if (n + 1u > g_radar.max_queue) g_radar.max_queue = n + 1u;
}

/* start the next queued read if the SPI and a buffer are free; from any context */
static void kick(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (g_radar.running && q_head != q_tail && !bgt60_dma_busy() && !g_radar.spi_owner_main) {
        fbuf_t *b = &fb[w_idx % NBUF];
        if (b->state == 0) {
            uint32_t i = q_tail % QLEN;
            b->state = 1;
            b->t_irq_us = q_t[i];
            b->late = q_late[i];
            int rc = bgt60_fifo_read_dma(tx_cmd, b->mem + HDR_ROOM, 4u + g_radar.words * 3u, dma_done);
            if (rc == 0) {
                b->frame_idx = g_radar.frame_idx++;
                q_tail++;
            } else {                            /* -2 SPI not ready yet, -1 HAL error: keep the edge, retry */
                b->state = 0;
                if (rc == -1) g_radar.dma_errors++;
            }
        }
    }
    __set_PRIMASK(primask);
}

static void dma_done(int status)                /* SPI/DMA interrupt */
{
    fbuf_t *b = &fb[w_idx % NBUF];
    b->t_done_us = timebase_us();
    if (status == 0) {
        b->state = 2;
        w_idx++;
    } else {
        b->state = 0;
        g_radar.dma_errors++;
    }
    kick();                                     /* the chip FIFO may already hold the next frame */
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (pin == PPG_INT_PIN_MASK) { ppg_exti(); return; }      /* PE15 MAX86174 INTB (Stage 6) */
    if (pin == IMU_INT_PIN_MASK) { imu_exti(); return; }      /* PB7 BMI270 INT1 */
    if (pin != RADAR_IRQ_PIN || !g_radar.running) return;
    q_push(timebase_us(), 0);
    kick();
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
    for (unsigned k = 0; k < NBUF; k++) fb[k].state = 0;
    w_idx = r_idx = 0;
    q_head = q_tail = 0;
    g_radar.frames_sent = g_radar.frames_dropped_mcu = g_radar.dma_errors = g_radar.fifo_errors = 0;
    g_radar.spi_errors = g_radar.late_reads = g_radar.max_queue = 0;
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
    g_radar.send_chirps = 0;                    /* the next start (recording) sends whole frames again */
    g_radar.stop_rc = rc;
    log_printf("RADAR stopped rc=%d reads=%lu sent=%lu late_ts=%lu queue_drop=%lu max_queue=%lu dma_err=%lu fifo_err=%lu "
               "spi_err=%lu", rc, (unsigned long)g_radar.frame_idx, (unsigned long)g_radar.frames_sent,
               (unsigned long)g_radar.late_reads, (unsigned long)g_radar.frames_dropped_mcu,
               (unsigned long)g_radar.max_queue, (unsigned long)g_radar.dma_errors, (unsigned long)g_radar.fifo_errors,
               (unsigned long)g_radar.spi_errors);
}

void radar_poll(void)
{
    if (!g_radar.running) return;
    /* live stream: send only the first send_chirps chirps. FIFO order is chirp after chirp (DS Fig. 42 mode 3), so
       they are the first bytes; only when one chirp is a whole number of FIFO words (samples x RX even). */
    uint32_t n_ch = g_radar.cfg.num_chirps_per_frame, n_rx = (uint32_t)__builtin_popcount(g_radar.cfg.rx_mask);
    uint32_t send_ch = n_ch;
    if (g_radar.send_chirps && g_radar.send_chirps < n_ch && (g_radar.cfg.num_samples_per_chirp * n_rx) % 2u == 0u)
        send_ch = g_radar.send_chirps;
    uint32_t send_words = g_radar.cfg.num_samples_per_chirp * n_rx / 2u * send_ch;
    if (send_ch == n_ch) send_words = g_radar.words;
    while (fb[r_idx % NBUF].state == 2) {       /* finished frames, oldest first */
        fbuf_t *b = &fb[r_idx % NBUF];
        radar_frame_hdr_t *h = (radar_frame_hdr_t *)b->mem;
        uint8_t gsr0 = b->mem[HDR_ROOM];
        h->frame_idx = b->frame_idx;
        h->cfg_id = g_radar.cfg_id;
        h->n_samples = g_radar.cfg.num_samples_per_chirp;
        h->n_chirps = (uint16_t)send_ch;
        h->rx_mask = g_radar.cfg.rx_mask;
        h->flags = b->late ? RADAR_FLAG_LATE_TS : 0u;
        h->words = send_words;
        h->fstat = 0;
        h->read_latency_us = b->t_done_us - b->t_irq_us;
        /* GSR0 error bits (DS Table 44): FOU_ERR bit3, SPI_BURST_ERR bit1, CLK_NUM_ERR bit0 */
        if (gsr0 & 0x08u) { h->flags |= RADAR_FLAG_FIFO_OU_ERR; g_radar.fifo_errors++; }
        if (gsr0 & 0x03u) { h->flags |= RADAR_FLAG_SPI_ERR; g_radar.spi_errors++; }
        /* FIFO status after the read (DS Table 43): fill = frames still waiting in the chip FIFO, FOF/FUF clear.
           Claim the SPI with interrupts off, so no IRQ can start a DMA between the check and the claim. */
        __disable_irq();
        int claim = !bgt60_dma_busy();
        if (claim) g_radar.spi_owner_main = 1;
        __enable_irq();
        if (claim) {
            uint32_t fs = 0;
            bgt60_read(BGT60_REG_FSTAT, &fs);
            g_radar.spi_owner_main = 0;
            h->fstat = fs;
            if (fs & (1u << 23)) { h->flags |= RADAR_FLAG_FIFO_OU_ERR; g_radar.fifo_errors++; }
            kick();                             /* edges that came during the FSTAT read */
        }
        if (transport_send(PKT_RADAR, b->t_irq_us, b->mem, HDR_ROOM + 4u + send_words * 3u) == 0)
            g_radar.frames_sent++;
        b->state = 0;
        r_idx++;
    }
    kick();                                     /* buffers freed: start a queued read */
    /* missed edge: line high (a whole frame waits) but nothing queued and nothing being read -> read it now */
    __disable_irq();
    if (q_head == q_tail && !bgt60_dma_busy() && !g_radar.spi_owner_main && bgt60_irq_level() &&
        !__HAL_GPIO_EXTI_GET_IT(RADAR_IRQ_PIN)) {
        q_push(timebase_us(), 1);
        g_radar.late_reads++;
    }
    __enable_irq();
    kick();
}
