/**
 * @file    radar.c
 * @brief   Radar frame acquisition: IRQ -> SPI1 DMA burst read into a frame buffer -> PKT_RADAR packet.
 *
 * Data flow:
 * 1. The radar raises its IRQ line when its FIFO holds one frame. The EXTI interrupt queues the edge time.
 * 2. A DMA burst read is started whenever the SPI and a frame buffer are free (from the EXTI interrupt, the
 *    DMA-complete interrupt or the main loop); it reads the whole frame into one of two buffers.
 * 3. radar_poll() (main loop) wraps each finished buffer in a PKT_RADAR packet and hands it to the transport.
 *
 * Acquisition (interrupts) and transport (main loop) are decoupled, so later on-MCU processing can consume frames
 * from the same buffers.
 *
 * Every IRQ edge time goes into a queue rather than a single "pending" slot: if an edge were lost while the SPI
 * was busy, the unread frame would keep the IRQ line high (no new rising edge) and acquisition would stop for the
 * rest of the recording. A frame that waits stays in the chip FIFO (8192 words). If the line is high with nothing
 * queued (an edge was missed anyway) the main loop reads the frame and marks its timestamp late
 * (::RADAR_FLAG_LATE_TS).
 *
 * Payload (PKT_RADAR version 1): radar_frame_hdr_t (24 B) | burst response (4 B: GSR0 + 3 padding bytes) |
 * FIFO bytes (3 per word, MSB first, two 12-bit samples per word, DS §5.2 Fig. 42 mode 3 order). The host
 * de-interleaves the samples.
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

#define MAX_WORDS 8192u /**< Chip FIFO depth in words (DS §5.2). */
#define HDR_ROOM  sizeof(radar_frame_hdr_t)
#define BUF_BYTES (HDR_ROOM + 4u + MAX_WORDS * 3u) /**< Header + burst response + largest frame. */

#define NBUF 2u /**< Frame buffers between DMA and transport (ring). */
#define QLEN 8u /**< IRQ edge times waiting for a read (power of two). */

/** Frame buffer states (fbuf_t::state). */
enum {
    FBUF_FREE = 0, /**< Available for the next DMA read. */
    FBUF_DMA = 1,  /**< DMA read in progress. */
    FBUF_READY = 2 /**< Frame complete, waiting for radar_poll(). */
};

/** One frame buffer. */
typedef struct {
    volatile uint8_t state; /**< FBUF_* value. */
    uint8_t late;           /**< Timestamp taken late (missed edge), see ::RADAR_FLAG_LATE_TS. */
    uint32_t t_irq_us;      /**< IRQ edge time (packet timestamp). */
    uint32_t t_done_us;     /**< DMA completion time. */
    uint32_t frame_idx;     /**< Frame counter at the start of the read. */
    uint8_t *mem;           /**< [header][4 B burst response][FIFO bytes]. */
} fbuf_t;

__attribute__((section(".dma_buffers"), aligned(32))) static uint8_t buf_mem[NBUF][BUF_BYTES];
__attribute__((section(".dma_buffers"), aligned(32))) static uint8_t tx_cmd[4u + MAX_WORDS * 3u];
static fbuf_t frame_buf[NBUF] = {{0, 0, 0, 0, 0, buf_mem[0]}, {0, 0, 0, 0, 0, buf_mem[1]}};
static volatile uint32_t w_idx, r_idx;   /**< next buffer for the DMA / for the transport (free-running) */
static volatile uint32_t q_time[QLEN];   /**< queued IRQ edge times */
static volatile uint8_t q_late[QLEN];    /**< queued "timestamp late" flags */
static volatile uint32_t q_head, q_tail; /**< edge queue indices (free-running) */

radar_state_t g_radar;
static uint32_t cfg_regs[BGT60_CFG_NREGS];

static void dma_done(int status);

/**
 * @brief Queue an IRQ edge time.
 * @note  The caller has interrupts disabled or is the EXTI interrupt.
 */
static void q_push(uint32_t t, uint8_t late)
{
    uint32_t n = q_head - q_tail;
    if (n >= QLEN) {
        g_radar.frames_dropped_mcu++; /* the chip FIFO is overflowing anyway */
        return;
    }
    q_time[q_head % QLEN] = t;
    q_late[q_head % QLEN] = late;
    q_head++;
    if (n + 1u > g_radar.max_queue) {
        g_radar.max_queue = n + 1u;
    }
}

/** Start the next queued read if the SPI and a buffer are free. Safe to call from any context. */
static void kick(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (g_radar.running && q_head != q_tail && !bgt60_dma_busy() && !g_radar.spi_owner_main) {
        fbuf_t *b = &frame_buf[w_idx % NBUF];
        if (b->state == FBUF_FREE) {
            uint32_t i = q_tail % QLEN;
            b->state = FBUF_DMA;
            b->t_irq_us = q_time[i];
            b->late = q_late[i];
            int rc = bgt60_fifo_read_dma(tx_cmd, b->mem + HDR_ROOM, 4u + g_radar.words * 3u, dma_done);
            if (rc == 0) {
                b->frame_idx = g_radar.frame_idx++;
                q_tail++;
            } else {
                /* -2 SPI not ready yet, -1 HAL error: keep the edge and retry */
                b->state = FBUF_FREE;
                if (rc == -1) {
                    g_radar.dma_errors++;
                }
            }
        }
    }
    __set_PRIMASK(primask);
}

/** DMA completion (SPI/DMA interrupt): mark the buffer ready and start the next read. */
static void dma_done(int status)
{
    fbuf_t *b = &frame_buf[w_idx % NBUF];
    b->t_done_us = timebase_us();
    if (status == 0) {
        b->state = FBUF_READY;
        w_idx++;
    } else {
        b->state = FBUF_FREE;
        g_radar.dma_errors++;
    }
    kick(); /* the chip FIFO may already hold the next frame */
}

/**
 * @brief HAL EXTI callback shared by all sensors: dispatches the PPG and IMU lines, queues radar IRQ edges.
 * @param pin EXTI line mask.
 */
void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (pin == PPG_INT_PIN_MASK) {
        ppg_exti(); /* PE15 MAX86174 INTB */
        return;
    }
    if (pin == IMU_INT_PIN_MASK) {
        imu_exti(); /* PB7 BMI270 INT1 */
        return;
    }
    if (pin != RADAR_IRQ_PIN || !g_radar.running) {
        return;
    }
    q_push(timebase_us(), 0);
    kick();
}

int radar_start(const radar_cfg_t *cfg)
{
    int rc = bgt60_cfg_generate(cfg, 1, cfg_regs, &g_radar.ach);
    if (rc) {
        log_printf("RADAR config rejected rc=%d", rc);
        return rc;
    }
    if (g_radar.ach.words_per_frame > MAX_WORDS) {
        /* one whole frame is read per burst: it must fit the chip FIFO */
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
    bgt60_set_spi_prescaler(3); /* 200 MHz / 8 = 25 MHz with MISO_HS_RD = 1 (bring-up stage 2 result) */
    uint32_t id = 0;
    bgt60_read(BGT60_REG_CHIP_ID, &id);
    int bad = bgt60_apply_config(bgt60_cfg_addrs, cfg_regs, BGT60_CFG_NREGS);
    memset(tx_cmd, 0, sizeof tx_cmd);
    tx_cmd[0] = (uint8_t)(BGT60_BURST_FIFO_CMD >> 24);
    tx_cmd[1] = (uint8_t)(BGT60_BURST_FIFO_CMD >> 16);
    tx_cmd[2] = (uint8_t)(BGT60_BURST_FIFO_CMD >> 8);
    tx_cmd[3] = (uint8_t)BGT60_BURST_FIFO_CMD;
    for (unsigned k = 0; k < NBUF; k++) {
        frame_buf[k].state = FBUF_FREE;
    }
    w_idx = r_idx = 0;
    q_head = q_tail = 0;
    g_radar.frames_sent = g_radar.frames_dropped_mcu = g_radar.dma_errors = g_radar.fifo_errors = 0;
    g_radar.spi_errors = g_radar.late_reads = g_radar.max_queue = 0;
    log_printf("RADAR chip 0x%06lX, cfg_id %u, %d regs written, read-back mismatches %d, SPI %lu Hz", (unsigned long)id,
               g_radar.cfg_id, BGT60_CFG_NREGS, bad, (unsigned long)g_bgt60.spi_hz);
    /* Full register list in two lines, for comparison with host/bgt60_config.py */
    for (int part = 0; part < 2; part++) {
        char line[200];
        int n = snprintf(line, sizeof line, "RADAR regs%d", part);
        for (int i = part * (BGT60_CFG_NREGS / 2); i < part * (BGT60_CFG_NREGS / 2) + (BGT60_CFG_NREGS / 2); i++) {
            n += snprintf(
                line + n, sizeof line - (size_t)n, " %08lX",
                (unsigned long)(((uint32_t)bgt60_cfg_addrs[i] << BGT60_SPI_ADDR_POS) | BGT60_SPI_WRITE | cfg_regs[i]));
        }
        log_printf("%s", line);
    }
    log_printf("RADAR achieved fs=%lu Hz f=%lu..%lu kHz chirp=%lu ns frame=%lu ns words=%lu gain=%u dB",
               (unsigned long)g_radar.ach.sample_rate_Hz, (unsigned long)(g_radar.ach.start_frequency_Hz / 1e3),
               (unsigned long)(g_radar.ach.end_frequency_Hz / 1e3),
               (unsigned long)(g_radar.ach.chirp_repetition_time_s * 1e9),
               (unsigned long)(g_radar.ach.frame_repetition_time_s * 1e9), (unsigned long)g_radar.words,
               g_radar.ach.if_gain_dB);
    if (id != BGT60TR13C_CHIP_ID || bad) {
        g_radar.spi_owner_main = 0;
        return -20;
    }
    g_radar.running = 1;
    rc = bgt60_start();
    g_radar.spi_owner_main = 0;
    log_printf("RADAR started rc=%d (TX power %u)", rc, cfg->tx_power_level);
    return rc;
}

void radar_stop(void)
{
    if (!g_radar.running) {
        return;
    }
    g_radar.running = 0;
    uint32_t t0 = HAL_GetTick();
    while (bgt60_dma_busy() && HAL_GetTick() - t0 < 50) {
    }
    g_radar.spi_owner_main = 1;
    int rc = bgt60_stop();
    g_radar.spi_owner_main = 0;
    bgt60_shifters(0);
    g_radar.send_chirps = 0; /* the next start (recording) sends whole frames again */
    g_radar.stop_rc = rc;
    log_printf("RADAR stopped rc=%d reads=%lu sent=%lu late_ts=%lu queue_drop=%lu max_queue=%lu dma_err=%lu "
               "fifo_err=%lu spi_err=%lu",
               rc, (unsigned long)g_radar.frame_idx, (unsigned long)g_radar.frames_sent,
               (unsigned long)g_radar.late_reads, (unsigned long)g_radar.frames_dropped_mcu,
               (unsigned long)g_radar.max_queue, (unsigned long)g_radar.dma_errors, (unsigned long)g_radar.fifo_errors,
               (unsigned long)g_radar.spi_errors);
}

void radar_poll(void)
{
    if (!g_radar.running) {
        return;
    }
    /* Live stream: send only the first send_chirps chirps. The FIFO holds chirp after chirp (DS Fig. 42 mode 3), so
       these are the first bytes; only possible when one chirp is a whole number of FIFO words (samples x RX even). */
    uint32_t n_ch = g_radar.cfg.num_chirps_per_frame, n_rx = (uint32_t)__builtin_popcount(g_radar.cfg.rx_mask);
    uint32_t send_ch = n_ch;
    if (g_radar.send_chirps && g_radar.send_chirps < n_ch && (g_radar.cfg.num_samples_per_chirp * n_rx) % 2u == 0u) {
        send_ch = g_radar.send_chirps;
    }
    uint32_t send_words = g_radar.cfg.num_samples_per_chirp * n_rx / 2u * send_ch;
    if (send_ch == n_ch) {
        send_words = g_radar.words;
    }
    while (frame_buf[r_idx % NBUF].state == FBUF_READY) {
        /* finished frames, oldest first */
        fbuf_t *b = &frame_buf[r_idx % NBUF];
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
        /* GSR0 error bits (DS Table 44) */
        if (gsr0 & BGT60_GSR0_FOU_ERR) {
            h->flags |= RADAR_FLAG_FIFO_OU_ERR;
            g_radar.fifo_errors++;
        }
        if (gsr0 & (BGT60_GSR0_BURST_ERROR | BGT60_GSR0_CLK_NUM_ERROR)) {
            h->flags |= RADAR_FLAG_SPI_ERR;
            g_radar.spi_errors++;
        }
        /* FIFO status after the read (DS Table 43): fill = data still waiting in the chip FIFO, FOF/FUF clear.
           Claim the SPI with interrupts off, so no IRQ can start a DMA between the check and the claim. */
        __disable_irq();
        int claim = !bgt60_dma_busy();
        if (claim) {
            g_radar.spi_owner_main = 1;
        }
        __enable_irq();
        if (claim) {
            uint32_t fs = 0;
            bgt60_read(BGT60_REG_FSTAT, &fs);
            g_radar.spi_owner_main = 0;
            h->fstat = fs;
            if (fs & BGT60_FSTAT_FOF_ERR) {
                h->flags |= RADAR_FLAG_FIFO_OU_ERR;
                g_radar.fifo_errors++;
            }
            kick(); /* edges that came during the FSTAT read */
        }
        if (transport_send(PKT_RADAR, b->t_irq_us, b->mem, HDR_ROOM + 4u + send_words * 3u) == 0) {
            g_radar.frames_sent++;
        }
        b->state = FBUF_FREE;
        r_idx++;
    }
    kick(); /* buffers freed: start a queued read */
    /* Missed edge: the line is high (a whole frame waits) but nothing is queued or being read -> read it now */
    __disable_irq();
    if (q_head == q_tail && !bgt60_dma_busy() && !g_radar.spi_owner_main && bgt60_irq_level() &&
        !__HAL_GPIO_EXTI_GET_IT(RADAR_IRQ_PIN)) {
        q_push(timebase_us(), 1);
        g_radar.late_reads++;
    }
    __enable_irq();
    kick();
}
