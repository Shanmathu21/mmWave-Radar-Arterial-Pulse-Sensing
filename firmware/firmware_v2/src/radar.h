#pragma once
#include <stdint.h>
#include "bgt60_cfg.h"

typedef struct __attribute__((packed)) {   /* PKT_RADAR payload header, 24 bytes. Must match fyp_proto.py */
    uint32_t frame_idx;        /* MCU frame counter since radar_start (gaps = MCU-side drops) */
    uint16_t cfg_id;           /* increments on every (re)configuration */
    uint16_t n_samples;
    uint16_t n_chirps;
    uint8_t  rx_mask;
    uint8_t  flags;            /* RADAR_FLAG_* */
    uint32_t words;            /* FIFO words in this frame (3 bytes each) */
    uint32_t fstat;            /* FSTAT register read right after the burst (fill should be 0) */
    uint32_t read_latency_us;  /* IRQ edge -> DMA complete */
} radar_frame_hdr_t;

#define RADAR_FLAG_FIFO_OU_ERR 0x01u
#define RADAR_FLAG_SPI_ERR     0x02u
#define RADAR_FLAG_LATE_TS     0x04u   /* IRQ edge was missed (line stuck high): timestamp = when the MCU noticed */

typedef struct {
    volatile int running;
    volatile int spi_owner_main;
    radar_cfg_t cfg;
    radar_achieved_t ach;
    uint32_t words;
    uint16_t cfg_id;
    uint16_t send_chirps;      /* 0 = whole frame to the host; N = only the first N chirps (live USB stream, CMD_STREAM).
                                  The chip still runs the full frame; the header says n_chirps = N, words = N chirps. */
    uint32_t frame_idx, frames_sent, frames_dropped_mcu, dma_errors, fifo_errors, spi_errors, late_reads, max_queue;
    int stop_rc;
} radar_state_t;

extern radar_state_t g_radar;

int  radar_start(const radar_cfg_t *cfg);
void radar_stop(void);
void radar_poll(void);     /* main loop: deferred reads + hand finished frames to transport */
