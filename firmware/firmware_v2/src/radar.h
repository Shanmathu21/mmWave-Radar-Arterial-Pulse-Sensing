/**
 * @file    radar.h
 * @brief   Radar frame acquisition: BGT60TR13C IRQ -> SPI DMA burst -> PKT_RADAR packets.
 */
#pragma once
#include <stdint.h>
#include "bgt60_cfg.h"

/** PKT_RADAR payload header (24 bytes, packed). Must match host/fyp_proto.py. */
typedef struct __attribute__((packed)) {
    uint32_t frame_idx;       /**< MCU frame counter since radar_start() (gaps = frames dropped on the MCU). */
    uint16_t cfg_id;          /**< Incremented on every (re)configuration. */
    uint16_t n_samples;       /**< Samples per chirp. */
    uint16_t n_chirps;        /**< Chirps in this packet. */
    uint8_t rx_mask;          /**< Enabled receivers. */
    uint8_t flags;            /**< RADAR_FLAG_* bits. */
    uint32_t words;           /**< FIFO words in this packet (3 bytes each). */
    uint32_t fstat;           /**< FSTAT register read right after the burst (fill should be 0). */
    uint32_t read_latency_us; /**< IRQ edge -> DMA complete. */
} radar_frame_hdr_t;

#define RADAR_FLAG_FIFO_OU_ERR 0x01u /**< Chip FIFO overflow/underflow (GSR0 FOU_ERR or FSTAT FOF_ERR). */
#define RADAR_FLAG_SPI_ERR     0x02u /**< SPI burst or clock-number error reported in GSR0. */
#define RADAR_FLAG_LATE_TS     0x04u /**< IRQ edge was missed (line stuck high): timestamp = when the MCU noticed. */

/** Acquisition state and statistics. */
typedef struct {
    volatile int running;        /**< 1 while frames are acquired. */
    volatile int spi_owner_main; /**< 1 while the main loop uses the SPI (no DMA read may start). */
    radar_cfg_t cfg;             /**< Active configuration. */
    radar_achieved_t ach;        /**< What the registers actually produce. */
    uint32_t words;              /**< FIFO words per frame. */
    uint16_t cfg_id;             /**< Configuration counter (radar_frame_hdr_t::cfg_id). */
    /** 0 = whole frame to the host; N = only the first N chirps (live USB stream, CMD_STREAM). The chip still runs
        the full frame; the header then says n_chirps = N and words = N chirps. */
    uint16_t send_chirps;
    uint32_t frame_idx;          /**< DMA reads started since radar_start(). */
    uint32_t frames_sent;        /**< Frames queued for USB / flash. */
    uint32_t frames_dropped_mcu; /**< IRQ edges dropped because the edge queue was full. */
    uint32_t dma_errors;         /**< DMA start or transfer errors. */
    uint32_t fifo_errors;        /**< Frames with a chip FIFO error flag. */
    uint32_t spi_errors;         /**< Frames with an SPI error flag in GSR0. */
    uint32_t late_reads;         /**< Frames read after a missed IRQ edge. */
    uint32_t max_queue;          /**< Longest edge queue seen. */
    int stop_rc;                 /**< bgt60_stop() result of the last stop. */
} radar_state_t;

/** Acquisition state. */
extern radar_state_t g_radar;

/**
 * @brief Configure the radar and start frame acquisition.
 *
 * Generates and writes the register list, verifies the chip ID and the register read-back, logs the configuration
 * ("RADAR ..." lines, including the full register list) and starts frame generation.
 *
 * @param cfg Radar settings.
 * @retval 0   Running.
 * @retval <0  bgt60_cfg_generate() error (configuration rejected), -12 frame larger than the chip FIFO,
 *             -20 wrong chip ID or register read-back mismatch, or a bgt60_start() error.
 */
int radar_start(const radar_cfg_t *cfg);

/** @brief Stop frame generation (TX off), disable the level shifters and log the acquisition statistics. */
void radar_stop(void);

/** @brief Main-loop task: hand finished frames to the transport, start deferred reads, recover missed IRQ edges. */
void radar_poll(void);
