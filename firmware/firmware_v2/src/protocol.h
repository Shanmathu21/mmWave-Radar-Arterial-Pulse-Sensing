/**
 * @file    protocol.h
 * @brief   Wire format of the device -> host packet stream over USB CDC (also used for host -> device commands).
 *
 * Little-endian. Must match host/fyp_proto.py.
 *
 * | Offset | Size | Field   | Meaning                                                              |
 * |-------:|-----:|---------|----------------------------------------------------------------------|
 * | 0      | 4    | magic   | 0x52505946 ("FYPR" in memory)                                        |
 * | 4      | 1    | type    | ::pkt_type_t                                                         |
 * | 5      | 1    | version | 1                                                                    |
 * | 6      | 2    | flags   | reserved, 0                                                          |
 * | 8      | 4    | seq     | per-type sequence number; a gap means dropped packet(s) of that type |
 * | 12     | 4    | t_us    | shared TIM2 1 MHz timestamp at the moment the data was captured      |
 * | 16     | 4    | length  | payload bytes N                                                      |
 * | 20     | N    | payload | type-specific                                                        |
 * | 20+N   | 4    | crc32   | zlib/IEEE CRC-32 over bytes [0, 20+N)                                |
 *
 * The same byte stream is written to the NAND flash during a recording (flashlog.c), so a flash dump is parsed
 * exactly like a live capture.
 */
#pragma once
#include <stdint.h>

#define PKT_MAGIC   0x52505946u /**< Packet start marker ("FYPR" in memory). */
#define PKT_VERSION 1u          /**< Header version. */
#define PKT_HDR_LEN 20u         /**< Header length in bytes. */
#define PKT_CRC_LEN 4u          /**< Trailing CRC-32 length in bytes. */

/** Packet types. */
typedef enum {
    PKT_HEARTBEAT = 1, /**< ::hb_payload_t, 10 Hz. */
    PKT_LOG = 2,       /**< Text log line (log_printf()). */
    PKT_RADAR = 3,     /**< One radar frame (radar_frame_hdr_t + FIFO bytes). */
    PKT_PPG = 4,       /**< PPG FIFO samples (ppg_pkt_hdr_t + samples). */
    PKT_IMU = 5,       /**< One IMU sample (imu_pkt_t). */
    PKT_FLASH = 6,     /**< One NAND page of a flash dump (flash_pkt_hdr_t + 2048 bytes). */
    PKT_TYPE_COUNT     /**< Number of packet types (array size). */
} pkt_type_t;

/** Packet header (20 bytes, packed). */
typedef struct __attribute__((packed)) {
    uint32_t magic;  /**< ::PKT_MAGIC. */
    uint8_t type;    /**< ::pkt_type_t. */
    uint8_t version; /**< ::PKT_VERSION. */
    uint16_t flags;  /**< Reserved, 0. */
    uint32_t seq;    /**< Per-type sequence number. */
    uint32_t t_us;   /**< Capture timestamp (TIM2, 1 MHz). */
    uint32_t length; /**< Payload length in bytes. */
} pkt_hdr_t;

/** PKT_HEARTBEAT payload (version 1). */
typedef struct __attribute__((packed)) {
    uint32_t count;                      /**< Heartbeat counter. */
    uint32_t hal_tick_ms;                /**< SysTick-based ms counter (independent check of TIM2). */
    uint32_t sysclk_hz;                  /**< SYSCLK in Hz. */
    uint8_t clock_source;                /**< 1 = HSE 25 MHz, 0 = HSI fallback. */
    uint8_t usb_clock;                   /**< 1 = HSI48 + CRS. */
    uint16_t stage;                      /**< Firmware identifier (102 = firmware v2). */
    uint32_t tx_dropped[PKT_TYPE_COUNT]; /**< Packets dropped per type because the TX ring was full. */
    uint32_t crs_isr;                    /**< CRS->ISR snapshot (SYNCOK/SYNCWARN/ERR flags). */
    uint32_t cyccnt;                     /**< DWT cycle counter at the same instant (core-clock cross-check). */
} hb_payload_t;
