/* Wire format MCU -> host over USB CDC. Little-endian. Must match tools/host/fyp_proto.py.
 *
 *   offset size field
 *   0      4    magic      = 0x52505946 ("FYPR" in memory)
 *   4      1    type       (pkt_type_t)
 *   5      1    version    = 1
 *   6      2    flags      (reserved, 0)
 *   8      4    seq        per-type sequence number; a gap = dropped packet(s) of that type
 *   12     4    t_us       shared TIM2 1 MHz timestamp at the moment the data was captured
 *   16     4    length     payload bytes
 *   20     N    payload
 *   20+N   4    crc32      zlib/IEEE CRC-32 over bytes [0, 20+N)
 */
#pragma once
#include <stdint.h>

#define PKT_MAGIC   0x52505946u
#define PKT_VERSION 1u
#define PKT_HDR_LEN 20u
#define PKT_CRC_LEN 4u

typedef enum {
    PKT_HEARTBEAT = 1,
    PKT_LOG       = 2,
    PKT_RADAR     = 3,
    PKT_PPG       = 4,
    PKT_IMU       = 5,
    PKT_FLASH     = 6,
    PKT_TYPE_COUNT
} pkt_type_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint8_t  type;
    uint8_t  version;
    uint16_t flags;
    uint32_t seq;
    uint32_t t_us;
    uint32_t length;
} pkt_hdr_t;

/* PKT_HEARTBEAT payload (version 1) */
typedef struct __attribute__((packed)) {
    uint32_t count;            /* heartbeat counter */
    uint32_t hal_tick_ms;      /* SysTick-based ms counter (independent check of TIM2) */
    uint32_t sysclk_hz;
    uint8_t  clock_source;     /* 1 = HSE 25 MHz, 0 = HSI fallback */
    uint8_t  usb_clock;        /* 1 = HSI48 + CRS */
    uint16_t stage;
    uint32_t tx_dropped[PKT_TYPE_COUNT];   /* packets dropped because the TX ring was full */
    uint32_t crs_isr;          /* CRS->ISR snapshot (SYNCOK/SYNCWARN/ERR flags) */
    uint32_t cyccnt;           /* DWT cycle counter at the same instant (core-clock cross-check) */
} hb_payload_t;
