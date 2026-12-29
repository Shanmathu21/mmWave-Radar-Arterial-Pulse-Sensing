/**
 * @file    transport.c
 * @brief   Packet transport: TX ring buffer drained to USB CDC, CRC-32 (see transport.h).
 *
 * Producers enqueue whole packets into a 64 kB ring; transport_poll() hands contiguous chunks of it to the CDC
 * driver. A full ring drops the packet (counted), but its sequence number is still consumed so the host sees the
 * gap. The same bytes are also given to the flash recorder while a recording runs.
 */
#include <string.h>
#include "transport.h"
#include "flashlog.h"
#include "usbd_cdc_if.h"
#include "stm32h7xx.h"

#define RING_SIZE (64u * 1024u) /**< TX ring size in bytes (power of two). */
#define CHUNK_MAX (16u * 1024u) /**< Largest block handed to one CDC transfer. */

__attribute__((section(".dma_buffers"), aligned(32))) static uint8_t ring[RING_SIZE];
static volatile uint32_t head, tail; /**< head: write index, tail: read index (both free-running) */
static volatile uint32_t inflight;   /**< bytes currently owned by the USB stack */
static uint32_t seq[PKT_TYPE_COUNT];
volatile uint32_t g_tx_dropped[PKT_TYPE_COUNT];
volatile int g_host_connected_event;
volatile int g_host_disconnected_event;

/* ---- CRC-32 (IEEE 802.3, reflected, init/xorout 0xFFFFFFFF) == Python zlib.crc32 ---- */
static uint32_t crc_table[256];

/** Build the 256-entry CRC-32 lookup table (polynomial 0xEDB88320, reflected). */
static void crc_init(void)
{
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) {
            c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
        }
        crc_table[i] = c;
    }
}

/** Continue a CRC-32 over @p n bytes (no initial or final XOR). */
static uint32_t crc_update(uint32_t crc, const uint8_t *p, uint32_t n)
{
    while (n--) {
        crc = crc_table[(crc ^ *p++) & 0xFFu] ^ (crc >> 8);
    }
    return crc;
}

uint32_t transport_crc32(const void *p, uint32_t n)
{
    return crc_update(0xFFFFFFFFu, p, n) ^ 0xFFFFFFFFu;
}

void transport_init(void)
{
    crc_init();
    head = tail = inflight = 0;
}

/** Copy @p n bytes into the ring at free-running position @p pos (wrapping at the end). */
static void ring_put(uint32_t pos, const void *src, uint32_t n)
{
    const uint8_t *s = src;
    uint32_t off = pos & (RING_SIZE - 1u);
    uint32_t first = (n < RING_SIZE - off) ? n : RING_SIZE - off;
    memcpy(&ring[off], s, first);
    memcpy(&ring[0], s + first, n - first);
}

int transport_send(pkt_type_t type, uint32_t t_us, const void *payload, uint32_t len)
{
    uint32_t total = PKT_HDR_LEN + len + PKT_CRC_LEN;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t s = seq[type]++;
    uint32_t free_bytes = RING_SIZE - (head - tail);
    int usb_ok = total <= free_bytes;
    uint32_t pos = head;
    if (usb_ok) {
        head = pos + total; /* reserve space */
    } else {
        g_tx_dropped[type]++;
    }
    __set_PRIMASK(primask);

    pkt_hdr_t h = {PKT_MAGIC, (uint8_t)type, PKT_VERSION, 0, s, t_us, len};
    uint32_t crc = crc_update(0xFFFFFFFFu, (const uint8_t *)&h, sizeof h);
    crc = crc_update(crc, payload, len) ^ 0xFFFFFFFFu;
    if (flashlog_recording() && flashlog_tap_begin(total) == 0) {
        /* the same bytes also go to the NAND recorder */
        flashlog_tap(&h, sizeof h);
        flashlog_tap(payload, len);
        flashlog_tap(&crc, 4);
    }
    if (!usb_ok) {
        return -1;
    }
    ring_put(pos, &h, sizeof h);
    ring_put(pos + sizeof h, payload, len);
    ring_put(pos + sizeof h + len, &crc, 4);
    /* NOTE: single producer context (main loop). If interrupts also produce packets, a "committed" index is needed
       so that transport_poll() never sends a reserved but not yet written region. */
    return 0;
}

void transport_poll(void)
{
    static int was_ready, open_pending;
    int ready = cdc_ready();
    if (ready && !was_ready) {
        open_pending = 1; /* never lose an open edge, even if a transfer is still in flight */
    }
    if (!ready && was_ready) {
        open_pending = 0;
        g_host_disconnected_event = 1;
    }
    was_ready = ready;
    if (open_pending && ready && !inflight) {
        /* Host opened the port: drop the backlog queued while nobody was listening, so the stream starts live
           (timestamps arrive in real time). Sequence numbers continue. A transfer that was in flight when the
           previous session closed completes first (inflight == 0), then the ring is flushed. */
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        tail = head;
        __set_PRIMASK(primask);
        open_pending = 0;
        g_host_connected_event = 1; /* single source of truth for "port opened" (consumed by main) */
    }
    if (inflight || !ready) {
        return;
    }
    uint32_t avail = head - tail;
    if (!avail) {
        return;
    }
    uint32_t off = tail & (RING_SIZE - 1u);
    uint32_t n = avail;
    if (n > RING_SIZE - off) {
        n = RING_SIZE - off; /* contiguous part only */
    }
    if (n > CHUNK_MAX) {
        n = CHUNK_MAX;
    }
    inflight = n;
    if (cdc_transmit(&ring[off], n) != 0) {
        inflight = 0; /* CDC busy: retry on the next poll */
    }
}

void transport_tx_done(void)
{
    tail += inflight;
    inflight = 0;
}

uint32_t transport_ring_used(void)
{
    return head - tail;
}
