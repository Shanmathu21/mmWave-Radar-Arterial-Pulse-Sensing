/**
 * @file    transport.h
 * @brief   Packet transport: framing (protocol.h), CRC-32 and a TX ring buffer drained to USB CDC.
 *
 * Producers enqueue whole packets; transport_poll() streams the ring to USB. Acquisition never blocks on USB: if the
 * ring is full the packet is dropped and counted, and its sequence number is still consumed so the host sees the
 * gap. While a flash recording runs, every packet is also handed to the flash recorder (flashlog.h).
 */
#pragma once
#include <stdint.h>
#include "protocol.h"

/** Packets dropped per type because the TX ring was full (reported in the heartbeat). */
extern volatile uint32_t g_tx_dropped[PKT_TYPE_COUNT];
/** Set by transport_poll() when the host opens the port; cleared by the consumer (main loop). */
extern volatile int g_host_connected_event;
/** Set by transport_poll() when the host closes the port; cleared by the consumer (main loop). */
extern volatile int g_host_disconnected_event;

/** @brief Reset the ring and build the CRC table. Call once before any transport_send(). */
void transport_init(void);

/**
 * @brief Frame and enqueue one packet (and record it in the flash while a recording runs).
 * @param type    Packet type.
 * @param t_us    Capture timestamp (timebase_us()).
 * @param payload Payload bytes.
 * @param len     Payload length in bytes.
 * @retval 0  Queued for USB.
 * @retval -1 Dropped for USB because the ring was full (counted in ::g_tx_dropped).
 * @note Single producer context (main loop) only; see the note in transport.c.
 */
int transport_send(pkt_type_t type, uint32_t t_us, const void *payload, uint32_t len);

/** @brief Main-loop task: detect port open/close and start the next USB transfer from the ring. */
void transport_poll(void);

/** @brief Called by the CDC layer (USB interrupt) when a transfer has completed. */
void transport_tx_done(void);

/** @return Bytes currently queued in the TX ring. */
uint32_t transport_ring_used(void);

/**
 * @brief zlib-compatible CRC-32 (IEEE 802.3, reflected, init and final XOR 0xFFFFFFFF).
 * @param p Data.
 * @param n Length in bytes.
 * @return CRC-32 of the data (equal to Python zlib.crc32).
 */
uint32_t transport_crc32(const void *p, uint32_t n);
