#pragma once
#include <stdint.h>
#include "protocol.h"

extern volatile uint32_t g_tx_dropped[PKT_TYPE_COUNT];
extern volatile int g_host_connected_event;
extern volatile int g_host_disconnected_event;   /* set by transport_poll when the host closes the port */

void transport_init(void);
int transport_send(pkt_type_t type, uint32_t t_us, const void *payload, uint32_t len); /* 0 ok, -1 dropped */
void transport_poll(void);       /* call from the main loop */
void transport_tx_done(void);    /* called by the CDC layer when a transfer completes */
uint32_t transport_ring_used(void);

uint32_t transport_crc32(const void *p, uint32_t n);   /* zlib-compatible CRC32 */
