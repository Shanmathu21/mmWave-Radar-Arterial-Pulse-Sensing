#pragma once
#include <stdint.h>
/* Flash recorder on the W25N04KV: every USB packet (same framing + CRC) is also appended to the NAND as a byte
 * stream, page by page, skipping bad blocks. A dump streams the pages back as PKT_FLASH so the host rebuilds the
 * recording with the same parser as a live capture. */

/* PKT_FLASH payload: header + 2048 data bytes */
typedef struct __attribute__((packed)) {
    uint32_t page;           /* physical page address */
    uint8_t  sr3;            /* SR-3 after the page read (ECC-1:0 = bits 5:4) */
    uint8_t  flags;          /* bit0: last page of the dump */
    uint16_t len;            /* data bytes following (2048) */
} flash_pkt_hdr_t;

int  flashlog_probe(void);                    /* read-only: JEDEC, SR-1/2/3, bad-block scan; logs "FLASH ..." */
int  flashlog_test(uint32_t block);           /* erase/program/verify one block (destructive for that block) */
int  flashlog_scan(void);                     /* find end of stored data (read-only) */
uint32_t flashlog_end_block(void);            /* first erased block after the data */
uint32_t flashlog_recordings(void);
uint64_t flashlog_free_bytes(void);
int  flashlog_erase(uint32_t expected_end_block); /* erase blocks [0, end) if end matches the host's dump */
int  flashlog_rec_start(uint32_t max_seconds);/* append a recording after the stored data; 0 = no time limit */
void flashlog_rec_stop(void);                 /* flush and stop */
int  flashlog_dump_start(uint32_t max_pages, uint32_t start_page); /* stream pages back (refused while recording) */
void flashlog_poll(void);                     /* main loop: recorder / dump state machines */
void flashlog_tap(const void *p, uint32_t n); /* called by transport_send for each part of a packet */
int  flashlog_tap_begin(uint32_t total);      /* reserve room for a whole packet; 0 = record it */
int  flashlog_recording(void);
void flashlog_info(void);                     /* log recorder counters */
/* PERF counters: pages written, bytes dropped (both since REC start), ring max fill since the previous call (bytes),
 * block erases skipped because the block was already erased as the guard */
void flashlog_perf(uint32_t *pages, uint32_t *dropped, uint32_t *ring_max, uint32_t *erases_skipped);
