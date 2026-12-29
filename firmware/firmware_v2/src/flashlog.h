/**
 * @file    flashlog.h
 * @brief   Flash recorder and dump on the W25N04KV NAND.
 *
 * While a recording runs, every packet sent by transport_send() (same framing and CRC as on USB) is also appended
 * to the NAND as a byte stream, page by page, skipping bad blocks. A dump streams the pages back as PKT_FLASH, so the
 * host rebuilds the recording with the same parser as a live capture.
 *
 * Data layout: recordings are appended. Each one starts on a fresh block whose first packet is the "REC started" log
 * line; blocks 0..end_block-1 hold data and end_block is the first good block whose page 0 is erased. Nothing is
 * overwritten; erasing happens only on the host's request after a verified dump (flashlog_erase()).
 */
#pragma once
#include <stdint.h>

/** PKT_FLASH payload header, followed by 2048 data bytes. */
typedef struct __attribute__((packed)) {
    uint32_t page; /**< Physical page address. */
    uint8_t sr3;   /**< SR-3 after the page read (ECC-1:0 = bits 5:4). */
    uint8_t flags; /**< Bit 0: last page of the dump. */
    uint16_t len;  /**< Data bytes that follow (2048). */
} flash_pkt_hdr_t;

/**
 * @brief Read-only device check: JEDEC ID, SR-1/2/3 and a bad-block scan; logs "FLASH ..." lines.
 * @retval 0  Pass.
 * @retval -1 Wrong JEDEC ID.
 * @retval -2 More bad blocks than the datasheet allows.
 */
int flashlog_probe(void);

/**
 * @brief Erase / program / verify test of one block (destroys the data in that block).
 * @param block Block to test.
 * @retval 0  Pass.
 * @retval -1 Refused (recorder or dump active, block out of range).
 * @retval -2 Factory-bad block.
 * @retval -3 Test failed.
 * @note Bring-up helper: not called by the current firmware (the linker drops it from the image).
 */
int flashlog_test(uint32_t block);

/** @brief Find the end of the stored data (read-only). @return 0, or -1 if the recorder or a dump is active. */
int flashlog_scan(void);

/**
 * @return First erased block after the stored data (scans if needed).
 * @note Not called by the current firmware (the linker drops it from the image).
 */
uint32_t flashlog_end_block(void);

/**
 * @return Number of recordings in the flash (scans if needed).
 * @note Not called by the current firmware (the linker drops it from the image).
 */
uint32_t flashlog_recordings(void);

/** @return Free bytes after the stored data, excluding known bad blocks (scans if needed). */
uint64_t flashlog_free_bytes(void);

/**
 * @brief Erase blocks [0, end) if @p expected_end_block matches the end of the stored data.
 *
 * The host passes the end block of the dump it has read and verified, so data recorded after that dump can never be
 * erased. Factory-bad blocks are skipped (their marks must survive).
 *
 * @retval 0  All data erased.
 * @retval -1 Refused: recording or dump in progress.
 * @retval -2 Refused: @p expected_end_block does not match.
 * @retval -3 Erase failures, or data still present afterwards.
 */
int flashlog_erase(uint32_t expected_end_block);

/**
 * @brief Start a recording appended after the stored data; logs "REC started ..." (the first recorded line).
 * @param max_seconds Time limit, 0 = none.
 * @retval 0  Started.
 * @retval -1 Already active.
 * @retval -2 Flash full.
 */
int flashlog_rec_start(uint32_t max_seconds);

/** @brief Stop accepting packets and flush the RAM ring to the flash; "REC stopped" is logged when done. */
void flashlog_rec_stop(void);

/**
 * @brief Start streaming pages back as PKT_FLASH (refused while recording).
 * @param max_pages  Page limit, 0 = all.
 * @param start_page First physical page.
 * @return 0 if started, -1 if a recording or dump is in progress.
 */
int flashlog_dump_start(uint32_t max_pages, uint32_t start_page);

/** @brief Main-loop task: runs the recorder (time-budgeted) and the dump state machines. */
void flashlog_poll(void);

/**
 * @brief Copy one part of a packet into the recorder ring (called by transport_send()).
 * @note  Only after flashlog_tap_begin() accepted the whole packet.
 */
void flashlog_tap(const void *p, uint32_t n);

/**
 * @brief Reserve ring space for a whole packet.
 * @param total Packet length in bytes.
 * @return 0 = record it; -1 = not recording, stopping, or no room (the bytes are counted as dropped).
 */
int flashlog_tap_begin(uint32_t total);

/** @return 1 while a recording runs or is being flushed. */
int flashlog_recording(void);

/** @brief Log the stored-data summary (when idle) and the recorder counters. */
void flashlog_info(void);

/**
 * @brief Counters for the PERF report.
 * @param[out] pages          Pages written since the recording started.
 * @param[out] dropped        Bytes dropped since the recording started.
 * @param[out] ring_max       Largest ring fill since the previous call (bytes).
 * @param[out] erases_skipped Block erases skipped because the block was already erased as the guard.
 */
void flashlog_perf(uint32_t *pages, uint32_t *dropped, uint32_t *ring_max, uint32_t *erases_skipped);
