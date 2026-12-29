/**
 * @file    flashlog.c
 * @brief   Flash recorder and dump for the W25N04KV (see flashlog.h; datasheet references in w25n.c).
 *
 * NAND rules followed (W25N04KV datasheet Rev C): erase a block before programming it (programming only turns
 * 1 -> 0); program the pages of a block in ascending order (8.2.10); full 2048-byte main-area pages (one program per
 * page, NoP 4); never touch the spare area (factory bad-block marks live at spare byte 0 of page 0, 10.2); check
 * E-FAIL / P-FAIL after each erase / program (7.3.2/7.3.3); WREN before every load / program / erase (8.2.5).
 *
 * Recorder: transport_send() copies each packet into a 128 kB RAM ring (flashlog_tap()); the recorder state machine
 * moves full pages from the ring to the NAND. Per block: PREP -> ERASING (only if the block was not already erased
 * as the previous block's guard) -> GUARD -> GUARD_ERASING (erase the next good block) -> 64 x (WAITDATA ->
 * PROGRAMMING). An erased block therefore always follows the newest data: the end marker survives a power cut in
 * the middle of a recording, and stale data from earlier use of the chip is never mistaken for part of a recording.
 *
 * The recorder runs for up to REC_BUDGET_US per main-loop pass instead of one state step per pass: with the blocking
 * I2C reads of PPG and IMU at 200 Hz a pass takes about 2 ms, and one step per pass (2+ passes per page) capped the
 * write rate at about 0.45 MB/s.
 */
#include <stdio.h>
#include <string.h>
#include "stm32h7xx_hal.h"
#include "flashlog.h"
#include "w25n.h"
#include "log.h"
#include "timebase.h"
#include "transport.h"
#include "protocol.h"

#define FRING_SIZE (128u * 1024u) /**< Recorder RAM ring in bytes (power of two). */
__attribute__((section(".dma_buffers"), aligned(32))) static uint8_t fring[FRING_SIZE];
static volatile uint32_t f_head, f_tail; /**< ring write / read positions (free-running) */
static uint8_t pagebuf[W25N_PAGE_SIZE];
static uint8_t bad_blocks[W25N_BLOCKS / 8]; /**< bitmap of blocks found bad (factory mark or E-/P-FAIL) */
static int nand_ready;                      /**< w25n_init() done */

#define REC_BUDGET_US 1000u       /**< Longest recorder turn per pass (the IMU has no FIFO: 5 ms per sample). */
#define NO_BLOCK      0xFFFFFFFFu /**< "No guard block". */

/** Recorder states. */
enum {
    R_OFF,          /**< Not recording. */
    R_PREP,         /**< Skip bad blocks, start erasing the next block (unless already erased as the guard). */
    R_ERASING,      /**< Waiting for the erase of the block about to be written. */
    R_WAITDATA,     /**< Waiting for a full page in the ring (or flushing the last partial page). */
    R_PROGRAMMING,  /**< Waiting for a page program to finish. */
    R_GUARD,        /**< Start erasing the next good block (the guard). */
    R_GUARD_ERASING /**< Waiting for the guard erase. */
};

/** Recorder state and counters (reset at every flashlog_rec_start()). */
static struct {
    int state, stopping, pending_page;
    uint32_t block, page_in_block, pages, bytes, dropped, bad_skipped, erase_fail, prog_fail, t0_ms, max_ms,
        max_prog_us, t_prog0, max_erase_us, t_erase0, guard_block, ring_max, erases_skipped;
} rec;

/** Dump state. */
static struct {
    int active;
    uint32_t block, page_in_block, pages, max_pages, ecc_corr, ecc_fail, skipped;
} dump;

/** Stored-data summary from the last flashlog_scan() (valid == 0: rescan when needed). */
static struct {
    int valid;
    uint32_t end_block, recordings, bad;
} store;

/** Mark block @p b as bad. */
static void mark_bad(uint32_t b)
{
    bad_blocks[b >> 3] |= (uint8_t)(1u << (b & 7u));
}

/** @return 1 if block @p b was found bad earlier. */
static int known_bad(uint32_t b)
{
    return (bad_blocks[b >> 3] >> (b & 7u)) & 1u;
}

/** Initialise the NAND driver on first use. */
static void ensure_init(void)
{
    if (!nand_ready) {
        w25n_init();
        nand_ready = 1;
    }
}

int flashlog_probe(void)
{
    ensure_init();
    uint32_t id = w25n_jedec();
    uint8_t s1 = w25n_get_sr(W25N_SR1), s2 = w25n_get_sr(W25N_SR2), s3 = w25n_get_sr(W25N_SR3);
    log_printf("FLASH SPI2 %lu Hz JEDEC=%06lX (expect EFAA23) SR1=0x%02X SR2=0x%02X SR3=0x%02X",
               (unsigned long)g_w25n_spi_hz, (unsigned long)id, s1, s2, s3);
    if (id != W25N_JEDEC_ID) {
        log_printf("FLASH RESULT FAIL id");
        return -1;
    }
    uint32_t t = HAL_GetTick(), nbad = 0;
    char buf[160];
    int n = 0;
    n += snprintf(buf + n, sizeof buf - n, "FLASH bad blocks:");
    memset(bad_blocks, 0, sizeof bad_blocks);
    for (uint32_t b = 0; b < W25N_BLOCKS; b++) {
        if (w25n_block_is_bad(b)) {
            mark_bad(b);
            nbad++;
            if (n < (int)sizeof buf - 8) {
                n += snprintf(buf + n, sizeof buf - n, " %lu", (unsigned long)b);
            }
        }
    }
    log_printf("FLASH scan %lu blocks in %lu ms: %lu bad (DS: >= 4016 valid)", (unsigned long)W25N_BLOCKS,
               (unsigned long)(HAL_GetTick() - t), (unsigned long)nbad);
    if (nbad) {
        log_printf("%s", buf);
    }
    int pass = nbad <= (W25N_BLOCKS - W25N_MIN_VALID_BLOCKS);
    log_printf("FLASH RESULT %s", pass ? "PASS" : "FAIL");
    return pass ? 0 : -2;
}

/** Test pattern byte @p i of page @p page (flashlog_test()). */
static uint8_t pat(uint32_t page, uint32_t i)
{
    return (uint8_t)((page * 131u) ^ (i * 7u) ^ (i >> 8) ^ 0x5Au);
}

int flashlog_test(uint32_t block)
{
    ensure_init();
    if (rec.state != R_OFF || dump.active) {
        log_printf("FLASH test refused: recorder/dump active");
        return -1;
    }
    if (block >= W25N_BLOCKS) {
        return -1;
    }
    uint32_t p0 = block * W25N_PAGES_PER_BLOCK;
    uint8_t s1 = w25n_get_sr(W25N_SR1), s3;
    if (s1 != 0x00) {
        /* still protected (power-up default): confirm the E-FAIL / P-FAIL bit positions harmlessly */
        w25n_block_erase_start(block);
        w25n_wait(20000, &s3);
        uint8_t se = s3;
        w25n_program_start(p0);
        w25n_wait(2000, &s3);
        log_printf("FLASH protected SR1=0x%02X: erase -> SR3=0x%02X (E-FAIL b2), program -> SR3=0x%02X (P-FAIL b3)", s1,
                   se, s3);
    }
    if (w25n_block_is_bad(block)) {
        log_printf("FLASH test: block %lu is factory bad", (unsigned long)block);
        return -2;
    }
    w25n_set_sr1(0x00);
    s1 = w25n_get_sr(W25N_SR1);

    /* 1. erase and check that every byte reads FFh */
    uint32_t t = timebase_us();
    w25n_block_erase_start(block);
    int to = w25n_wait(20000, &s3);
    uint32_t t_be = timebase_us() - t;
    int efail = to || (s3 & W25N_EFAIL);
    uint32_t nonff = 0, ecc_bad = 0;
    for (uint32_t p = 0; p < W25N_PAGES_PER_BLOCK; p++) {
        w25n_page_read_start(p0 + p);
        w25n_wait(1000, &s3);
        w25n_read_buf(0, pagebuf, W25N_PAGE_SIZE);
        for (uint32_t i = 0; i < W25N_PAGE_SIZE; i++) {
            nonff += pagebuf[i] != 0xFF;
        }
    }

    /* 2. program all pages with a pattern, measuring load and program times */
    uint32_t tpp_max = 0, tpp_sum = 0, pfail = 0, t_load_sum = 0;
    for (uint32_t p = 0; p < W25N_PAGES_PER_BLOCK; p++) {
        for (uint32_t i = 0; i < W25N_PAGE_SIZE; i++) {
            pagebuf[i] = pat(p0 + p, i);
        }
        uint32_t tl = timebase_us();
        w25n_load(0, pagebuf, W25N_PAGE_SIZE);
        t_load_sum += timebase_us() - tl;
        t = timebase_us();
        w25n_program_start(p0 + p);
        to = w25n_wait(5000, &s3);
        uint32_t d = timebase_us() - t;
        tpp_sum += d;
        if (d > tpp_max) {
            tpp_max = d;
        }
        pfail += to || (s3 & W25N_PFAIL);
    }

    /* 3. read back and compare */
    uint32_t mism = 0, t_rd_max = 0;
    for (uint32_t p = 0; p < W25N_PAGES_PER_BLOCK; p++) {
        t = timebase_us();
        w25n_page_read_start(p0 + p);
        w25n_wait(1000, &s3);
        uint32_t d = timebase_us() - t;
        if (d > t_rd_max) {
            t_rd_max = d;
        }
        if (W25N_SR3_ECC(s3)) {
            ecc_bad++;
        }
        w25n_read_buf(0, pagebuf, W25N_PAGE_SIZE);
        for (uint32_t i = 0; i < W25N_PAGE_SIZE; i++) {
            mism += pagebuf[i] != pat(p0 + p, i);
        }
    }

    /* 4. erase again and check the first page */
    w25n_block_erase_start(block);
    w25n_wait(20000, &s3);
    uint32_t nonff2 = 0;
    w25n_page_read_start(p0);
    w25n_wait(1000, 0);
    w25n_read_buf(0, pagebuf, W25N_PAGE_SIZE);
    for (uint32_t i = 0; i < W25N_PAGE_SIZE; i++) {
        nonff2 += pagebuf[i] != 0xFF;
    }
    int pass = !efail && nonff == 0 && pfail == 0 && mism == 0 && ecc_bad == 0 && nonff2 == 0 && s1 == 0x00;
    log_printf("FLASH test block %lu: SR1 now 0x%02X | erase %lu us %s, erased non-FF bytes %lu | program 64 pages: "
               "tPP avg %lu max %lu us, P-FAIL %lu, load 2048 B avg %lu us | read-back mismatches %lu, ECC flags %lu, "
               "tRD max %lu us | re-erase non-FF %lu",
               (unsigned long)block, s1, (unsigned long)t_be, efail ? "E-FAIL" : "ok", (unsigned long)nonff,
               (unsigned long)(tpp_sum / 64u), (unsigned long)tpp_max, (unsigned long)pfail,
               (unsigned long)(t_load_sum / 64u), (unsigned long)mism, (unsigned long)ecc_bad, (unsigned long)t_rd_max,
               (unsigned long)nonff2);
    log_printf("FLASH TEST %s", pass ? "PASS" : "FAIL");
    return pass ? 0 : -3;
}

/** @return 1 if all bytes of the page buffer @p p are FFh. */
static int page_erased(const uint8_t *p)
{
    for (uint32_t i = 0; i < W25N_PAGE_SIZE; i++) {
        if (p[i] != 0xFFu) {
            return 0;
        }
    }
    return 1;
}

/** Read page @p pib of @p block into pagebuf; @return 1 if it is erased. */
static int block_page_erased(uint32_t block, uint32_t pib)
{
    uint8_t s3;
    w25n_page_read_start(block * W25N_PAGES_PER_BLOCK + pib);
    w25n_wait(1000, &s3);
    w25n_read_buf(0, pagebuf, W25N_PAGE_SIZE);
    return page_erased(pagebuf);
}

/**
 * @brief Decide whether an erased page @p pib of @p block is free space rather than data.
 *
 * A page full of FFh could in theory be data (for example saturated radar samples), so it only counts as erased
 * space if a second page of the same block (page 1 for page 0, otherwise the last page) is erased too.
 */
static int is_free_space(uint32_t block, uint32_t pib)
{
    uint32_t other = pib == 0u ? 1u : W25N_PAGES_PER_BLOCK - 1u;
    return pib == other || block_page_erased(block, other);
}

/** @return 1 if the page starts with the "REC started" log packet (first packet of a recording). */
static int page_is_rec_start(const uint8_t *p)
{
    pkt_hdr_t h;
    memcpy(&h, p, sizeof h);
    return h.magic == PKT_MAGIC && h.type == PKT_LOG && h.length >= 11u &&
           memcmp(p + PKT_HDR_LEN, "REC started", 11) == 0;
}

int flashlog_scan(void)
{
    ensure_init();
    if (rec.state != R_OFF || dump.active) {
        return -1;
    }
    uint8_t s3;
    store.end_block = W25N_BLOCKS;
    store.recordings = 0;
    store.bad = 0;
    for (uint32_t b = 0; b < W25N_BLOCKS; b++) {
        if (known_bad(b) || w25n_block_is_bad(b)) {
            mark_bad(b);
            store.bad++;
            continue;
        }
        w25n_page_read_start(b * W25N_PAGES_PER_BLOCK);
        w25n_wait(1000, &s3);
        w25n_read_buf(0, pagebuf, W25N_PAGE_SIZE);
        if (page_erased(pagebuf)) {
            if (is_free_space(b, 0)) {
                store.end_block = b;
                break;
            }
            continue; /* page of FFh data: the block holds data */
        }
        store.recordings += page_is_rec_start(pagebuf);
    }
    store.valid = 1;
    return 0;
}

uint32_t flashlog_end_block(void)
{
    if (!store.valid) {
        flashlog_scan();
    }
    return store.end_block;
}

uint32_t flashlog_recordings(void)
{
    if (!store.valid) {
        flashlog_scan();
    }
    return store.recordings;
}

uint64_t flashlog_free_bytes(void)
{
    if (!store.valid) {
        flashlog_scan();
    }
    uint32_t bad_after = 0;
    for (uint32_t b = store.end_block; b < W25N_BLOCKS; b++) {
        bad_after += known_bad(b);
    }
    uint32_t free_blocks = W25N_BLOCKS - store.end_block - bad_after;
    return (uint64_t)free_blocks * W25N_PAGES_PER_BLOCK * W25N_PAGE_SIZE;
}

int flashlog_erase(uint32_t expected_end_block)
{
    ensure_init();
    if (rec.state != R_OFF || dump.active) {
        log_printf("ERASE refused: recording or dump in progress");
        return -1;
    }
    flashlog_scan();
    if (expected_end_block != store.end_block) {
        log_printf("ERASE refused: host read up to block %lu, flash data ends at block %lu (dump again)",
                   (unsigned long)expected_end_block, (unsigned long)store.end_block);
        return -2;
    }
    w25n_set_sr1(0x00); /* unprotect the array (volatile) */
    uint32_t n = 0, efail = 0, skipped = 0, t0 = HAL_GetTick(), recs = store.recordings;
    uint8_t s3;
    for (uint32_t b = 0; b < store.end_block; b++) {
        if (known_bad(b) || w25n_block_is_bad(b)) {
            skipped++;
            continue;
        }
        w25n_block_erase_start(b);
        if (w25n_wait(20000, &s3) || (s3 & W25N_EFAIL)) {
            efail++;
            mark_bad(b);
        } else {
            n++;
        }
        if ((b & 15u) == 0u) {
            transport_poll();
        }
    }
    flashlog_scan();
    log_printf("ERASE done: %lu blocks erased (%lu recordings), E-FAIL %lu, bad skipped %lu, %lu ms; "
               "data now ends at block %lu",
               (unsigned long)n, (unsigned long)recs, (unsigned long)efail, (unsigned long)skipped,
               (unsigned long)(HAL_GetTick() - t0), (unsigned long)store.end_block);
    return (efail || store.end_block != 0) ? -3 : 0;
}

/* ---------------------------------------------------------------------------------------------------------------
 * Recorder
 * --------------------------------------------------------------------------------------------------------------- */

int flashlog_recording(void)
{
    return rec.state != R_OFF;
}

int flashlog_tap_begin(uint32_t total)
{
    if (rec.state == R_OFF || rec.stopping == 2) {
        return -1;
    }
    uint32_t used = f_head - f_tail;
    if (FRING_SIZE - used < total) {
        rec.dropped += total;
        rec.ring_max = FRING_SIZE;
        return -1;
    }
    if (used + total > rec.ring_max) {
        rec.ring_max = used + total;
    }
    return 0;
}

void flashlog_perf(uint32_t *pages, uint32_t *dropped, uint32_t *ring_max, uint32_t *erases_skipped)
{
    *pages = rec.pages;
    *dropped = rec.dropped;
    *ring_max = rec.ring_max;
    *erases_skipped = rec.erases_skipped;
    rec.ring_max = f_head - f_tail; /* maximum fill since the previous call */
}

void flashlog_tap(const void *p, uint32_t n)
{
    const uint8_t *s = p;
    uint32_t off = f_head & (FRING_SIZE - 1u);
    uint32_t first = (n < FRING_SIZE - off) ? n : FRING_SIZE - off;
    memcpy(&fring[off], s, first);
    memcpy(&fring[0], s + first, n - first);
    f_head += n;
    rec.bytes += n;
}

/** Move @p n bytes from the ring to @p dst. */
static void ring_take(uint8_t *dst, uint32_t n)
{
    uint32_t off = f_tail & (FRING_SIZE - 1u);
    uint32_t first = (n < FRING_SIZE - off) ? n : FRING_SIZE - off;
    memcpy(dst, &fring[off], first);
    memcpy(dst + first, &fring[0], n - first);
    f_tail += n;
}

int flashlog_rec_start(uint32_t max_seconds)
{
    ensure_init();
    if (rec.state != R_OFF || dump.active) {
        log_printf("REC refused: already active");
        return -1;
    }
    if (!store.valid) {
        flashlog_scan();
    }
    if (store.end_block >= W25N_BLOCKS) {
        log_printf("REC refused: flash full");
        return -2;
    }
    w25n_set_sr1(0x00); /* unprotect the array (volatile) */
    memset(&rec, 0, sizeof rec);
    rec.guard_block = NO_BLOCK;  /* the first block is always erased before use */
    rec.block = store.end_block; /* append after the stored recordings */
    f_head = f_tail = 0;
    rec.max_ms = max_seconds * 1000u;
    rec.t0_ms = HAL_GetTick();
    rec.state = R_PREP;
    log_printf("REC started #%lu at block %lu (%lu earlier recordings kept), SR1=0x%02X",
               (unsigned long)(store.recordings + 1u), (unsigned long)rec.block, (unsigned long)store.recordings,
               w25n_get_sr(W25N_SR1));
    store.valid = 0; /* the layout changes: rescan when next needed */
    return 0;        /* the caller (app.c) starts the sensors after this line */
}

void flashlog_info(void)
{
    if (rec.state == R_OFF && !dump.active) {
        uint64_t fb = flashlog_free_bytes();
        log_printf("FLASH data: %lu recordings in blocks 0..%ld, %lu bad blocks, %lu MB free",
                   (unsigned long)store.recordings, (long)store.end_block - 1, (unsigned long)store.bad,
                   (unsigned long)(fb >> 20));
    }
    log_printf("REC state=%d pages=%lu (%lu kB) bytes_in=%lu dropped=%lu bad_skipped=%lu erase_fail=%lu prog_fail=%lu "
               "block=%lu max_tPP=%lu us max_tBE=%lu us ring=%lu",
               rec.state, (unsigned long)rec.pages, (unsigned long)(rec.pages * 2u), (unsigned long)rec.bytes,
               (unsigned long)rec.dropped, (unsigned long)rec.bad_skipped, (unsigned long)rec.erase_fail,
               (unsigned long)rec.prog_fail, (unsigned long)rec.block, (unsigned long)rec.max_prog_us,
               (unsigned long)rec.max_erase_us, (unsigned long)(f_head - f_tail));
}

void flashlog_rec_stop(void)
{
    if (rec.state == R_OFF || rec.stopping) {
        return;
    }
    log_printf("REC stop after %lu ms", (unsigned long)(HAL_GetTick() - rec.t0_ms)); /* still recorded */
    rec.stopping = 2; /* no more packets accepted; flush */
}

/**
 * While the NAND is busy: keep polling (return 1) only if a full page is already waiting or the recorder is
 * flushing; otherwise hand the CPU back to the main loop (return 0).
 */
static int busy_wait_worthwhile(void)
{
    return (f_head - f_tail) >= W25N_PAGE_SIZE || rec.stopping;
}

/**
 * @brief Run one recorder state step.
 * @return 1 if the recorder can continue right away, 0 if it is waiting (flash busy with nothing queued, no data
 *         yet, or off).
 */
static int rec_poll(void)
{
    uint8_t s3;
    if (rec.max_ms && !rec.stopping && HAL_GetTick() - rec.t0_ms >= rec.max_ms) {
        flashlog_rec_stop();
    }
    switch (rec.state) {
    case R_PREP:
        while (rec.block < W25N_BLOCKS && (known_bad(rec.block) || w25n_block_is_bad(rec.block))) {
            mark_bad(rec.block);
            rec.bad_skipped++;
            rec.block++;
        }
        if (rec.block >= W25N_BLOCKS) {
            log_printf("REC flash full");
            rec.stopping = 2;
            rec.state = R_OFF;
            return 0;
        }
        if (rec.block == rec.guard_block) {
            /* already erased (and checked) as the previous block's guard */
            rec.erases_skipped++;
            rec.state = R_GUARD;
            return 1;
        }
        w25n_block_erase_start(rec.block);
        rec.t_erase0 = timebase_us();
        rec.state = R_ERASING;
        return 1;
    case R_ERASING:
        /* the block about to be written */
        s3 = w25n_get_sr(W25N_SR3);
        if (s3 & W25N_BUSY) {
            return busy_wait_worthwhile();
        }
        {
            uint32_t d = timebase_us() - rec.t_erase0;
            if (d > rec.max_erase_us) {
                rec.max_erase_us = d;
            }
        }
        if (s3 & W25N_EFAIL) {
            rec.erase_fail++;
            mark_bad(rec.block);
            rec.block++;
            rec.state = R_PREP;
            return 1;
        }
        rec.state = R_GUARD;
        return 1;
    case R_GUARD: {
        /* Guard: erase the NEXT good block before writing into this one, so an erased block always follows the
           newest data */
        uint32_t g = rec.block + 1u;
        while (g < W25N_BLOCKS && (known_bad(g) || w25n_block_is_bad(g))) {
            g++;
        }
        if (g >= W25N_BLOCKS) {
            /* last good block of the chip: nothing to guard */
            rec.guard_block = NO_BLOCK;
            rec.page_in_block = 0;
            rec.state = R_WAITDATA;
            return 1;
        }
        rec.guard_block = g;
        w25n_block_erase_start(g);
        rec.t_erase0 = timebase_us();
        rec.state = R_GUARD_ERASING;
        return 1;
    }
    case R_GUARD_ERASING:
        s3 = w25n_get_sr(W25N_SR3);
        if (s3 & W25N_BUSY) {
            return busy_wait_worthwhile();
        }
        {
            uint32_t d = timebase_us() - rec.t_erase0;
            if (d > rec.max_erase_us) {
                rec.max_erase_us = d;
            }
        }
        if (s3 & W25N_EFAIL) {
            /* that block is bad: guard with the next good one */
            rec.erase_fail++;
            mark_bad(rec.guard_block);
            rec.guard_block = NO_BLOCK;
            rec.state = R_GUARD;
            return 1;
        }
        rec.page_in_block = 0;
        rec.state = R_WAITDATA;
        return 1;
    case R_WAITDATA: {
        uint32_t used = f_head - f_tail;
        if (!rec.pending_page) {
            if (used >= W25N_PAGE_SIZE) {
                ring_take(pagebuf, W25N_PAGE_SIZE);
            } else if (rec.stopping && used) {
                memset(pagebuf, 0xFF, sizeof pagebuf); /* pad the last page with erased bytes */
                ring_take(pagebuf, used);
            } else {
                if (rec.stopping) {
                    rec.state = R_OFF;
                    log_printf("REC stopped");
                    flashlog_info();
                }
                return 0;
            }
            rec.pending_page = 1;
        }
        w25n_load(0, pagebuf, W25N_PAGE_SIZE);
        w25n_program_start(rec.block * W25N_PAGES_PER_BLOCK + rec.page_in_block);
        rec.t_prog0 = timebase_us();
        rec.state = R_PROGRAMMING;
        return 1;
    }
    case R_PROGRAMMING:
        s3 = w25n_get_sr(W25N_SR3);
        if (s3 & W25N_BUSY) {
            return busy_wait_worthwhile();
        }
        {
            uint32_t d = timebase_us() - rec.t_prog0;
            if (d > rec.max_prog_us) {
                rec.max_prog_us = d;
            }
        }
        if (s3 & W25N_PFAIL) {
            /* retry the same data in the next good block */
            rec.prog_fail++;
            mark_bad(rec.block);
            rec.block++;
            rec.state = R_PREP;
            return 1;
        }
        rec.pending_page = 0;
        rec.pages++;
        if (++rec.page_in_block >= W25N_PAGES_PER_BLOCK) {
            rec.block++;
            rec.state = R_PREP;
        } else {
            rec.state = R_WAITDATA;
        }
        return 1;
    default:
        return 0;
    }
}

/* ---------------------------------------------------------------------------------------------------------------
 * Dump
 * --------------------------------------------------------------------------------------------------------------- */

int flashlog_dump_start(uint32_t max_pages, uint32_t start_page)
{
    ensure_init();
    if (rec.state != R_OFF || dump.active) {
        log_printf("DUMP refused: recording or dump in progress");
        return -1;
    }
    memset(&dump, 0, sizeof dump);
    dump.max_pages = max_pages ? max_pages : 0xFFFFFFFFu;
    if (!store.valid) {
        flashlog_scan();
    }
    dump.block = start_page / W25N_PAGES_PER_BLOCK;
    dump.page_in_block = start_page % W25N_PAGES_PER_BLOCK;
    dump.active = 1;
    log_printf("DUMP start page=%lu max_pages=%lu", (unsigned long)start_page, (unsigned long)max_pages);
    return 0;
}

/** Send the next page of the dump (one page per call, only while the USB ring has room). */
static void dump_poll(void)
{
    static struct __attribute__((packed)) {
        flash_pkt_hdr_t h;
        uint8_t d[W25N_PAGE_SIZE];
    } pk;

    if (transport_ring_used() > 48u * 1024u) {
        return; /* let USB drain (64 kB ring) */
    }
    if (dump.page_in_block == 0) {
        while (dump.block < W25N_BLOCKS && (known_bad(dump.block) || w25n_block_is_bad(dump.block))) {
            dump.block++;
        }
    }
    int last = 0;
    if (dump.block >= store.end_block || dump.block >= W25N_BLOCKS || dump.pages >= dump.max_pages) {
        last = 1;
    }
    uint8_t s3 = 0;
    uint32_t page = dump.block * W25N_PAGES_PER_BLOCK + dump.page_in_block;
    if (!last) {
        w25n_page_read_start(page);
        w25n_wait(1000, &s3);
        w25n_read_buf(0, pk.d, W25N_PAGE_SIZE);
        if (page_erased(pk.d) && is_free_space(dump.block, dump.page_in_block)) {
            if (dump.page_in_block == 0) {
                last = 1; /* erased block start = end of the data */
            } else {
                /* unused tail of a recording's last block */
                dump.skipped += W25N_PAGES_PER_BLOCK - dump.page_in_block;
                dump.page_in_block = 0;
                dump.block++;
                return;
            }
        }
    }
    if (last) {
        log_printf("DUMP done pages=%lu end_block=%lu recordings=%lu ecc_corrected=%lu ecc_uncorrectable=%lu "
                   "erased_pages_skipped=%lu",
                   (unsigned long)dump.pages, (unsigned long)store.end_block, (unsigned long)store.recordings,
                   (unsigned long)dump.ecc_corr, (unsigned long)dump.ecc_fail, (unsigned long)dump.skipped);
        dump.active = 0;
        return;
    }
    uint8_t ecc = W25N_SR3_ECC(s3);
    if (ecc == 2u) {
        dump.ecc_fail++;
    } else if (ecc) {
        dump.ecc_corr++;
    }
    pk.h.page = page;
    pk.h.sr3 = s3;
    pk.h.flags = 0;
    pk.h.len = W25N_PAGE_SIZE;
    transport_send(PKT_FLASH, timebase_us(), &pk, sizeof pk);
    dump.pages++;
    if (++dump.page_in_block >= W25N_PAGES_PER_BLOCK) {
        dump.page_in_block = 0;
        dump.block++;
    }
}

void flashlog_poll(void)
{
    if (rec.state != R_OFF) {
        uint32_t t0 = timebase_us();
        while (rec_poll() && rec.state != R_OFF && timebase_us() - t0 < REC_BUDGET_US) {
        }
    }
    if (dump.active) {
        dump_poll();
    }
}
