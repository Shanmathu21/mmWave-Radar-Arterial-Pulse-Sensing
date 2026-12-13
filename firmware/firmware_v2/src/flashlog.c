/* Flash recorder / dump for the W25N04KV (see flashlog.h, w25n.c for datasheet references).
 * Rules followed (W25N04KV DS Rev C): erase a block before programming it (only 1->0 programming), program pages of
 * a block in ascending order (8.2.10), full 2048-B main-area pages (one program per page, NoP 4), never touch the
 * spare area (factory bad-block marks live at spare byte 0 of page 0, 10.2), check E-FAIL / P-FAIL after each
 * erase / program (7.3.2/7.3.3), WREN before every load / program / erase (8.2.5).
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

#define FRING_SIZE (128u * 1024u)                      /* power of two */
__attribute__((section(".dma_buffers"), aligned(32))) static uint8_t fring[FRING_SIZE];
static volatile uint32_t f_head, f_tail;
static uint8_t pagebuf[W25N_PAGE_SIZE];
static uint8_t page_bad[W25N_BLOCKS / 8];              /* blocks found bad (factory mark or E-/P-FAIL) */
static int inited;

/* Recorder state machine, run from flashlog_poll() for up to REC_BUDGET_US per main-loop pass (2026-12-11 faster
 * writer; before, one state step per pass = 2+ passes per page, which capped the rate at ~0.45 MB/s once the
 * blocking I2C reads of PPG + IMU at 200 Hz made each pass ~2 ms long). Per block: PREP -> ERASING (only if the
 * block was not already erased as the previous block's guard) -> GUARD -> GUARD_ERASING (erase the next good block,
 * now non-blocking) -> 64 x (WAITDATA -> PROGRAMMING). Same NAND layout and the same rule as before: an erased
 * block always follows the newest data. */
#define REC_BUDGET_US 1000u                            /* longest recorder turn per pass: IMU has no FIFO (5 ms) */
#define NO_BLOCK      0xFFFFFFFFu
enum { R_OFF, R_PREP, R_ERASING, R_WAITDATA, R_PROGRAMMING, R_GUARD, R_GUARD_ERASING };
static struct {
    int state, stopping, pending_page;
    uint32_t block, page_in_block, pages, bytes, dropped, bad_skipped, erase_fail, prog_fail, t0_ms, max_ms,
             max_prog_us, t_prog0, max_erase_us, t_erase0, guard_block, ring_max, erases_skipped;
} R;

static struct { int active; uint32_t block, page_in_block, pages, max_pages, ecc_corr, ecc_fail, skipped; } D;

/* Data layout (firmware v1): recordings are appended. Each one starts on a fresh block whose first packet is the
 * "REC started" log line; blocks 0..end_block-1 hold data, end_block is the first good block whose page 0 is
 * erased. A recording's unused tail pages stay erased (the dump skips them). */
static struct { int valid; uint32_t end_block, recordings, bad; } S;

static void mark_bad(uint32_t b) { page_bad[b >> 3] |= (uint8_t)(1u << (b & 7u)); }
static int known_bad(uint32_t b) { return (page_bad[b >> 3] >> (b & 7u)) & 1u; }

static void ensure_init(void)
{
    if (!inited) { w25n_init(); inited = 1; }
}

int flashlog_probe(void)
{
    ensure_init();
    uint32_t id = w25n_jedec();
    uint8_t s1 = w25n_get_sr(W25N_SR1), s2 = w25n_get_sr(W25N_SR2), s3 = w25n_get_sr(W25N_SR3);
    log_printf("FLASH SPI2 %lu Hz JEDEC=%06lX (expect EFAA23) SR1=0x%02X SR2=0x%02X SR3=0x%02X",
               (unsigned long)g_w25n_spi_hz, (unsigned long)id, s1, s2, s3);
    if (id != 0xEFAA23u) { log_printf("FLASH RESULT FAIL id"); return -1; }
    uint32_t t = HAL_GetTick(), nbad = 0;
    char buf[160]; int n = 0;
    n += snprintf(buf + n, sizeof buf - n, "FLASH bad blocks:");
    memset(page_bad, 0, sizeof page_bad);
    for (uint32_t b = 0; b < W25N_BLOCKS; b++) {
        if (w25n_block_is_bad(b)) {
            mark_bad(b); nbad++;
            if (n < (int)sizeof buf - 8) n += snprintf(buf + n, sizeof buf - n, " %lu", (unsigned long)b);
        }
    }
    log_printf("FLASH scan %lu blocks in %lu ms: %lu bad (DS: >= 4016 valid)", (unsigned long)W25N_BLOCKS,
               (unsigned long)(HAL_GetTick() - t), (unsigned long)nbad);
    if (nbad) log_printf("%s", buf);
    int pass = nbad <= (W25N_BLOCKS - 4016u);
    log_printf("FLASH RESULT %s", pass ? "PASS" : "FAIL");
    return pass ? 0 : -2;
}

static uint8_t pat(uint32_t page, uint32_t i) { return (uint8_t)((page * 131u) ^ (i * 7u) ^ (i >> 8) ^ 0x5Au); }

int flashlog_test(uint32_t block)
{
    ensure_init();
    if (R.state != R_OFF || D.active) { log_printf("FLASH test refused: recorder/dump active"); return -1; }
    if (block >= W25N_BLOCKS) return -1;
    uint32_t p0 = block * W25N_PAGES_PER_BLOCK;
    uint8_t s1 = w25n_get_sr(W25N_SR1), s3;
    if (s1 != 0x00) {   /* still protected (power-up default): confirm E-FAIL/P-FAIL bit positions harmlessly */
        w25n_block_erase_start(block); w25n_wait(20000, &s3);
        uint8_t se = s3;
        w25n_program_start(p0); w25n_wait(2000, &s3);
        log_printf("FLASH protected SR1=0x%02X: erase -> SR3=0x%02X (E-FAIL b2), program -> SR3=0x%02X (P-FAIL b3)",
                   s1, se, s3);
    }
    if (w25n_block_is_bad(block)) { log_printf("FLASH test: block %lu is factory bad", (unsigned long)block); return -2; }
    w25n_set_sr1(0x00);
    s1 = w25n_get_sr(W25N_SR1);
    uint32_t t = timebase_us();
    w25n_block_erase_start(block);
    int to = w25n_wait(20000, &s3);
    uint32_t t_be = timebase_us() - t;
    int efail = to || (s3 & W25N_EFAIL);
    uint32_t nonff = 0, ecc_bad = 0;
    for (uint32_t p = 0; p < W25N_PAGES_PER_BLOCK; p++) {
        w25n_page_read_start(p0 + p); w25n_wait(1000, &s3);
        w25n_read_buf(0, pagebuf, W25N_PAGE_SIZE);
        for (uint32_t i = 0; i < W25N_PAGE_SIZE; i++) nonff += pagebuf[i] != 0xFF;
    }
    uint32_t tpp_max = 0, tpp_sum = 0, pfail = 0, t_load_sum = 0;
    for (uint32_t p = 0; p < W25N_PAGES_PER_BLOCK; p++) {
        for (uint32_t i = 0; i < W25N_PAGE_SIZE; i++) pagebuf[i] = pat(p0 + p, i);
        uint32_t tl = timebase_us();
        w25n_load(0, pagebuf, W25N_PAGE_SIZE);
        t_load_sum += timebase_us() - tl;
        t = timebase_us();
        w25n_program_start(p0 + p);
        to = w25n_wait(5000, &s3);
        uint32_t d = timebase_us() - t;
        tpp_sum += d; if (d > tpp_max) tpp_max = d;
        pfail += to || (s3 & W25N_PFAIL);
    }
    uint32_t mism = 0, t_rd_max = 0;
    for (uint32_t p = 0; p < W25N_PAGES_PER_BLOCK; p++) {
        t = timebase_us();
        w25n_page_read_start(p0 + p); w25n_wait(1000, &s3);
        uint32_t d = timebase_us() - t; if (d > t_rd_max) t_rd_max = d;
        if ((s3 >> 4) & 3u) ecc_bad++;
        w25n_read_buf(0, pagebuf, W25N_PAGE_SIZE);
        for (uint32_t i = 0; i < W25N_PAGE_SIZE; i++) mism += pagebuf[i] != pat(p0 + p, i);
    }
    w25n_block_erase_start(block);
    w25n_wait(20000, &s3);
    uint32_t nonff2 = 0;
    w25n_page_read_start(p0); w25n_wait(1000, 0);
    w25n_read_buf(0, pagebuf, W25N_PAGE_SIZE);
    for (uint32_t i = 0; i < W25N_PAGE_SIZE; i++) nonff2 += pagebuf[i] != 0xFF;
    int pass = !efail && nonff == 0 && pfail == 0 && mism == 0 && ecc_bad == 0 && nonff2 == 0 && s1 == 0x00;
    log_printf("FLASH test block %lu: SR1 now 0x%02X | erase %lu us %s, erased non-FF bytes %lu | program 64 pages: "
               "tPP avg %lu max %lu us, P-FAIL %lu, load 2048 B avg %lu us | read-back mismatches %lu, ECC flags %lu, "
               "tRD max %lu us | re-erase non-FF %lu",
               (unsigned long)block, s1, (unsigned long)t_be, efail ? "E-FAIL" : "ok", (unsigned long)nonff,
               (unsigned long)(tpp_sum / 64u), (unsigned long)tpp_max, (unsigned long)pfail,
               (unsigned long)(t_load_sum / 64u), (unsigned long)mism, (unsigned long)ecc_bad,
               (unsigned long)t_rd_max, (unsigned long)nonff2);
    log_printf("FLASH TEST %s", pass ? "PASS" : "FAIL");
    return pass ? 0 : -3;
}

static int page_erased(const uint8_t *p)
{
    for (uint32_t i = 0; i < W25N_PAGE_SIZE; i++) if (p[i] != 0xFFu) return 0;
    return 1;
}

/* a page full of 0xFF could in theory be data (e.g. saturated radar samples): only call it "erased space" if a
 * second page of the same block (page 1 for page 0, otherwise the last page) is erased too */
static int block_page_erased(uint32_t block, uint32_t pib)
{
    uint8_t s3;
    w25n_page_read_start(block * W25N_PAGES_PER_BLOCK + pib);
    w25n_wait(1000, &s3);
    w25n_read_buf(0, pagebuf, W25N_PAGE_SIZE);
    return page_erased(pagebuf);
}

static int is_free_space(uint32_t block, uint32_t pib)
{
    uint32_t other = pib == 0u ? 1u : W25N_PAGES_PER_BLOCK - 1u;
    return pib == other || block_page_erased(block, other);
}

static int page_is_rec_start(const uint8_t *p)
{
    pkt_hdr_t h;
    memcpy(&h, p, sizeof h);
    return h.magic == PKT_MAGIC && h.type == PKT_LOG && h.length >= 11u && memcmp(p + PKT_HDR_LEN, "REC started", 11) == 0;
}

/* find the end of the stored data (read-only) */
int flashlog_scan(void)
{
    ensure_init();
    if (R.state != R_OFF || D.active) return -1;
    uint8_t s3;
    S.end_block = W25N_BLOCKS; S.recordings = 0; S.bad = 0;
    for (uint32_t b = 0; b < W25N_BLOCKS; b++) {
        if (known_bad(b) || w25n_block_is_bad(b)) { mark_bad(b); S.bad++; continue; }
        w25n_page_read_start(b * W25N_PAGES_PER_BLOCK);
        w25n_wait(1000, &s3);
        w25n_read_buf(0, pagebuf, W25N_PAGE_SIZE);
        if (page_erased(pagebuf)) {
            if (is_free_space(b, 0)) { S.end_block = b; break; }
            continue;                                      /* 0xFF data page: block holds data */
        }
        S.recordings += page_is_rec_start(pagebuf);
    }
    S.valid = 1;
    return 0;
}

uint32_t flashlog_end_block(void) { if (!S.valid) flashlog_scan(); return S.end_block; }
uint32_t flashlog_recordings(void) { if (!S.valid) flashlog_scan(); return S.recordings; }
uint64_t flashlog_free_bytes(void)
{
    if (!S.valid) flashlog_scan();
    uint32_t bad_after = 0;
    for (uint32_t b = S.end_block; b < W25N_BLOCKS; b++) bad_after += known_bad(b);
    uint32_t free_blocks = W25N_BLOCKS - S.end_block - bad_after;
    return (uint64_t)free_blocks * W25N_PAGES_PER_BLOCK * W25N_PAGE_SIZE;
}

/* Erase blocks [0, end_block) - only when the host confirms the end_block it has read and verified, so data
 * recorded after that dump can never be erased. Factory-bad blocks are skipped (their marks must survive). */
int flashlog_erase(uint32_t expected_end_block)
{
    ensure_init();
    if (R.state != R_OFF || D.active) { log_printf("ERASE refused: recording or dump in progress"); return -1; }
    flashlog_scan();
    if (expected_end_block != S.end_block) {
        log_printf("ERASE refused: host read up to block %lu, flash data ends at block %lu (dump again)",
                   (unsigned long)expected_end_block, (unsigned long)S.end_block);
        return -2;
    }
    w25n_set_sr1(0x00);                                    /* unprotect array (volatile) */
    uint32_t n = 0, efail = 0, skipped = 0, t0 = HAL_GetTick(), recs = S.recordings;
    uint8_t s3;
    for (uint32_t b = 0; b < S.end_block; b++) {
        if (known_bad(b) || w25n_block_is_bad(b)) { skipped++; continue; }
        w25n_block_erase_start(b);
        if (w25n_wait(20000, &s3) || (s3 & W25N_EFAIL)) { efail++; mark_bad(b); } else n++;
        if ((b & 15u) == 0u) transport_poll();
    }
    flashlog_scan();
    log_printf("ERASE done: %lu blocks erased (%lu recordings), E-FAIL %lu, bad skipped %lu, %lu ms; data now ends at block %lu",
               (unsigned long)n, (unsigned long)recs, (unsigned long)efail, (unsigned long)skipped,
               (unsigned long)(HAL_GetTick() - t0), (unsigned long)S.end_block);
    return (efail || S.end_block != 0) ? -3 : 0;
}

/* ---------------- recorder ---------------- */
int flashlog_recording(void) { return R.state != R_OFF; }

int flashlog_tap_begin(uint32_t total)
{
    if (R.state == R_OFF || R.stopping == 2) return -1;
    uint32_t used = f_head - f_tail;
    if (FRING_SIZE - used < total) { R.dropped += total; R.ring_max = FRING_SIZE; return -1; }
    if (used + total > R.ring_max) R.ring_max = used + total;
    return 0;
}

void flashlog_perf(uint32_t *pages, uint32_t *dropped, uint32_t *ring_max, uint32_t *erases_skipped)
{
    *pages = R.pages; *dropped = R.dropped; *ring_max = R.ring_max; *erases_skipped = R.erases_skipped;
    R.ring_max = f_head - f_tail;                          /* max fill since the previous call */
}

void flashlog_tap(const void *p, uint32_t n)
{
    const uint8_t *s = p;
    uint32_t off = f_head & (FRING_SIZE - 1u);
    uint32_t first = (n < FRING_SIZE - off) ? n : FRING_SIZE - off;
    memcpy(&fring[off], s, first);
    memcpy(&fring[0], s + first, n - first);
    f_head += n;
    R.bytes += n;
}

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
    if (R.state != R_OFF || D.active) { log_printf("REC refused: already active"); return -1; }
    if (!S.valid) flashlog_scan();
    if (S.end_block >= W25N_BLOCKS) { log_printf("REC refused: flash full"); return -2; }
    w25n_set_sr1(0x00);                                    /* unprotect array (volatile) */
    memset(&R, 0, sizeof R);
    R.guard_block = NO_BLOCK;                              /* the first block is always erased before use */
    R.block = S.end_block;                                 /* append after the stored recordings */
    f_head = f_tail = 0;
    R.max_ms = max_seconds * 1000u;
    R.t0_ms = HAL_GetTick();
    R.state = R_PREP;
    log_printf("REC started #%lu at block %lu (%lu earlier recordings kept), SR1=0x%02X",
               (unsigned long)(S.recordings + 1u), (unsigned long)R.block, (unsigned long)S.recordings,
               w25n_get_sr(W25N_SR1));
    S.valid = 0;                                           /* layout changes: rescan when next needed */
    return 0;                                              /* v1: app.c starts the sensors after this line */
}

void flashlog_info(void)
{
    if (R.state == R_OFF && !D.active) {
        uint64_t fb = flashlog_free_bytes();
        log_printf("FLASH data: %lu recordings in blocks 0..%ld, %lu bad blocks, %lu MB free",
                   (unsigned long)S.recordings, (long)S.end_block - 1, (unsigned long)S.bad, (unsigned long)(fb >> 20));
    }
    log_printf("REC state=%d pages=%lu (%lu kB) bytes_in=%lu dropped=%lu bad_skipped=%lu erase_fail=%lu prog_fail=%lu "
               "block=%lu max_tPP=%lu us max_tBE=%lu us ring=%lu",
               R.state, (unsigned long)R.pages, (unsigned long)(R.pages * 2u), (unsigned long)R.bytes,
               (unsigned long)R.dropped, (unsigned long)R.bad_skipped, (unsigned long)R.erase_fail,
               (unsigned long)R.prog_fail, (unsigned long)R.block, (unsigned long)R.max_prog_us,
               (unsigned long)R.max_erase_us, (unsigned long)(f_head - f_tail));
}

void flashlog_rec_stop(void)
{
    if (R.state == R_OFF || R.stopping) return;
    log_printf("REC stop after %lu ms", (unsigned long)(HAL_GetTick() - R.t0_ms));   /* still recorded */
    R.stopping = 2;                                        /* no more packets accepted; flush */
}

/* While the NAND is busy: keep polling (return 1) only if a full page is already waiting or we are flushing,
 * otherwise hand the CPU back to the main loop (return 0). */
static int busy_wait_worthwhile(void) { return (f_head - f_tail) >= W25N_PAGE_SIZE || R.stopping; }

/* One state step. Returns 1 if the recorder can continue right away, 0 if it is waiting (flash busy with nothing
 * queued, no data yet, or off). */
static int rec_poll(void)
{
    uint8_t s3;
    if (R.max_ms && !R.stopping && HAL_GetTick() - R.t0_ms >= R.max_ms) flashlog_rec_stop();
    switch (R.state) {
    case R_PREP:
        while (R.block < W25N_BLOCKS && (known_bad(R.block) || w25n_block_is_bad(R.block))) {
            mark_bad(R.block); R.bad_skipped++; R.block++;
        }
        if (R.block >= W25N_BLOCKS) { log_printf("REC flash full"); R.stopping = 2; R.state = R_OFF; return 0; }
        if (R.block == R.guard_block) {                    /* already erased (and checked) as the previous guard */
            R.erases_skipped++;
            R.state = R_GUARD;
            return 1;
        }
        w25n_block_erase_start(R.block);
        R.t_erase0 = timebase_us();
        R.state = R_ERASING;
        return 1;
    case R_ERASING:                                        /* the block we are about to write */
        s3 = w25n_get_sr(W25N_SR3);
        if (s3 & W25N_BUSY) return busy_wait_worthwhile();
        { uint32_t d = timebase_us() - R.t_erase0; if (d > R.max_erase_us) R.max_erase_us = d; }
        if (s3 & W25N_EFAIL) { R.erase_fail++; mark_bad(R.block); R.block++; R.state = R_PREP; return 1; }
        R.state = R_GUARD;
        return 1;
    case R_GUARD: {
        /* guard: erase the NEXT good block before writing into this one, so an erased block always follows the
           newest data - the end marker survives a power cut mid-recording, and stale data from older use of the
           chip can never be mistaken for part of a recording */
        uint32_t g = R.block + 1u;
        while (g < W25N_BLOCKS && (known_bad(g) || w25n_block_is_bad(g))) g++;
        if (g >= W25N_BLOCKS) {                            /* last good block of the chip: nothing to guard */
            R.guard_block = NO_BLOCK;
            R.page_in_block = 0;
            R.state = R_WAITDATA;
            return 1;
        }
        R.guard_block = g;
        w25n_block_erase_start(g);
        R.t_erase0 = timebase_us();
        R.state = R_GUARD_ERASING;
        return 1;
    }
    case R_GUARD_ERASING:
        s3 = w25n_get_sr(W25N_SR3);
        if (s3 & W25N_BUSY) return busy_wait_worthwhile();
        { uint32_t d = timebase_us() - R.t_erase0; if (d > R.max_erase_us) R.max_erase_us = d; }
        if (s3 & W25N_EFAIL) {                             /* that block is bad: guard with the next good one */
            R.erase_fail++; mark_bad(R.guard_block); R.guard_block = NO_BLOCK; R.state = R_GUARD; return 1;
        }
        R.page_in_block = 0;
        R.state = R_WAITDATA;
        return 1;
    case R_WAITDATA: {
        uint32_t used = f_head - f_tail;
        if (!R.pending_page) {
            if (used >= W25N_PAGE_SIZE) {
                ring_take(pagebuf, W25N_PAGE_SIZE);
            } else if (R.stopping && used) {
                memset(pagebuf, 0xFF, sizeof pagebuf);     /* pad the last page with erased bytes */
                ring_take(pagebuf, used);
            } else {
                if (R.stopping) { R.state = R_OFF; log_printf("REC stopped"); flashlog_info(); }
                return 0;
            }
            R.pending_page = 1;
        }
        w25n_load(0, pagebuf, W25N_PAGE_SIZE);
        w25n_program_start(R.block * W25N_PAGES_PER_BLOCK + R.page_in_block);
        R.t_prog0 = timebase_us();
        R.state = R_PROGRAMMING;
        return 1;
    }
    case R_PROGRAMMING:
        s3 = w25n_get_sr(W25N_SR3);
        if (s3 & W25N_BUSY) return busy_wait_worthwhile();
        { uint32_t d = timebase_us() - R.t_prog0; if (d > R.max_prog_us) R.max_prog_us = d; }
        if (s3 & W25N_PFAIL) {                             /* retry the same data in the next good block */
            R.prog_fail++; mark_bad(R.block); R.block++; R.state = R_PREP; return 1;
        }
        R.pending_page = 0;
        R.pages++;
        if (++R.page_in_block >= W25N_PAGES_PER_BLOCK) { R.block++; R.state = R_PREP; }
        else R.state = R_WAITDATA;
        return 1;
    default:
        return 0;
    }
}

/* ---------------- dump ---------------- */
int flashlog_dump_start(uint32_t max_pages, uint32_t start_page)
{
    ensure_init();
    if (R.state != R_OFF || D.active) { log_printf("DUMP refused: recording or dump in progress"); return -1; }
    memset(&D, 0, sizeof D);
    D.max_pages = max_pages ? max_pages : 0xFFFFFFFFu;
    if (!S.valid) flashlog_scan();
    D.block = start_page / W25N_PAGES_PER_BLOCK;
    D.page_in_block = start_page % W25N_PAGES_PER_BLOCK;
    D.active = 1;
    log_printf("DUMP start page=%lu max_pages=%lu", (unsigned long)start_page, (unsigned long)max_pages);
    return 0;
}

static void dump_poll(void)
{
    static struct __attribute__((packed)) { flash_pkt_hdr_t h; uint8_t d[W25N_PAGE_SIZE]; } pk;
    if (transport_ring_used() > 48u * 1024u) return;      /* let USB drain (ring 64 kB) */
    if (D.page_in_block == 0) {
        while (D.block < W25N_BLOCKS && (known_bad(D.block) || w25n_block_is_bad(D.block))) D.block++;
    }
    int last = 0;
    if (D.block >= S.end_block || D.block >= W25N_BLOCKS || D.pages >= D.max_pages) last = 1;
    uint8_t s3 = 0;
    uint32_t page = D.block * W25N_PAGES_PER_BLOCK + D.page_in_block;
    if (!last) {
        w25n_page_read_start(page);
        w25n_wait(1000, &s3);
        w25n_read_buf(0, pk.d, W25N_PAGE_SIZE);
        if (page_erased(pk.d) && is_free_space(D.block, D.page_in_block)) {
            if (D.page_in_block == 0) last = 1;            /* erased block start = end of data */
            else { D.skipped += W25N_PAGES_PER_BLOCK - D.page_in_block; D.page_in_block = 0; D.block++; return; }
        }
    }
    if (last) {
        log_printf("DUMP done pages=%lu end_block=%lu recordings=%lu ecc_corrected=%lu ecc_uncorrectable=%lu "
                   "erased_pages_skipped=%lu", (unsigned long)D.pages, (unsigned long)S.end_block,
                   (unsigned long)S.recordings, (unsigned long)D.ecc_corr, (unsigned long)D.ecc_fail,
                   (unsigned long)D.skipped);
        D.active = 0;
        return;
    }
    uint8_t ecc = (s3 >> 4) & 3u;
    if (ecc == 2u) D.ecc_fail++; else if (ecc) D.ecc_corr++;
    pk.h.page = page; pk.h.sr3 = s3; pk.h.flags = 0; pk.h.len = W25N_PAGE_SIZE;
    transport_send(PKT_FLASH, timebase_us(), &pk, sizeof pk);
    D.pages++;
    if (++D.page_in_block >= W25N_PAGES_PER_BLOCK) { D.page_in_block = 0; D.block++; }
}

void flashlog_poll(void)
{
    if (R.state != R_OFF) {
        uint32_t t0 = timebase_us();
        while (rec_poll() && R.state != R_OFF && timebase_us() - t0 < REC_BUDGET_US) { }
    }
    if (D.active) dump_poll();
}
