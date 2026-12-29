/**
 * @file    cmd.c
 * @brief   Host -> device command channel (see cmd.h).
 *
 * Received bytes are queued by cmd_rx() (USB interrupt) and parsed in the main loop by cmd_poll(), which
 * resynchronises on ::PKT_MAGIC, checks the CRC-32 and dispatches each command.
 *
 * Bootloader entry: the request stores a magic word in a .noinit DTCM variable and performs a system reset; right
 * after the reset (clean peripheral and clock state, before HAL_Init) cmd_boot_check() jumps to the ST system
 * bootloader. Entry address 0x1FF09800 for STM32H74x/75x: ST community answers citing AN2606 (system memory
 * 0x1FF00000, bootloader start 0x1FF09800). The address is not trusted blindly: the vector table there must hold an
 * initial stack pointer inside RAM and a Thumb reset vector inside system memory (0x1FF00000-0x1FF1FFFF), otherwise
 * there is no jump. Nothing touches option bytes, flash or protection; BOOT0 recovery stays available.
 */
#include <string.h>
#include "stm32h7xx_hal.h"
#include "cmd.h"
#include "protocol.h"
#include "transport.h"
#include "log.h"
#include "app.h"
#include "flashlog.h"
#include "ppg.h"
#include "usbd_cdc_if.h"
#include "usbd_core.h"

#define BL_BASE    0x1FF09800u /**< ST system bootloader vector table (STM32H74x/75x, AN2606). */
#define BOOT_MAGIC 0xB0071DF0u /**< g_boot_magic value that requests the bootloader after reset. */

/* Memory ranges used to validate the bootloader vector table */
#define DTCM_START     0x20000000u /**< DTCM RAM, 128 kB. */
#define DTCM_END       0x20020000u
#define AXI_SRAM_START 0x24000000u /**< AXI SRAM, 512 kB. */
#define AXI_SRAM_END   0x24080000u
#define SYSMEM_START   0x1FF00000u /**< System memory (bootloader), 128 kB. */
#define SYSMEM_END     0x1FF20000u

#define CMD_MAX_PAYLOAD 64u /**< Longest accepted command payload in bytes. */

/** Bootloader request flag; survives the system reset (.noinit section). */
__attribute__((section(".noinit"))) volatile uint32_t g_boot_magic;

#define RX_RING_SIZE 1024u /**< Command receive ring size (power of two). */
static volatile uint8_t rx_ring[RX_RING_SIZE];
static volatile uint32_t rx_head, rx_tail;
volatile uint32_t g_cmd_rx_overflow, g_cmd_crc_errors;

void cmd_rx(const uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        if (rx_head - rx_tail < RX_RING_SIZE) {
            rx_ring[rx_head++ & (RX_RING_SIZE - 1u)] = b[i];
        } else {
            g_cmd_rx_overflow++;
        }
    }
}

/**
 * @brief Read and validate the system bootloader's initial stack pointer and reset vector.
 * @param[out] sp Initial stack pointer from the vector table.
 * @param[out] pc Reset vector from the vector table.
 * @return 1 if both look valid (SP in DTCM or AXI SRAM, Thumb PC inside system memory), 0 otherwise.
 */
static int bl_vectors(uint32_t *sp, uint32_t *pc)
{
    *sp = *(volatile uint32_t *)BL_BASE;
    *pc = *(volatile uint32_t *)(BL_BASE + 4u);
    int sp_ok = (*sp >= DTCM_START && *sp <= DTCM_END) || (*sp >= AXI_SRAM_START && *sp <= AXI_SRAM_END);
    int pc_ok = (*pc & 1u) && (*pc >= SYSMEM_START) && (*pc < SYSMEM_END);
    return sp_ok && pc_ok;
}

void cmd_boot_check(void)
{
    if (g_boot_magic != BOOT_MAGIC) {
        return;
    }
    g_boot_magic = 0;
    uint32_t sp, pc;
    if (!bl_vectors(&sp, &pc)) {
        return; /* refuse: boot the application normally */
    }
    __disable_irq();
    SysTick->CTRL = 0;
    for (int i = 0; i < 8; i++) {
        NVIC->ICER[i] = 0xFFFFFFFFu;
        NVIC->ICPR[i] = 0xFFFFFFFFu;
    }
    SCB->VTOR = BL_BASE;
    __DSB();
    __ISB();
    __enable_irq();
    __asm volatile("msr msp, %0\n bx %1\n" ::"r"(sp), "r"(pc));
    for (;;) {
    }
}

/** Switch everything off, detach from USB and reset with the bootloader request flag set. Does not return. */
static void enter_bootloader(void)
{
    app_shutdown(); /* radar TX off, LED off (the PPG AFE survives an MCU reset) */
    log_printf("CMD bootloader: reset -> system bootloader (USB DFU)");
    uint32_t t = HAL_GetTick();
    while (HAL_GetTick() - t < 200u) {
        transport_poll(); /* let the log line go out */
    }
    USBD_Stop(&g_usbd); /* detach so the host sees the disconnect */
    HAL_Delay(50);
    g_boot_magic = BOOT_MAGIC;
    __DSB();
    NVIC_SystemReset();
}

/**
 * @brief Execute one command.
 * @param type Command code (CMD_*).
 * @param p    Payload.
 * @param len  Payload length in bytes (at most ::CMD_MAX_PAYLOAD).
 */
static void handle(uint8_t type, const uint8_t *p, uint32_t len)
{
    switch (type) {
    case CMD_INFO: {
        uint32_t sp, pc;
        int ok = bl_vectors(&sp, &pc);
        log_printf("CMD info");
        app_info();
        log_printf("INFO bootloader@0x%08lX sp=0x%08lX pc=0x%08lX valid=%d | rx_ovf=%lu crc_err=%lu",
                   (unsigned long)BL_BASE, (unsigned long)sp, (unsigned long)pc, ok, (unsigned long)g_cmd_rx_overflow,
                   (unsigned long)g_cmd_crc_errors);
        break;
    }
    case CMD_BOOTLOADER: {
        uint32_t key = 0, sp, pc;
        if (len == 4) {
            memcpy(&key, p, 4);
        }
        if (key != CMD_BOOTLOADER_KEY) {
            log_printf("CMD bootloader: bad key");
            break;
        }
        if (!bl_vectors(&sp, &pc)) {
            log_printf("CMD bootloader: refused, vectors at 0x%08lX invalid (sp=0x%08lX pc=0x%08lX)",
                       (unsigned long)BL_BASE, (unsigned long)sp, (unsigned long)pc);
            break;
        }
        enter_bootloader();
        break;
    }
    case CMD_FLASH_INFO:
        log_printf("CMD flash_info");
        if (flashlog_recording()) {
            log_printf("FLASH info refused while recording");
            break;
        }
        flashlog_probe();
        flashlog_info();
        break;
    case CMD_REC_START: {
        uint32_t secs = 0, sensors = 0;
        if (len >= 4) {
            memcpy(&secs, p, 4);
        }
        if (len >= 8) {
            memcpy(&sensors, p + 4, 4);
        }
        log_printf("CMD start %lu s (0 = default) sensors 0x%lX (0 = app_config.h)", (unsigned long)secs,
                   (unsigned long)sensors);
        app_rec_start(secs, sensors);
        break;
    }
    case CMD_PPG_CFG: {
        ppg_cfg_t c;
        char b[176];
        log_printf("CMD ppg_cfg %lu B", (unsigned long)len);
        if (app_recording()) {
            log_printf("PPG cfg refused: recording");
            break;
        }
        if (ppg_cfg_decode(p, len, &c)) {
            log_printf("PPG cfg refused: payload %lu B (want 0, 5, or %u with version byte 2)", (unsigned long)len,
                       PPG_CFG_V2_LEN);
            break;
        }
        int bad = ppg_cfg_check(&c);
        if (bad) {
            log_printf("PPG cfg refused: field %d out of range", bad);
            break;
        }
        if (ppg_set_cfg(&c)) {
            log_printf("PPG cfg refused: PPG running");
            break;
        }
        ppg_cfg_format(b, sizeof b, &g_ppg_cfg);
        log_printf("PPG cfg set %s spf=%d", b, ppg_samples_per_frame(&g_ppg_cfg));
        break;
    }
    case CMD_REC_STOP:
        log_printf("CMD stop");
        if (app_recording()) {
            app_rec_stop("command");
        } else {
            log_printf("REC not recording");
        }
        break;
    case CMD_STATUS:
        app_status();
        break;
    case CMD_SESSION: {
        uint32_t t[3] = {0, 0, 0}; /* optional: pre_s, rec_s, post_s (timed mode) */
        if (len >= 12) {
            memcpy(t, p, 12);
        }
        log_printf("CMD session (bench test) pre_s=%lu rec_s=%lu post_s=%lu (0 = app_config.h)", (unsigned long)t[0],
                   (unsigned long)t[1], (unsigned long)t[2]);
        app_session_start(1, t[0], t[1], t[2]);
        break;
    }
    case CMD_STREAM: {
        uint32_t on = 1;
        if (len >= 4) {
            memcpy(&on, p, 4);
        }
        log_printf("CMD stream %s", on ? "start" : "stop");
        if (on) {
            app_stream_start();
        } else {
            app_stream_stop("command");
        }
        break;
    }
    case CMD_TAP:
        log_printf("CMD tap (virtual)");
        app_session_virtual_tap();
        break;
    case CMD_FLASH_ERASE: {
        uint32_t key = 0, end = 0xFFFFFFFFu;
        if (len >= 8) {
            memcpy(&key, p, 4);
            memcpy(&end, p + 4, 4);
        }
        log_printf("CMD erase up to block %lu", (unsigned long)end);
        if (key != CMD_FLASH_ERASE_KEY) {
            log_printf("ERASE refused: bad key");
            break;
        }
        if (app_recording()) {
            log_printf("ERASE refused: recording");
            break;
        }
        flashlog_erase(end);
        break;
    }
    case CMD_FLASH_DUMP: {
        uint32_t n = 0, start = 0;
        if (len >= 4) {
            memcpy(&n, p, 4);
        }
        if (len >= 8) {
            memcpy(&start, p + 4, 4);
        }
        log_printf("CMD flash_dump");
        flashlog_dump_start(n, start);
        break;
    }
    default:
        log_printf("CMD unknown type 0x%02X", type);
    }
}

void cmd_poll(void)
{
    static uint8_t buf[PKT_HDR_LEN + CMD_MAX_PAYLOAD + PKT_CRC_LEN];
    static uint32_t n;
    while (rx_tail != rx_head && n < sizeof buf) {
        buf[n++] = rx_ring[rx_tail++ & (RX_RING_SIZE - 1u)];
    }
    for (;;) {
        /* resynchronise on the packet magic */
        uint32_t i = 0;
        while (i + 4u <= n) {
            uint32_t m;
            memcpy(&m, buf + i, 4);
            if (m == PKT_MAGIC) {
                break;
            }
            i++;
        }
        if (i + 4u > n) {
            /* no magic: keep the last 3 bytes, they may be the start of one */
            if (n > 3u) {
                memmove(buf, buf + n - 3u, 3u);
                n = 3u;
            }
            return;
        }
        if (i) {
            memmove(buf, buf + i, n - i);
            n -= i;
        }
        if (n < PKT_HDR_LEN) {
            return;
        }
        pkt_hdr_t h;
        memcpy(&h, buf, sizeof h);
        if (h.length > CMD_MAX_PAYLOAD) {
            memmove(buf, buf + 1, --n); /* not a valid command header: skip this magic */
            continue;
        }
        uint32_t total = PKT_HDR_LEN + h.length + PKT_CRC_LEN;
        if (n < total) {
            return;
        }
        uint32_t crc;
        memcpy(&crc, buf + PKT_HDR_LEN + h.length, 4);
        if (transport_crc32(buf, PKT_HDR_LEN + h.length) != crc) {
            g_cmd_crc_errors++;
            memmove(buf, buf + 1, --n);
            continue;
        }
        handle(h.type, buf + PKT_HDR_LEN, h.length);
        memmove(buf, buf + total, n - total);
        n -= total;
    }
}
