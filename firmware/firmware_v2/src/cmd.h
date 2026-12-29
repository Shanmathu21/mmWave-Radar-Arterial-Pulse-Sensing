/**
 * @file    cmd.h
 * @brief   Host -> device command channel.
 *
 * Commands use the same framing as device -> host packets (pkt_hdr_t + payload + CRC-32, protocol.h); the header's
 * type field holds the command code and the payload is at most 64 bytes. Every command is answered with PKT_LOG
 * lines ("CMD ...", followed by "REC" / "STATUS" / "DUMP" / "CFG" lines). The type numbers are kept from the
 * bring-up firmware so the same host framing works.
 */
#pragma once
#include <stdint.h>

/** Command codes (pkt_hdr_t::type of a host -> device packet). */
enum {
    /** Firmware version, settings ("CFG" lines) and bootloader vector check. No payload. */
    CMD_INFO = 0x40,
    /** PPG settings for the next recordings; refused while recording. Payload: 0 B = app_config.h defaults,
        5 B "<HBBB" fr_clk_div, led_pa, adc_rge, tint (bring-up format), or 18 B "<BH15B" version 2 = all
        ppg_cfg_t fields (ppg.h). Answered with "PPG cfg set ...". */
    CMD_PPG_CFG = 0x41,
    /** Payload "DFU!" (::CMD_BOOTLOADER_KEY): everything off, reset into the ST system bootloader (USB DFU). */
    CMD_BOOTLOADER = 0x42,
    /** W25N04KV probe: JEDEC ID, status registers, bad-block scan and recorder counters. No payload. */
    CMD_FLASH_INFO = 0x43,
    /** Start a PC recording. Payload [u32 seconds (0 = APP_REC_DEFAULT_S) [, u32 sensors REC_RADAR | REC_PPG |
        REC_IMU, 0 = the app_config.h set]]. */
    CMD_REC_START = 0x45,
    /** End the recording (or live stream, or session) early. No payload. */
    CMD_REC_STOP = 0x46,
    /** Stream the flash back as PKT_FLASH. Payload u32 max pages (0 = all) [, u32 start page]. */
    CMD_FLASH_DUMP = 0x47,
    /** Idle / recording / flushing state and counters ("STATUS" lines). No payload. */
    CMD_STATUS = 0x48,
    /** Battery recording started from the PC (bench test; ends back in PC mode).
        Payload [u32 pre_s, u32 rec_s, u32 post_s] (0 = app_config.h values). */
    CMD_SESSION = 0x4A,
    /** Virtual tap gesture while a session waits for taps (logged as virtual, not a sync mark). No payload. */
    CMD_TAP = 0x4B,
    /** Erase blocks [0, end_block). Payload u32 key "ERAS" (::CMD_FLASH_ERASE_KEY), u32 end_block from the
        verified dump; refused if end_block does not match the flash. */
    CMD_FLASH_ERASE = 0x49,
    /** Live radar stream to the PC, nothing written to the flash. Payload [u32 1 = start (default), 0 = stop].
        Also stops on ::CMD_REC_STOP and when the PC closes the port. */
    CMD_STREAM = 0x4C,
};

#define CMD_BOOTLOADER_KEY  0x21554644u /**< "DFU!" as a little-endian u32. */
#define CMD_FLASH_ERASE_KEY 0x53415245u /**< "ERAS" as a little-endian u32. */

/**
 * @brief Queue received bytes for the command parser.
 * @param buf Received bytes.
 * @param len Number of bytes.
 * @note Called from the CDC receive callback (USB interrupt context). Bytes that do not fit the 1 kB receive ring
 *       are dropped and counted.
 */
void cmd_rx(const uint8_t *buf, uint32_t len);

/** @brief Main-loop task: parse queued bytes into commands (resynchronising on the packet magic) and execute them. */
void cmd_poll(void);

/**
 * @brief Jump to the ST system bootloader if the previous reset was requested by ::CMD_BOOTLOADER.
 * @note Must be the first call in main(), before HAL_Init(), so the bootloader starts from a clean reset state.
 */
void cmd_boot_check(void);
