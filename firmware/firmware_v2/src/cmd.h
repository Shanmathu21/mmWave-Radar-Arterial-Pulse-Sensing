#pragma once
#include <stdint.h>
/* Host -> device commands (firmware v2). Framing = pkt_hdr_t + payload + CRC32, same as device->host (protocol.h).
 * Each command is answered with PKT_LOG lines ("CMD ...", then "REC"/"STATUS"/"DUMP"/"CFG" lines).
 * Type numbers are kept from the bring-up firmware so the same host framing works. */
enum {
    CMD_INFO       = 0x40,   /* firmware version + settings (CFG lines) + bootloader vector check */
    CMD_BOOTLOADER = 0x42,   /* payload "DFU!": everything off, reset into the ST system bootloader (USB DFU) */
    CMD_FLASH_INFO = 0x43,   /* W25N04KV probe: JEDEC, status registers, bad-block scan + recorder counters */
    CMD_REC_START  = 0x45,   /* payload u32 seconds (optional; 0 or absent = APP_REC_DEFAULT_S) */
    CMD_REC_STOP   = 0x46,   /* end the recording early */
    CMD_FLASH_DUMP = 0x47,   /* payload u32 max pages (0 = all) [, u32 start page]: stream back as PKT_FLASH */
    CMD_STATUS     = 0x48,   /* idle / recording / flushing + counters */
    CMD_SESSION    = 0x4A,   /* v2: battery recording now (bench test; ends in PC mode); payload [u32 pre_s, rec_s, post_s] */
    CMD_TAP        = 0x4B,   /* v2: virtual tap gesture while a session waits for taps (logged as virtual) */
    CMD_FLASH_ERASE = 0x49,  /* payload u32 key "ERAS", u32 end_block from the verified dump: erase blocks [0,end) */
};
#define CMD_BOOTLOADER_KEY 0x21554644u   /* "DFU!" little-endian */
#define CMD_FLASH_ERASE_KEY 0x53415245u  /* "ERAS" little-endian */

void cmd_rx(const uint8_t *buf, uint32_t len);   /* from the CDC receive callback (USB IRQ) */
void cmd_poll(void);                             /* main loop */
void cmd_boot_check(void);                       /* first thing in main(): enter bootloader if requested */
