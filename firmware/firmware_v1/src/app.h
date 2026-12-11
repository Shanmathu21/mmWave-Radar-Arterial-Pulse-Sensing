#pragma once
#include <stdint.h>
/* Firmware v1 recording controller: sensors are off until "start"; a recording runs for the requested time
 * (default APP_REC_DEFAULT_S) or until "stop", writing every packet to the W25N04KV NAND (flashlog.c). */
#define FW_NAME     "firmware_v1"
#define FW_VERSION  "1.0.0"

int  app_rec_start(uint32_t seconds);   /* 0 = default duration; logs "REC ..." / "CFG ..." lines */
void app_rec_stop(const char *reason);  /* stops sensors, then flushes the flash */
int  app_recording(void);               /* 1 while sensors run for a recording */
void app_poll(void);                    /* main loop: time limit, flash-full handling */
void app_status(void);                  /* logs "STATUS ..." */
void app_info(void);                    /* logs firmware version + "CFG ..." lines */
void app_shutdown(void);                /* everything off (before bootloader entry) */
void app_boot(void);                    /* after USB init: PC mode or battery mode (app_config.h) */
int  app_field_test(uint32_t setup_s, uint32_t rec_s);   /* bench test of battery mode over USB */
void app_idle(void);                    /* end of main loop: sleep until the next interrupt when idle */
