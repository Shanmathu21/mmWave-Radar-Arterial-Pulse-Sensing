#pragma once
#include <stdint.h>
/* Firmware v2 recording controller.
 *   PC mode: sensors are off until "start"; a recording runs for the requested time (default APP_REC_DEFAULT_S)
 *            or until "stop", writing every packet to the W25N04KV NAND (flashlog.c) - as firmware v1.
 *   Battery: timed 1 + 8 + 1 min recording (default) or tap-started rounds (see app.c / app_config.h). */
#define FW_NAME     "firmware_v2"
#define FW_VERSION  "2.3.0"

/* sensors: REC_RADAR | REC_PPG | REC_IMU, 0 = the app_config.h APP_*_ENABLE set. seconds 0 = default duration.
   Logs "REC ..." / "CFG ..." lines; the PPG runs with g_ppg_cfg (app_config.h defaults or CMD_PPG_CFG). */
#define REC_RADAR   0x1u
#define REC_PPG     0x2u
#define REC_IMU     0x4u
int  app_rec_start(uint32_t seconds, uint32_t sensors);
void app_rec_stop(const char *reason);  /* PC recording: stop sensors + flush; session: close the session */
int  app_recording(void);               /* 1 while a PC recording, a live stream or a session is in progress */
/* live radar stream to the PC (CMD_STREAM, placement tool): radar only, APP_STREAM_CHIRPS chirps per frame over USB,
   nothing written to the flash. Stops on CMD_STREAM 0, CMD_REC_STOP, or when the PC closes the port. */
int  app_stream_start(void);
void app_stream_stop(const char *reason);
void app_poll(void);                    /* main loop: time limits, session state machine, flash-full handling */
void app_status(void);                  /* logs "STATUS ..." */
void app_info(void);                    /* logs firmware version + "CFG ..." lines */
void app_shutdown(void);                /* everything off (before bootloader entry) */
void app_boot(void);                    /* after USB init: PC mode, or battery session (app_config.h) */
/* start the battery recording of APP_FIELD_MODE (timed or tap session); from_pc = bench test: ends back in PC
   mode. Timed mode: rec_s > 0 overrides the app_config.h times (bench), 0 = use them. */
int  app_session_start(int from_pc, uint32_t pre_s, uint32_t rec_s, uint32_t post_s);
void app_session_virtual_tap(void);     /* bench test: act as if the tap gesture was made (logged as virtual) */
void app_idle(void);                    /* end of main loop: sleep until the next interrupt when idle */
