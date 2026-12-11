/* FYP_RADAR firmware v2 - record raw radar + PPG + IMU to the W25N04KV NAND, read back over USB.
 *
 *   power-up               : PC mode if a PC enumerates USB within APP_USB_DETECT_MS, else a battery session
 *                            (3 tap-started rounds, IMU recorded throughout -> Stop mode), see app.c / app_config.h
 *   PC mode                : sensors OFF until a command, heartbeat every 100 ms over USB CDC
 *   CMD start [s]          : record for s seconds (default APP_REC_DEFAULT_S = 30) -> flash
 *   CMD stop               : end early;  CMD dump: stream the recording back;  CMD status / info
 * Settings: src/app_config.h (compile time). A recording keeps running if the host closes the USB port.
 * Timestamps: TIM2 1 MHz (timebase.c), taken at each sensor's data-ready interrupt, shared by all streams.
 */
#include <stdint.h>
#include "stm32h7xx_hal.h"
#include "clock.h"
#include "timebase.h"
#include "transport.h"
#include "usbd_cdc_if.h"
#include "radar.h"
#include "ppg.h"
#include "cmd.h"
#include "imu.h"
#include "flashlog.h"
#include "app.h"
#include "log.h"

#define FW_STAGE 102u                   /* heartbeat "stage" field: 102 = firmware v2 */

typedef struct {
    uint32_t magic;            /* 0xB007CAFE */
    uint32_t stage;
    int32_t  clock_rc;         /* clock_init() result */
    int32_t  usb_rc;           /* cdc_init() result */
    uint32_t heartbeat;
    uint32_t t_us;
    uint32_t usb_state;        /* USBD_STATE_* (3 = configured) */
    uint32_t dtr;
} app_status_t;

volatile app_status_t g_status = {0xB007CAFEu, FW_STAGE, 99, 99, 0, 0, 0, 0};

int main(void)
{
    cmd_boot_check();                   /* bootloader requested by CMD_BOOTLOADER? (clean post-reset state) */
    SCB_EnableICache();                 /* D-cache stays off for now: DMA buffers need no maintenance */
    HAL_Init();                         /* SysTick 1 ms on HSI */
    g_status.clock_rc = clock_init();
    HAL_InitTick(TICK_INT_PRIORITY);    /* re-time SysTick for the new HCLK */

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    timebase_init();
    transport_init();
    g_status.usb_rc = cdc_init();

    app_boot();                         /* PC mode or battery mode (waits up to APP_USB_DETECT_MS for enumeration) */

    uint32_t next = timebase_us() + 100000u;
    hb_payload_t hb = {0};
    for (;;) {
        uint32_t now = timebase_us();
        if ((int32_t)(now - next) >= 0) {
            next += 100000u;
            hb.count++;
            hb.hal_tick_ms = HAL_GetTick();
            hb.sysclk_hz = g_clock.sysclk_hz;
            hb.clock_source = g_clock.source;
            hb.usb_clock = 1;
            hb.stage = FW_STAGE;
            for (int i = 0; i < PKT_TYPE_COUNT; i++) hb.tx_dropped[i] = g_tx_dropped[i];
            hb.crs_isr = CRS->ISR;
            hb.cyccnt = DWT->CYCCNT;
            transport_send(PKT_HEARTBEAT, now, &hb, sizeof hb);
            g_status.heartbeat = hb.count;
        }
        transport_poll();
        if (g_host_connected_event) {           /* host opened the port: say hello (sensors stay as they are) */
            g_host_connected_event = 0;
            log_printf("APP %s %s ready (%s); commands: start [s] / stop / status / info / dump / session / tap", FW_NAME, FW_VERSION,
                       app_recording() ? "recording" : "idle");
        }
        if (g_host_disconnected_event) {        /* v1: a running recording continues until its time or "stop" */
            g_host_disconnected_event = 0;
        }
        radar_poll();
        ppg_poll();
        imu_poll();
        flashlog_poll();
        app_poll();
        cmd_poll();
        app_idle();
        g_status.t_us = now;
        g_status.usb_state = g_usbd.dev_state;
        g_status.dtr = g_cdc_dtr;
    }
}
