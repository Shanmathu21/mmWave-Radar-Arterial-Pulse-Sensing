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

/* PERF (2026-12-11, faster flash writer): while a recording runs, one "PERF" log line per second with the CPU time
 * of each main-loop task in us per second (DWT cycle counter; interrupt time is inside whichever task it hit, the
 * USB interrupt is also given on its own), loop passes, longest pass, and the flash recorder's pages, drops and
 * ring fill for that second. */
enum { P_RADAR, P_PPG, P_IMU, P_FLASH, P_USB, P_APP, P_N };
static uint32_t perf_cyc[P_N], perf_loops, perf_loop_max, perf_t0_us, perf_pages0, perf_drop0, perf_usb0;
extern volatile uint32_t g_usb_irq_cycles;
#define PERF_RUN(i, call) do { uint32_t c0_ = DWT->CYCCNT; call; perf_cyc[i] += DWT->CYCCNT - c0_; } while (0)

static void perf_report(uint32_t now)
{
    if (!flashlog_recording()) { perf_t0_us = now; perf_loops = perf_loop_max = 0; for (int i = 0; i < P_N; i++) perf_cyc[i] = 0;
                                 perf_pages0 = perf_drop0 = 0; perf_usb0 = g_usb_irq_cycles; return; }
    if (now - perf_t0_us < 1000000u) return;
    uint32_t pages, dropped, ring_max, skipped;
    flashlog_perf(&pages, &dropped, &ring_max, &skipped);
    if (pages < perf_pages0) perf_pages0 = perf_drop0 = 0;            /* new recording: counters restarted */
    uint32_t mhz = g_clock.sysclk_hz / 1000000u, usb = g_usb_irq_cycles;
    /* "PERF" + task times (us per s; usbirq is included in the others) + passes, longest pass (us) + flash pages,
       dropped bytes, ring max (kB), erases skipped (total) - kept short: log lines are cut at 199 characters */
    log_printf("PERF radar=%lu ppg=%lu imu=%lu flash=%lu usb=%lu app=%lu usbirq=%lu loops=%lu maxloop=%lu pages=%lu "
               "drop=%lu ringkB=%lu eskip=%lu",
               (unsigned long)(perf_cyc[P_RADAR] / mhz), (unsigned long)(perf_cyc[P_PPG] / mhz),
               (unsigned long)(perf_cyc[P_IMU] / mhz), (unsigned long)(perf_cyc[P_FLASH] / mhz),
               (unsigned long)(perf_cyc[P_USB] / mhz), (unsigned long)(perf_cyc[P_APP] / mhz),
               (unsigned long)((usb - perf_usb0) / mhz), (unsigned long)perf_loops, (unsigned long)(perf_loop_max / mhz),
               (unsigned long)(pages - perf_pages0), (unsigned long)(dropped - perf_drop0),
               (unsigned long)(ring_max / 1024u), (unsigned long)skipped);
    perf_t0_us = now;
    perf_loops = perf_loop_max = 0;
    for (int i = 0; i < P_N; i++) perf_cyc[i] = 0;
    perf_pages0 = pages; perf_drop0 = dropped; perf_usb0 = usb;
}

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
        uint32_t loop_c0 = DWT->CYCCNT;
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
        PERF_RUN(P_USB, transport_poll());
        if (g_host_connected_event) {           /* host opened the port: say hello (sensors stay as they are) */
            g_host_connected_event = 0;
            log_printf("APP %s %s ready (%s); commands: start [s] / stop / status / info / dump / session / tap / stream", FW_NAME, FW_VERSION,
                       app_recording() ? "recording" : "idle");
        }
        if (g_host_disconnected_event) {        /* v1: a running recording continues until its time or "stop" */
            g_host_disconnected_event = 0;
            app_stream_stop("PC closed the port"); /* v2.3: the live stream does not (radar off when nobody watches) */
        }
        PERF_RUN(P_RADAR, radar_poll());
        PERF_RUN(P_PPG, ppg_poll());
        PERF_RUN(P_IMU, imu_poll());
        PERF_RUN(P_FLASH, flashlog_poll());
        PERF_RUN(P_APP, app_poll(); cmd_poll(); app_idle());
        g_status.t_us = now;
        g_status.usb_state = g_usbd.dev_state;
        g_status.dtr = g_cdc_dtr;
        uint32_t loop_d = DWT->CYCCNT - loop_c0;
        perf_loops++;
        if (loop_d > perf_loop_max) perf_loop_max = loop_d;
        perf_report(timebase_us());
    }
}
