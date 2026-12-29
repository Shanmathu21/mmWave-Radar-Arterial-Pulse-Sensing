/**
 * @file    main.c
 * @brief   Firmware v2 entry point: system start-up, heartbeat and the cooperative main loop.
 *
 * The firmware records raw radar (BGT60TR13C), PPG (MAX86174A) and IMU (BMI270) data to the W25N04KV NAND flash
 * and reads it back over USB CDC. All streams share one 1 MHz timestamp (TIM2, see timebase.c) taken at each
 * sensor's data-ready interrupt.
 *
 * Operating modes (decided once by app_boot(), see app.c and app_config.h):
 * - PC mode: a PC enumerates the USB device within APP_USB_DETECT_MS of power-up. The sensors stay off until a
 *   host command arrives (cmd.h); a heartbeat packet is sent every 100 ms.
 * - Battery mode: no PC is found. The battery recording selected by APP_FIELD_MODE runs (timed recording by
 *   default, or a tap-started session) and the MCU then enters Stop mode.
 *
 * Host commands in PC mode: "start [s]" records for s seconds (default APP_REC_DEFAULT_S) to the flash, "stop" ends
 * a recording early, "dump" streams the flash back, "status" / "info" report state and settings. A recording keeps
 * running if the host closes the USB port. All settings are compile-time values in app_config.h.
 *
 * The main loop is cooperative: every module provides a non-blocking *_poll() function that is called once per
 * pass. While a flash recording runs, one "PERF" log line per second reports the CPU time of each task.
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

#define FW_STAGE            102u        /**< Heartbeat "stage" field: 102 identifies firmware v2. */
#define STATUS_MAGIC        0xB007CAFEu /**< Marks a valid ::g_status block for the debugger. */
#define RC_NOT_RUN          99          /**< Initial return-code value: the init step has not run yet. */
#define HEARTBEAT_PERIOD_US 100000u     /**< PKT_HEARTBEAT period (10 Hz). */

/** Start-up and liveness status, kept in RAM for inspection with a debugger (no UART on this board). */
typedef struct {
    uint32_t magic;     /**< ::STATUS_MAGIC. */
    uint32_t stage;     /**< ::FW_STAGE. */
    int32_t clock_rc;   /**< clock_init() result. */
    int32_t usb_rc;     /**< cdc_init() result. */
    uint32_t heartbeat; /**< Heartbeat packets sent. */
    uint32_t t_us;      /**< timebase_us() at the last main-loop pass. */
    uint32_t usb_state; /**< USBD_STATE_* (3 = configured). */
    uint32_t dtr;       /**< 1 while the host has the port open (DTR set). */
} app_status_t;

volatile app_status_t g_status = {STATUS_MAGIC, FW_STAGE, RC_NOT_RUN, RC_NOT_RUN, 0, 0, 0, 0};

/* ---------------------------------------------------------------------------------------------------------------
 * PERF report
 *
 * While a recording runs, one "PERF" log line per second gives the CPU time of each main-loop task in us per second
 * (DWT cycle counter; interrupt time is counted in whichever task it interrupted, and the USB interrupt is also
 * reported on its own), the number of loop passes, the longest pass, and the flash recorder's pages, dropped bytes
 * and ring fill for that second.
 * --------------------------------------------------------------------------------------------------------------- */

/** Main-loop tasks measured by the PERF report. */
enum {
    PERF_RADAR,
    PERF_PPG,
    PERF_IMU,
    PERF_FLASH,
    PERF_USB,
    PERF_APP,
    PERF_TASK_COUNT
};

static uint32_t perf_cyc[PERF_TASK_COUNT], perf_loops, perf_loop_max, perf_t0_us, perf_pages0, perf_drop0, perf_usb0;
extern volatile uint32_t g_usb_irq_cycles;

/** Run @p call and add its duration in CPU cycles to task @p i of the PERF report. */
#define PERF_RUN(i, call)                 \
    do {                                  \
        uint32_t c0_ = DWT->CYCCNT;       \
        call;                             \
        perf_cyc[i] += DWT->CYCCNT - c0_; \
    } while (0)

/**
 * @brief Log one PERF line per second while the flash recorder runs; reset the counters otherwise.
 * @param now Current time from timebase_us().
 */
static void perf_report(uint32_t now)
{
    if (!flashlog_recording()) {
        perf_t0_us = now;
        perf_loops = perf_loop_max = 0;
        for (int i = 0; i < PERF_TASK_COUNT; i++) {
            perf_cyc[i] = 0;
        }
        perf_pages0 = perf_drop0 = 0;
        perf_usb0 = g_usb_irq_cycles;
        return;
    }
    if (now - perf_t0_us < 1000000u) {
        return;
    }
    uint32_t pages, dropped, ring_max, skipped;
    flashlog_perf(&pages, &dropped, &ring_max, &skipped);
    if (pages < perf_pages0) {
        perf_pages0 = perf_drop0 = 0; /* new recording: the recorder's counters restarted */
    }
    uint32_t mhz = g_clock.sysclk_hz / 1000000u, usb = g_usb_irq_cycles;
    /* Fields: task times in us per second (usbirq is also included in the others), loop passes, longest pass (us),
       flash pages, dropped bytes, ring maximum (kB), erases skipped (total). Kept short: log lines are cut at
       199 characters. */
    log_printf("PERF radar=%lu ppg=%lu imu=%lu flash=%lu usb=%lu app=%lu usbirq=%lu loops=%lu maxloop=%lu pages=%lu "
               "drop=%lu ringkB=%lu eskip=%lu",
               (unsigned long)(perf_cyc[PERF_RADAR] / mhz), (unsigned long)(perf_cyc[PERF_PPG] / mhz),
               (unsigned long)(perf_cyc[PERF_IMU] / mhz), (unsigned long)(perf_cyc[PERF_FLASH] / mhz),
               (unsigned long)(perf_cyc[PERF_USB] / mhz), (unsigned long)(perf_cyc[PERF_APP] / mhz),
               (unsigned long)((usb - perf_usb0) / mhz), (unsigned long)perf_loops,
               (unsigned long)(perf_loop_max / mhz), (unsigned long)(pages - perf_pages0),
               (unsigned long)(dropped - perf_drop0), (unsigned long)(ring_max / 1024u), (unsigned long)skipped);
    perf_t0_us = now;
    perf_loops = perf_loop_max = 0;
    for (int i = 0; i < PERF_TASK_COUNT; i++) {
        perf_cyc[i] = 0;
    }
    perf_pages0 = pages;
    perf_drop0 = dropped;
    perf_usb0 = usb;
}

/* ---------------------------------------------------------------------------------------------------------------
 * Entry point
 * --------------------------------------------------------------------------------------------------------------- */

/**
 * @brief Firmware entry point: initialise the system, choose PC or battery mode, then run the main loop forever.
 */
int main(void)
{
    cmd_boot_check();   /* system bootloader requested by CMD_BOOTLOADER? (clean post-reset state) */
    SCB_EnableICache(); /* D-cache stays off: the DMA buffers then need no cache maintenance */
    HAL_Init();         /* SysTick 1 ms on HSI */
    g_status.clock_rc = clock_init();
    HAL_InitTick(TICK_INT_PRIORITY); /* re-time SysTick for the new HCLK */

    /* DWT cycle counter: PERF report and heartbeat core-clock cross-check */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    timebase_init();
    transport_init();
    g_status.usb_rc = cdc_init();

    app_boot(); /* PC mode or battery mode (waits up to APP_USB_DETECT_MS for USB enumeration) */

    uint32_t next = timebase_us() + HEARTBEAT_PERIOD_US;
    hb_payload_t hb = {0};
    for (;;) {
        uint32_t loop_c0 = DWT->CYCCNT;
        uint32_t now = timebase_us();
        if ((int32_t)(now - next) >= 0) {
            next += HEARTBEAT_PERIOD_US;
            hb.count++;
            hb.hal_tick_ms = HAL_GetTick();
            hb.sysclk_hz = g_clock.sysclk_hz;
            hb.clock_source = g_clock.source;
            hb.usb_clock = 1;
            hb.stage = FW_STAGE;
            for (int i = 0; i < PKT_TYPE_COUNT; i++) {
                hb.tx_dropped[i] = g_tx_dropped[i];
            }
            hb.crs_isr = CRS->ISR;
            hb.cyccnt = DWT->CYCCNT;
            transport_send(PKT_HEARTBEAT, now, &hb, sizeof hb);
            g_status.heartbeat = hb.count;
        }
        PERF_RUN(PERF_USB, transport_poll());
        if (g_host_connected_event) {
            /* Host opened the port: say hello (the sensors stay as they are). */
            g_host_connected_event = 0;
            log_printf(
                "APP %s %s ready (%s); commands: start [s] / stop / status / info / dump / session / tap / stream",
                FW_NAME, FW_VERSION, app_recording() ? "recording" : "idle");
        }
        if (g_host_disconnected_event) {
            /* Host closed the port: a flash recording continues until its time or "stop", but the live radar
               stream stops so the radar is never left on with nobody watching. */
            g_host_disconnected_event = 0;
            app_stream_stop("PC closed the port");
        }
        PERF_RUN(PERF_RADAR, radar_poll());
        PERF_RUN(PERF_PPG, ppg_poll());
        PERF_RUN(PERF_IMU, imu_poll());
        PERF_RUN(PERF_FLASH, flashlog_poll());
        PERF_RUN(PERF_APP, app_poll(); cmd_poll(); app_idle());
        g_status.t_us = now;
        g_status.usb_state = g_usbd.dev_state;
        g_status.dtr = g_cdc_dtr;
        uint32_t loop_d = DWT->CYCCNT - loop_c0;
        perf_loops++;
        if (loop_d > perf_loop_max) {
            perf_loop_max = loop_d;
        }
        perf_report(timebase_us());
    }
}
