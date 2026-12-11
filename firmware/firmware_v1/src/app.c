/* Firmware v1 recording controller (see app.h). All sensor settings come from app_config.h (compile time).
 *
 * Recording sequence (start):  flash recorder on -> "APP"/"CFG" log lines -> probe + start IMU, PPG, radar.
 *   Everything from "REC started" on is written to the NAND, so each recording carries its own settings and the
 *   drivers' start-up/read-back log lines.
 * Stop (time limit, "stop" command, flash full): sensors off first (their "stopped" lines are still recorded),
 *   then the recorder flushes its RAM ring to the NAND and logs "REC stopped".
 *
 * Data-rate guard: the measured NAND write cost is ~1 ms per 2048-B page (tPP ~336 us + 2048-B load at 25 MHz,
 * BRINGUP.md flash section), i.e. ~2 MB/s. A configuration needing more than APP_FLASH_MAX_BPS (half of that)
 * is refused instead of silently dropping data.
 */
#include <stdio.h>
#include "stm32h7xx_hal.h"
#include "app.h"
#include "app_config.h"
#include "flashlog.h"
#include "log.h"
#include "radar.h"
#include "ppg.h"
#include "imu.h"
#include "protocol.h"
#include "w25n.h"
#include "transport.h"
#include "usbd_cdc_if.h"
#include "usbd_core.h"

#define APP_FLASH_MAX_BPS   1000000u
#define PKT_OVERHEAD        (PKT_HDR_LEN + PKT_CRC_LEN)
#define FLASH_USABLE_BYTES  (4000ull * W25N_PAGES_PER_BLOCK * W25N_PAGE_SIZE)   /* DS: >= 4016 good blocks */

static const radar_cfg_t APP_RADAR = {
    .start_frequency_Hz = APP_RADAR_START_HZ, .end_frequency_Hz = APP_RADAR_END_HZ,
    .sample_rate_Hz = APP_RADAR_SAMPLE_RATE_HZ, .chirp_repetition_time_s = APP_RADAR_CHIRP_TIME_S,
    .frame_repetition_time_s = APP_RADAR_FRAME_TIME_S, .num_samples_per_chirp = APP_RADAR_SAMPLES,
    .num_chirps_per_frame = APP_RADAR_CHIRPS, .rx_mask = APP_RADAR_RX_MASK, .tx_mask = 0x1,
    .tx_power_level = APP_RADAR_TX_POWER, .if_gain_dB = APP_RADAR_IF_GAIN_DB, .hp_cutoff_Hz = APP_RADAR_HP_CUTOFF_HZ,
    .aaf_cutoff_Hz = 500000};
static const ppg_cfg_t APP_PPG = {APP_PPG_FR_CLK_DIV, APP_PPG_LED_PA, APP_PPG_ADC_RGE, APP_PPG_TINT};

static struct {
    int active, radar_on, ppg_on, imu_on;
    uint32_t t0_ms, dur_ms, est_bps;
} A;

/* boot mode (see app_config.h "battery (field) mode") */
enum { M_PC, M_FIELD_WAIT, M_FIELD_REC, M_FIELD_ERROR };
static const char *const MODE_NAME[] = {"pc", "battery-setup", "battery-recording", "battery-error"};
static struct { int mode, led_ok, led_on; uint32_t t_mode_ms, t_led_ms, setup_ms, rec_s; } F;

static const uint32_t IMU_ODR_HZ[16] = {0, 1, 2, 3, 6, 12, 25, 50, 100, 200, 400, 800, 1600, 3200, 0, 0};

static void log_cfg(void)
{
    log_printf("APP %s %s build %s %s", FW_NAME, FW_VERSION, __DATE__, __TIME__);
    log_printf("CFG rec default_s=%lu max_s=%lu radar=%d ppg=%d imu=%d", (unsigned long)APP_REC_DEFAULT_S,
               (unsigned long)APP_REC_MAX_S, APP_RADAR_ENABLE, APP_PPG_ENABLE, APP_IMU_ENABLE);
    log_printf("CFG radar start_khz=%lu end_khz=%lu fs_hz=%lu chirp_ns=%lu frame_ns=%lu samples=%u chirps=%u "
               "rx_mask=%u tx_mask=%u tx_power=%u if_gain_db=%u hp_hz=%lu aaf_hz=%lu",
               (unsigned long)(APP_RADAR.start_frequency_Hz / 1e3 + 0.5), (unsigned long)(APP_RADAR.end_frequency_Hz / 1e3 + 0.5),
               (unsigned long)(APP_RADAR.sample_rate_Hz + 0.5), (unsigned long)(APP_RADAR.chirp_repetition_time_s * 1e9 + 0.5),
               (unsigned long)(APP_RADAR.frame_repetition_time_s * 1e9 + 0.5), APP_RADAR.num_samples_per_chirp,
               APP_RADAR.num_chirps_per_frame, APP_RADAR.rx_mask, APP_RADAR.tx_mask, APP_RADAR.tx_power_level,
               APP_RADAR.if_gain_dB, (unsigned long)APP_RADAR.hp_cutoff_Hz, (unsigned long)APP_RADAR.aaf_cutoff_Hz);
    log_printf("CFG ppg fr_clk_div=%u led_pa=%u adc_rge=%u tint=%u", APP_PPG.fr_clk_div, APP_PPG.led_pa,
               APP_PPG.adc_rge, APP_PPG.tint);
    log_printf("CFG imu odr_code=%u odr_hz=%lu acc_range=%u gyr_range=%u", APP_IMU_ODR,
               (unsigned long)IMU_ODR_HZ[APP_IMU_ODR & 15u], APP_IMU_ACC_RANGE, APP_IMU_GYR_RANGE);
}

/* bytes/s written to flash for the enabled sensors (+ heartbeat/log), or 0 if the radar config is invalid */
static uint32_t estimate_bps(void)
{
    double bps = 10.0 * (sizeof(hb_payload_t) + PKT_OVERHEAD) + 2000.0;            /* heartbeat 10 Hz + logs */
    if (APP_RADAR_ENABLE) {
        uint32_t regs[BGT60_CFG_NREGS];
        radar_achieved_t ach;
        if (bgt60_cfg_generate(&APP_RADAR, 1, regs, &ach)) return 0;
        bps += (sizeof(radar_frame_hdr_t) + ach.words_per_frame * 3.0 + PKT_OVERHEAD) / ach.frame_repetition_time_s;
    }
    if (APP_PPG_ENABLE)   /* one packet per frame typically: header + 2 samples x 3 B */
        bps += (32768.0 / APP_PPG.fr_clk_div) * (sizeof(ppg_pkt_hdr_t) + 6.0 + PKT_OVERHEAD);
    if (APP_IMU_ENABLE)
        bps += IMU_ODR_HZ[APP_IMU_ODR & 15u] * (double)(sizeof(imu_pkt_t) + PKT_OVERHEAD);
    return (uint32_t)bps;
}

int app_recording(void) { return A.active; }

int app_rec_start(uint32_t seconds)
{
    if (A.active || flashlog_recording()) { log_printf("REC refused: already recording"); return -1; }
    if (seconds == 0) seconds = APP_REC_DEFAULT_S;
    if (seconds > APP_REC_MAX_S) {
        log_printf("REC refused: %lu s > APP_REC_MAX_S %lu s", (unsigned long)seconds, (unsigned long)APP_REC_MAX_S);
        return -2;
    }
    uint32_t bps = estimate_bps();
    if (bps == 0) { log_printf("REC refused: radar settings invalid (see CFG radar)"); log_cfg(); return -3; }
    if (bps > APP_FLASH_MAX_BPS) {
        log_printf("REC refused: settings need ~%lu B/s, flash limit %lu B/s (lower radar frame rate/size)",
                   (unsigned long)bps, (unsigned long)APP_FLASH_MAX_BPS);
        return -4;
    }
    if ((uint64_t)bps * seconds > FLASH_USABLE_BYTES) {
        log_printf("REC refused: %lu s x %lu B/s does not fit the flash (%lu MB)", (unsigned long)seconds,
                   (unsigned long)bps, (unsigned long)(FLASH_USABLE_BYTES >> 20));
        return -5;
    }
    if (flashlog_rec_start(0)) return -6;                  /* logs "REC started" (first recorded line) */
    A.active = 1;
    A.t0_ms = HAL_GetTick();
    A.dur_ms = seconds * 1000u;
    A.est_bps = bps;
    log_printf("REC duration %lu s, estimated %lu B/s (%lu kB total)", (unsigned long)seconds, (unsigned long)bps,
               (unsigned long)((uint64_t)bps * seconds / 1024u));
    log_cfg();

    int fail = 0;
    if (APP_IMU_ENABLE) {
        A.imu_on = imu_probe() == 0 && imu_start(APP_IMU_ODR, APP_IMU_ACC_RANGE, APP_IMU_GYR_RANGE) == 0;
        if (!A.imu_on) { log_printf("REC IMU failed to start"); fail = 1; }
    }
    if (APP_PPG_ENABLE && !fail) {
        A.ppg_on = ppg_probe() == 0 && ppg_start(&APP_PPG) == 0;
        if (!A.ppg_on) { log_printf("REC PPG failed to start"); fail = 1; }
    }
    if (APP_RADAR_ENABLE && !fail) {
        A.radar_on = radar_start(&APP_RADAR) == 0;
        if (!A.radar_on) { log_printf("REC RADAR failed to start"); fail = 1; }
    }
    if (fail) { app_rec_stop("sensor start failed"); return -7; }
    A.t0_ms = HAL_GetTick();                               /* duration counts from when all sensors run */
    return 0;
}

static void sensors_off(void)
{
    if (A.radar_on) radar_stop();                          /* TX off */
    if (A.ppg_on) ppg_stop();                              /* LED off */
    if (A.imu_on) imu_stop();
    A.radar_on = A.ppg_on = A.imu_on = 0;
}

void app_rec_stop(const char *reason)
{
    if (!A.active) return;
    log_printf("REC stopping (%s) after %lu ms", reason, (unsigned long)(HAL_GetTick() - A.t0_ms));
    sensors_off();                                         /* their "stopped" lines are still recorded */
    A.active = 0;
    flashlog_rec_stop();                                   /* flush; "REC stopped" follows when done */
}

static void field_poll(void);

void app_poll(void)
{
    if (F.mode != M_PC) field_poll();
    if (!A.active) return;
    if (HAL_GetTick() - A.t0_ms >= A.dur_ms) app_rec_stop("time");
    else if (!flashlog_recording()) {                      /* recorder ended on its own (flash full) */
        log_printf("REC recorder ended (flash full?)");
        sensors_off();
        A.active = 0;
    }
}

void app_status(void)
{
    const char *st = A.active ? "recording" : flashlog_recording() ? "flushing" : "idle";
    log_printf("STATUS mode=%s", MODE_NAME[F.mode]);
    uint32_t el = A.active ? HAL_GetTick() - A.t0_ms : 0;
    log_printf("STATUS %s elapsed_ms=%lu duration_ms=%lu radar=%d ppg=%d imu=%d est_bps=%lu", st, (unsigned long)el,
               (unsigned long)(A.active ? A.dur_ms : 0), A.radar_on, A.ppg_on, A.imu_on, (unsigned long)A.est_bps);
    flashlog_info();
}

void app_info(void)
{
    log_cfg();
    log_printf("INFO estimated %lu B/s with these settings, flash limit %lu B/s", (unsigned long)estimate_bps(),
               (unsigned long)APP_FLASH_MAX_BPS);
}

void app_shutdown(void)
{
    if (A.active) app_rec_stop("shutdown");
    else flashlog_rec_stop();
    radar_stop();
    ppg_stop();
    imu_stop();
}

/* ======================= boot mode + battery (field) mode ======================= */

/* PC or battery? A PC enumerates the device within ~1 s of power-up (USB state CONFIGURED); a battery or a
 * charger never does. VBUS can't be used: PA9 (VBUS sense) is not connected on this board. */
void app_boot(void)
{
    uint32_t t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < APP_USB_DETECT_MS && g_usbd.dev_state != USBD_STATE_CONFIGURED) { }   /* busy wait: no sleep while USB enumerates */
    int pc = g_usbd.dev_state == USBD_STATE_CONFIGURED;
    if (pc || !APP_FIELD_MODE) {
        F.mode = M_PC;
        log_printf("APP %s %s: PC mode (USB enumerated after %lu ms) - no automatic recording", FW_NAME, FW_VERSION,
                   (unsigned long)(HAL_GetTick() - t0));
        return;
    }
    F.mode = M_FIELD_WAIT;
    F.t_mode_ms = F.t_led_ms = HAL_GetTick();
    F.setup_ms = APP_FIELD_SETUP_S * 1000u;
    F.rec_s = APP_FIELD_REC_S;
    F.led_ok = ppg_probe() == 0;                          /* I2C + AFE check; the green LED is the status light */
    log_printf("APP %s %s: battery mode - setup %lu s, then record %lu s", FW_NAME, FW_VERSION,
               (unsigned long)APP_FIELD_SETUP_S, (unsigned long)APP_FIELD_REC_S);
}

static void led(int on)
{
    if (!F.led_ok || F.led_on == on) return;
    F.led_on = on;
    ppg_led(on, APP_STATUS_LED_PA);
}

static void blink(uint32_t period_ms, uint32_t on_ms)
{
    uint32_t ph = (HAL_GetTick() - F.t_led_ms) % period_ms;
    led(ph < on_ms);
}

/* Everything off, then Stop mode for good: no interrupt is left enabled, so nothing wakes the MCU; the next
 * session starts with a power-up. Stop (not Standby) keeps every GPIO as it is (radar level shifters disabled,
 * chip selects high), RM0433 "Stop mode"; SRAM and registers are kept, clocks stopped. */
static void enter_low_power(void)
{
    led(0);
    log_printf("APP done: sensors off, MCU entering Stop mode - unplug the battery");
    uint32_t t = HAL_GetTick();
    while (HAL_GetTick() - t < 50u) transport_poll();
    USBD_Stop(&g_usbd);
    SysTick->CTRL = 0;
    __disable_irq();
    for (int i = 0; i < 8; i++) { NVIC->ICER[i] = 0xFFFFFFFFu; NVIC->ICPR[i] = 0xFFFFFFFFu; }
    __enable_irq();
    for (;;) HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);
}

static void field_poll(void)
{
    uint32_t now = HAL_GetTick();
    switch (F.mode) {
    case M_FIELD_WAIT:
        blink(2000u, 150u);
        if (now - F.t_mode_ms >= F.setup_ms) {
            led(0);
            if (app_rec_start(F.rec_s) == 0) F.mode = M_FIELD_REC;
            else { F.mode = M_FIELD_ERROR; F.t_led_ms = HAL_GetTick(); }
            F.t_mode_ms = HAL_GetTick();
            F.led_on = 0;                                  /* PPG recording owns the LED now (ppg_start/stop) */
        }
        break;
    case M_FIELD_REC:
        if (!A.active && !flashlog_recording()) enter_low_power();     /* time up and flash flushed */
        break;
    case M_FIELD_ERROR:
        if (!A.active && !flashlog_recording()) blink(200u, 100u);     /* fast blink until unplugged */
        break;
    default:
        break;
    }
}

/* bench test over USB: run the battery sequence now (shorter times allowed), ending in Stop mode (USB detaches) */
int app_field_test(uint32_t setup_s, uint32_t rec_s)
{
    if (F.mode != M_PC || A.active || flashlog_recording()) { log_printf("FIELDTEST refused: busy"); return -1; }
    if (rec_s == 0 || rec_s > APP_REC_MAX_S || setup_s > 600u) { log_printf("FIELDTEST refused: bad times"); return -2; }
    F.led_ok = ppg_probe() == 0;
    F.led_on = 0;
    F.setup_ms = setup_s * 1000u;
    F.rec_s = rec_s;
    F.t_mode_ms = F.t_led_ms = HAL_GetTick();
    F.mode = M_FIELD_WAIT;
    log_printf("FIELDTEST battery sequence: setup %lu s, record %lu s, then Stop mode (USB will disconnect)",
               (unsigned long)setup_s, (unsigned long)rec_s);
    return 0;
}

void app_idle(void)
{
    if (F.mode == M_FIELD_WAIT || (F.mode == M_FIELD_ERROR && !flashlog_recording())) __WFI();   /* SysTick wakes */
}
