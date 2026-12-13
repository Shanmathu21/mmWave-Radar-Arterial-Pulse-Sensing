/* BMI270 IMU - step IMU-a: read-only probe (no register writes).
 *
 * Sources:
 *  - Bosch BMI270_SensorAPI (github boschsensortec/BMI270_SensorAPI, BSD-3-Clause), bmi2_defs.h:
 *    BMI2_I2C_PRIM_ADDR 0x68 (SDO=GND) / SEC 0x69, BMI2_CHIP_ID_ADDR 0x00, BMI2_STATUS_ADDR 0x03,
 *    BMI2_SENSORTIME_ADDR 0x18 (3 bytes), BMI2_INTERNAL_STATUS_ADDR 0x21, BMI2_ACC_CONF_ADDR 0x40,
 *    BMI2_GYR_CONF_ADDR 0x42, BMI2_PWR_CONF_ADDR 0x7C, BMI2_PWR_CTRL_ADDR 0x7D; bmi270.h BMI270_CHIP_ID 0x24.
 *    bmi2.c: in advanced power save (default after POR) the API waits 450 us after each access.
 *  - Board (FYP_RADAR.pdf, IMU sheet): U9 BMI270, CSB=3V3 (I2C mode), SDO=GND, VDD=VDDIO=3V3, R7/R8 4.7k pull-ups
 *    to 3V3 on I2C_SCL_1/I2C_SDA_1, INT1 -> I2C_INT_1. MCU: I2C1 PB8 SCL / PB9 SDA, INT PB7 (project brief).
 *  - PB8 I2C1_SCL AF4, PB9 I2C1_SDA AF4: Zephyr hal_stm32 dts/st/h7/stm32h743vitx-pinctrl.dtsi.
 *  - I2C timing: same RM0433 TIMINGR construction as ppg.c (PCLK1 100 MHz -> ~98 kHz).
 */
#include <stdio.h>
#include "stm32h7xx_hal.h"
#include "imu.h"
#include "log.h"
#include "app_config.h"

#define IMU_SCL_PIN  GPIO_PIN_8
#define IMU_SDA_PIN  GPIO_PIN_9
#define IMU_INT_PIN  GPIO_PIN_7     /* GPIOB */

I2C_HandleTypeDef g_imu_i2c;

static int pinb(uint16_t n) { return HAL_GPIO_ReadPin(GPIOB, n) == GPIO_PIN_SET; }

static void bus_mode(uint32_t mode, uint32_t af)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = IMU_SCL_PIN | IMU_SDA_PIN;
    g.Mode = mode;
    g.Pull = GPIO_NOPULL;                 /* R7/R8 4.7k to 3V3 on the board */
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Alternate = af;
    HAL_GPIO_Init(GPIOB, &g);
}

static int rd(uint8_t reg, uint8_t *v, uint16_t n)
{
    int rc = HAL_I2C_Mem_Read(&g_imu_i2c, BMI270_I2C_ADDR7 << 1, reg, I2C_MEMADD_SIZE_8BIT, v, n, 20) == HAL_OK ? 0 : -1;
    HAL_Delay(1);                         /* >= 450 us between accesses in advanced power save (bmi2.c) */
    return rc;
}

int imu_probe(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef gi = {0};
    gi.Pin = IMU_INT_PIN; gi.Mode = GPIO_MODE_INPUT; gi.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &gi);
    bus_mode(GPIO_MODE_INPUT, 0);
    HAL_Delay(1);
    int scl0 = pinb(IMU_SCL_PIN), sda0 = pinb(IMU_SDA_PIN), int0 = pinb(IMU_INT_PIN);
    log_printf("IMU idle SCL=%d SDA=%d INT1=%d (expect 1 1 x)", scl0, sda0, int0);

    if (scl0 && !sda0) {                  /* bus recovery: 9 clocks */
        bus_mode(GPIO_MODE_OUTPUT_OD, 0);
        HAL_GPIO_WritePin(GPIOB, IMU_SDA_PIN, GPIO_PIN_SET);
        for (int i = 0; i < 9; i++) {
            HAL_GPIO_WritePin(GPIOB, IMU_SCL_PIN, GPIO_PIN_RESET); HAL_Delay(1);
            HAL_GPIO_WritePin(GPIOB, IMU_SCL_PIN, GPIO_PIN_SET);   HAL_Delay(1);
        }
        bus_mode(GPIO_MODE_INPUT, 0);
        log_printf("IMU bus recovery: SDA now %d", pinb(IMU_SDA_PIN));
    }

    RCC_PeriphCLKInitTypeDef pc = {0};
    pc.PeriphClockSelection = RCC_PERIPHCLK_I2C123;
    pc.I2c123ClockSelection = RCC_I2C123CLKSOURCE_D2PCLK1;
    HAL_RCCEx_PeriphCLKConfig(&pc);
    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();
    bus_mode(GPIO_MODE_AF_OD, GPIO_AF4_I2C1);
    uint32_t pclk = HAL_RCC_GetPCLK1Freq();
#if APP_IMU_I2C_KHZ == 400
    /* 2026-12-11 fast mode, same TIMINGR construction as ppg.c: tPRESC 80 ns, SCL low 20 / high 12 tPRESC
       (1.6 / 0.96 us >= fast-mode 1.3 / 0.6 us), SCLDEL/SDADEL codes 3/2; R7/R8 4.7k pull-ups. Blocking reads at 100 kHz
       took ~350 ms of CPU per second at 200 Hz (PERF), the main limit on the flash write rate. */
    uint32_t presc = (pclk + 12500000u - 1u) / 12500000u;
    uint32_t scll = 19u, sclh = 11u, scldel = 3u, sdadel = 2u;
#else
    uint32_t presc = (pclk + 6250000u - 1u) / 6250000u;
    uint32_t scll = 31u, sclh = 31u, scldel = 7u, sdadel = 2u;
#endif
    if (presc < 1) presc = 1;
    if (presc > 16) presc = 16;
    g_imu_i2c.Instance = I2C1;
    g_imu_i2c.Init.Timing = ((presc - 1u) << 28) | (scldel << 20) | (sdadel << 16) | (sclh << 8) | scll;
    g_imu_i2c.Init.OwnAddress1 = 0;
    g_imu_i2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    g_imu_i2c.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    g_imu_i2c.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    g_imu_i2c.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    int rc = HAL_I2C_Init(&g_imu_i2c);
    log_printf("IMU i2c1 init rc=%d pclk1=%lu TIMINGR=0x%08lX scl~%lu Hz", rc, (unsigned long)pclk,
               (unsigned long)g_imu_i2c.Init.Timing,
               (unsigned long)((double)pclk / (presc * (double)(scll + 1u + sclh + 1u))));
    if (rc) return -1;

    char buf[120]; int n = snprintf(buf, sizeof buf, "IMU scan ACK:"), nfound = 0, ours = 0;
    for (uint16_t a = 0x08; a <= 0x77; a++) {
        if (HAL_I2C_IsDeviceReady(&g_imu_i2c, a << 1, 1, 2) == HAL_OK) {
            nfound++;
            if (a == BMI270_I2C_ADDR7) ours = 1;
            if (n < (int)sizeof buf - 6) n += snprintf(buf + n, sizeof buf - n, " 0x%02X", a);
        }
    }
    log_printf("%s (%d device(s); expect 0x%02X)", buf, nfound, BMI270_I2C_ADDR7);
    if (!ours) { log_printf("IMU RESULT FAIL no ACK at 0x%02X err=0x%lX", BMI270_I2C_ADDR7, (unsigned long)g_imu_i2c.ErrorCode); return -2; }

    uint8_t id = 0, err = 0, st = 0, ist = 0, pconf = 0, pctrl = 0, acc = 0, gyr = 0;
    int e = rd(0x00, &id, 1) | rd(0x02, &err, 1) | rd(0x03, &st, 1) | rd(0x21, &ist, 1) | rd(0x7C, &pconf, 1) |
            rd(0x7D, &pctrl, 1) | rd(0x40, &acc, 1) | rd(0x42, &gyr, 1);
    log_printf("IMU CHIP_ID=0x%02X (expect 0x24) ERR=0x%02X STATUS=0x%02X INTERNAL_STATUS=0x%02X PWR_CONF=0x%02X "
               "PWR_CTRL=0x%02X ACC_CONF=0x%02X GYR_CONF=0x%02X rc=%d", id, err, st, ist, pconf, pctrl, acc, gyr, e);

    uint8_t t1[3] = {0}, t2[3] = {0};
    uint32_t m1 = HAL_GetTick();
    int et = rd(0x18, t1, 3);
    HAL_Delay(20);
    uint32_t m2 = HAL_GetTick();
    et |= rd(0x18, t2, 3);
    uint32_t s1 = t1[0] | (t1[1] << 8) | ((uint32_t)t1[2] << 16), s2 = t2[0] | (t2[1] << 8) | ((uint32_t)t2[2] << 16);
    uint32_t ds = (s2 - s1) & 0xFFFFFFu;
    log_printf("IMU SENSORTIME %lu -> %lu (+%lu ticks in ~%lu ms MCU) rc=%d", (unsigned long)s1, (unsigned long)s2,
               (unsigned long)ds, (unsigned long)(m2 - m1), et);

    (void)ds;   /* informational: SENSORTIME did not advance before config load (observed), not a pass criterion */
    int pass = (e == 0) && (et == 0) && id == 0x24;
    log_printf("IMU RESULT %s", pass ? "PASS" : "FAIL");
    return pass ? 0 : -3;
}

/* ===================== IMU-b: config load + accel/gyro streaming (100 Hz, data-ready on INT1) =====================
 * Sequence = Bosch bmi2_sec_init / bmi2_soft_reset / write_config_file (bmi2.c, commit 41129fc):
 *   CMD 0x7E = 0xB6 (soft reset), wait 2000 us; PWR_CONF 0x7C bit0 (adv. power save) = 0, wait >= 450 us;
 *   INIT_CTRL 0x59 bit0 = 0; per chunk: INIT_ADDR_0/1 0x5B/0x5C = (index/2)&0x0F, (index/2)>>4, then burst to
 *   INIT_DATA 0x5E; INIT_CTRL bit0 = 1; wait 20000 us; INTERNAL_STATUS 0x21 & 0x0F == 1 -> init OK.
 * Sensor config (bmi2_defs.h; v1: ODR and ranges from app_config.h, defaults below):
 *   ACC_CONF 0x40 = filter_perf(b7)=1 | bwp NORMAL_AVG4(2)<<4 | ODR_100HZ(0x08) = 0xA8,
 *   ACC_RANGE 0x41 = RANGE_4G(1); GYR_CONF 0x42 = filter_perf(b7)=1 | noise_perf(b6)=POWER_OPT(0) | bwp NORMAL(2)<<4 |
 *   ODR_100HZ(0x08) = 0xA8, GYR_RANGE 0x43 = RANGE_500(2); PWR_CTRL 0x7D = ACC_EN 0x04 | GYR_EN 0x02 | TEMP_EN 0x08;
 *   INT1_IO_CTRL 0x53 = OUTPUT_EN(b3) | LEVEL active-high(b1), push-pull = 0x0A; INT_LATCH 0x55 = 0 (non-latched);
 *   INT_MAP_DATA 0x58 = DRDY_INT(0x04) on INT1 (lower nibble). Data: 0x0C..0x17 acc/gyr XYZ LSB first, 0x18..0x1A
 *   SENSORTIME (39.0625 us/LSB), TEMPERATURE 0x22/0x23: degC = int16/512 + 23.
 */
#include "timebase.h"
#include "transport.h"

extern const uint8_t bmi270_config_file[8192];
static volatile int imu_running, imu_pending;
static volatile uint32_t imu_pending_t;
static uint32_t imu_idx, imu_last_service_ms;
static int16_t imu_temp;
static uint32_t imu_poll_ms = 15u;       /* STATUS-poll fallback period: ~1.5 sample periods */
static imu_sink_t imu_sink;

void imu_set_sink(imu_sink_t sink) { imu_sink = sink; }
int imu_running_now(void) { return imu_running; }

static int wr(uint8_t reg, const uint8_t *v, uint16_t n)
{
    return HAL_I2C_Mem_Write(&g_imu_i2c, BMI270_I2C_ADDR7 << 1, reg, I2C_MEMADD_SIZE_8BIT, (uint8_t *)v, n, 50) == HAL_OK ? 0 : -1;
}
static int wr1(uint8_t reg, uint8_t v) { return wr(reg, &v, 1); }

void imu_exti(void)
{
    if (!imu_running) return;
    imu_pending_t = timebase_us();
    imu_pending = 1;
}

static void int1_exti(int enable)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = IMU_INT_PIN;
    g.Mode = enable ? GPIO_MODE_IT_RISING : GPIO_MODE_INPUT;    /* INT1 push-pull active-high */
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &g);
    if (enable) {
        __HAL_GPIO_EXTI_CLEAR_IT(IMU_INT_PIN);
        HAL_NVIC_SetPriority(EXTI9_5_IRQn, 4, 0);
        HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
    } else {
        HAL_NVIC_DisableIRQ(EXTI9_5_IRQn);
    }
}

int imu_start(uint8_t odr, uint8_t acc_range, uint8_t gyr_range)
{
    imu_running = 0;
    int1_exti(0);
    int e = wr1(0x7E, 0xB6);                 /* soft reset */
    HAL_Delay(3);
    uint8_t id = 0;
    e |= rd(0x00, &id, 1);
    e |= wr1(0x7C, 0x02);                    /* adv. power save off (fifo_self_wakeup kept) */
    HAL_Delay(1);
    e |= wr1(0x59, 0x00);                    /* INIT_CTRL: prepare config load */
    uint32_t t0 = HAL_GetTick();
    for (uint32_t i = 0; i < sizeof bmi270_config_file && !e; i += 64u) {
        uint8_t a[2] = {(uint8_t)((i / 2u) & 0x0Fu), (uint8_t)((i / 2u) >> 4)};
        e |= wr(0x5B, a, 2);
        e |= wr(0x5E, &bmi270_config_file[i], 64);
    }
    uint32_t t_load = HAL_GetTick() - t0;
    e |= wr1(0x59, 0x01);                    /* INIT_CTRL: start initialisation */
    HAL_Delay(20);
    uint8_t ist = 0;
    e |= rd(0x21, &ist, 1);
    int init_ok = (ist & 0x0Fu) == 1u;

    /* ACC_CONF/GYR_CONF = filter_perf (b7) | bwp NORMAL (2 << 4) | ODR (bmi2_defs.h); ranges: bmi2_defs.h codes */
    const uint8_t acc[2] = {(uint8_t)(0xA0u | (odr & 0x0Fu)), (uint8_t)(acc_range & 0x03u)};
    const uint8_t gyr[2] = {(uint8_t)(0xA0u | (odr & 0x0Fu)), (uint8_t)(gyr_range & 0x07u)};
    imu_poll_ms = odr >= 0x0Au ? 4u : odr >= 0x09u ? 8u : odr >= 0x08u ? 15u : odr >= 0x07u ? 30u : 60u;
    e |= wr(0x40, acc, 2);
    e |= wr(0x42, gyr, 2);
    e |= wr1(0x53, 0x0A);
    e |= wr1(0x55, 0x00);
    e |= wr1(0x58, 0x04);
    e |= wr1(0x7D, 0x0E);                    /* acc + gyr + temp on */
    HAL_Delay(50);                           /* sensor start-up */
    uint8_t rb[4] = {0}, err = 0, pc = 0, map = 0, io = 0;
    e |= rd(0x40, rb, 4);
    e |= rd(0x02, &err, 1);
    e |= rd(0x7D, &pc, 1);
    e |= rd(0x58, &map, 1);
    e |= rd(0x53, &io, 1);
    int bad = (rb[0] != acc[0]) + ((rb[1] & 0x03) != acc[1]) + (rb[2] != gyr[0]) + ((rb[3] & 0x07) != gyr[1]) + (pc != 0x0E) +
              (map != 0x04) + ((io & 0x0E) != 0x0A);
    imu_idx = 0;
    imu_pending = 0;
    imu_last_service_ms = HAL_GetTick();
    imu_running = 1;
    int1_exti(1);
    log_printf("IMU started rc=%d chip=0x%02X config %u B in %lu ms INTERNAL_STATUS=0x%02X (%s) ERR=0x%02X "
               "readback ACC %02X/%02X GYR %02X/%02X PWR_CTRL %02X MAP %02X IO %02X mismatches=%d | odr_code %u acc_range %u gyr_range %u",
               e, id, (unsigned)sizeof bmi270_config_file, (unsigned long)t_load, ist, init_ok ? "init ok" : "INIT FAIL",
               err, rb[0], rb[1], rb[2], rb[3], pc, map, io, bad, odr, acc_range, gyr_range);
    return (e || !init_ok || bad) ? -1 : 0;
}

void imu_stop(void)
{
    if (g_imu_i2c.Instance == NULL) return;
    imu_running = 0;
    int1_exti(0);
    int e = wr1(0x7E, 0xB6);                 /* soft reset -> sensors off */
    log_printf("IMU stopped rc=%d samples=%lu", e, (unsigned long)imu_idx);
}

void imu_poll(void)
{
    if (!imu_running) return;
    uint32_t now_ms = HAL_GetTick();
    uint8_t flags = 0;
    uint32_t t;
    if (imu_pending) {
        __disable_irq();
        t = imu_pending_t; imu_pending = 0;
        __enable_irq();
    } else if (now_ms - imu_last_service_ms >= imu_poll_ms) {        /* INT edge missed: poll STATUS drdy */
        uint8_t st = 0;
        if (rd(0x03, &st, 1) || !(st & 0xC0u)) { imu_last_service_ms = now_ms; return; }
        t = timebase_us(); flags |= 1u;
    } else {
        return;
    }
    imu_last_service_ms = now_ms;
    uint8_t d[15];
    imu_pkt_t pk;
    int e = HAL_I2C_Mem_Read(&g_imu_i2c, BMI270_I2C_ADDR7 << 1, 0x0C, I2C_MEMADD_SIZE_8BIT, d, 15, 20) != HAL_OK;
    if ((imu_idx % 50u) == 0u) {                                 /* temperature twice per second */
        uint8_t tt[2];
        if (HAL_I2C_Mem_Read(&g_imu_i2c, BMI270_I2C_ADDR7 << 1, 0x22, I2C_MEMADD_SIZE_8BIT, tt, 2, 20) == HAL_OK)
            imu_temp = (int16_t)(tt[0] | (tt[1] << 8));
    }
    if (e) flags |= 2u;
    pk.idx = imu_idx++;
    pk.int_t_us = t;
    pk.sensortime = d[12] | (d[13] << 8) | ((uint32_t)d[14] << 16);
    for (int i = 0; i < 6; i++) pk.data[i] = (int16_t)(d[2 * i] | (d[2 * i + 1] << 8));
    pk.temp = imu_temp;
    pk.flags = flags;
    pk.reserved = 0;
    pk.read_latency_us = timebase_us() - t;
    transport_send(PKT_IMU, t, &pk, sizeof pk);
    if (imu_sink && !e) {
        int16_t v[6];                                            /* aligned copy (pk is packed) */
        for (int i = 0; i < 6; i++) v[i] = pk.data[i];
        imu_sink(t, v);
    }
}
