/**
 * @file    imu.c
 * @brief   BMI270 IMU driver: read-only probe, config-file load and accelerometer/gyroscope streaming (see imu.h).
 *
 * Sources:
 * - Bosch BMI270_SensorAPI (github boschsensortec/BMI270_SensorAPI, BSD-3-Clause, commit 41129fc), bmi2_defs.h
 *   register addresses and codes; bmi270.h BMI270_CHIP_ID 0x24. bmi2.c: in advanced power save (the default after
 *   power-on reset) the API waits 450 us after each access.
 * - Board (FYP_RADAR.pdf, IMU sheet): U9 BMI270, CSB = 3V3 (I2C mode), SDO = GND, VDD = VDDIO = 3V3, R7/R8 4.7k
 *   pull-ups to 3V3 on I2C_SCL_1 / I2C_SDA_1, INT1 -> I2C_INT_1. MCU: I2C1 PB8 SCL / PB9 SDA, INT PB7.
 * - PB8 I2C1_SCL AF4, PB9 I2C1_SDA AF4: Zephyr hal_stm32 dts/st/h7/stm32h743vitx-pinctrl.dtsi.
 * - I2C timing: same RM0433 TIMINGR construction as ppg.c (APP_IMU_I2C_KHZ: 100 or 400 kHz).
 *
 * Start-up sequence (Bosch bmi2_sec_init / bmi2_soft_reset / write_config_file, bmi2.c):
 * CMD = soft reset, wait 2 ms; PWR_CONF bit 0 (advanced power save) = 0, wait >= 450 us; INIT_CTRL = 0; per
 * 64-byte chunk: INIT_ADDR_0/1 = (index / 2) & 0x0F, (index / 2) >> 4, then a burst to INIT_DATA; INIT_CTRL = 1;
 * wait 20 ms; INTERNAL_STATUS & 0x0F == 1 -> initialisation OK.
 *
 * Sensor configuration (bmi2_defs.h; ODR and ranges from app_config.h):
 * - ACC_CONF / GYR_CONF = filter_perf (b7) = 1 | bwp NORMAL (2 << 4) | ODR code; ACC_RANGE / GYR_RANGE = range
 *   codes (written together with the CONF register as a 2-byte burst).
 * - PWR_CTRL = ACC_EN 0x04 | GYR_EN 0x02 | TEMP_EN 0x08.
 * - INT1_IO_CTRL = OUTPUT_EN (b3) | LEVEL active-high (b1), push-pull = 0x0A; INT_LATCH = 0 (non-latched);
 *   INT_MAP_DATA = DRDY_INT (0x04) on INT1.
 * - Data: 0x0C..0x17 acc/gyr XYZ LSB first, 0x18..0x1A SENSORTIME (39.0625 us/LSB), TEMPERATURE 0x22/0x23:
 *   deg C = int16 / 512 + 23.
 */
#include <stdio.h>
#include "stm32h7xx_hal.h"
#include "imu.h"
#include "log.h"
#include "app_config.h"
#include "timebase.h"
#include "transport.h"

#define IMU_SCL_PIN GPIO_PIN_8
#define IMU_SDA_PIN GPIO_PIN_9
#define IMU_INT_PIN GPIO_PIN_7 /* GPIOB */

/* BMI270 registers (bmi2_defs.h) */
#define BMI270_REG_CHIP_ID         0x00u
#define BMI270_REG_ERR             0x02u
#define BMI270_REG_STATUS          0x03u
#define BMI270_REG_ACC_X_LSB       0x0Cu /**< Start of the 12 data bytes (acc XYZ, gyr XYZ) + sensor time. */
#define BMI270_REG_SENSORTIME      0x18u
#define BMI270_REG_INTERNAL_STATUS 0x21u
#define BMI270_REG_TEMPERATURE     0x22u
#define BMI270_REG_ACC_CONF        0x40u /**< Followed by ACC_RANGE 0x41. */
#define BMI270_REG_GYR_CONF        0x42u /**< Followed by GYR_RANGE 0x43. */
#define BMI270_REG_INT1_IO_CTRL    0x53u
#define BMI270_REG_INT_LATCH       0x55u
#define BMI270_REG_INT_MAP_DATA    0x58u
#define BMI270_REG_INIT_CTRL       0x59u
#define BMI270_REG_INIT_ADDR_0     0x5Bu /**< Followed by INIT_ADDR_1 0x5C. */
#define BMI270_REG_INIT_DATA       0x5Eu
#define BMI270_REG_PWR_CONF        0x7Cu
#define BMI270_REG_PWR_CTRL        0x7Du
#define BMI270_REG_CMD             0x7Eu

/* BMI270 register values */
#define BMI270_CHIP_ID          0x24u /**< bmi270.h BMI270_CHIP_ID. */
#define BMI270_CMD_SOFT_RESET   0xB6u
#define BMI270_PWR_CONF_NO_APS  0x02u /**< Advanced power save off, fifo_self_wakeup kept. */
#define BMI270_INIT_CTRL_PREP   0x00u /**< Prepare the config-file load. */
#define BMI270_INIT_CTRL_START  0x01u /**< Start the initialisation. */
#define BMI270_CONF_PERF_NORMAL 0xA0u /**< filter_perf (b7) | bwp NORMAL (2 << 4); OR in the ODR code. */
#define BMI270_INT1_PP_HIGH     0x0Au /**< INT1_IO_CTRL: output enable, active high, push-pull. */
#define BMI270_INT_MAP_DRDY     0x04u /**< INT_MAP_DATA: data-ready on INT1. */
#define BMI270_PWR_CTRL_ON      0x0Eu /**< PWR_CTRL: accelerometer + gyroscope + temperature on. */
#define BMI270_STATUS_DRDY      0xC0u /**< STATUS: drdy_acc (b7) | drdy_gyr (b6). */

I2C_HandleTypeDef g_imu_i2c;

/** @return Level of GPIOB pin @p n (1 = high). */
static int pinb(uint16_t n)
{
    return HAL_GPIO_ReadPin(GPIOB, n) == GPIO_PIN_SET;
}

/** Configure the SCL/SDA pins (input, open-drain output or I2C alternate function). */
static void bus_mode(uint32_t mode, uint32_t af)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = IMU_SCL_PIN | IMU_SDA_PIN;
    g.Mode = mode;
    g.Pull = GPIO_NOPULL; /* R7/R8 4.7k to 3V3 on the board */
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Alternate = af;
    HAL_GPIO_Init(GPIOB, &g);
}

/** Read @p n register bytes, then wait 1 ms (>= 450 us between accesses in advanced power save, bmi2.c). */
static int rd(uint8_t reg, uint8_t *v, uint16_t n)
{
    int rc =
        HAL_I2C_Mem_Read(&g_imu_i2c, BMI270_I2C_ADDR7 << 1, reg, I2C_MEMADD_SIZE_8BIT, v, n, 20) == HAL_OK ? 0 : -1;
    HAL_Delay(1);
    return rc;
}

int imu_probe(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef gi = {0};
    gi.Pin = IMU_INT_PIN;
    gi.Mode = GPIO_MODE_INPUT;
    gi.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &gi);

    /* 1. idle bus levels (both must be high) + INT level */
    bus_mode(GPIO_MODE_INPUT, 0);
    HAL_Delay(1);
    int scl0 = pinb(IMU_SCL_PIN), sda0 = pinb(IMU_SDA_PIN), int0 = pinb(IMU_INT_PIN);
    log_printf("IMU idle SCL=%d SDA=%d INT1=%d (expect 1 1 x)", scl0, sda0, int0);

    /* 2. bus recovery if SDA is held low: 9 SCL clocks (open-drain), standard I2C practice */
    if (scl0 && !sda0) {
        bus_mode(GPIO_MODE_OUTPUT_OD, 0);
        HAL_GPIO_WritePin(GPIOB, IMU_SDA_PIN, GPIO_PIN_SET);
        for (int i = 0; i < 9; i++) {
            HAL_GPIO_WritePin(GPIOB, IMU_SCL_PIN, GPIO_PIN_RESET);
            HAL_Delay(1);
            HAL_GPIO_WritePin(GPIOB, IMU_SCL_PIN, GPIO_PIN_SET);
            HAL_Delay(1);
        }
        bus_mode(GPIO_MODE_INPUT, 0);
        log_printf("IMU bus recovery: SDA now %d", pinb(IMU_SDA_PIN));
    }

    /* 3. I2C1 peripheral */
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
    /* Fast mode, same TIMINGR construction as ppg.c: tPRESC 80 ns, SCL low 20 / high 12 tPRESC (1.6 / 0.96 us >=
       fast-mode minimums 1.3 / 0.6 us), SCLDEL/SDADEL codes 3/2; R7/R8 4.7k pull-ups. Blocking reads at 100 kHz took
       ~350 ms of CPU per second at 200 Hz (PERF), the main limit on the flash write rate. */
    uint32_t presc = (pclk + 12500000u - 1u) / 12500000u;
    uint32_t scll = 19u, sclh = 11u, scldel = 3u, sdadel = 2u;
#else
    /* Standard mode: tPRESC >= 160 ns, SCL low/high 32 tPRESC each (~98 kHz at PCLK1 100 MHz) */
    uint32_t presc = (pclk + 6250000u - 1u) / 6250000u;
    uint32_t scll = 31u, sclh = 31u, scldel = 7u, sdadel = 2u;
#endif
    if (presc < 1) {
        presc = 1;
    }
    if (presc > 16) {
        presc = 16;
    }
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
    if (rc) {
        return -1;
    }

    /* 4. address scan (address + W, no data: harmless) */
    char buf[120];
    int n = snprintf(buf, sizeof buf, "IMU scan ACK:"), nfound = 0, ours = 0;
    for (uint16_t a = 0x08; a <= 0x77; a++) {
        if (HAL_I2C_IsDeviceReady(&g_imu_i2c, a << 1, 1, 2) == HAL_OK) {
            nfound++;
            if (a == BMI270_I2C_ADDR7) {
                ours = 1;
            }
            if (n < (int)sizeof buf - 6) {
                n += snprintf(buf + n, sizeof buf - n, " 0x%02X", a);
            }
        }
    }
    log_printf("%s (%d device(s); expect 0x%02X)", buf, nfound, BMI270_I2C_ADDR7);
    if (!ours) {
        log_printf("IMU RESULT FAIL no ACK at 0x%02X err=0x%lX", BMI270_I2C_ADDR7, (unsigned long)g_imu_i2c.ErrorCode);
        return -2;
    }

    /* 5. identity and power-on state */
    uint8_t id = 0, err = 0, st = 0, ist = 0, pconf = 0, pctrl = 0, acc = 0, gyr = 0;
    int e = rd(BMI270_REG_CHIP_ID, &id, 1) | rd(BMI270_REG_ERR, &err, 1) | rd(BMI270_REG_STATUS, &st, 1) |
            rd(BMI270_REG_INTERNAL_STATUS, &ist, 1) | rd(BMI270_REG_PWR_CONF, &pconf, 1) |
            rd(BMI270_REG_PWR_CTRL, &pctrl, 1) | rd(BMI270_REG_ACC_CONF, &acc, 1) | rd(BMI270_REG_GYR_CONF, &gyr, 1);
    log_printf("IMU CHIP_ID=0x%02X (expect 0x24) ERR=0x%02X STATUS=0x%02X INTERNAL_STATUS=0x%02X PWR_CONF=0x%02X "
               "PWR_CTRL=0x%02X ACC_CONF=0x%02X GYR_CONF=0x%02X rc=%d",
               id, err, st, ist, pconf, pctrl, acc, gyr, e);

    /* 6. sensor time, twice 20 ms apart */
    uint8_t t1[3] = {0}, t2[3] = {0};
    uint32_t m1 = HAL_GetTick();
    int et = rd(BMI270_REG_SENSORTIME, t1, 3);
    HAL_Delay(20);
    uint32_t m2 = HAL_GetTick();
    et |= rd(BMI270_REG_SENSORTIME, t2, 3);
    uint32_t s1 = t1[0] | (t1[1] << 8) | ((uint32_t)t1[2] << 16), s2 = t2[0] | (t2[1] << 8) | ((uint32_t)t2[2] << 16);
    uint32_t ds = (s2 - s1) & 0xFFFFFFu;
    log_printf("IMU SENSORTIME %lu -> %lu (+%lu ticks in ~%lu ms MCU) rc=%d", (unsigned long)s1, (unsigned long)s2,
               (unsigned long)ds, (unsigned long)(m2 - m1), et);

    (void)ds; /* informational: SENSORTIME did not advance before the config load (observed), not a pass criterion */
    int pass = (e == 0) && (et == 0) && id == BMI270_CHIP_ID;
    log_printf("IMU RESULT %s", pass ? "PASS" : "FAIL");
    return pass ? 0 : -3;
}

/* ---------------------------------------------------------------------------------------------------------------
 * Streaming: config-file load, accelerometer + gyroscope, data-ready on INT1
 * --------------------------------------------------------------------------------------------------------------- */

extern const uint8_t bmi270_config_file[8192]; /**< bmi270_config.c */
static volatile int imu_running, imu_pending;
static volatile uint32_t imu_pending_t; /**< data-ready edge time from imu_exti() */
static uint32_t imu_idx, imu_last_service_ms;
static int16_t imu_temp;
static uint32_t imu_poll_ms = 15u; /**< STATUS-poll fallback period: ~1.5 sample periods */
static imu_sink_t imu_sink;

void imu_set_sink(imu_sink_t sink)
{
    imu_sink = sink;
}

int imu_running_now(void)
{
    return imu_running;
}

/** Write @p n register bytes. @return 0 on success, -1 on an I2C error. */
static int wr(uint8_t reg, const uint8_t *v, uint16_t n)
{
    return HAL_I2C_Mem_Write(&g_imu_i2c, BMI270_I2C_ADDR7 << 1, reg, I2C_MEMADD_SIZE_8BIT, (uint8_t *)v, n, 50) ==
                   HAL_OK
               ? 0
               : -1;
}

/** Write one register byte. */
static int wr1(uint8_t reg, uint8_t v)
{
    return wr(reg, &v, 1);
}

void imu_exti(void)
{
    if (!imu_running) {
        return;
    }
    imu_pending_t = timebase_us();
    imu_pending = 1;
}

/** Enable (rising edge, priority 4) or disable the INT1 interrupt on PB7. */
static void int1_exti(int enable)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = IMU_INT_PIN;
    g.Mode = enable ? GPIO_MODE_IT_RISING : GPIO_MODE_INPUT; /* INT1 push-pull, active high */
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

    /* Soft reset and config-file load */
    int e = wr1(BMI270_REG_CMD, BMI270_CMD_SOFT_RESET);
    HAL_Delay(3);
    uint8_t id = 0;
    e |= rd(BMI270_REG_CHIP_ID, &id, 1);
    e |= wr1(BMI270_REG_PWR_CONF, BMI270_PWR_CONF_NO_APS);
    HAL_Delay(1);
    e |= wr1(BMI270_REG_INIT_CTRL, BMI270_INIT_CTRL_PREP);
    uint32_t t0 = HAL_GetTick();
    for (uint32_t i = 0; i < sizeof bmi270_config_file && !e; i += 64u) {
        uint8_t a[2] = {(uint8_t)((i / 2u) & 0x0Fu), (uint8_t)((i / 2u) >> 4)};
        e |= wr(BMI270_REG_INIT_ADDR_0, a, 2);
        e |= wr(BMI270_REG_INIT_DATA, &bmi270_config_file[i], 64);
    }
    uint32_t t_load = HAL_GetTick() - t0;
    e |= wr1(BMI270_REG_INIT_CTRL, BMI270_INIT_CTRL_START);
    HAL_Delay(20);
    uint8_t ist = 0;
    e |= rd(BMI270_REG_INTERNAL_STATUS, &ist, 1);
    int init_ok = (ist & 0x0Fu) == 1u;

    /* Sensor configuration: CONF = filter_perf | bwp NORMAL | ODR, then the range code (2-byte bursts) */
    const uint8_t acc[2] = {(uint8_t)(BMI270_CONF_PERF_NORMAL | (odr & 0x0Fu)), (uint8_t)(acc_range & 0x03u)};
    const uint8_t gyr[2] = {(uint8_t)(BMI270_CONF_PERF_NORMAL | (odr & 0x0Fu)), (uint8_t)(gyr_range & 0x07u)};
    /* STATUS-poll fallback period ~1.5 sample periods: 400 Hz 4 ms, 200 Hz 8 ms, 100 Hz 15 ms, 50 Hz 30 ms */
    imu_poll_ms = odr >= 0x0Au ? 4u : odr >= 0x09u ? 8u : odr >= 0x08u ? 15u : odr >= 0x07u ? 30u : 60u;
    e |= wr(BMI270_REG_ACC_CONF, acc, 2);
    e |= wr(BMI270_REG_GYR_CONF, gyr, 2);
    e |= wr1(BMI270_REG_INT1_IO_CTRL, BMI270_INT1_PP_HIGH);
    e |= wr1(BMI270_REG_INT_LATCH, 0x00);
    e |= wr1(BMI270_REG_INT_MAP_DATA, BMI270_INT_MAP_DRDY);
    e |= wr1(BMI270_REG_PWR_CTRL, BMI270_PWR_CTRL_ON);
    HAL_Delay(50); /* sensor start-up */

    /* Read back */
    uint8_t rb[4] = {0}, err = 0, pc = 0, map = 0, io = 0;
    e |= rd(BMI270_REG_ACC_CONF, rb, 4);
    e |= rd(BMI270_REG_ERR, &err, 1);
    e |= rd(BMI270_REG_PWR_CTRL, &pc, 1);
    e |= rd(BMI270_REG_INT_MAP_DATA, &map, 1);
    e |= rd(BMI270_REG_INT1_IO_CTRL, &io, 1);
    int bad = (rb[0] != acc[0]) + ((rb[1] & 0x03) != acc[1]) + (rb[2] != gyr[0]) + ((rb[3] & 0x07) != gyr[1]) +
              (pc != BMI270_PWR_CTRL_ON) + (map != BMI270_INT_MAP_DRDY) + ((io & 0x0E) != BMI270_INT1_PP_HIGH);

    imu_idx = 0;
    imu_pending = 0;
    imu_last_service_ms = HAL_GetTick();
    imu_running = 1;
    int1_exti(1);
    log_printf("IMU started rc=%d chip=0x%02X config %u B in %lu ms INTERNAL_STATUS=0x%02X (%s) ERR=0x%02X "
               "readback ACC %02X/%02X GYR %02X/%02X PWR_CTRL %02X MAP %02X IO %02X mismatches=%d | odr_code %u "
               "acc_range %u gyr_range %u",
               e, id, (unsigned)sizeof bmi270_config_file, (unsigned long)t_load, ist,
               init_ok ? "init ok" : "INIT FAIL", err, rb[0], rb[1], rb[2], rb[3], pc, map, io, bad, odr, acc_range,
               gyr_range);
    return (e || !init_ok || bad) ? -1 : 0;
}

void imu_stop(void)
{
    if (g_imu_i2c.Instance == NULL) {
        return;
    }
    imu_running = 0;
    int1_exti(0);
    int e = wr1(BMI270_REG_CMD, BMI270_CMD_SOFT_RESET); /* soft reset -> sensors off */
    log_printf("IMU stopped rc=%d samples=%lu", e, (unsigned long)imu_idx);
}

void imu_poll(void)
{
    if (!imu_running) {
        return;
    }
    uint32_t now_ms = HAL_GetTick();
    uint8_t flags = 0;
    uint32_t t;
    if (imu_pending) {
        __disable_irq();
        t = imu_pending_t;
        imu_pending = 0;
        __enable_irq();
    } else if (now_ms - imu_last_service_ms >= imu_poll_ms) {
        /* INT edge missed: poll the STATUS data-ready bits */
        uint8_t st = 0;
        if (rd(BMI270_REG_STATUS, &st, 1) || !(st & BMI270_STATUS_DRDY)) {
            imu_last_service_ms = now_ms;
            return;
        }
        t = timebase_us();
        flags |= 1u;
    } else {
        return;
    }
    imu_last_service_ms = now_ms;
    uint8_t d[15];
    imu_pkt_t pk;
    int e = HAL_I2C_Mem_Read(&g_imu_i2c, BMI270_I2C_ADDR7 << 1, BMI270_REG_ACC_X_LSB, I2C_MEMADD_SIZE_8BIT, d, 15,
                             20) != HAL_OK;
    if ((imu_idx % 50u) == 0u) {
        /* temperature every 50 samples */
        uint8_t tt[2];
        if (HAL_I2C_Mem_Read(&g_imu_i2c, BMI270_I2C_ADDR7 << 1, BMI270_REG_TEMPERATURE, I2C_MEMADD_SIZE_8BIT, tt, 2,
                             20) == HAL_OK) {
            imu_temp = (int16_t)(tt[0] | (tt[1] << 8));
        }
    }
    if (e) {
        flags |= 2u;
    }
    pk.idx = imu_idx++;
    pk.int_t_us = t;
    pk.sensortime = d[12] | (d[13] << 8) | ((uint32_t)d[14] << 16);
    for (int i = 0; i < 6; i++) {
        pk.data[i] = (int16_t)(d[2 * i] | (d[2 * i + 1] << 8));
    }
    pk.temp = imu_temp;
    pk.flags = flags;
    pk.reserved = 0;
    pk.read_latency_us = timebase_us() - t;
    transport_send(PKT_IMU, t, &pk, sizeof pk);
    if (imu_sink && !e) {
        int16_t v[6]; /* aligned copy (pk is packed) */
        for (int i = 0; i < 6; i++) {
            v[i] = pk.data[i];
        }
        imu_sink(t, v);
    }
}
