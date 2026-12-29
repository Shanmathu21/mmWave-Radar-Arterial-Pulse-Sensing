/**
 * @file    ppg.c
 * @brief   MAX86174A PPG AFE: read-only probe, configuration through the max86174-stm32 library, FIFO streaming,
 *          status light (see ppg.h).
 *
 * Sources:
 * - MAX86174A/B datasheet 19-100999 Rev 1 (2/22): I2C address Table 7 (p.33); I2C read format Fig. 22/23 (register
 *   pointer write + REPEATED START + read, auto-increment); max 400 kHz (p.11); register map and reset values
 *   (p.43-84); PART_ID 0x40 = MAX86174A (p.84); Status 1 PWR_RDY reset 1, non-maskable on INTB, cleared by reading
 *   Status 1 (p.46/48); INTB default INTB_FCFG = 0x1, INTB_OCFG = 0x0 open-drain active-low (p.57/58).
 * - Board (FYP_RADAR.pdf): U8 MAX86174, CSB/I2C_SEL = 1V8 (I2C mode), ADDR = GND; I2C_SCL_2 = PB10 (pin 46),
 *   I2C_SDA_2 = PB11 (pin 47), I2C_INT_2 = PE15 (pin 45), through U7 TXS0104E (VCCA 1V8 / VCCB 3V3).
 * - PB10 I2C2_SCL AF4, PB11 I2C2_SDA AF4: Zephyr hal_stm32 dts/st/h7/stm32h743vitx-pinctrl.dtsi.
 * - I2C kernel clock = rcc_pclk1 (RCC_I2C123CLKSOURCE_D2PCLK1); TIMINGR fields per RM0433 I2C timing:
 *   tPRESC = (PRESC+1)/f, tSCLL = (SCLL+1) tPRESC, tSCLH = (SCLH+1) tPRESC, tSCLDEL = (SCLDEL+1) tPRESC,
 *   tSDADEL = SDADEL tPRESC.
 *
 * Continuous PPG (MEAS1 green LED1, PD1 -> PPG1, PD2 -> PPG2; optional MEAS2 ambient): the registers are written
 * through the 19-FYP-2023 max86174-stm32 library (lib/max86174-stm32) on our I2C transport (max86174_port.c), and
 * every field can be changed at run time (CMD_PPG_CFG). With the app_config.h defaults the register image equals
 * the one the bring-up driver wrote: 0x13=00 0x14=00 0x15=05 0x16=02 0x17=01, MEAS1 0x20=00 0x21=80|TINT<<3
 * 0x22=ADC2<<2|ADC1 0x23=28 0x24=00 0x25=LED 0x26=00, 0x12=01, 0x58=40 0x59=00.
 */
#include <stdio.h>
#include "stm32h7xx_hal.h"
#include "ppg.h"
#include "app_config.h"
#include "clock.h"
#include "log.h"
#include "timebase.h"
#include "transport.h"
#include "max86174.h"
#include "max86174_port.h"

#define PPG_SCL_PORT GPIOB
#define PPG_SCL_PIN  GPIO_PIN_10
#define PPG_SDA_PORT GPIOB
#define PPG_SDA_PIN  GPIO_PIN_11
#define PPG_INT_PORT GPIOE
#define PPG_INT_PIN  GPIO_PIN_15

/* MAX86174 registers accessed directly (datasheet register map) */
#define MAX86174_REG_STATUS1       0x00u /**< Followed by STATUS2 0x01. */
#define MAX86174_REG_STATUS2       0x01u
#define MAX86174_REG_FIFO_COUNTER1 0x05u /**< count[8] (bit 7), OVF_COUNTER[6:0]; followed by COUNTER2 0x06. */
#define MAX86174_REG_FIFO_DATA     0x07u /**< FIFO data (burst reads do not advance the register pointer). */
#define MAX86174_REG_FIFO_CONFIG2  0x09u
#define MAX86174_REG_SYS_CONFIG1   0x11u /**< Bit 0 RESET (self-clearing), bit 1 SHDN. */
#define MAX86174_REG_PPG_FILTER    0x14u /**< PPG filter setup. */
#define MAX86174_REG_FR_CLK_DIV_H  0x1Bu
#define MAX86174_REG_FR_CLK_DIV_L  0x1Cu
#define MAX86174_REG_INT_EN1       0x58u
#define MAX86174_REG_INT_EN2       0x59u
#define MAX86174_REG_REV_ID        0xFEu
#define MAX86174_REG_PART_ID       0xFFu

/* Register values */
#define MAX86174_RESET          0x01u /**< SYS_CONFIG1: soft reset (power-on register values, LED currents 0). */
#define MAX86174_SHDN           0x02u /**< SYS_CONFIG1: shutdown, registers kept. */
#define MAX86174_RUN            0x00u /**< SYS_CONFIG1: running. */
#define MAX86174_FIFO_FLUSH     0x18u /**< FIFO_CONFIG2: FIFO_STAT_CLR = 1, FLUSH_FIFO (self-clearing), stop on full. */
#define MAX86174_INT1_FRAME_RDY 0x40u /**< INT_EN1: FRAME_RDY_EN -> INTB. */
#define MAX86174_PART_ID_A      0x40u /**< PART_ID of the MAX86174A. */
#define MAX86174_PART_ID_B      0x41u /**< PART_ID of the MAX86174B. */

I2C_HandleTypeDef g_ppg_i2c;

/** @return Level of a GPIO pin (1 = high). */
static int pin(GPIO_TypeDef *p, uint16_t n)
{
    return HAL_GPIO_ReadPin(p, n) == GPIO_PIN_SET;
}

/** Configure the SCL/SDA pins (input, open-drain output or I2C alternate function). */
static void gpio_mode(uint32_t mode, uint32_t af)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = PPG_SCL_PIN | PPG_SDA_PIN;
    g.Mode = mode;
    g.Pull = GPIO_NOPULL; /* the TXS0104E has its own pull-ups, plus R4/R5 4.7k on the 1V8 side */
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Alternate = af;
    HAL_GPIO_Init(GPIOB, &g);
}

/**
 * @brief I2C2 TIMINGR value from the actual PCLK1.
 *
 * Standard mode: tPRESC >= 160 ns, SCL low/high 32 tPRESC each (~95 kHz).
 * APP_PPG_I2C_KHZ 400 (fast mode, DS p.11 max 400 kHz): tPRESC >= 80 ns, SCL low 20 / high 12 tPRESC (1.6 us /
 * 0.96 us at 12.5 MHz; fast-mode minimums tLOW >= 1.3 us, tHIGH >= 0.6 us), ~390 kHz before rise time.
 *
 * @param pclk        PCLK1 in Hz.
 * @param[out] scl_hz Resulting SCL frequency (ignoring rise time).
 * @return TIMINGR register value.
 */
static uint32_t timingr(uint32_t pclk, uint32_t *scl_hz)
{
#if APP_PPG_I2C_KHZ == 400
    uint32_t presc = (pclk + 12500000u - 1u) / 12500000u;  /* PRESC+1 */
    uint32_t scll = 19, sclh = 11, scldel = 3, sdadel = 2; /* 1.6 us / 0.96 us / 0.32 us / 0.16 us at 100 MHz */
#else
    uint32_t presc = (pclk + 6250000u - 1u) / 6250000u;    /* PRESC+1 */
    uint32_t scll = 31, sclh = 31, scldel = 7, sdadel = 2; /* 5.1 us / 5.1 us / 1.28 us / 0.32 us at 100 MHz */
#endif
    if (presc < 1) {
        presc = 1;
    }
    if (presc > 16) {
        presc = 16;
    }
    double tp = (double)presc / pclk;
    *scl_hz = (uint32_t)(1.0 / ((scll + 1 + sclh + 1) * tp));
    return ((presc - 1u) << 28) | (scldel << 20) | (sdadel << 16) | (sclh << 8) | scll;
}

/**
 * @brief Read @p n register bytes.
 *
 * The timeout grows with the burst: a full FIFO read (255 x 3 B) takes ~69 ms at 100 kHz (~90 us/byte).
 *
 * @return 0 on success, -1 on an I2C error.
 */
static int rd(uint8_t reg, uint8_t *v, uint16_t n)
{
    return HAL_I2C_Mem_Read(&g_ppg_i2c, MAX86174_I2C_ADDR7 << 1, reg, I2C_MEMADD_SIZE_8BIT, v, n, 20u + n / 8u) ==
                   HAL_OK
               ? 0
               : -1;
}

int ppg_probe(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    /* 1. idle bus levels (both must be high through the shifter) + INT level */
    GPIO_InitTypeDef gi = {0};
    gi.Pin = PPG_INT_PIN;
    gi.Mode = GPIO_MODE_INPUT;
    gi.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(PPG_INT_PORT, &gi);
    gpio_mode(GPIO_MODE_INPUT, 0);
    HAL_Delay(1);
    int scl0 = pin(PPG_SCL_PORT, PPG_SCL_PIN), sda0 = pin(PPG_SDA_PORT, PPG_SDA_PIN),
        int0 = pin(PPG_INT_PORT, PPG_INT_PIN);
    log_printf("PPG idle SCL=%d SDA=%d INT=%d (expect 1 1 x)", scl0, sda0, int0);

    /* 2. bus recovery if SDA is held low: 9 SCL clocks (open-drain), standard I2C practice */
    if (scl0 && !sda0) {
        gpio_mode(GPIO_MODE_OUTPUT_OD, 0);
        HAL_GPIO_WritePin(PPG_SDA_PORT, PPG_SDA_PIN, GPIO_PIN_SET);
        for (int i = 0; i < 9; i++) {
            HAL_GPIO_WritePin(PPG_SCL_PORT, PPG_SCL_PIN, GPIO_PIN_RESET);
            HAL_Delay(1);
            HAL_GPIO_WritePin(PPG_SCL_PORT, PPG_SCL_PIN, GPIO_PIN_SET);
            HAL_Delay(1);
        }
        gpio_mode(GPIO_MODE_INPUT, 0);
        log_printf("PPG bus recovery: SDA now %d", pin(PPG_SDA_PORT, PPG_SDA_PIN));
    }

    /* 3. I2C2 peripheral */
    RCC_PeriphCLKInitTypeDef pc = {0};
    pc.PeriphClockSelection = RCC_PERIPHCLK_I2C123;
    pc.I2c123ClockSelection = RCC_I2C123CLKSOURCE_D2PCLK1;
    HAL_RCCEx_PeriphCLKConfig(&pc);
    __HAL_RCC_I2C2_CLK_ENABLE();
    __HAL_RCC_I2C2_FORCE_RESET();
    __HAL_RCC_I2C2_RELEASE_RESET();
    gpio_mode(GPIO_MODE_AF_OD, GPIO_AF4_I2C2);
    uint32_t pclk = HAL_RCC_GetPCLK1Freq(), scl_hz;
    g_ppg_i2c.Instance = I2C2;
    g_ppg_i2c.Init.Timing = timingr(pclk, &scl_hz);
    g_ppg_i2c.Init.OwnAddress1 = 0;
    g_ppg_i2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    g_ppg_i2c.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    g_ppg_i2c.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    g_ppg_i2c.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    int rc = HAL_I2C_Init(&g_ppg_i2c);
    log_printf("PPG i2c2 init rc=%d pclk1=%lu TIMINGR=0x%08lX scl~%lu Hz", rc, (unsigned long)pclk,
               (unsigned long)g_ppg_i2c.Init.Timing, (unsigned long)scl_hz);
    if (rc) {
        return -1;
    }

    /* 4. address scan (address + W, no data: harmless) */
    char buf[120];
    int n = 0, found_ours = 0, nfound = 0;
    n += snprintf(buf + n, sizeof buf - n, "PPG scan ACK:");
    for (uint16_t a = 0x08; a <= 0x77; a++) {
        if (HAL_I2C_IsDeviceReady(&g_ppg_i2c, a << 1, 1, 2) == HAL_OK) {
            nfound++;
            if (a == MAX86174_I2C_ADDR7) {
                found_ours = 1;
            }
            if (n < (int)sizeof buf - 6) {
                n += snprintf(buf + n, sizeof buf - n, " 0x%02X", a);
            }
        }
    }
    log_printf("%s (%d device(s); expect 0x%02X)", buf, nfound, MAX86174_I2C_ADDR7);
    if (!found_ours) {
        log_printf("PPG RESULT FAIL no ACK at 0x%02X err=0x%lX", MAX86174_I2C_ADDR7,
                   (unsigned long)g_ppg_i2c.ErrorCode);
        return -2;
    }

    /* 5. identity */
    uint8_t id = 0, rev = 0;
    int e = rd(MAX86174_REG_PART_ID, &id, 1) | rd(MAX86174_REG_REV_ID, &rev, 1);
    log_printf("PPG PART_ID=0x%02X (0x40=MAX86174A, 0x41=B) REV=0x%02X rc=%d", id, rev, e);
    if (e || (id != MAX86174_PART_ID_A && id != MAX86174_PART_ID_B)) {
        log_printf("PPG RESULT FAIL identity");
        return -3;
    }

    /* 5b. soft RESET (0x11 bit 0, self-clearing, DS p.53): an MCU reset does not reset the AFE (own supply), so a
       previous session may have left it running with the LED on. RESET restores the power-on register values. */
    uint8_t one = MAX86174_RESET, v11 = 1;
    HAL_I2C_Mem_Write(&g_ppg_i2c, MAX86174_I2C_ADDR7 << 1, MAX86174_REG_SYS_CONFIG1, I2C_MEMADD_SIZE_8BIT, &one, 1, 20);
    for (int i = 0; i < 10 && (v11 & 1u); i++) {
        HAL_Delay(1);
        rd(MAX86174_REG_SYS_CONFIG1, &v11, 1);
    }

    /* 6. power-on reset values of the configuration registers (datasheet register details), single-byte reads */
    static const uint8_t addr[] = {0x08, 0x09, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x1B, 0x1C,
                                   0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x52, 0x53, 0x58, 0x59};
    static const uint8_t rst[] = {0x7F, 0x08, 0x00, 0x00, 0x00, 0x00, 0x05, 0x02, 0x00, 0x01, 0x00,
                                  0x18, 0x3A, 0x28, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00};
    /* Defined bits only: bits shown as "-" in the register details have no defined reset value
       (e.g. 0x15 bits [7:4] read 0x5 on our part, observed 2026-11-22) */
    static const uint8_t msk[] = {0xFF, 0x3E, 0xBF, 0x3F, 0x1F, 0xBF, 0x0F, 0x07, 0x07, 0x7F, 0xFF,
                                  0xDF, 0xFF, 0xF8, 0x77, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x8F};
    int ok = 0, nreg = (int)sizeof addr;
    n = snprintf(buf, sizeof buf, "PPG reset-value mismatches:");
    for (int i = 0; i < nreg; i++) {
        uint8_t v = 0;
        if (rd(addr[i], &v, 1) == 0 && (v & msk[i]) == (rst[i] & msk[i])) {
            ok++;
        } else if (n < (int)sizeof buf - 14) {
            n += snprintf(buf + n, sizeof buf - n, " %02X=%02X(%02X)", addr[i], v, rst[i]);
        }
    }
    log_printf("PPG reset values match %d/%d", ok, nreg);
    if (ok != nreg) {
        log_printf("%s", buf);
    }

    /* 7. burst read with auto-increment (Fig. 23): registers 0x1A..0x1C must read 0x00 0x01 0x00 */
    uint8_t b3[3] = {0xEE, 0xEE, 0xEE};
    int eb = rd(0x1A, b3, 3);
    int burst_ok = (eb == 0 && b3[0] == 0x00 && b3[1] == 0x01 && b3[2] == 0x00);
    log_printf("PPG burst 0x1A..0x1C = %02X %02X %02X (expect 00 01 00) %s", b3[0], b3[1], b3[2],
               burst_ok ? "ok" : "BAD");

    /* 8. INT path: PWR_RDY (non-maskable) holds INTB low until Status 1 is read */
    int int_before = pin(PPG_INT_PORT, PPG_INT_PIN);
    uint8_t s1 = 0, s2 = 0;
    rd(MAX86174_REG_STATUS1, &s1, 1);
    rd(MAX86174_REG_STATUS2, &s2, 1);
    HAL_Delay(1);
    int int_after = pin(PPG_INT_PORT, PPG_INT_PIN);
    log_printf("PPG STATUS1=0x%02X STATUS2=0x%02X INT before=%d after=%d (open-drain active-low)", s1, s2, int_before,
               int_after);

    int pass =
        (e == 0) && (id == MAX86174_PART_ID_A || id == MAX86174_PART_ID_B) && ok == nreg && burst_ok && int_after == 1;
    log_printf("PPG RESULT %s", pass ? "PASS" : "FAIL");
    return pass ? 0 : -3;
}

/* ---------------------------------------------------------------------------------------------------------------
 * Continuous PPG: configuration through the max86174-stm32 library, FIFO streaming
 * --------------------------------------------------------------------------------------------------------------- */

/** ppg_cfg_t initialiser with the app_config.h defaults. */
#define PPG_CFG_APP_INIT                                                                                         \
    {APP_PPG_FR_CLK_DIV, APP_PPG_LED_PA, APP_PPG_LED_RGE, APP_PPG_ADC_RGE, APP_PPG_ADC_RGE2, APP_PPG_TINT,       \
     APP_PPG_NEXP,       APP_PPG_DAC1,   APP_PPG_DAC2,    APP_PPG_ALC_DIS, APP_PPG_FDM,      APP_PPG_LED_SETTLE, \
     APP_PPG_PD_SETTLE,  APP_PPG_FILT,   APP_PPG_SINC3,   APP_PPG_AMB}
ppg_cfg_t g_ppg_cfg = PPG_CFG_APP_INIT; /**< active configuration; changed by CMD_PPG_CFG */

#define NOUART NULL, 0    /**< Library arguments for "no UART feedback" (max86174_port.c discards it anyway). */
static Max86174 dev;      /**< library handle; its SPI fields are unused with our transport */
static ppg_cfg_t run_cfg; /**< configuration loaded into the chip */
static int cfg_rc = -2, cfg_bad, ppg_spf = 2; /**< cfg_rc -2: nothing configured or configuration refused */

static volatile int ppg_running;
static int ppg_quiet; /**< status-light use: no log lines */
static volatile int ppg_pending;
static volatile uint32_t ppg_pending_t; /**< INTB edge time from ppg_exti() */
static uint32_t ppg_frame_idx;

static struct {
    ppg_pkt_hdr_t h;
    uint8_t raw[255 * 3];
} __attribute__((packed)) ppg_pkt;

/** Write one register byte. @return 0 on success, -1 on an I2C error. */
static int wr(uint8_t reg, uint8_t v)
{
    return HAL_I2C_Mem_Write(&g_ppg_i2c, MAX86174_I2C_ADDR7 << 1, reg, I2C_MEMADD_SIZE_8BIT, &v, 1, 20) == HAL_OK ? 0
                                                                                                                  : -1;
}

void ppg_cfg_defaults(ppg_cfg_t *c)
{
    static const ppg_cfg_t d = PPG_CFG_APP_INIT;
    *c = d;
}

int ppg_samples_per_frame(const ppg_cfg_t *c)
{
    return c->amb ? 4 : 2;
}

int ppg_cfg_check(const ppg_cfg_t *c)
{
    /* field ranges = register field widths (DS p.60-66); led_pa (field 2) uses the whole byte */
    if (c->fr_clk_div < 16u || c->fr_clk_div > 32766u) {
        return 1;
    }
    if (c->led_rge > 3u) {
        return 3;
    }
    if (c->adc_rge1 > 3u) {
        return 4;
    }
    if (c->adc_rge2 > 3u) {
        return 5;
    }
    if (c->tint > 3u) {
        return 6;
    }
    if (c->n_exp > 7u) {
        return 7;
    }
    if (c->dac1 > 7u) {
        return 8;
    }
    if (c->dac2 > 7u) {
        return 9;
    }
    if (c->alc_dis > 1u) {
        return 10;
    }
    if (c->fdm > 1u) {
        return 11;
    }
    if (c->led_settle > 3u) {
        return 12;
    }
    if (c->pd_settle > 7u) {
        return 13;
    }
    if (c->filt & 0x40u) {
        return 14;
    }
    if (c->sinc3 > 1u) {
        return 15;
    }
    if (c->amb > 1u) {
        return 16;
    }
    return 0;
}

int ppg_cfg_decode(const uint8_t *p, uint32_t len, ppg_cfg_t *o)
{
    ppg_cfg_defaults(o);
    if (len == 0) {
        return 0; /* back to the app_config.h defaults */
    }
    if (len == 5) {
        /* bring-up format "<HBBB" */
        o->fr_clk_div = (uint16_t)(p[0] | (p[1] << 8));
        o->led_pa = p[2];
        o->adc_rge1 = o->adc_rge2 = p[3];
        o->tint = p[4];
        return 0;
    }
    if (len == PPG_CFG_V2_LEN && p[0] == 2u) {
        /* "<BH15B": version 2, fr_clk_div, then the byte fields of ppg_cfg_t */
        const uint8_t *b = p + 3;
        o->fr_clk_div = (uint16_t)(p[1] | (p[2] << 8));
        o->led_pa = b[0];
        o->led_rge = b[1];
        o->adc_rge1 = b[2];
        o->adc_rge2 = b[3];
        o->tint = b[4];
        o->n_exp = b[5];
        o->dac1 = b[6];
        o->dac2 = b[7];
        o->alc_dis = b[8];
        o->fdm = b[9];
        o->led_settle = b[10];
        o->pd_settle = b[11];
        o->filt = b[12];
        o->sinc3 = b[13];
        o->amb = b[14];
        return 0;
    }
    return -1;
}

int ppg_cfg_format(char *buf, int n, const ppg_cfg_t *c)
{
    return snprintf(buf, (size_t)n,
                    "fr_div=%u led_pa=%u led_rge=%u adc_rge1=%u adc_rge2=%u tint=%u nexp=%u dac1=%u "
                    "dac2=%u alc_dis=%u fdm=%u led_settle=%u pd_settle=%u filt=%u sinc3=%u amb=%u",
                    c->fr_clk_div, c->led_pa, c->led_rge, c->adc_rge1, c->adc_rge2, c->tint, c->n_exp, c->dac1, c->dac2,
                    c->alc_dis, c->fdm, c->led_settle, c->pd_settle, c->filt, c->sinc3, c->amb);
}

void ppg_exti(void)
{
    if (!ppg_running) {
        return;
    }
    ppg_pending_t = timebase_us();
    ppg_pending = 1;
}

/** Enable (falling edge, priority 4) or disable the INTB interrupt on PE15. */
static void int_exti(int enable)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = PPG_INT_PIN;
    g.Mode = enable ? GPIO_MODE_IT_FALLING : GPIO_MODE_INPUT; /* INTB open-drain active-low (0x17 INTB_OCFG = 0) */
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(PPG_INT_PORT, &g);
    if (enable) {
        __HAL_GPIO_EXTI_CLEAR_IT(PPG_INT_PIN);
        HAL_NVIC_SetPriority(EXTI15_10_IRQn, 4, 0);
        HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
    } else {
        HAL_NVIC_DisableIRQ(EXTI15_10_IRQn);
    }
}

static int light_ready; /**< status light configured by ppg_light_init() */

/**
 * @brief Configure one measurement slot (library field setters; each is read-modify-write + read-back check).
 * @param m       Measurement slot 1..6.
 * @param c       Settings.
 * @param ambient 1 = direct ambient (LED off), 0 = LED measurement.
 */
static void meas_setup(uint8_t m, const ppg_cfg_t *c, int ambient)
{
    const uint8_t cfg2 = (uint8_t)(0x20u + 8u * (m - 1u) + 2u); /* MEASx Configuration 2 */
    /* DRVA = LED1_DRV: the GREEN emitter on our board (the library names LED1_DRV "ir" after its own board); DRVB
       current is set to 0 below */
    max86174_meas_set_led_driver_a_to_ir(&dev, m, NOUART);
    max86174_meas_set_led_driver_b_to_ir(&dev, m, NOUART);
    if (ambient) {
        max86174_meas_enable_direct_ambient_measurement(&dev, m, NOUART); /* AMB = 1: LED off, ambient only */
    } else {
        max86174_meas_disable_direct_ambient_measurement(&dev, m, NOUART);
    }
    max86174_meas_set_photodiodes_config(&dev, m, 2, NOUART); /* PDSEL = 2: PD1 -> PPG1, PD2 -> PPG2 */
    max86174_meas_set_adc_integration_time(&dev, m, c->tint, NOUART);
    max86174_meas_set_num_exposures_per_measurement(&dev, m, c->n_exp, NOUART);
    max86174_meas_set_ppg_1_positive_full_scale_range(&dev, m, c->adc_rge1, NOUART);
    max86174_meas_set_ppg_2_positive_full_scale_range(&dev, m, c->adc_rge2, NOUART);
    max86174_meas_set_max_led_current(&dev, m, c->led_rge, NOUART); /* LED_RGE */
    max86174_meas_set_alc_method(&dev, m, c->fdm, NOUART);          /* 0 CDM, 1 FDM */
    if (c->sinc3) {
        max86174_spi_update_ones_of_byte_with_feedback(&dev, cfg2, 0x80, NULL, "SINC3", 0);
    } else {
        max86174_spi_update_zeros_of_byte_with_feedback(&dev, cfg2, 0x7F, NULL, "SINC3", 0);
    }
    max86174_meas_set_pd_settling_time(&dev, m, c->pd_settle, NOUART);
    max86174_meas_set_led_settling_time(&dev, m, c->led_settle, NOUART);
    max86174_meas_set_offset_current_for_adc_conversion_on_ppg_1(&dev, m, c->dac1, NOUART);
    max86174_meas_set_offset_current_for_adc_conversion_on_ppg_2(&dev, m, c->dac2, NOUART);
    max86174_meas_set_led_driver_a_current(&dev, m, ambient ? 0u : c->led_pa, NOUART);
    max86174_meas_set_led_driver_b_current(&dev, m, 0u, NOUART);
}

int ppg_configure(const ppg_cfg_t *c)
{
    light_ready = 0; /* a measurement (or reset) replaces the status light */
    ppg_running = 0;
    int_exti(0);
    int bad_field = ppg_cfg_check(c);
    if (bad_field) {
        if (!ppg_quiet) {
            log_printf("PPG config refused: field %d out of range", bad_field);
        }
        cfg_rc = -2; /* chip not touched; ppg_run() will refuse too */
        return -2;
    }
    run_cfg = *c;
    max86174_port_reset();
    /* RESET (0x11 bit 0, self-clearing, DS p.53), then SHDN while configuring (SYNC_MODE 0 = internal 32.768 kHz) */
    max86174_reset_sensor(&dev);
    uint8_t v = 1;
    for (int i = 0; i < 10 && (v & 1u); i++) {
        HAL_Delay(1);
        max86174_spi_read_byte(&dev, MAX86174_REG_SYS_CONFIG1, &v);
    }
    max86174_shutdown_sensor(&dev, NOUART);
    if (c->alc_dis) {
        max86174_disable_analog_alc(&dev, NOUART); /* 0x13 bit 4 */
    } else {
        max86174_enable_analog_alc(&dev, NOUART);
    }
    max86174_disable_collect_raw_data(&dev, NOUART);            /* 0x13 bit 1: one ambient-corrected value per sample */
    max86174_disable_meas1_settings_for_all_meas(&dev, NOUART); /* 0x13 bit 0: MEAS2 uses its own registers */
    max86174_spi_write_byte_with_feedback(&dev, MAX86174_REG_PPG_FILTER, c->filt, NULL, "PPG Filter Setup", 0);
    max86174_set_pd1_bias(&dev, 1, NOUART); /* 0x15 = 0x05: PD1/PD2_BIAS = 1, 0-125 pF; VEMD8080 47 pF at 0 V */
    max86174_set_pd2_bias(&dev, 1, NOUART);
    max86174_set_pin_functional_config(&dev, 0x02, NOUART); /* 0x16 INTB_FCFG = 1: cleared by status/FIFO read */
    /* 0x17: INTB open-drain active-low; TRIGLED4_SEL = 1 (required with SYNC_MODE 0, DS p.29) */
    max86174_set_output_pin_configuration(&dev, 0x01, NOUART);
    /* FR_CLK_DIV written directly: max86174_set_frame_rate() truncates 32768 / rate (200 Hz -> 163) */
    max86174_spi_write_byte_with_feedback(&dev, MAX86174_REG_FR_CLK_DIV_H, (uint8_t)(c->fr_clk_div >> 8), NULL,
                                          "FR_CLK_DIV MSB", 0);
    max86174_spi_write_byte_with_feedback(&dev, MAX86174_REG_FR_CLK_DIV_L, (uint8_t)c->fr_clk_div, NULL,
                                          "FR_CLK_DIV LSB", 0);
    meas_setup(1, c, 0);
    if (c->amb) {
        meas_setup(2, c, 1);
    }
    max86174_enable_measurements(&dev, c->amb ? 0x03u : 0x01u, NOUART); /* 0x12 MEAS1_EN (+ MEAS2_EN) */
    max86174_spi_write_byte_with_feedback(&dev, MAX86174_REG_INT_EN1, MAX86174_INT1_FRAME_RDY, NULL,
                                          "Interrupt Enable 1", 0);
    max86174_spi_write_byte_with_feedback(&dev, MAX86174_REG_INT_EN2, 0x00, NULL, "Interrupt Enable 2", 0);
    cfg_rc = g_max86174_port.io_errors ? -1 : 0;
    cfg_bad = (int)g_max86174_port.mismatches;
    if (!ppg_quiet) {
        char b[176];
        ppg_cfg_format(b, sizeof b, c);
        log_printf("PPG config %s", b);
        if (cfg_bad || cfg_rc) {
            log_printf("PPG config problem: %lu read-back mismatch(es), first at reg 0x%02X wrote 0x%02X read 0x%02X; "
                       "%lu I2C error(s) in %lu writes",
                       (unsigned long)g_max86174_port.mismatches, g_max86174_port.first_reg,
                       g_max86174_port.first_wrote, g_max86174_port.first_read,
                       (unsigned long)g_max86174_port.io_errors, (unsigned long)g_max86174_port.writes);
        }
    }
    return (cfg_rc || cfg_bad) ? -1 : 0;
}

int ppg_run(void)
{
    if (cfg_rc == -2) {
        return -2; /* no accepted configuration loaded */
    }
    uint32_t io0 = g_max86174_port.io_errors;
    max86174_spi_write_byte(&dev, MAX86174_REG_FIFO_CONFIG2, MAX86174_FIFO_FLUSH);
    uint8_t s[2];
    max86174_spi_read_bytes(&dev, MAX86174_REG_STATUS1, s, 2); /* clear status / INTB */
    ppg_frame_idx = 0;
    ppg_pending = 0;
    ppg_spf = ppg_samples_per_frame(&run_cfg);
    ppg_running = 1;
    int_exti(1);
    max86174_start_sensor(&dev, NOUART); /* SHDN = 0: start frames */
    int e = cfg_rc | (g_max86174_port.io_errors != io0 ? -1 : 0);
    if (!ppg_quiet) {
        log_printf("PPG started rc=%d readback-mismatch=%d fr_div=%u (%lu mfps nominal) LED1 %u x0.125 mA ADC_RGE %u "
                   "TINT %u PD_BIAS 1 spf=%d i2c_khz=%u",
                   e, cfg_bad, run_cfg.fr_clk_div, (unsigned long)(32768000u / run_cfg.fr_clk_div), run_cfg.led_pa,
                   run_cfg.adc_rge1, run_cfg.tint, ppg_spf, (unsigned)APP_PPG_I2C_KHZ);
    }
    return (e || cfg_bad) ? -1 : 0;
}

int ppg_start(const ppg_cfg_t *c)
{
    /* A configuration with read-back mismatches still runs (as the bring-up driver did); the log line carries the
       count. */
    if (ppg_configure(c) == -2) {
        return -2; /* refused before touching the chip */
    }
    return ppg_run();
}

void ppg_stop(void)
{
    if (g_ppg_i2c.Instance == NULL) {
        return; /* I2C never initialised: nothing to stop */
    }
    light_ready = 0;
    ppg_running = 0;
    int_exti(0);
    cfg_rc = -2;                                          /* RESET clears the configuration */
    int e = wr(MAX86174_REG_SYS_CONFIG1, MAX86174_RESET); /* soft reset -> no measurement, LED currents 0 */
    log_printf("PPG stopped rc=%d frames=%lu", e, (unsigned long)ppg_frame_idx);
}

void ppg_poll(void)
{
    if (!ppg_running) {
        return;
    }
    int level = !pin(PPG_INT_PORT, PPG_INT_PIN); /* INTB low = asserted */
    if (!ppg_pending && !level) {
        return;
    }
    uint32_t t0 = timebase_us();
    uint32_t t_int;
    uint8_t flags = 0;
    __disable_irq();
    if (ppg_pending) {
        t_int = ppg_pending_t;
        ppg_pending = 0;
    } else {
        t_int = t0; /* edge missed: serviced on level */
        flags |= 1u;
    }
    __enable_irq();

    ppg_pkt_hdr_t *h = &ppg_pkt.h;
    uint8_t st[2] = {0, 0}, cnt[2] = {0, 0};
    int e = rd(MAX86174_REG_STATUS1, st, 2);     /* STATUS1, STATUS2 (auto-increment) */
    e |= rd(MAX86174_REG_FIFO_COUNTER1, cnt, 2); /* FIFO_COUNTER1 (count[8], OVF[6:0]), COUNTER2 */
    uint16_t count = (uint16_t)(((cnt[0] >> 7) << 8) | cnt[1]);
    uint16_t n = count > 255 ? 255 : count;
    n -= (uint16_t)(n % (uint16_t)ppg_spf); /* whole frames only (2 or 4 samples per frame); the rest next time */
    if (!e && n) {
        e |= rd(MAX86174_REG_FIFO_DATA, ppg_pkt.raw, (uint16_t)(n * 3u)); /* FIFO burst */
    }
    if (e) {
        flags |= 2u;
        n = 0;
    }
    h->frame_idx = ppg_frame_idx++;
    h->n_samples = n;
    h->status1 = st[0];
    h->status2 = st[1];
    h->fifo_count = count;
    h->ovf = cnt[0] & 0x7Fu;
    h->flags = flags;
    h->int_t_us = t_int;
    h->read_latency_us = timebase_us() - t_int;
    transport_send(PKT_PPG, t_int, &ppg_pkt, (uint32_t)(sizeof(ppg_pkt_hdr_t) + n * 3u));
}

int ppg_set_cfg(const ppg_cfg_t *c)
{
    if (ppg_running) {
        return -2; /* never mid-recording: a capture keeps one configuration */
    }
    if (ppg_cfg_check(c)) {
        return -1;
    }
    g_ppg_cfg = *c;
    return 0;
}

/* ---------------------------------------------------------------------------------------------------------------
 * Status light (green LED1)
 * --------------------------------------------------------------------------------------------------------------- */

/** Status-light measurement: the bring-up settings (64 fps, ADC 32 uA, TINT 117 us, LED1 led_pa x 0.125 mA). */
static ppg_cfg_t light_cfg(uint8_t led_pa)
{
    ppg_cfg_t c = {512u, led_pa, 0u, 3u, 3u, 3u, 0u, 0u, 0u, 0u, 0u, 1u, 1u, 0x00u, 0u, 0u};
    return c;
}

/* The green LED1 is lit by running a measurement configuration without reading the FIFO or logging; off = soft
   RESET (0x11 bit 0, DS p.53: measurement stopped, LED currents 0). */
int ppg_led(int on, uint8_t led_pa)
{
    if (g_ppg_i2c.Instance == NULL) {
        return -1; /* ppg_probe() not run or failed */
    }
    if (!on) {
        ppg_running = 0;
        int_exti(0);
        cfg_rc = -2;
        return wr(MAX86174_REG_SYS_CONFIG1, MAX86174_RESET);
    }
    const ppg_cfg_t c = light_cfg(led_pa);
    ppg_quiet = 1;
    int rc = ppg_start(&c);
    ppg_quiet = 0;
    ppg_running = 0; /* no FIFO service, no packets */
    int_exti(0);
    return rc;
}

/* Status light without blocking the main loop: ppg_led(1) re-runs the whole configuration (~100 I2C transfers
   through the library, ~40 ms at 100 kHz), long enough to lose IMU samples - and a lost sample can be one of the
   taps. ppg_light_init() runs that sequence once; ppg_light() then only toggles SHDN (0x11 bit 1; the registers are
   kept in shutdown) and flushes the FIFO when switching on (0x09 = 0x18), so the unread FIFO never sits full. */
int ppg_light_init(uint8_t led_pa)
{
    light_ready = 0;
    if (g_ppg_i2c.Instance == NULL) {
        return -1;
    }
    const ppg_cfg_t c = light_cfg(led_pa);
    ppg_quiet = 1;
    int rc = ppg_start(&c);
    ppg_quiet = 0;
    ppg_running = 0; /* no FIFO service, no packets */
    int_exti(0);
    rc |= wr(MAX86174_REG_SYS_CONFIG1, MAX86174_SHDN); /* SHDN = 1: LED off, configuration kept */
    light_ready = rc == 0;
    return rc;
}

int ppg_light(int on)
{
    if (!light_ready) {
        return -1;
    }
    if (!on) {
        return wr(MAX86174_REG_SYS_CONFIG1, MAX86174_SHDN);
    }
    return wr(MAX86174_REG_FIFO_CONFIG2, MAX86174_FIFO_FLUSH) | wr(MAX86174_REG_SYS_CONFIG1, MAX86174_RUN);
}
