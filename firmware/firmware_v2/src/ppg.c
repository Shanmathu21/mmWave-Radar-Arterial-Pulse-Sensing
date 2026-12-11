/* MAX86174A PPG AFE - Stage 6a read-only probe (no register writes, LED stays off).
 *
 * Sources:
 *  - MAX86174A/B datasheet 19-100999 Rev 1 (2/22): I2C address Table 7 (p.33), I2C read format Fig. 22/23
 *    (register pointer write + REPEATED START + read, auto-increment), max 400 kHz (p.11),
 *    register map + reset values (p.43-84), PART_ID 0x40 = MAX86174A (p.84),
 *    Status 1 PWR_RDY reset 1, non-maskable on INTB, cleared by reading Status 1 (p.46/48);
 *    INTB default INTB_FCFG=0x1, INTB_OCFG=0x0 open-drain active-low (p.57/58).
 *  - Board (FYP_RADAR.pdf): U8 MAX86174, CSB/I2C_SEL=1V8 (I2C mode), ADDR=GND; I2C_SCL_2 = PB10 (pin 46),
 *    I2C_SDA_2 = PB11 (pin 47), I2C_INT_2 = PE15 (pin 45), via U7 TXS0104E (VCCA 1V8 / VCCB 3V3).
 *  - PB10 I2C2_SCL AF4, PB11 I2C2_SDA AF4: Zephyr hal_stm32 dts/st/h7/stm32h743vitx-pinctrl.dtsi.
 *  - I2C kernel clock = rcc_pclk1 (RCC_I2C123CLKSOURCE_D2PCLK1); TIMINGR fields per RM0433 I2C timing:
 *    tPRESC=(PRESC+1)/f, tSCLL=(SCLL+1)tPRESC, tSCLH=(SCLH+1)tPRESC, tSCLDEL=(SCLDEL+1)tPRESC, tSDADEL=SDADEL*tPRESC.
 */
#include <stdio.h>
#include "stm32h7xx_hal.h"
#include "ppg.h"
#include "clock.h"
#include "log.h"

#define PPG_SCL_PORT GPIOB
#define PPG_SCL_PIN  GPIO_PIN_10
#define PPG_SDA_PORT GPIOB
#define PPG_SDA_PIN  GPIO_PIN_11
#define PPG_INT_PORT GPIOE
#define PPG_INT_PIN  GPIO_PIN_15

I2C_HandleTypeDef g_ppg_i2c;

static int pin(GPIO_TypeDef *p, uint16_t n) { return HAL_GPIO_ReadPin(p, n) == GPIO_PIN_SET; }

static void gpio_mode(uint32_t mode, uint32_t af)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = PPG_SCL_PIN | PPG_SDA_PIN;
    g.Mode = mode;
    g.Pull = GPIO_NOPULL;            /* TXS0104E has its own pull-ups + R4/R5 4.7k on the 1V8 side */
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Alternate = af;
    HAL_GPIO_Init(GPIOB, &g);
}

/* Standard-mode timing from the actual PCLK1: tPRESC >= 160 ns, SCL low/high 32 tPRESC each (~95 kHz). */
static uint32_t timingr(uint32_t pclk, uint32_t *scl_hz)
{
    uint32_t presc = (pclk + 6250000u - 1u) / 6250000u;      /* PRESC+1 */
    if (presc < 1) presc = 1;
    if (presc > 16) presc = 16;
    double tp = (double)presc / pclk;
    uint32_t scll = 31, sclh = 31, scldel = 7, sdadel = 2;    /* 5.1 us / 5.1 us / 1.28 us / 0.32 us at 100 MHz */
    *scl_hz = (uint32_t)(1.0 / ((scll + 1 + sclh + 1) * tp));
    return ((presc - 1u) << 28) | (scldel << 20) | (sdadel << 16) | (sclh << 8) | scll;
}

static int rd(uint8_t reg, uint8_t *v, uint16_t n)
{
    return HAL_I2C_Mem_Read(&g_ppg_i2c, MAX86174_I2C_ADDR7 << 1, reg, I2C_MEMADD_SIZE_8BIT, v, n, 20) == HAL_OK ? 0 : -1;
}

int ppg_probe(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    /* 1. idle bus levels (both must be high through the shifter) + INT level */
    GPIO_InitTypeDef gi = {0};
    gi.Pin = PPG_INT_PIN; gi.Mode = GPIO_MODE_INPUT; gi.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(PPG_INT_PORT, &gi);
    gpio_mode(GPIO_MODE_INPUT, 0);
    HAL_Delay(1);
    int scl0 = pin(PPG_SCL_PORT, PPG_SCL_PIN), sda0 = pin(PPG_SDA_PORT, PPG_SDA_PIN), int0 = pin(PPG_INT_PORT, PPG_INT_PIN);
    log_printf("PPG idle SCL=%d SDA=%d INT=%d (expect 1 1 x)", scl0, sda0, int0);

    /* 2. bus recovery if SDA is held low: 9 SCL clocks (open-drain), standard I2C practice */
    if (scl0 && !sda0) {
        gpio_mode(GPIO_MODE_OUTPUT_OD, 0);
        HAL_GPIO_WritePin(PPG_SDA_PORT, PPG_SDA_PIN, GPIO_PIN_SET);
        for (int i = 0; i < 9; i++) {
            HAL_GPIO_WritePin(PPG_SCL_PORT, PPG_SCL_PIN, GPIO_PIN_RESET); HAL_Delay(1);
            HAL_GPIO_WritePin(PPG_SCL_PORT, PPG_SCL_PIN, GPIO_PIN_SET);   HAL_Delay(1);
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
    if (rc) return -1;

    /* 4. address scan (address + W, no data: harmless) */
    char buf[120]; int n = 0, found_ours = 0, nfound = 0;
    n += snprintf(buf + n, sizeof buf - n, "PPG scan ACK:");
    for (uint16_t a = 0x08; a <= 0x77; a++) {
        if (HAL_I2C_IsDeviceReady(&g_ppg_i2c, a << 1, 1, 2) == HAL_OK) {
            nfound++;
            if (a == MAX86174_I2C_ADDR7) found_ours = 1;
            if (n < (int)sizeof buf - 6) n += snprintf(buf + n, sizeof buf - n, " 0x%02X", a);
        }
    }
    log_printf("%s (%d device(s); expect 0x%02X)", buf, nfound, MAX86174_I2C_ADDR7);
    if (!found_ours) {
        log_printf("PPG RESULT FAIL no ACK at 0x%02X err=0x%lX", MAX86174_I2C_ADDR7, (unsigned long)g_ppg_i2c.ErrorCode);
        return -2;
    }

    /* 5. identity */
    uint8_t id = 0, rev = 0;
    int e = rd(0xFF, &id, 1) | rd(0xFE, &rev, 1);
    log_printf("PPG PART_ID=0x%02X (0x40=MAX86174A, 0x41=B) REV=0x%02X rc=%d", id, rev, e);
    if (e || (id != 0x40 && id != 0x41)) { log_printf("PPG RESULT FAIL identity"); return -3; }

    /* 5b. soft RESET (0x11 bit0, self-clearing, DS p.53): an MCU reset does not reset the AFE (own supply), so a
       previous session may have left it running with the LED on. RESET restores POR register values. */
    uint8_t one = 0x01, v11 = 1;
    HAL_I2C_Mem_Write(&g_ppg_i2c, MAX86174_I2C_ADDR7 << 1, 0x11, I2C_MEMADD_SIZE_8BIT, &one, 1, 20);
    for (int i = 0; i < 10 && (v11 & 1u); i++) { HAL_Delay(1); rd(0x11, &v11, 1); }

    /* 6. power-on reset values of config registers (datasheet register details), single-byte reads */
    static const uint8_t addr[] = {0x08, 0x09, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x1B, 0x1C,
                                   0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x52, 0x53, 0x58, 0x59};
    static const uint8_t rst[]  = {0x7F, 0x08, 0x00, 0x00, 0x00, 0x00, 0x05, 0x02, 0x00, 0x01, 0x00,
                                   0x18, 0x3A, 0x28, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00};
    /* defined bits only: bits shown as "-" in the register details have no defined reset value
       (e.g. 0x15 bits[7:4] read 0x5 on our part - observed 2026-11-22) */
    static const uint8_t msk[]  = {0xFF, 0x3E, 0xBF, 0x3F, 0x1F, 0xBF, 0x0F, 0x07, 0x07, 0x7F, 0xFF,
                                   0xDF, 0xFF, 0xF8, 0x77, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x8F};
    int ok = 0, nreg = (int)sizeof addr;
    n = snprintf(buf, sizeof buf, "PPG reset-value mismatches:");
    for (int i = 0; i < nreg; i++) {
        uint8_t v = 0;
        if (rd(addr[i], &v, 1) == 0 && (v & msk[i]) == (rst[i] & msk[i])) ok++;
        else if (n < (int)sizeof buf - 14) n += snprintf(buf + n, sizeof buf - n, " %02X=%02X(%02X)", addr[i], v, rst[i]);
    }
    log_printf("PPG reset values match %d/%d", ok, nreg);
    if (ok != nreg) log_printf("%s", buf);

    /* 7. burst read with auto-increment (Fig. 23): 0x1A..0x1C must be 0x00 0x01 0x00 */
    uint8_t b3[3] = {0xEE, 0xEE, 0xEE};
    int eb = rd(0x1A, b3, 3);
    int burst_ok = (eb == 0 && b3[0] == 0x00 && b3[1] == 0x01 && b3[2] == 0x00);
    log_printf("PPG burst 0x1A..0x1C = %02X %02X %02X (expect 00 01 00) %s", b3[0], b3[1], b3[2], burst_ok ? "ok" : "BAD");

    /* 8. INT path: PWR_RDY (non-maskable) holds INTB low until Status 1 is read */
    int int_before = pin(PPG_INT_PORT, PPG_INT_PIN);
    uint8_t s1 = 0, s2 = 0;
    rd(0x00, &s1, 1);
    rd(0x01, &s2, 1);
    HAL_Delay(1);
    int int_after = pin(PPG_INT_PORT, PPG_INT_PIN);
    log_printf("PPG STATUS1=0x%02X STATUS2=0x%02X INT before=%d after=%d (open-drain active-low)", s1, s2, int_before, int_after);

    int pass = (e == 0) && (id == 0x40 || id == 0x41) && ok == nreg && burst_ok && int_after == 1;
    log_printf("PPG RESULT %s", pass ? "PASS" : "FAIL");
    return pass ? 0 : -3;
}

/* ===================== Stage 6b: continuous PPG (MEAS1, green LED1, PD1->PPG1, PD2->PPG2) ===================== */
#include "timebase.h"
#include "transport.h"

/* 64 fps (FR_CLK_DIV 512), LED1 4 mA (0x20 x 0.125 mA, 32 mA range), ADC 32 uA FS, TINT 117.1 us (user: 64 Hz) */
const ppg_cfg_t PPG_CFG_DEFAULT = {512u, 0x20u, 3u, 3u};
ppg_cfg_t g_ppg_cfg = {512u, 0x20u, 3u, 3u};              /* active config; changed by CMD_PPG_CFG */

static volatile int ppg_running;
static int ppg_quiet;                                      /* status-light use: no log line */
static volatile int ppg_pending;
static volatile uint32_t ppg_pending_t;
static uint32_t ppg_frame_idx;
static struct { ppg_pkt_hdr_t h; uint8_t raw[255 * 3]; } __attribute__((packed)) ppg_pkt;

static int wr(uint8_t reg, uint8_t v)
{
    return HAL_I2C_Mem_Write(&g_ppg_i2c, MAX86174_I2C_ADDR7 << 1, reg, I2C_MEMADD_SIZE_8BIT, &v, 1, 20) == HAL_OK ? 0 : -1;
}

void ppg_exti(void)
{
    if (!ppg_running) return;
    ppg_pending_t = timebase_us();
    ppg_pending = 1;
}

static void int_exti(int enable)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = PPG_INT_PIN;
    g.Mode = enable ? GPIO_MODE_IT_FALLING : GPIO_MODE_INPUT;   /* INTB open-drain active-low (0x17 INTB_OCFG=0) */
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

static int light_ready;

int ppg_start(const ppg_cfg_t *c)
{
    light_ready = 0;                                       /* measurement (or reset) replaces the status light */
    ppg_running = 0;
    int_exti(0);
    /* RESET (0x11 bit0, self-clearing, DS p.53) then SHDN while configuring */
    int e = wr(0x11, 0x01);
    uint8_t v = 1;
    for (int i = 0; i < 10 && (v & 1u); i++) { HAL_Delay(1); rd(0x11, &v, 1); }
    e |= wr(0x11, 0x02);                                   /* SHDN=1, SYNC_MODE=0 (internal 32.768 kHz), I2C on */
    const uint8_t regs[][3] = {                            /* reg, value, defined-bit mask for read-back */
        {0x13, 0x00, 0x1F},                                /* ALC on, PROX off, computed (not raw) data */
        {0x14, 0x00, 0xBF},                                /* no COI2, digital LPF off (raw-ish data to host) */
        {0x15, 0x05, 0x0F},                                /* PD1/PD2_BIAS=1: 0-125 pF; VEMD8080 47 pF @0 V */
        {0x16, 0x02, 0x07},                                /* INTB_FCFG=1: cleared by status/FIFO read */
        {0x17, 0x01, 0x07},                                /* INTB open-drain active-low; TRIGLED4_SEL=1 (required, SYNC_MODE 0, DS p.29) */
        {0x1B, (uint8_t)(c->fr_clk_div >> 8), 0x7F},
        {0x1C, (uint8_t)c->fr_clk_div, 0xFF},
        {0x20, 0x00, 0x4F},                                /* MEAS1: DRVA -> LED1_DRV, DRVB -> LED1 (PA=0 = off), AMB=0 */
        {0x21, (uint8_t)(0x80 | ((c->tint & 3u) << 3)), 0xDF},  /* PDSEL=2: PD1->PPG1, PD2->PPG2; AVER=1 */
        {0x22, (uint8_t)(((c->adc_rge & 3u) << 2) | (c->adc_rge & 3u)), 0xFF},  /* CDM, LED_RGE=0 (32 mA FS) */
        {0x23, 0x28, 0xF8},                                /* PD settle 12.1 us, LED settle 12.0 us (defaults) */
        {0x24, 0x00, 0x77},                                /* no DAC offset */
        {0x25, c->led_pa, 0xFF},                           /* LED driver A current */
        {0x26, 0x00, 0xFF},                                /* LED driver B off */
        {0x12, 0x01, 0x3F},                                /* MEAS1_EN only */
        {0x58, 0x40, 0xFE},                                /* FRAME_RDY_EN -> INTB */
        {0x59, 0x00, 0x8F},
        {0x09, 0x18, 0x00},                                /* FIFO_STAT_CLR=1, FLUSH_FIFO (self-clearing), stop on full */
    };
    int bad = 0;
    for (unsigned i = 0; i < sizeof regs / sizeof regs[0]; i++) {
        e |= wr(regs[i][0], regs[i][1]);
        if (regs[i][2]) {
            uint8_t r = 0;
            if (rd(regs[i][0], &r, 1) || ((r ^ regs[i][1]) & regs[i][2])) bad++;
        }
    }
    uint8_t s[2];
    rd(0x00, s, 2);                                        /* clear status / INTB */
    ppg_frame_idx = 0;
    ppg_pending = 0;
    ppg_running = 1;
    int_exti(1);
    e |= wr(0x11, 0x00);                                   /* SHDN=0: start frames */
    if (!ppg_quiet)
        log_printf("PPG started rc=%d readback-mismatch=%d fr_div=%u (%lu mfps nominal) LED1 %u x0.125 mA ADC_RGE %u TINT %u PD_BIAS 1",
                   e, bad, c->fr_clk_div, (unsigned long)(32768000u / c->fr_clk_div), c->led_pa, c->adc_rge, c->tint);
    return (e || bad) ? -1 : 0;
}

void ppg_stop(void)
{
    if (g_ppg_i2c.Instance == NULL) return;                /* I2C never initialised: nothing to stop */
    light_ready = 0;
    ppg_running = 0;
    int_exti(0);
    int e = wr(0x11, 0x01);                                /* soft RESET -> no measurement, LED currents 0 */
    log_printf("PPG stopped rc=%d frames=%lu", e, (unsigned long)ppg_frame_idx);
}

void ppg_poll(void)
{
    if (!ppg_running) return;
    int level = !pin(PPG_INT_PORT, PPG_INT_PIN);           /* INTB low = asserted */
    if (!ppg_pending && !level) return;
    uint32_t t0 = timebase_us();
    uint32_t t_int;
    uint8_t flags = 0;
    __disable_irq();
    if (ppg_pending) { t_int = ppg_pending_t; ppg_pending = 0; } else { t_int = t0; flags |= 1u; }
    __enable_irq();

    ppg_pkt_hdr_t *h = &ppg_pkt.h;
    uint8_t st[2] = {0, 0}, cnt[2] = {0, 0};
    int e = rd(0x00, st, 2);                               /* STATUS1, STATUS2 (auto-increment) */
    e |= rd(0x05, cnt, 2);                                 /* FIFO_COUNTER1 (count[8], OVF[6:0]), COUNTER2 */
    uint16_t count = (uint16_t)(((cnt[0] >> 7) << 8) | cnt[1]);
    uint16_t n = count > 255 ? 255 : count;
    n &= (uint16_t)~1u;                                    /* whole frames only (2 samples/frame); rest next time */
    if (!e && n) e |= rd(0x07, ppg_pkt.raw, (uint16_t)(n * 3u));   /* FIFO burst: pointer does not auto-increment */
    if (e) { flags |= 2u; n = 0; }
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
    if (c->fr_clk_div < 16u || c->fr_clk_div > 32766u || c->adc_rge > 3u || c->tint > 3u) return -1;  /* DS p.60-64 */
    g_ppg_cfg = *c;
    if (ppg_running) return ppg_start(&g_ppg_cfg);        /* RESET + reconfigure; new "PPG started" log line */
    return 0;
}

/* Status light (firmware v1 battery mode): the green LED1 is lit by running the normal measurement configuration
 * (exactly the register values of ppg_start, 64 fps, LED1 led_pa x 0.125 mA) without reading the FIFO or logging;
 * off = soft RESET (0x11 bit0, DS p.53: measurement stopped, LED currents 0) - the same as ppg_stop. */
int ppg_led(int on, uint8_t led_pa)
{
    if (g_ppg_i2c.Instance == NULL) return -1;             /* ppg_probe() not run / failed */
    if (!on) {
        ppg_running = 0;
        int_exti(0);
        return wr(0x11, 0x01);
    }
    const ppg_cfg_t c = {512u, led_pa, 3u, 3u};
    ppg_quiet = 1;
    int rc = ppg_start(&c);
    ppg_quiet = 0;
    ppg_running = 0;                                       /* no FIFO service, no packets */
    int_exti(0);
    return rc;
}

/* v2 status light without blocking the main loop: ppg_led(1) re-runs the whole ppg_start register sequence
 * (~30 I2C transfers, ~15-20 ms at 100 kHz), long enough to lose a 100 Hz IMU sample - and a lost sample can be
 * one of the taps. ppg_light_init() does that sequence once, then ppg_light() only toggles SHDN (0x11 bit1, the
 * same bit ppg_start sets while configuring; registers are kept in shutdown) and flushes the FIFO when switching
 * on (0x09 = 0x18 as in ppg_start), so the unread FIFO never sits full. */
int ppg_light_init(uint8_t led_pa)
{
    light_ready = 0;
    if (g_ppg_i2c.Instance == NULL) return -1;
    const ppg_cfg_t c = {512u, led_pa, 3u, 3u};
    ppg_quiet = 1;
    int rc = ppg_start(&c);
    ppg_quiet = 0;
    ppg_running = 0;                                       /* no FIFO service, no packets */
    int_exti(0);
    rc |= wr(0x11, 0x02);                                  /* SHDN=1: LED off, configuration kept */
    light_ready = rc == 0;
    return rc;
}

int ppg_light(int on)
{
    if (!light_ready) return -1;
    if (!on) return wr(0x11, 0x02);
    return wr(0x09, 0x18) | wr(0x11, 0x00);
}
