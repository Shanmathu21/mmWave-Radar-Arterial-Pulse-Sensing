/**
 * @file    bgt60_cfg.c
 * @brief   GUI-style radar configuration -> BGT60TR13C register list (see bgt60_cfg.h).
 *
 * C twin of host/bgt60_config.py; keep both in sync (the host validates the firmware output word by word).
 *
 * Method: decoded from the output of Infineon's "XENSIV BGT60TRXX register configurator, SDK v3.3.0" (38/38 and
 * 37/38 registers reproduced; the one difference is an equivalent T_FED encoding) and the BGT60TR13C datasheet
 * v2.4.9 §3.4.1, §3.4.2, Tables 21/30/33/34/36/37/38, §4.10/4.11.
 */
#include <math.h>
#include "bgt60_cfg.h"

#define F_CLK 80e6          /**< Radar reference clock in Hz. */
#define T_CLK (1.0 / F_CLK) /**< One reference clock period in s. */

/** Fixed timer values used by the configurator. */
enum {
    TR_WKUP_MUL = 8,
    TR_WKUP = 39,
    TR_INIT0_MUL = 1,
    TR_INIT0 = 225,
    TR_INIT1_MUL = 0,
    TR_INIT1 = 70,
    TR_START = 10,
    TR_END = 14,
    TR_EDU = 0,
    TR_PAEN = 30,
    TR_SSTART = 31,
    BB_RSTCNT = 127
};

/* Fixed register values used by the configurator */
#define PACR1_VAL         0xE967FDu
#define PACR2_VAL         0x0805B4u
#define CSCI_VAL          0x000BE0u
#define CSCDS_VAL         0x000B60u
#define CSC1_VAL          0x000490u
#define CSC_UNUSED        0x000480u
#define SADC_VAL          0x010700u
#define SFCTL_RSVD        (0x1Eu << 19)
#define SFCTL_FIFO_LP     (1u << 13)
#define T_FASTDOWN_BUDGET (40 * T_CLK)

const uint8_t bgt60_cfg_addrs[BGT60_CFG_NREGS] = {
    0x00, 0x01, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11, 0x12, 0x16, 0x1D,
    0x24, 0x2B, 0x2C, 0x2D, 0x2E, 0x2F, 0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x3F, 0x47, 0x4F, 0x56, 0x5B};

const radar_cfg_t RADAR_CFG_GUI_REFERENCE = {.start_frequency_Hz = 58e9,
                                             .end_frequency_Hz = 63.5e9,
                                             .sample_rate_Hz = 2e6,
                                             .chirp_repetition_time_s = 0.001,
                                             .frame_repetition_time_s = 1.0 / 30.0,
                                             .num_samples_per_chirp = 256,
                                             .num_chirps_per_frame = 8,
                                             .rx_mask = 0x7,
                                             .tx_mask = 0x1,
                                             .tx_power_level = 10,
                                             .if_gain_dB = 18,
                                             .hp_cutoff_Hz = 20000,
                                             .aaf_cutoff_Hz = 500000};

/** Duration of a timer with a multiplier: (tr * 2^mul * 8 + mul + 3) clock periods. */
static double t_mul(int tr, int mul)
{
    return (tr * (double)(1 << mul) * 8 + mul + 3) * T_CLK;
}

/**
 * @brief Find the timer value and multiplier that come closest to a duration.
 * @param t        Wanted duration in s.
 * @param max_mul  Largest multiplier to try.
 * @param mul_out  Best multiplier.
 * @param tr_out   Best timer value (1..255).
 * @return 0 if a representable value was found, -1 otherwise.
 */
static int best_mul_timer(double t, int max_mul, int *mul_out, int *tr_out)
{
    double best_err = 1e9;
    int found = 0;
    for (int mul = 0; mul <= max_mul; mul++) {
        int tr = (int)lround((t / T_CLK - mul - 3) / (8.0 * (1 << mul)));
        if (tr < 1 || tr > 255) {
            continue;
        }
        double err = fabs(t_mul(tr, mul) - t);
        if (err < best_err - 1e-12) {
            best_err = err;
            *mul_out = mul;
            *tr_out = tr;
            found = 1;
        }
    }
    return found ? 0 : -1;
}

int bgt60_cfg_generate(const radar_cfg_t *c, int miso_hs, uint32_t r[BGT60_CFG_NREGS], radar_achieved_t *a)
{
    const double T_START = (TR_START * 8 + 10) * T_CLK, T_END = (TR_END * 8 + 5) * T_CLK;
    const double T_EDU = (TR_EDU == 0 ? 2 : 8 * TR_EDU + 5) * T_CLK, T_PAEN = TR_PAEN * 8 * T_CLK;
    const double T_SSTART = (TR_SSTART * 8 + 1) * T_CLK;
    const double T_WU = t_mul(TR_WKUP, TR_WKUP_MUL), T_INIT0 = t_mul(TR_INIT0, TR_INIT0_MUL);
    const double T_INIT1 = t_mul(TR_INIT1, TR_INIT1_MUL);

    /* Parameter checks */
    double f0 = round(c->start_frequency_Hz / 1e5) * 1e5; /* configurator's 100 kHz grid */
    double f1 = round(c->end_frequency_Hz / 1e5) * 1e5;
    if (f0 < 58e9 || f1 > 63.5e9 || f1 <= f0) {
        return -1; /* DS Table 54/55 RF range */
    }
    int adc_div = (int)lround(F_CLK / c->sample_rate_Hz);
    if (adc_div < 20 || adc_div > 1023) {
        return -2; /* DS Table 22 ADC_DIV */
    }
    if (c->num_samples_per_chirp < 1 || c->num_samples_per_chirp > 4095) {
        return -3;
    }
    if (c->num_chirps_per_frame < 1 || c->num_chirps_per_frame > 4096) {
        return -4;
    }
    if (!(c->rx_mask & 7) || c->tx_power_level > 31) {
        return -5;
    }

    /* Chirp: slope, PLL start frequency, ramp time */
    double fs = F_CLK / adc_div;
    double t_acq = c->num_samples_per_chirp / fs;
    double slope = (f1 - f0) / (T_SSTART + t_acq);
    if (slope > 400e12) {
        return -6; /* DS Table 54: 400 MHz/us max */
    }
    long rsu = lround(slope * T_CLK * 1048576.0 / 640e6);
    double slope_q = rsu * 640e6 / 1048576.0 / T_CLK;
    double f_ramp0 = f0 - slope_q * (T_PAEN - T_START);
    long fsu = lround((f_ramp0 / 640e6 - 96.0) * 1048576.0);
    int rtu = (int)ceil(round((T_PAEN + T_SSTART + t_acq - T_START) / (8 * T_CLK) * 1e6) / 1e6);
    if (rtu > 16383) {
        return -7;
    }

    /* Chirp and frame timing: end-of-chirp and end-of-frame delays */
    double active = T_START + rtu * 8 * T_CLK + T_END + T_EDU;
    int sed_mul, sed, fed_mul, fed;
    if (best_mul_timer(c->chirp_repetition_time_s - active - T_FASTDOWN_BUDGET, 10, &sed_mul, &sed)) {
        return -8;
    }
    double t_chirp = active + t_mul(sed, sed_mul);
    double fixed = T_WU + T_INIT0 + T_INIT1 + (c->num_chirps_per_frame - 1) * t_chirp + active;
    if (best_mul_timer(c->frame_repetition_time_s - fixed, 15, &fed_mul, &fed)) {
        return -9;
    }

    /* Baseband: IF gain (high-pass gain + VGA steps) and high-pass cut-off */
    int g = c->if_gain_dB;
    int hp_gain = g < 30 ? 1 : 0;
    int vga = (int)lround((g - (hp_gain ? 18 : 30)) / 5.0);
    if (vga < 0 || vga > 6) {
        return -10;
    }
    int hpf = c->hp_cutoff_Hz == 20000   ? 0
              : c->hp_cutoff_Hz == 45000 ? 1
              : c->hp_cutoff_Hz == 70000 ? 2
              : c->hp_cutoff_Hz == 80000 ? 3
                                         : -1;
    if (hpf < 0) {
        return -11;
    }

    /* Receiver enables and per-channel baseband settings */
    uint32_t rx_bits = 0, bbch = 0, n_rx = 0, csu2 = 0;
    for (int ch = 0; ch < 3; ch++) {
        if (c->rx_mask & (1u << ch)) {
            rx_bits |= 3u << (12 + 2 * ch);
            bbch |= 1u << ch;
            n_rx++;
        }
        csu2 |= ((uint32_t)hp_gain << (20 + ch)) | ((uint32_t)vga << (2 + 5 * ch)) | ((uint32_t)hpf << (5 * ch));
    }
    uint32_t words = (uint32_t)c->num_samples_per_chirp * c->num_chirps_per_frame * n_rx / 2u;
    uint32_t cref = (words < 8192u ? words : 8192u) - 1u;

    /* Register values, in the order of bgt60_cfg_addrs */
    uint32_t v[BGT60_CFG_NREGS] = {
        /* 0x00 MAIN   */ (TR_WKUP_MUL << 12) | (TR_WKUP << 4) | (3u << 19) | (3u << 17),
        /* 0x01 ADC0   */ ((uint32_t)adc_div << 14) | (1u << 9) | (4u << 2),
        /* 0x04 PACR1  */ PACR1_VAL,
        /* 0x05 PACR2  */ PACR2_VAL,
        /* 0x06 SFCTL  */ SFCTL_RSVD | SFCTL_FIFO_LP | (miso_hs ? (1u << 16) : 0u) | (cref & 0x1FFFu),
        /* 0x07 SADC   */ SADC_VAL,
        /* 0x08 CSI_0  */ 0,
        /* 0x09 CSI_1  */ 0,
        /* 0x0A CSI_2  */ 0,
        /* 0x0B CSCI   */ CSCI_VAL,
        /* 0x0C CSDS_0 */ 0,
        /* 0x0D CSDS_1 */ 0,
        /* 0x0E CSDS_2 */ 0,
        /* 0x0F CSCDS  */ CSCDS_VAL,
        /* 0x10 CSU1_0 */ (1u << 20) | rx_bits | (1u << 11) | (1u << 10) | (1u << 6) | (1u << 4) | (c->tx_mask & 1u),
        /* 0x11 CSU1_1 */ (bbch << 20) | ((uint32_t)BB_RSTCNT << 13) | (1u << 12) | (1u << 10) |
            (c->tx_power_level & 31u),
        /* 0x12 CSU1_2 */ csu2,
        /* 0x16 CSC1   */ CSC1_VAL,
        /* 0x1D CSC2   */ CSC_UNUSED,
        /* 0x24 CSC3   */ CSC_UNUSED,
        /* 0x2B CSC4   */ CSC_UNUSED,
        /* 0x2C CCR0   */ (TR_INIT1_MUL << 22) | (TR_INIT1 << 14) | (15u << 10) | (1u << 9) | TR_END,
        /* 0x2D CCR1   */ ((uint32_t)fed_mul << 19) | ((uint32_t)fed << 11) | (2u << 9) | TR_START,
        /* 0x2E CCR2   */ ((uint32_t)(c->num_chirps_per_frame - 1) << 12) | 0u,
        /* 0x2F CCR3   */ (TR_INIT0_MUL << 22) | (TR_INIT0 << 14) | (TR_SSTART << 9) | TR_PAEN,
        /* 0x30 PLL1_0 */ (uint32_t)fsu & 0xFFFFFFu,
        /* 0x31 PLL1_1 */ (uint32_t)rsu & 0xFFFFFFu,
        /* 0x32 PLL1_2 */ ((uint32_t)TR_EDU << 16) | (uint32_t)rtu,
        /* 0x33 PLL1_3 */ c->num_samples_per_chirp,
        /* 0x34 PLL1_4 */ 0,
        /* 0x35 PLL1_5 */ 0,
        /* 0x36 PLL1_6 */ 0,
        /* 0x37 PLL1_7 */ ((uint32_t)sed_mul << 19) | ((uint32_t)sed << 11) | (1u << 8) | (1u << 4),
        /* 0x3F PLL2_7 */ 1u << 8,
        /* 0x47 PLL3_7 */ 1u << 8,
        /* 0x4F PLL4_7 */ 1u << 8,
        /* 0x56        */ 0,
        /* 0x5B        */ 0};
    for (int i = 0; i < BGT60_CFG_NREGS; i++) {
        r[i] = v[i];
    }

    if (a) {
        double f_pa_on = 640e6 * (96.0 + fsu / 1048576.0) + slope_q * (T_PAEN - T_START);
        a->sample_rate_Hz = fs;
        a->start_frequency_Hz = f_pa_on;
        a->end_frequency_Hz = f_pa_on + slope_q * (T_SSTART + t_acq);
        a->chirp_repetition_time_s = t_chirp;
        a->frame_repetition_time_s = fixed + t_mul(fed, fed_mul);
        a->if_gain_dB = (uint8_t)((hp_gain ? 18 : 30) + 5 * vga);
        a->words_per_frame = words;
    }
    return 0;
}
