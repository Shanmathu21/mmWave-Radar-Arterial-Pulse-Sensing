/* GUI-style radar configuration -> BGT60TR13C register list. C twin of tools/host/bgt60_config.py
 * (method decoded from Infineon's register configurator output; see that file for the derivation). */
#pragma once
#include <stdint.h>

typedef struct {                 /* mirrors config.json "fmcw_single_shape" */
    double   start_frequency_Hz;
    double   end_frequency_Hz;
    double   sample_rate_Hz;
    double   chirp_repetition_time_s;
    double   frame_repetition_time_s;
    uint16_t num_samples_per_chirp;
    uint16_t num_chirps_per_frame;
    uint8_t  rx_mask;            /* bit0 = RX1 .. bit2 = RX3 */
    uint8_t  tx_mask;            /* bit0 = TX1 */
    uint8_t  tx_power_level;     /* 0..31 */
    uint8_t  if_gain_dB;         /* 18..60 */
    uint32_t hp_cutoff_Hz;       /* 20000 / 45000 / 70000 / 80000 */
    uint32_t aaf_cutoff_Hz;      /* informational (fixed 500 kHz on BGT60TR13C, DS Table 58) */
} radar_cfg_t;

typedef struct {                 /* what the registers actually produce */
    double sample_rate_Hz, start_frequency_Hz, end_frequency_Hz;
    double chirp_repetition_time_s, frame_repetition_time_s;
    uint8_t if_gain_dB;
    uint32_t words_per_frame;
} radar_achieved_t;

#define BGT60_CFG_NREGS 38
extern const uint8_t bgt60_cfg_addrs[BGT60_CFG_NREGS];

extern const radar_cfg_t RADAR_CFG_GUI_REFERENCE;   /* ref/Sm_data capture settings */

/* returns 0 ok, <0 invalid parameter; regs[i] is the 24-bit value for bgt60_cfg_addrs[i] */
int bgt60_cfg_generate(const radar_cfg_t *c, int miso_hs, uint32_t regs[BGT60_CFG_NREGS], radar_achieved_t *a);
