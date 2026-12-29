/**
 * @file    bgt60_cfg.h
 * @brief   GUI-style radar configuration -> BGT60TR13C register list.
 *
 * C twin of host/bgt60_config.py (method decoded from Infineon's register configurator output; see that file for
 * the derivation). Keep both in sync: the host checks the firmware's register list word by word ("RADAR regs" log
 * lines).
 */
#pragma once
#include <stdint.h>

/** Radar settings, with the same meaning as config.json "fmcw_single_shape" of the Infineon Radar Fusion GUI. */
typedef struct {
    double start_frequency_Hz;      /**< Chirp start frequency. */
    double end_frequency_Hz;        /**< Chirp end frequency. */
    double sample_rate_Hz;          /**< ADC sample rate (80 MHz / ADC_DIV). */
    double chirp_repetition_time_s; /**< Time from one chirp start to the next. */
    double frame_repetition_time_s; /**< Time from one frame start to the next. */
    uint16_t num_samples_per_chirp; /**< ADC samples per chirp and RX channel. */
    uint16_t num_chirps_per_frame;  /**< Chirps per frame. */
    uint8_t rx_mask;                /**< Enabled receivers: bit0 = RX1 .. bit2 = RX3. */
    uint8_t tx_mask;                /**< Enabled transmitter: bit0 = TX1. */
    uint8_t tx_power_level;         /**< TX power code 0..31. */
    uint8_t if_gain_dB;             /**< IF gain 18..60 dB. */
    uint32_t hp_cutoff_Hz;          /**< High-pass cut-off: 20000, 45000, 70000 or 80000 Hz. */
    uint32_t aaf_cutoff_Hz;         /**< Informational: fixed 500 kHz on the BGT60TR13C (DS Table 58). */
} radar_cfg_t;

/** Values the generated registers actually produce (after quantisation). */
typedef struct {
    double sample_rate_Hz;          /**< ADC sample rate. */
    double start_frequency_Hz;      /**< Frequency when the PA switches on. */
    double end_frequency_Hz;        /**< Frequency at the end of the acquisition window. */
    double chirp_repetition_time_s; /**< Chirp repetition time. */
    double frame_repetition_time_s; /**< Frame repetition time. */
    uint8_t if_gain_dB;             /**< IF gain. */
    uint32_t words_per_frame;       /**< FIFO words per frame (samples x chirps x RX / 2). */
} radar_achieved_t;

#define BGT60_CFG_NREGS 38 /**< Number of registers in the generated list. */

/** Register addresses of the generated list, in write order. */
extern const uint8_t bgt60_cfg_addrs[BGT60_CFG_NREGS];

/** Settings of the GUI reference capture (ref/Sm_data). Kept as a reference; not used by the current firmware. */
extern const radar_cfg_t RADAR_CFG_GUI_REFERENCE;

/**
 * @brief Generate the register list for a radar configuration.
 * @param c        Requested settings.
 * @param miso_hs  1 = set SFCTL.MISO_HS_RD (needed for SPI clocks above 25 MHz).
 * @param regs     Output: 24-bit value for each address in ::bgt60_cfg_addrs.
 * @param a        Output (may be NULL): values the registers actually produce.
 * @retval 0       Success.
 * @retval -1..-11 Invalid parameter: -1 RF range, -2 sample rate, -3 samples, -4 chirps, -5 RX mask or TX power,
 *                 -6 chirp slope, -7 ramp time, -8 chirp time, -9 frame time, -10 IF gain, -11 high-pass cut-off.
 */
int bgt60_cfg_generate(const radar_cfg_t *c, int miso_hs, uint32_t regs[BGT60_CFG_NREGS], radar_achieved_t *a);
