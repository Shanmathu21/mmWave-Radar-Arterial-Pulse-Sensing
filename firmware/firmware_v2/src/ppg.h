/**
 * @file    ppg.h
 * @brief   MAX86174A PPG analog front end on I2C2: configuration, frame streaming and the status light.
 *
 * Datasheet 19-100999 Rev 1. Registers are written through the 19-FYP-2023 max86174-stm32 library
 * (lib/max86174-stm32) on our I2C transport (max86174_port.c). The green LED1 doubles as the board's status light
 * when no measurement runs.
 */
#pragma once
#include <stdint.h>

#define MAX86174_I2C_ADDR7 0x6Au               /**< DS Table 7: ADDR = 0 -> write 0xD4 / read 0xD5. */
#define PPG_INT_PIN_MASK   ((uint16_t)0x8000u) /**< EXTI line mask of PE15 (GPIO_PIN_15), INTB. */

/**
 * PPG settings. Every field is a register code; app_config.h APP_PPG_* holds the boot defaults.
 *
 * MEAS1 = green LED1, PD1 -> PPG1, PD2 -> PPG2. With amb = 1, MEAS2 measures the same photodiodes with direct
 * ambient (LED off), using the same integration time, exposures, ranges, settling, DAC and method.
 */
typedef struct {
    uint16_t fr_clk_div; /**< Frame rate = 32768 / fr_clk_div (DS p.22); 512 -> 64 fps, 164 -> 199.8 fps. */
    uint8_t led_pa;      /**< MEAS1 LED driver A (LED1_DRV) current code: 0.125 mA/LSB at led_rge 0 (32 mA FS). */
    uint8_t led_rge;     /**< MEASx_LED_RGE 0..3 (0x22[5:4]). */
    uint8_t adc_rge1;    /**< MEASx_PPG1_ADC_RGE 0..3 = 4/8/16/32 uA full scale (0x22[1:0]). */
    uint8_t adc_rge2;    /**< MEASx_PPG2_ADC_RGE 0..3 (0x22[3:2]). */
    uint8_t tint;        /**< MEASx_TINT 0..3 = 14.6/29.2/58.6/117.1 us (0x21[4:3]). */
    uint8_t n_exp;       /**< Exposures per sample, code 0..7 (0x21[2:0]). */
    uint8_t dac1;        /**< PPG1 DC offset DAC code 0..7 (0x24[2:0]). */
    uint8_t dac2;        /**< PPG2 DC offset DAC code 0..7 (0x24[6:4]). */
    uint8_t alc_dis;     /**< 1 = analog ambient light cancellation off (0x13 bit 4). */
    uint8_t fdm;         /**< 0x22 bit 6: 0 = central difference (CDM), 1 = forward difference (FDM). */
    uint8_t led_settle;  /**< LED settling code 0..3 (0x23[4:3]). */
    uint8_t pd_settle;   /**< PD settling code 0..7 (0x23[7:5]). */
    uint8_t filt;        /**< PPG filter setup register 0x14, raw byte (bit 6 undefined). */
    uint8_t sinc3;       /**< 0x22 bit 7. */
    uint8_t amb;         /**< 1 = MEAS2 direct-ambient channel (4 FIFO samples per frame instead of 2). */
} ppg_cfg_t;

/** Length of a version-2 CMD_PPG_CFG payload ("<BH15B": version 2, fr_clk_div, the 15 byte fields of ppg_cfg_t). */
#define PPG_CFG_V2_LEN 18u

/**
 * @brief Decode a CMD_PPG_CFG payload.
 *
 * Formats: 0 bytes = app_config.h defaults; 5 bytes "<HBBB" fr_clk_div, led_pa, adc_rge (both photodiodes), tint
 * (bring-up format, other fields = defaults); 18 bytes "<BH15B" version 2, fr_clk_div, then the 15 byte fields in
 * the order of ppg_cfg_t.
 *
 * @param p    Payload.
 * @param len  Payload length.
 * @param out  Decoded settings (starts from the defaults).
 * @return 0 on success, -1 for a bad length or version.
 */
int ppg_cfg_decode(const uint8_t *p, uint32_t len, ppg_cfg_t *out);

/**
 * @brief Check every field against its register field width.
 * @return 0 if valid, else the 1-based position of the first bad field in ppg_cfg_t (1 fr_clk_div .. 16 amb).
 */
int ppg_cfg_check(const ppg_cfg_t *c);

/** @brief Fill @p c with the app_config.h defaults. */
void ppg_cfg_defaults(ppg_cfg_t *c);

/**
 * @brief Format the settings as "fr_div=.. led_pa=.. ..." for log lines.
 * @return snprintf() result.
 */
int ppg_cfg_format(char *buf, int n, const ppg_cfg_t *c);

/** @return FIFO samples per frame: 2, or 4 with the ambient channel. */
int ppg_samples_per_frame(const ppg_cfg_t *c);

/**
 * PKT_PPG payload header (20 bytes, packed), followed by n_samples x 3 raw FIFO bytes (DS p.29-30: tag[23:20] +
 * 20-bit two's complement). Packet t_us = TIM2 time of the INTB (FRAME_RDY) falling edge.
 */
typedef struct __attribute__((packed)) {
    uint32_t frame_idx;       /**< Serviced interrupt counter since ppg_start(). */
    uint16_t n_samples;       /**< FIFO samples in this packet, whole frames (2 per frame, 4 with ambient). */
    uint8_t status1;          /**< Register 0x00 read in this service. */
    uint8_t status2;          /**< Register 0x01 (bit 0 LED1_COMPB = LED headroom too low). */
    uint16_t fifo_count;      /**< FIFO_DATA_COUNT before the read. */
    uint8_t ovf;              /**< OVF_COUNTER (samples lost). */
    uint8_t flags;            /**< Bit 0: serviced on level (edge missed); bit 1: I2C error. */
    uint32_t int_t_us;        /**< INTB edge time. */
    uint32_t read_latency_us; /**< INTB edge -> FIFO read complete. */
} ppg_pkt_hdr_t;

/** Active configuration for recordings (boot: app_config.h defaults; changed by CMD_PPG_CFG). */
extern ppg_cfg_t g_ppg_cfg;

/**
 * @brief Check and store new settings in ::g_ppg_cfg.
 * @retval 0  Stored.
 * @retval -1 Invalid field.
 * @retval -2 Refused: the PPG is running (a capture keeps one configuration).
 */
int ppg_set_cfg(const ppg_cfg_t *cfg);

/**
 * @brief Read-only bring-up test: bus levels, I2C2 set-up, address scan, identity, reset values, burst read and the
 *        INTB path; logs "PPG ..." lines. Also performs a soft reset of the AFE.
 * @retval 0  Pass.
 * @retval -1 I2C initialisation failed.
 * @retval -2 No ACK at ::MAX86174_I2C_ADDR7.
 * @retval -3 Identity or register checks failed.
 * @note Initialises I2C2, so it must run before any other PPG function.
 */
int ppg_probe(void);

/**
 * @brief Soft reset and configure the AFE; the chip is left in shutdown (no LED, no frames). Logs "PPG config ...".
 * @retval 0  Configured.
 * @retval -1 I2C error or register read-back mismatch ("PPG config problem ..." names the first bad register).
 * @retval -2 Refused: invalid settings (chip not touched).
 */
int ppg_configure(const ppg_cfg_t *cfg);

/**
 * @brief After ppg_configure(): flush the FIFO and start frames. Logs "PPG started ...".
 * @retval 0  Running.
 * @retval -1 Configuration or start had errors (frames still run; the log line carries the counts).
 * @retval -2 Nothing configured.
 */
int ppg_run(void);

/** @brief ppg_configure() followed by ppg_run(). @return As ppg_run(), or -2 if the settings were refused. */
int ppg_start(const ppg_cfg_t *cfg);

/** @brief Stop: soft reset to power-on defaults (no measurement, LED current 0). */
void ppg_stop(void);

/** @brief Main-loop task: service FRAME_RDY (edge or level) and send a PKT_PPG packet. */
void ppg_poll(void);

/**
 * @brief Status light via a full measurement configuration (slow: ~100 I2C transfers when switching on).
 * @param on     1 = LED on, 0 = off (soft reset).
 * @param led_pa LED1 current code (x 0.125 mA).
 * @return 0 on success.
 * @note Firmware v1 status light, superseded by ppg_light_init() / ppg_light(); not called by the current firmware
 *       (the linker drops it from the image).
 */
int ppg_led(int on, uint8_t led_pa);

/**
 * @brief Prepare the status light: configure the LED measurement once and leave it in shutdown (LED off).
 * @param led_pa LED1 current code (x 0.125 mA).
 * @return 0 on success; afterwards ppg_light() switches the LED with 1-2 register writes.
 */
int ppg_light_init(uint8_t led_pa);

/**
 * @brief Switch the status light (needs ppg_light_init()). 1-2 register writes (~1 ms): safe while the IMU streams.
 * @return 0 on success, -1 if the light is not prepared or on an I2C error.
 */
int ppg_light(int on);

/** @brief EXTI hook for PE15 (INTB), called from HAL_GPIO_EXTI_Callback(): records the frame-ready edge time. */
void ppg_exti(void);
