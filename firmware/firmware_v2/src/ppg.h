#pragma once
#include <stdint.h>
/* MAX86174A PPG AFE on I2C2 (Stage 6). Datasheet 19-100999 Rev 1. */
#define MAX86174_I2C_ADDR7   0x6Au   /* DS Table 7: ADDR=0 -> write 0xD4 / read 0xD5 (7-bit 0x6A) */

typedef struct {
    uint16_t fr_clk_div;     /* frame rate = 32768 / fr_clk_div (DS p.22); 512 -> 64 fps */
    uint8_t  led_pa;         /* MEAS1_DRVA_PA: LED1 current, 0.125 mA/LSB at LED_RGE=0 (32 mA FS) */
    uint8_t  adc_rge;        /* MEASx_PPGy_ADC_RGE: 0..3 = 4/8/16/32 uA full scale */
    uint8_t  tint;           /* MEASx_TINT: 0..3 = 14.6/29.2/58.6/117.1 us */
} ppg_cfg_t;

/* PKT_PPG payload header (20 B, packed), followed by n_samples * 3 raw FIFO bytes (DS p.29-30:
   tag[23:20] + 20-bit two's complement). Packet t_us = TIM2 time of the INTB (FRAME_RDY) falling edge. */
typedef struct __attribute__((packed)) {
    uint32_t frame_idx;      /* serviced interrupt counter since ppg_start */
    uint16_t n_samples;      /* FIFO samples in this packet (2 per frame: PPG1, PPG2) */
    uint8_t  status1;        /* reg 0x00 read in this service */
    uint8_t  status2;        /* reg 0x01 (bit0 LED1_COMPB = LED headroom too low) */
    uint16_t fifo_count;     /* FIFO_DATA_COUNT before the read */
    uint8_t  ovf;            /* OVF_COUNTER (samples lost) */
    uint8_t  flags;          /* bit0: serviced on level (edge missed), bit1: I2C error */
    uint32_t int_t_us;
    uint32_t read_latency_us;
} ppg_pkt_hdr_t;

extern const ppg_cfg_t PPG_CFG_DEFAULT;
extern ppg_cfg_t g_ppg_cfg;
int  ppg_set_cfg(const ppg_cfg_t *cfg);  /* validate + store; restarts the PPG if running */
int  ppg_probe(void);                    /* read-only bring-up test; logs "PPG ..." lines; 0 = pass */
int  ppg_start(const ppg_cfg_t *cfg);    /* reset + configure + run; logs "PPG started ..." */
void ppg_stop(void);                     /* soft RESET -> POR defaults: no measurement, LED current 0 */
void ppg_poll(void);                     /* main loop: service FRAME_RDY, send PKT_PPG */
int  ppg_led(int on, uint8_t led_pa);    /* status light: LED1 on/off without measurement output */
int  ppg_light_init(uint8_t led_pa);    /* v2 status light: configure once (LED off); then ppg_light() */
int  ppg_light(int on);                 /* v2: 1-2 register writes (~1 ms) - safe to call while the IMU streams */
void ppg_exti(void);                     /* from HAL_GPIO_EXTI_Callback for PE15 */
#define PPG_INT_PIN_MASK  ((uint16_t)0x8000u)   /* GPIO_PIN_15 */
