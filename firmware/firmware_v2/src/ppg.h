#pragma once
#include <stdint.h>
/* MAX86174A PPG AFE on I2C2 (Stage 6). Datasheet 19-100999 Rev 1. Register access through the 19-FYP-2023
   max86174-stm32 library (lib/max86174-stm32) on our I2C transport (max86174_port.c). */
#define MAX86174_I2C_ADDR7   0x6Au   /* DS Table 7: ADDR=0 -> write 0xD4 / read 0xD5 (7-bit 0x6A) */

/* Every field is a register code; app_config.h APP_PPG_* holds the boot defaults. MEAS1 = green LED1, PD1->PPG1,
   PD2->PPG2. With amb = 1, MEAS2 measures the same photodiodes with direct ambient (LED off) using the same
   TINT / exposures / ranges / settling / DAC / method. */
typedef struct {
    uint16_t fr_clk_div;     /* frame rate = 32768 / fr_clk_div (DS p.22); 512 -> 64 fps, 164 -> 199.8 fps */
    uint8_t  led_pa;         /* MEAS1 LED driver A (LED1_DRV) current code: 0.125 mA/LSB at led_rge 0 (32 mA FS) */
    uint8_t  led_rge;        /* MEASx_LED_RGE 0..3 (0x22[5:4]) */
    uint8_t  adc_rge1;       /* MEASx_PPG1_ADC_RGE 0..3 = 4/8/16/32 uA full scale (0x22[1:0]) */
    uint8_t  adc_rge2;       /* MEASx_PPG2_ADC_RGE 0..3 (0x22[3:2]) */
    uint8_t  tint;           /* MEASx_TINT 0..3 = 14.6/29.2/58.6/117.1 us (0x21[4:3]) */
    uint8_t  n_exp;          /* exposures per sample code 0..7 (0x21[2:0]) */
    uint8_t  dac1, dac2;     /* DC offset DAC codes 0..7 for PPG1 (0x24[2:0]) / PPG2 (0x24[6:4]) */
    uint8_t  alc_dis;        /* 1 = analog ambient light cancellation off (0x13 bit 4) */
    uint8_t  fdm;            /* 0x22 bit 6: 0 = central difference (CDM), 1 = forward difference (FDM) */
    uint8_t  led_settle;     /* 0..3 (0x23[4:3]) */
    uint8_t  pd_settle;      /* 0..7 (0x23[7:5]) */
    uint8_t  filt;           /* PPG filter setup 0x14, raw byte (bit 6 undefined) */
    uint8_t  sinc3;          /* 0x22 bit 7 */
    uint8_t  amb;            /* 1 = MEAS2 direct ambient channel (4 FIFO samples per frame instead of 2) */
} ppg_cfg_t;

/* CMD_PPG_CFG payloads (cmd.c): 0 B = back to the app_config.h defaults; 5 B "<HBBB" fr_clk_div, led_pa, adc_rge
   (both PDs), tint (bring-up format, rest = defaults); 18 B "<BH15B" version 2, fr_clk_div, then the 15 byte
   fields in the order of ppg_cfg_t above. */
#define PPG_CFG_V2_LEN 18u
int  ppg_cfg_decode(const uint8_t *p, uint32_t len, ppg_cfg_t *out);   /* 0 ok, -1 bad length/version */
int  ppg_cfg_check(const ppg_cfg_t *c);   /* 0 ok, else the bad field: 1-based position in ppg_cfg_t (1 fr_clk_div .. 16 amb) */
void ppg_cfg_defaults(ppg_cfg_t *c);                                    /* app_config.h values */
int  ppg_cfg_format(char *buf, int n, const ppg_cfg_t *c);              /* "fr_div=.. led_pa=.. ..." for logs */
int  ppg_samples_per_frame(const ppg_cfg_t *c);                         /* 2, or 4 with the ambient channel */

/* PKT_PPG payload header (20 B, packed), followed by n_samples * 3 raw FIFO bytes (DS p.29-30:
   tag[23:20] + 20-bit two's complement). Packet t_us = TIM2 time of the INTB (FRAME_RDY) falling edge. */
typedef struct __attribute__((packed)) {
    uint32_t frame_idx;      /* serviced interrupt counter since ppg_start */
    uint16_t n_samples;      /* FIFO samples in this packet, whole frames (2 per frame, 4 with the ambient channel) */
    uint8_t  status1;        /* reg 0x00 read in this service */
    uint8_t  status2;        /* reg 0x01 (bit0 LED1_COMPB = LED headroom too low) */
    uint16_t fifo_count;     /* FIFO_DATA_COUNT before the read */
    uint8_t  ovf;            /* OVF_COUNTER (samples lost) */
    uint8_t  flags;          /* bit0: serviced on level (edge missed), bit1: I2C error */
    uint32_t int_t_us;
    uint32_t read_latency_us;
} ppg_pkt_hdr_t;

extern ppg_cfg_t g_ppg_cfg;              /* active configuration for recordings (boot: app_config.h defaults) */
int  ppg_set_cfg(const ppg_cfg_t *cfg);  /* check + store (refused while the PPG runs); 0 = ok */
int  ppg_probe(void);                    /* read-only bring-up test; logs "PPG ..." lines; 0 = pass */
int  ppg_configure(const ppg_cfg_t *cfg);/* RESET + configure, chip left in shutdown (no LED, no frames); logs "PPG config ...".
                                            0 ok, -1 I2C error / read-back mismatch ("PPG config problem ..."), -2 refused */
int  ppg_run(void);                      /* after ppg_configure: flush FIFO, start frames; logs "PPG started ..."; -2 = nothing configured */
int  ppg_start(const ppg_cfg_t *cfg);    /* ppg_configure + ppg_run */
void ppg_stop(void);                     /* soft RESET -> POR defaults: no measurement, LED current 0 */
void ppg_poll(void);                     /* main loop: service FRAME_RDY, send PKT_PPG */
int  ppg_led(int on, uint8_t led_pa);    /* status light: LED1 on/off without measurement output */
int  ppg_light_init(uint8_t led_pa);    /* v2 status light: configure once (LED off); then ppg_light() */
int  ppg_light(int on);                 /* v2: 1-2 register writes (~1 ms) - safe to call while the IMU streams */
void ppg_exti(void);                     /* from HAL_GPIO_EXTI_Callback for PE15 */
#define PPG_INT_PIN_MASK  ((uint16_t)0x8000u)   /* GPIO_PIN_15 */
