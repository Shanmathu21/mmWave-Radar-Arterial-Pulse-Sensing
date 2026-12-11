#pragma once
#include <stdint.h>
/* BMI270 IMU on I2C1 (PB8 SCL, PB9 SDA, INT1 PB7). */
#define BMI270_I2C_ADDR7  0x68u      /* BMI2_I2C_PRIM_ADDR (SDO = GND on this board) */
int imu_probe(void);                 /* read-only bring-up test; logs "IMU ..." lines; 0 = pass */

/* PKT_IMU payload (packed, 28 B), one sample per packet. Packet t_us = TIM2 time of the INT1 data-ready edge. */
typedef struct __attribute__((packed)) {
    uint32_t idx;            /* sample counter since imu_start */
    uint32_t int_t_us;
    uint32_t sensortime;     /* BMI270 24-bit sensor time, 39.0625 us/LSB */
    int16_t  data[6];        /* acc X,Y,Z, gyr X,Y,Z raw; scale = 32768 / range (range from the "IMU started" log) */
    int16_t  temp;           /* degC = temp/512 + 23 (updated every 50 samples) */
    uint8_t  flags;          /* bit0: serviced by STATUS poll (INT edge missed), bit1: I2C error */
    uint8_t  reserved;
    uint32_t read_latency_us;
} imu_pkt_t;
int  imu_start(uint8_t odr, uint8_t acc_range, uint8_t gyr_range);  /* bmi2_defs.h codes (app_config.h); soft reset,
                             config file load, acc+gyr, INT1 data-ready; logs "IMU started ..." */
void imu_stop(void);         /* soft reset (sensors off) */
void imu_poll(void);         /* main loop */
void imu_exti(void);         /* from HAL_GPIO_EXTI_Callback for PB7 */
#define IMU_INT_PIN_MASK  ((uint16_t)0x0080u)   /* GPIO_PIN_7 */
