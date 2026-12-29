/**
 * @file    imu.h
 * @brief   Bosch BMI270 IMU on I2C1 (PB8 SCL, PB9 SDA, INT1 on PB7): accelerometer + gyroscope streaming.
 */
#pragma once
#include <stdint.h>

#define BMI270_I2C_ADDR7 0x68u               /**< BMI2_I2C_PRIM_ADDR (SDO = GND on this board). */
#define IMU_INT_PIN_MASK ((uint16_t)0x0080u) /**< EXTI line mask of PB7 (GPIO_PIN_7). */

/** PKT_IMU payload (28 bytes, packed), one sample per packet. Packet t_us = TIM2 time of the INT1 data-ready edge. */
typedef struct __attribute__((packed)) {
    uint32_t idx;             /**< Sample counter since imu_start(). */
    uint32_t int_t_us;        /**< Data-ready edge time (TIM2). */
    uint32_t sensortime;      /**< BMI270 24-bit sensor time, 39.0625 us/LSB. */
    int16_t data[6];          /**< acc X, Y, Z, gyr X, Y, Z raw; scale = 32768 / range ("IMU started" log line). */
    int16_t temp;             /**< deg C = temp / 512 + 23 (updated every 50 samples). */
    uint8_t flags;            /**< Bit 0: serviced by STATUS poll (INT edge missed); bit 1: I2C error. */
    uint8_t reserved;         /**< 0. */
    uint32_t read_latency_us; /**< Data-ready edge -> data read. */
} imu_pkt_t;

/**
 * @brief Read-only bring-up test: bus levels, I2C1 set-up, address scan, chip ID and sensor time; logs "IMU ...".
 * @retval 0  Pass.
 * @retval -1 I2C initialisation failed.
 * @retval -2 No ACK at ::BMI270_I2C_ADDR7.
 * @retval -3 Wrong chip ID or read error.
 * @note Also initialises I2C1, so it must run before imu_start().
 */
int imu_probe(void);

/**
 * @brief Start streaming: soft reset, config-file load, accelerometer + gyroscope on, INT1 data-ready.
 * @param odr       ODR code for both sensors (bmi2_defs.h, app_config.h APP_IMU_ODR).
 * @param acc_range Accelerometer range code (0..3 = +-2/4/8/16 g).
 * @param gyr_range Gyroscope range code (0..4 = +-2000/1000/500/250/125 deg/s).
 * @return 0 on success, -1 on an I2C error, a failed initialisation or a register read-back mismatch.
 *         Logs "IMU started ...".
 */
int imu_start(uint8_t odr, uint8_t acc_range, uint8_t gyr_range);

/** @brief Stop streaming (soft reset: sensors off). */
void imu_stop(void);

/** @brief Main-loop task: read a new sample (data-ready edge, or STATUS poll if an edge was missed), send PKT_IMU. */
void imu_poll(void);

/** @brief EXTI hook for PB7, called from HAL_GPIO_EXTI_Callback(): records the data-ready edge time. */
void imu_exti(void);

/**
 * Per-sample callback, called from imu_poll() after the sample was queued for USB/flash.
 * @param t_us Data-ready edge time.
 * @param d    Raw acc X, Y, Z, gyr X, Y, Z.
 */
typedef void (*imu_sink_t)(uint32_t t_us, const int16_t d[6]);

/** @brief Register the per-sample callback (used by the tap-gesture detector); NULL = none. */
void imu_set_sink(imu_sink_t sink);

/**
 * @return 1 while streaming.
 * @note Not called by the current firmware (the linker drops it from the image).
 */
int imu_running_now(void);
