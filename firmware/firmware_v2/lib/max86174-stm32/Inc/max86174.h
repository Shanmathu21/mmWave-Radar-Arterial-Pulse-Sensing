/*
 * max86174.h
 *
 *  Created on: Feb 26, 2024
 *      Author: supun & dakshina
 */

#ifndef INC_MAX86174_H_
#define INC_MAX86174_H_

#include <stdint.h>
#include "max86174_config.h"
#include MAX86174_HAL_HEADER

#ifdef __cplusplus
extern "C" {
#endif

// structs
typedef struct {
	SPI_HandleTypeDef *spi_ptr;
	GPIO_TypeDef *cs_port;
	uint16_t cs_pin;
} Max86174;

typedef struct {
	uint8_t tag;
	int data;
} Sample;

// status register functions
uint8_t max86174_get_config_status(Max86174 *sensor);
uint8_t max86174_get_fifo_frame_ready_status(Max86174 *sensor);
uint8_t max86174_get_fifo_ready_status(Max86174 *sensor);

// fifo functions
Sample max86174_fifo_read_sample(Max86174 *sensor, uint8_t *fifo_buf_ptr, uint16_t index, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
uint16_t max86174_fifo_read_data(Max86174 *sensor, uint8_t *fifo_buf_ptr, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
uint16_t max86174_fifo_read_num_unread_items_with_pointers(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
uint16_t max86174_fifo_read_num_unread_items(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
uint8_t max86174_fifo_read_overflow_count(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
uint8_t max86174_fifo_read_msb_of_num_unread_items(Max86174 *sensor, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_fifo_write_read_pointer(Max86174 *sensor, uint8_t new_ptr_val, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
uint8_t max86174_fifo_read_read_pointer(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
uint8_t max86174_fifo_read_write_pointer(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_fifo_set_full(Max86174 *sensor, uint8_t full_val, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_fifo_set_mark(Max86174 *sensor, uint8_t fifo_mark, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_fifo_flush(Max86174 *sensor, uint8_t flush, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_fifo_stat_clear(Max86174 *sensor, uint8_t stat_clear, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_fifo_set_full_type(Max86174 *sensor, uint8_t full_type, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_fifo_set_ro(Max86174 *sensor, uint8_t ro, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);

void max86174_set_system_sync(Max86174 *sensor, UART_HandleTypeDef *uart_ptr,uint8_t uart_feedback_flag);

// pin functional configuration
void max86174_set_pin_functional_config(Max86174 *sensor, uint8_t value, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);

// output pin configuration
void max86174_set_output_pin_configuration(Max86174 *sensor, uint8_t value, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);

// part id & revision id read functions
void max86174_read_part_id(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_read_revision_id(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);

// interrupt related functions
void max86174_configure_threshold_1_out_of_range_interrupt_on_int_b(Max86174 *sensor, uint8_t state,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_configure_threshold_2_out_of_range_interrupt_on_int_b(Max86174 *sensor, uint8_t state,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_configure_exposure_out_of_range_interrupt_on_int_b(Max86174 *sensor, uint8_t state,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_configure_alc_overflow_interrupt_on_int_b(Max86174 *sensor, uint8_t state, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_configure_fifo_data_ready_interrupt_on_int_b(Max86174 *sensor, uint8_t state,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_configure_frame_captured_interrupt_on_int_b(Max86174 *sensor, uint8_t state, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_configure_fifo_full_interrupt_on_int_b(Max86174 *sensor, uint8_t state, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);

void max86174_config_invalid_cfg(Max86174 *sensor, uint8_t en, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_config_led4_compb(Max86174 *sensor, uint8_t en, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_config_led3_compb(Max86174 *sensor, uint8_t en, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_config_led2_compb(Max86174 *sensor, uint8_t en, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_config_led1_compb(Max86174 *sensor, uint8_t en, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);

// meas related functions
void max86174_meas_set_led_driver_b_current(Max86174 *sensor, uint8_t meas_num, uint8_t led_current_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_meas_set_led_driver_a_current(Max86174 *sensor, uint8_t meas_num, uint8_t led_current_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_meas_set_offset_current_for_adc_conversion_on_ppg_1(Max86174 *sensor, uint8_t meas_num,
		uint8_t offset_sel, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_meas_set_offset_current_for_adc_conversion_on_ppg_2(Max86174 *sensor, uint8_t meas_num,
		uint8_t offset_sel, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_meas_set_led_settling_time(Max86174 *sensor, uint8_t meas_num, uint8_t settling_time_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_meas_set_pd_settling_time(Max86174 *sensor, uint8_t meas_num, uint8_t settling_time_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_meas_set_ppg_1_positive_full_scale_range(Max86174 *sensor, uint8_t meas_num, uint8_t range_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_meas_set_ppg_2_positive_full_scale_range(Max86174 *sensor, uint8_t meas_num, uint8_t range_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_meas_set_max_led_current(Max86174 *sensor, uint8_t meas_num, uint8_t max_led_current_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_meas_set_alc_method(Max86174 *sensor, uint8_t meas_num, uint8_t alc_method, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_meas_set_second_order_decimation_filter(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_meas_set_sinc3_decimation_filter(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_meas_set_num_exposures_per_measurement(Max86174 *sensor, uint8_t meas_num, uint8_t num_exposure_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_meas_set_adc_integration_time(Max86174 *sensor, uint8_t meas_num, uint8_t int_time_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_meas_set_photodiodes_config(Max86174 *sensor, uint8_t meas_num, uint8_t pd_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_meas_set_led_driver_a_to_ir(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_meas_set_led_driver_a_to_green(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_meas_set_led_driver_a_to_red(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_meas_set_led_driver_b_to_ir(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_meas_set_led_driver_b_to_green(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_meas_set_led_driver_b_to_red(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_meas_enable_direct_ambient_measurement(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_meas_disable_direct_ambient_measurement(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_meas_set_forward_diff_method(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_meas_set_central_diff_method(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);

// global settings
void max86174_set_pd2_bias(Max86174 *sensor, uint8_t bias, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_set_pd1_bias(Max86174 *sensor, uint8_t bias, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_disable_digital_filter_globally(Max86174 *sensor, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_set_iir_filter_globally(Max86174 *sensor, uint8_t cutoff_freq_sel, uint8_t samples_averaged,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_set_decimation_filter_globally(Max86174 *sensor, uint8_t filter_type, uint8_t samples_averaged,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_fine_tune_fr_clock_frequency(Max86174 *sensor, uint8_t shift_freq, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_set_frame_rate(Max86174 *sensor, float frame_rate, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_enable_meas1_settings_for_all_meas(Max86174 *sensor, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_disable_meas1_settings_for_all_meas(Max86174 *sensor, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_enable_collect_raw_data(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_disable_collect_raw_data(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_enable_analog_alc(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_disable_analog_alc(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_enable_measurements(Max86174 *sensor, uint8_t meas_to_enable, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_enable_i2c(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_disable_i2c(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_reset_sensor(Max86174 *sensor);
void max86174_shutdown_sensor(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_start_sensor(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);

void max86174_set_threshold_meas(Max86174 *sensor, uint8_t thresh1_meas, uint8_t thresh2_meas,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_set_threshold_hyst(Max86174 *sensor, uint8_t thresh1_ppg, uint8_t thresh2_ppg, uint8_t time_hyst,
		uint8_t level_hyst, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag);
void max86174_set_ppg_hi_threshold1(Max86174 *sensor, uint8_t thresh1_upper_, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_set_ppg_lo_threshold1(Max86174 *sensor, uint8_t thresh1_lower_, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_set_ppg_hi_threshold2(Max86174 *sensor, uint8_t thresh2_upper_, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);
void max86174_set_ppg_lo_threshold2(Max86174 *sensor, uint8_t thresh2_lower_, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag);

// spi communication function
void max86174_spi_update_zeros_of_byte_with_feedback(Max86174 *sensor, uint8_t reg_addr, uint8_t data,
		UART_HandleTypeDef *uart_ptr, char *reg_name, uint8_t uart_feedback_flag);
void max86174_spi_update_ones_of_byte_with_feedback(Max86174 *sensor, uint8_t reg_addr, uint8_t data,
		UART_HandleTypeDef *uart_ptr, char *reg_name, uint8_t uart_feedback_flag);
void max86174_spi_write_byte_with_feedback(Max86174 *sensor, uint8_t reg_addr, uint8_t data,
		UART_HandleTypeDef *uart_ptr, char *reg_name, uint8_t uart_feedback_flag);
void max86174_spi_write_byte(Max86174 *sensor, uint8_t reg_addr, uint8_t data);
void max86174_spi_read_byte(Max86174 *sensor, uint8_t reg_addr, uint8_t *rd_data_buf);
void max86174_spi_read_bytes(Max86174 *sensor, uint8_t reg_addr, uint8_t *rd_data_buf, uint8_t num_bytes);

#ifdef __cplusplus
}
#endif

#endif /* INC_MAX86174_H_ */
