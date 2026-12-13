/*
 * max86174.c
 *
 *  Created on: Feb 26, 2024
 *      Author: supun & dakshina
 */
#include "max86174.h"

#include <stdio.h>

/* ============ register addresses ====================== */

// status registers
static const uint8_t status_1_reg_addr = 0x00;
static const uint8_t status_2_reg_addr = 0x01;

// fifo registers
static const uint8_t fifo_write_ptr_reg_addr = 0x03;
static const uint8_t fifo_read_ptr_reg_addr = 0x04;
static const uint8_t fifo_counter_1_reg_addr = 0x05;
static const uint8_t fifo_counter_2_reg_addr = 0x06;
static const uint8_t fifo_data_reg_addr = 0x07;
static const uint8_t fifo_configuration_1_reg_addr = 0x08;
static const uint8_t fifo_configuration_2_reg_addr = 0x09;
static const uint8_t system_sync_reg_addr = 0x10;

// register addresses
static const uint8_t system_config_1_reg_addr = 0x11;
static const uint8_t system_config_2_reg_addr = 0x12;
static const uint8_t system_config_3_reg_addr = 0x13;
static const uint8_t ppg_filter_setup_reg_addr = 0x14;
static const uint8_t pd_bias_reg_addr = 0x15;
static const uint8_t pin_functional_config_reg_addr = 0x16;
static const uint8_t output_pin_config_reg_addr = 0x17;

// PPG Frame Rate Clock registers
static const uint8_t fr_clock_frequency_select_reg_addr = 0x1A;
static const uint8_t fr_clock_divider_msbs_reg_addr = 0x1B;
static const uint8_t fr_clock_divider_lsbs_reg_addr = 0x1C;

// meas 1 registers
static const uint8_t meas1_selects_reg_addr = 0x20;
static const uint8_t meas1_config_1_reg_addr = 0x21;
static const uint8_t meas1_config_2_reg_addr = 0x22;
static const uint8_t meas1_config_3_reg_addr = 0x23;
static const uint8_t meas1_config_4_reg_addr = 0x24;
static const uint8_t meas1_leda_current_reg_addr = 0x25;
static const uint8_t meas1_ledb_current_reg_addr = 0x26;

// meas 2 registers
static const uint8_t meas2_selects_reg_addr = 0x28;
static const uint8_t meas2_config_1_reg_addr = 0x29;
static const uint8_t meas2_config_2_reg_addr = 0x2A;
static const uint8_t meas2_config_3_reg_addr = 0x2B;
static const uint8_t meas2_config_4_reg_addr = 0x2C;
static const uint8_t meas2_leda_current_reg_addr = 0x2D;
static const uint8_t meas2_ledb_current_reg_addr = 0x2E;

// meas 3 registers
static const uint8_t meas3_selects_reg_addr = 0x30;
static const uint8_t meas3_config_1_reg_addr = 0x31;
static const uint8_t meas3_config_2_reg_addr = 0x32;
static const uint8_t meas3_config_3_reg_addr = 0x33;
static const uint8_t meas3_config_4_reg_addr = 0x34;
static const uint8_t meas3_leda_current_reg_addr = 0x35;
static const uint8_t meas3_ledb_current_reg_addr = 0x36;

// meas 4 registers
static const uint8_t meas4_selects_reg_addr = 0x38;
static const uint8_t meas4_config_1_reg_addr = 0x39;
static const uint8_t meas4_config_2_reg_addr = 0x3A;
static const uint8_t meas4_config_3_reg_addr = 0x3B;
static const uint8_t meas4_config_4_reg_addr = 0x3C;
static const uint8_t meas4_leda_current_reg_addr = 0x3D;
static const uint8_t meas4_ledb_current_reg_addr = 0x3E;

// meas 5 registers
static const uint8_t meas5_selects_reg_addr = 0x40;
static const uint8_t meas5_config_1_reg_addr = 0x41;
static const uint8_t meas5_config_2_reg_addr = 0x42;
static const uint8_t meas5_config_3_reg_addr = 0x43;
static const uint8_t meas5_config_4_reg_addr = 0x44;
static const uint8_t meas5_leda_current_reg_addr = 0x45;
static const uint8_t meas5_ledb_current_reg_addr = 0x46;

// meas 6 registers
static const uint8_t meas6_selects_reg_addr = 0x48;
static const uint8_t meas6_config_1_reg_addr = 0x49;
static const uint8_t meas6_config_2_reg_addr = 0x4A;
static const uint8_t meas6_config_3_reg_addr = 0x4B;
static const uint8_t meas6_config_4_reg_addr = 0x4C;
static const uint8_t meas6_leda_current_reg_addr = 0x4D;
static const uint8_t meas6_ledb_current_reg_addr = 0x4E;

// PPG Threshold Interrupts registers
static const uint8_t threshold_meas_sel_reg_addr = 0x50;
static const uint8_t threshold_hyst_reg_addr = 0x51;
static const uint8_t ppg_hi_thresh1_reg_addr = 0x52;
static const uint8_t ppg_lo_thresh1_reg_addr = 0x53;
static const uint8_t ppg_hi_thresh2_reg_addr = 0x54;
static const uint8_t ppg_lo_thresh2_reg_addr = 0x55;

// interrupt enable registers
static const uint8_t int_en_1_reg_addr = 0x58;
static const uint8_t int_en_2_reg_addr = 0x59;

// part id & revision id registers
static const uint8_t revision_id_reg_addr = 0xFE;
static const uint8_t part_id_reg_addr = 0xFF;

/* ============ functions ====================== */

// returns whether the configuration is valid or not (0: valid, 1: invalid)
uint8_t max86174_get_config_status(Max86174 *sensor){
	uint8_t rd_data;

	max86174_spi_read_byte(sensor, status_2_reg_addr, &rd_data);

	rd_data = (rd_data & 0x80) >> 7;

	return rd_data;
}

// returns whether a new frame is available in the fifo
uint8_t max86174_get_fifo_frame_ready_status(Max86174 *sensor){
	uint8_t rd_data;

	max86174_spi_read_byte(sensor, status_1_reg_addr, &rd_data);

	rd_data = (rd_data & 0x40) >> 6;

	return rd_data;
}

// returns whether new data is available in the fifo
uint8_t max86174_get_fifo_ready_status(Max86174 *sensor){
	uint8_t rd_data;

	max86174_spi_read_byte(sensor, status_1_reg_addr, &rd_data);

	rd_data = (rd_data & 0x20) >> 5;

	return rd_data;
}

// reads a data sample from the fifo_buf
Sample max86174_fifo_read_sample(Max86174 *sensor, uint8_t *fifo_buf_ptr, uint16_t index, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag){
	Sample sample;

	sample.tag = fifo_buf_ptr[(3*index + 0)%(FIFO_LEN)] >> 4;
	sample.data = (0x00 << 24) | ((fifo_buf_ptr[(3*index + 0)%(FIFO_LEN)] & 0x0F) << 16) | (fifo_buf_ptr[(3*index + 1)%(FIFO_LEN)] << 8) | (fifo_buf_ptr[(3*index + 2)%(FIFO_LEN)]);

	// if the data is negative, sign extend the data
	if ((fifo_buf_ptr[(3*index + 0)%(FIFO_LEN)] & 0x08) != 0) {
		sample.data = sample.data | 0xFFF00000;
	}


	if (uart_feedback_flag > 0) {
		char uart_buf[50];
		int uart_len;
		uart_len = sprintf(uart_buf, "FIFO Data: (%d) %d | 0x%02X 0x%02X 0x%02X\r\n", sample.tag, sample.data, fifo_buf_ptr[(3*index + 0)%(FIFO_LEN)], fifo_buf_ptr[(3*index + 1)%(FIFO_LEN)],
				fifo_buf_ptr[(3*index + 2)%(FIFO_LEN)]);
		HAL_UART_Transmit(uart_ptr, (uint8_t*) uart_buf, uart_len, 100);
	}

	return sample;
}

// reads all the available bytes from the fifo and store in the fifo_buf
uint16_t max86174_fifo_read_data(Max86174 *sensor, uint8_t *fifo_buf_ptr, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag){
	uint16_t fifo_count = max86174_fifo_read_num_unread_items_with_pointers(sensor, uart_ptr, uart_feedback_flag);
//	uint16_t fifo_count = max86174_fifo_read_num_unread_items(sensor, uart_ptr, uart_feedback_flag);
	uint8_t ovf_count = max86174_fifo_read_overflow_count(sensor, uart_ptr, uart_feedback_flag);

	if (ovf_count > 0){
		fifo_count = 255;
	}

	max86174_spi_read_bytes(sensor, fifo_data_reg_addr, fifo_buf_ptr, 2*3);
	max86174_fifo_flush(sensor, 1, uart_ptr, 0);

	return fifo_count;
}

// reads the number of unread items in the fifo with pointers
uint16_t max86174_fifo_read_num_unread_items_with_pointers(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag){
	uint8_t rd_ptr = max86174_fifo_read_read_pointer(sensor, uart_ptr, uart_feedback_flag);
	uint8_t wr_ptr = max86174_fifo_read_write_pointer(sensor, uart_ptr, uart_feedback_flag);
	uint8_t fifo_count_msb = max86174_fifo_read_msb_of_num_unread_items(sensor, uart_ptr, uart_feedback_flag);

	uint16_t local_fifo_count;

	if (fifo_count_msb > 0){
		local_fifo_count = 256;
	}
	else{
		local_fifo_count = (wr_ptr >= rd_ptr) ? (wr_ptr - rd_ptr) : (256 - rd_ptr + wr_ptr);
	}

	return local_fifo_count;
}

// reads the number of unread items in the fifo
uint16_t max86174_fifo_read_num_unread_items(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t fifo_count_lsbs, fifo_count_msb;

	max86174_spi_read_byte(sensor, fifo_counter_2_reg_addr, &fifo_count_lsbs);
	fifo_count_msb = max86174_fifo_read_msb_of_num_unread_items(sensor, uart_ptr, uart_feedback_flag);

	uint16_t fifo_count = (fifo_count_msb << 8) | fifo_count_lsbs;


	if (uart_feedback_flag > 0) {
		char uart_buf[50];
		int uart_len;
		uart_len = sprintf(uart_buf, "FIFO Count: %d\r\n", fifo_count);
		HAL_UART_Transmit(uart_ptr, (uint8_t*) uart_buf, uart_len, 100);
	}

	return fifo_count;
}

/* The overflow counter OVF_COUNTER logs the number of samples lost if the FIFO
 * is not read When a complete sample is read from the FIFO, the OVF_COUNTER is
 * reset to zero */
uint8_t max86174_fifo_read_overflow_count(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t rd_data;

	max86174_spi_read_byte(sensor, fifo_counter_1_reg_addr, &rd_data);

	if (uart_feedback_flag > 0) {
		char uart_buf[50];
		int uart_len;
		uart_len = sprintf(uart_buf, "FIFO Counter 1: %d\r\n", rd_data);
		HAL_UART_Transmit(uart_ptr, (uint8_t*) uart_buf, uart_len, 100);
	}

	rd_data = rd_data & 0x7F;

	return rd_data;
}

// reads the most significant bit of the number of items available in the FIFO
// for the host to read.
uint8_t max86174_fifo_read_msb_of_num_unread_items(Max86174 *sensor, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t rd_data;

	max86174_spi_read_byte(sensor, fifo_counter_1_reg_addr, &rd_data);

	if (uart_feedback_flag > 0) {
		char uart_buf[50];
		int uart_len;
		uart_len = sprintf(uart_buf, "FIFO Counter 1: %d\r\n", rd_data);
		HAL_UART_Transmit(uart_ptr, (uint8_t*) uart_buf, uart_len, 100);
	}

	rd_data = rd_data >> 7;

	return rd_data;
}

// writes the given value to the fifo read pointer
void max86174_fifo_write_read_pointer(Max86174 *sensor, uint8_t new_ptr_val, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	max86174_spi_write_byte_with_feedback(sensor, fifo_read_ptr_reg_addr, new_ptr_val, uart_ptr, "FIFO Read Pointer",
			uart_feedback_flag);
}

/* reads the read pointer of the fifo
 * FIFO_RD_PTR points to the FIFO location from which the next sample is to be
 * read using the serial interface. This pointer advances each time a sample is
 * read from the circular FIFO. */
uint8_t max86174_fifo_read_read_pointer(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t rd_data;

	max86174_spi_read_byte(sensor, fifo_read_ptr_reg_addr, &rd_data);

	if (uart_feedback_flag > 0) {
		char uart_buf[50];
		int uart_len;
		uart_len = sprintf(uart_buf, "FIFO Read Pointer: %d\r\n", rd_data);
		HAL_UART_Transmit(uart_ptr, (uint8_t*) uart_buf, uart_len, 100);
	}

	return rd_data;
}

/* reads the write pointer of the fifo
 * This pointer advances for each sample pushed on to the circular FIFO.
 * The write pointer wraps around to count 0x00 as the next FIFO location after
 * count 0xFF.*/
uint8_t max86174_fifo_read_write_pointer(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t rd_data;

	max86174_spi_read_byte(sensor, fifo_write_ptr_reg_addr, &rd_data);

	if (uart_feedback_flag > 0) {
		char uart_buf[50];
		int uart_len;
		uart_len = sprintf(uart_buf, "FIFO Write Pointer: %d\r\n", rd_data);
		HAL_UART_Transmit(uart_ptr, (uint8_t*) uart_buf, uart_len, 100);
	}

	return rd_data;
}

// FIFO_A_FULL sets the high watermark for the FIFO and determines when the
// status bit A_FULL[7](0x00) is asserted.
void max86174_fifo_set_full(Max86174 *sensor, uint8_t full_val, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	max86174_spi_write_byte_with_feedback(sensor, fifo_configuration_1_reg_addr, full_val, uart_ptr,
			"FIFO Configuration 1", uart_feedback_flag);
}

// When FIFO_MARK is set to 1, a marker tag is pushed to the FIFO. FIFO_MARK is
// a self-clearing bit. The marker tag is useful for differentiating the data in
// the FIFO before and after the tag.
void max86174_fifo_set_mark(Max86174 *sensor, uint8_t fifo_mark, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, fifo_configuration_2_reg_addr, &cur_reg_val);

	new_reg_val = (cur_reg_val & 0x1E) | (fifo_mark << 5);

	max86174_spi_write_byte_with_feedback(sensor, fifo_configuration_2_reg_addr, new_reg_val, uart_ptr,
			"FIFO Configuration 2", uart_feedback_flag);
}

// Flushes the FIFO
void max86174_fifo_flush(Max86174 *sensor, uint8_t flush, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, fifo_configuration_2_reg_addr, &cur_reg_val);

	new_reg_val = (cur_reg_val & 0x2E) | (flush << 4);

	max86174_spi_write_byte(sensor, fifo_configuration_2_reg_addr, new_reg_val);
}

// Clears the status bits A_FULL[7](0x00), FRAME_RDY[6](0x00), and
// FIFO_DATA_RDY[5](0x00) and their corresponding interrupts
void max86174_fifo_stat_clear(Max86174 *sensor, uint8_t stat_clear, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, fifo_configuration_2_reg_addr, &cur_reg_val);

	new_reg_val = (cur_reg_val & 0x36) | (stat_clear << 3);

	max86174_spi_write_byte_with_feedback(sensor, fifo_configuration_2_reg_addr, new_reg_val, uart_ptr,
			"FIFO Configuration 2", uart_feedback_flag);
}

// A_FULL_TYPE defines the behavior of the status bit A_FULL[7](0x00) and its
// corresponding interrupt.
void max86174_fifo_set_full_type(Max86174 *sensor, uint8_t full_type, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, fifo_configuration_2_reg_addr, &cur_reg_val);

	new_reg_val = (cur_reg_val & 0x3A) | (full_type << 2);

	max86174_spi_write_byte_with_feedback(sensor, fifo_configuration_2_reg_addr, new_reg_val, uart_ptr,
			"FIFO Configuration 2", uart_feedback_flag);
}

// FIFO_RO bit controls the behavior of the FIFO when the FIFO becomes
// completely filled with data.
void max86174_fifo_set_ro(Max86174 *sensor, uint8_t ro, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, fifo_configuration_2_reg_addr, &cur_reg_val);

	new_reg_val = (cur_reg_val & 0x3C) | (ro << 1);

	max86174_spi_write_byte_with_feedback(sensor, fifo_configuration_2_reg_addr, new_reg_val, uart_ptr,
			"FIFO Configuration 2", uart_feedback_flag);
}

// Set the system sync
void max86174_set_system_sync(Max86174 *sensor, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	max86174_spi_write_byte_with_feedback(sensor, system_sync_reg_addr, 0x40, uart_ptr, "System Sync",
			uart_feedback_flag);
}


// Set pin functional configurations
void max86174_set_pin_functional_config(Max86174 *sensor, uint8_t value, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag){
	max86174_spi_write_byte_with_feedback(sensor, pin_functional_config_reg_addr, value, uart_ptr,
			"Pin Functional Configuration", uart_feedback_flag);
}

// Set output pin configurations
void max86174_set_output_pin_configuration(Max86174 *sensor, uint8_t value, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag){
	max86174_spi_write_byte_with_feedback(sensor, output_pin_config_reg_addr, value, uart_ptr,
			"Output Pin Configuration", uart_feedback_flag);
}

// reads the revision id of the sensor
void max86174_read_revision_id(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t rd_data;
	char uart_buf[50];
	int uart_len;

	max86174_spi_read_byte(sensor, revision_id_reg_addr, &rd_data);

	uart_len = sprintf(uart_buf, "Revision ID: %d\r\n", rd_data);
	HAL_UART_Transmit(uart_ptr, (uint8_t*) uart_buf, uart_len, 100);
}

// reads the part id of the sensor
void max86174_read_part_id(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t rd_data;
	char uart_buf[50];
	int uart_len;

	max86174_spi_read_byte(sensor, part_id_reg_addr, &rd_data);

	uart_len = sprintf(uart_buf, "Part ID: 0x%02X\r\n", rd_data);
	HAL_UART_Transmit(uart_ptr, (uint8_t*) uart_buf, uart_len, 100);
}

// configure the int b to fire when the selected threshold 1 meas exposure
// goes out of the threshold 1 values
void max86174_configure_threshold_1_out_of_range_interrupt_on_int_b(Max86174 *sensor, uint8_t state,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, int_en_1_reg_addr, &cur_reg_val);

	cur_reg_val = cur_reg_val & 0xFC;
	new_reg_val = cur_reg_val | (state << 1);

	max86174_spi_write_byte_with_feedback(sensor, int_en_1_reg_addr, new_reg_val, uart_ptr, "Interrupt Enable 1",
			uart_feedback_flag);
}

// configure the int b to fire when the selected threshold 2 meas exposure
// goes out of the threshold 2 values
void max86174_configure_threshold_2_out_of_range_interrupt_on_int_b(Max86174 *sensor, uint8_t state,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, int_en_1_reg_addr, &cur_reg_val);

	cur_reg_val = cur_reg_val & 0xFA;
	new_reg_val = cur_reg_val | (state << 2);

	max86174_spi_write_byte_with_feedback(sensor, int_en_1_reg_addr, new_reg_val, uart_ptr, "Interrupt Enable 1",
			uart_feedback_flag);
}

// configure the int b to fire when the exposure of a measurement goes out
// of the specified range
void max86174_configure_exposure_out_of_range_interrupt_on_int_b(Max86174 *sensor, uint8_t state,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, int_en_1_reg_addr, &cur_reg_val);

	cur_reg_val = cur_reg_val & 0xF6;
	new_reg_val = cur_reg_val | (state << 3);

	max86174_spi_write_byte_with_feedback(sensor, int_en_1_reg_addr, new_reg_val, uart_ptr, "Interrupt Enable 1",
			uart_feedback_flag);
}

// configure the int b to fire when the ambient light correction function
// overflows
void max86174_configure_alc_overflow_interrupt_on_int_b(Max86174 *sensor, uint8_t state, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, int_en_1_reg_addr, &cur_reg_val);

	cur_reg_val = cur_reg_val & 0xEE;
	new_reg_val = cur_reg_val | (state << 4);

	max86174_spi_write_byte_with_feedback(sensor, int_en_1_reg_addr, new_reg_val, uart_ptr, "Interrupt Enable 1",
			uart_feedback_flag);
}

// configure the int b to fire when a new fifo data is available
void max86174_configure_fifo_data_ready_interrupt_on_int_b(Max86174 *sensor, uint8_t state,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, int_en_1_reg_addr, &cur_reg_val);

	cur_reg_val = cur_reg_val & 0xDE;
	new_reg_val = cur_reg_val | (state << 5);

	max86174_spi_write_byte_with_feedback(sensor, int_en_1_reg_addr, new_reg_val, uart_ptr, "Interrupt Enable 1",
			uart_feedback_flag);
}

// configure the int b to fire when all the data for a frame is captured and
// stored in fifo
void max86174_configure_frame_captured_interrupt_on_int_b(Max86174 *sensor, uint8_t state, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, int_en_1_reg_addr, &cur_reg_val);

	cur_reg_val = cur_reg_val & 0xBE;
	new_reg_val = cur_reg_val | (state << 6);

	max86174_spi_write_byte_with_feedback(sensor, int_en_1_reg_addr, new_reg_val, uart_ptr, "Interrupt Enable 1",
			uart_feedback_flag);
}

// configure the int b to fire on fifo full condition
void max86174_configure_fifo_full_interrupt_on_int_b(Max86174 *sensor, uint8_t state, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, int_en_1_reg_addr, &cur_reg_val);

	cur_reg_val = cur_reg_val & 0x7E;
	new_reg_val = cur_reg_val | (state << 7);

	max86174_spi_write_byte_with_feedback(sensor, int_en_1_reg_addr, new_reg_val, uart_ptr, "Interrupt Enable 1",
			uart_feedback_flag);
}

// Enables the INVALID_CFG[7] status bit to trigger the INTB output pin.
void max86174_config_invalid_cfg(Max86174 *sensor, uint8_t en, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, int_en_2_reg_addr, &cur_reg_val);

	new_reg_val = (en << 7) | (cur_reg_val & 0x7F);

	max86174_spi_write_byte_with_feedback(sensor, int_en_2_reg_addr, new_reg_val, uart_ptr, "Invalid Configuration",
			uart_feedback_flag);
}

// Enables the LED4_COMPB[3] status bit to trigger the INTB output pin.
void max86174_config_led4_compb(Max86174 *sensor, uint8_t en, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, int_en_2_reg_addr, &cur_reg_val);

	new_reg_val = (en << 3) | (cur_reg_val & 0xF7);

	max86174_spi_write_byte_with_feedback(sensor, int_en_2_reg_addr, new_reg_val, uart_ptr, "LED4 COMPB",
			uart_feedback_flag);
}

// Enables the LED3_COMPB[2 status bit to trigger the INTB output pin.
void max86174_config_led3_compb(Max86174 *sensor, uint8_t en, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, int_en_2_reg_addr, &cur_reg_val);

	new_reg_val = (en << 2) | (cur_reg_val & 0xFB);

	max86174_spi_write_byte_with_feedback(sensor, int_en_2_reg_addr, new_reg_val, uart_ptr, "LED3 COMPB",
			uart_feedback_flag);
}

// Enables the LED2_COMPB[1] status bit to trigger the INTB output pin.
void max86174_config_led2_compb(Max86174 *sensor, uint8_t en, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, int_en_2_reg_addr, &cur_reg_val);

	new_reg_val = (en << 1) | (cur_reg_val & 0xFD);

	max86174_spi_write_byte_with_feedback(sensor, int_en_2_reg_addr, new_reg_val, uart_ptr, "LED2 COMPB",
			uart_feedback_flag);
}

// Enables the LED1_COMPB[0] status bit to trigger the INTB output pin.
void max86174_config_led1_compb(Max86174 *sensor, uint8_t en, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, int_en_2_reg_addr, &cur_reg_val);

	new_reg_val = en | (cur_reg_val & 0xFE);

	max86174_spi_write_byte_with_feedback(sensor, int_en_2_reg_addr, new_reg_val, uart_ptr, "LED1 COMPB",
			uart_feedback_flag);
}

// set the current for LED driver B. The selected led current depend on the
// selected led current range
void max86174_meas_set_led_driver_b_current(Max86174 *sensor, uint8_t meas_num, uint8_t led_current_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	if (meas_num == 1) {
		max86174_spi_write_byte_with_feedback(sensor, meas1_ledb_current_reg_addr, led_current_sel, uart_ptr,
				"MEAS1 LEDA Current", uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_write_byte_with_feedback(sensor, meas2_ledb_current_reg_addr, led_current_sel, uart_ptr,
				"MEAS2 LEDA Current", uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_write_byte_with_feedback(sensor, meas3_ledb_current_reg_addr, led_current_sel, uart_ptr,
				"MEAS3 LEDA Current", uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_write_byte_with_feedback(sensor, meas4_ledb_current_reg_addr, led_current_sel, uart_ptr,
				"MEAS4 LEDA Current", uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_write_byte_with_feedback(sensor, meas5_ledb_current_reg_addr, led_current_sel, uart_ptr,
				"MEAS5 LEDA Current", uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_write_byte_with_feedback(sensor, meas6_ledb_current_reg_addr, led_current_sel, uart_ptr,
				"MEAS6 LEDA Current", uart_feedback_flag);
	}
}

// set the current for LED driver A. The selected led current depend on the
// selected led current range
void max86174_meas_set_led_driver_a_current(Max86174 *sensor, uint8_t meas_num, uint8_t led_current_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	if (meas_num == 1) {
		max86174_spi_write_byte_with_feedback(sensor, meas1_leda_current_reg_addr, led_current_sel, uart_ptr,
				"MEAS1 LEDA Current", uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_write_byte_with_feedback(sensor, meas2_leda_current_reg_addr, led_current_sel, uart_ptr,
				"MEAS2 LEDA Current", uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_write_byte_with_feedback(sensor, meas3_leda_current_reg_addr, led_current_sel, uart_ptr,
				"MEAS3 LEDA Current", uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_write_byte_with_feedback(sensor, meas4_leda_current_reg_addr, led_current_sel, uart_ptr,
				"MEAS4 LEDA Current", uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_write_byte_with_feedback(sensor, meas5_leda_current_reg_addr, led_current_sel, uart_ptr,
				"MEAS5 LEDA Current", uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_write_byte_with_feedback(sensor, meas6_leda_current_reg_addr, led_current_sel, uart_ptr,
				"MEAS6 LEDA Current", uart_feedback_flag);
	}
}

/* set the offset current(uA) added before adc conversion on PPG 1
 * 0x0: 0
 * 0x1: 4
 * 0x2: 8
 * 0x3: 12
 * 0x4: 16
 * 0x5: 20
 * 0x6: 24
 * 0x7: 28*/
void max86174_meas_set_offset_current_for_adc_conversion_on_ppg_1(Max86174 *sensor, uint8_t meas_num,
		uint8_t offset_sel, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (offset_sel > 7) {
		HAL_UART_Transmit(uart_ptr, (uint8_t*) "Invalid offset selection\r\n", 26, 100);
	}

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_config_4_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x70;
		new_reg_val = cur_reg_val | offset_sel;

		max86174_spi_write_byte_with_feedback(sensor, meas1_config_4_reg_addr, new_reg_val, uart_ptr,
				"MEAS1 Configuration 4", uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_config_4_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x70;
		new_reg_val = cur_reg_val | offset_sel;

		max86174_spi_write_byte_with_feedback(sensor, meas2_config_4_reg_addr, new_reg_val, uart_ptr,
				"MEAS2 Configuration 4", uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_config_4_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x70;
		new_reg_val = cur_reg_val | offset_sel;

		max86174_spi_write_byte_with_feedback(sensor, meas3_config_4_reg_addr, new_reg_val, uart_ptr,
				"MEAS3 Configuration 4", uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_config_4_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x70;
		new_reg_val = cur_reg_val | offset_sel;

		max86174_spi_write_byte_with_feedback(sensor, meas4_config_4_reg_addr, new_reg_val, uart_ptr,
				"MEAS4 Configuration 4", uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_config_4_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x70;
		new_reg_val = cur_reg_val | offset_sel;

		max86174_spi_write_byte_with_feedback(sensor, meas5_config_4_reg_addr, new_reg_val, uart_ptr,
				"MEAS5 Configuration 4", uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_config_4_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x70;
		new_reg_val = cur_reg_val | offset_sel;

		max86174_spi_write_byte_with_feedback(sensor, meas6_config_4_reg_addr, new_reg_val, uart_ptr,
				"MEAS6 Configuration 4", uart_feedback_flag);
	}
}

/* set the offset current(uA) added before adc conversion on PPG 2
 * 0x0: 0
 * 0x1: 4
 * 0x2: 8
 * 0x3: 12
 * 0x4: 16
 * 0x5: 20
 * 0x6: 24
 * 0x7: 28*/
void max86174_meas_set_offset_current_for_adc_conversion_on_ppg_2(Max86174 *sensor, uint8_t meas_num,
		uint8_t offset_sel, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (offset_sel > 7) {
		HAL_UART_Transmit(uart_ptr, (uint8_t*) "Invalid offset selection\r\n", 26, 100);
	}

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_config_4_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x07;
		new_reg_val = cur_reg_val | (offset_sel << 4);

		max86174_spi_write_byte_with_feedback(sensor, meas1_config_4_reg_addr, new_reg_val, uart_ptr,
				"MEAS1 Configuration 4", uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_config_4_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x07;
		new_reg_val = cur_reg_val | (offset_sel << 4);

		max86174_spi_write_byte_with_feedback(sensor, meas2_config_4_reg_addr, new_reg_val, uart_ptr,
				"MEAS2 Configuration 4", uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_config_4_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x07;
		new_reg_val = cur_reg_val | (offset_sel << 4);

		max86174_spi_write_byte_with_feedback(sensor, meas3_config_4_reg_addr, new_reg_val, uart_ptr,
				"MEAS3 Configuration 4", uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_config_4_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x07;
		new_reg_val = cur_reg_val | (offset_sel << 4);

		max86174_spi_write_byte_with_feedback(sensor, meas4_config_4_reg_addr, new_reg_val, uart_ptr,
				"MEAS4 Configuration 4", uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_config_4_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x07;
		new_reg_val = cur_reg_val | (offset_sel << 4);

		max86174_spi_write_byte_with_feedback(sensor, meas5_config_4_reg_addr, new_reg_val, uart_ptr,
				"MEAS5 Configuration 4", uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_config_4_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x07;
		new_reg_val = cur_reg_val | (offset_sel << 4);

		max86174_spi_write_byte_with_feedback(sensor, meas6_config_4_reg_addr, new_reg_val, uart_ptr,
				"MEAS6 Configuration 4", uart_feedback_flag);
	}
}

/* set the time(us) between the rising edge of the LED on and the start of
 * ADC conversion 0x0: 8.0 0x1: 12.0 0x2: 16.0 0x3: 24.0*/
void max86174_meas_set_led_settling_time(Max86174 *sensor, uint8_t meas_num, uint8_t settling_time_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (settling_time_sel > 3) {
		HAL_UART_Transmit(uart_ptr, (uint8_t*) "Invalid settling time selection\r\n", 32, 100);
	}

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_config_3_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xE0;
		new_reg_val = cur_reg_val | (settling_time_sel << 3);

		max86174_spi_write_byte_with_feedback(sensor, meas1_config_3_reg_addr, new_reg_val, uart_ptr,
				"MEAS1 Configuration 3", uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_config_3_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xE0;
		new_reg_val = cur_reg_val | (settling_time_sel << 3);

		max86174_spi_write_byte_with_feedback(sensor, meas2_config_3_reg_addr, new_reg_val, uart_ptr,
				"MEAS2 Configuration 3", uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_config_3_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xE0;
		new_reg_val = cur_reg_val | (settling_time_sel << 3);

		max86174_spi_write_byte_with_feedback(sensor, meas3_config_3_reg_addr, new_reg_val, uart_ptr,
				"MEAS3 Configuration 3", uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_config_3_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xE0;
		new_reg_val = cur_reg_val | (settling_time_sel << 3);

		max86174_spi_write_byte_with_feedback(sensor, meas4_config_3_reg_addr, new_reg_val, uart_ptr,
				"MEAS4 Configuration 3", uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_config_3_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xE0;
		new_reg_val = cur_reg_val | (settling_time_sel << 3);

		max86174_spi_write_byte_with_feedback(sensor, meas5_config_3_reg_addr, new_reg_val, uart_ptr,
				"MEAS5 Configuration 3", uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_config_3_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xE0;
		new_reg_val = cur_reg_val | (settling_time_sel << 3);

		max86174_spi_write_byte_with_feedback(sensor, meas6_config_3_reg_addr, new_reg_val, uart_ptr,
				"MEAS6 Configuration 3", uart_feedback_flag);
	}
}

/* set the time(us) between a dark sample and an exposure sample for the
 * meas 0x0: 8.1 0x1: 12.1 0x2: 16.1 0x3: 24.1 0x4: 32.1 0x5: 48.1 0x6: 64.1
 * 0x7: 80.1 */
void max86174_meas_set_pd_settling_time(Max86174 *sensor, uint8_t meas_num, uint8_t settling_time_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (settling_time_sel > 7) {
		HAL_UART_Transmit(uart_ptr, (uint8_t*) "Invalid settling time selection\r\n", 32, 100);
	}

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_config_3_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x18;
		new_reg_val = cur_reg_val | (settling_time_sel << 5);

		max86174_spi_write_byte_with_feedback(sensor, meas1_config_3_reg_addr, new_reg_val, uart_ptr,
				"MEAS1 Configuration 3", uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_config_3_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x18;
		new_reg_val = cur_reg_val | (settling_time_sel << 5);

		max86174_spi_write_byte_with_feedback(sensor, meas2_config_3_reg_addr, new_reg_val, uart_ptr,
				"MEAS2 Configuration 3", uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_config_3_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x18;
		new_reg_val = cur_reg_val | (settling_time_sel << 5);

		max86174_spi_write_byte_with_feedback(sensor, meas3_config_3_reg_addr, new_reg_val, uart_ptr,
				"MEAS3 Configuration 3", uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_config_3_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x18;
		new_reg_val = cur_reg_val | (settling_time_sel << 5);

		max86174_spi_write_byte_with_feedback(sensor, meas4_config_3_reg_addr, new_reg_val, uart_ptr,
				"MEAS4 Configuration 3", uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_config_3_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x18;
		new_reg_val = cur_reg_val | (settling_time_sel << 5);

		max86174_spi_write_byte_with_feedback(sensor, meas5_config_3_reg_addr, new_reg_val, uart_ptr,
				"MEAS5 Configuration 3", uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_config_3_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x18;
		new_reg_val = cur_reg_val | (settling_time_sel << 5);

		max86174_spi_write_byte_with_feedback(sensor, meas6_config_3_reg_addr, new_reg_val, uart_ptr,
				"MEAS6 Configuration 3", uart_feedback_flag);
	}
}

/* set the positive full scale range for ppg 1 on meas
 * 0x0: 4.0
 * 0x1: 8.0
 * 0x2: 16.0
 * 0x3: 32.0  */
void max86174_meas_set_ppg_1_positive_full_scale_range(Max86174 *sensor, uint8_t meas_num, uint8_t range_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (range_sel > 3) {
		HAL_UART_Transmit(uart_ptr, (uint8_t*) "Invalid range selection\r\n", 24, 100);
	}

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xFC;
		new_reg_val = cur_reg_val | range_sel;

		max86174_spi_write_byte_with_feedback(sensor, meas1_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS1 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xFC;
		new_reg_val = cur_reg_val | range_sel;

		max86174_spi_write_byte_with_feedback(sensor, meas2_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS2 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xFC;
		new_reg_val = cur_reg_val | range_sel;

		max86174_spi_write_byte_with_feedback(sensor, meas3_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS3 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xFC;
		new_reg_val = cur_reg_val | range_sel;

		max86174_spi_write_byte_with_feedback(sensor, meas4_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS4 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xFC;
		new_reg_val = cur_reg_val | range_sel;

		max86174_spi_write_byte_with_feedback(sensor, meas5_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS5 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xFC;
		new_reg_val = cur_reg_val | range_sel;

		max86174_spi_write_byte_with_feedback(sensor, meas6_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS6 Configuration 2", uart_feedback_flag);
	}
}

/* set the positive full scale range for ppg 2 on meas
 * 0x0: 4.0
 * 0x1: 8.0
 * 0x2: 16.0
 * 0x3: 32.0  */
void max86174_meas_set_ppg_2_positive_full_scale_range(Max86174 *sensor, uint8_t meas_num, uint8_t range_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (range_sel > 3) {
		HAL_UART_Transmit(uart_ptr, (uint8_t*) "Invalid range selection\r\n", 24, 100);
	}

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xF3;
		new_reg_val = cur_reg_val | (range_sel << 2);

		max86174_spi_write_byte_with_feedback(sensor, meas1_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS1 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xF3;
		new_reg_val = cur_reg_val | (range_sel << 2);

		max86174_spi_write_byte_with_feedback(sensor, meas2_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS2 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xF3;
		new_reg_val = cur_reg_val | (range_sel << 2);

		max86174_spi_write_byte_with_feedback(sensor, meas3_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS3 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xF3;
		new_reg_val = cur_reg_val | (range_sel << 2);

		max86174_spi_write_byte_with_feedback(sensor, meas4_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS4 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xF3;
		new_reg_val = cur_reg_val | (range_sel << 2);

		max86174_spi_write_byte_with_feedback(sensor, meas5_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS5 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xF3;
		new_reg_val = cur_reg_val | (range_sel << 2);

		max86174_spi_write_byte_with_feedback(sensor, meas6_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS6 Configuration 2", uart_feedback_flag);
	}
}

/* set the maximum led current
 * 0x0: 32
 * 0x1: 64
 * 0x2: 96
 * 0x3: 128*/
void max86174_meas_set_max_led_current(Max86174 *sensor, uint8_t meas_num, uint8_t max_led_current_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (max_led_current_sel > 3) {
		HAL_UART_Transmit(uart_ptr, (uint8_t*) "Invalid max LED current selection\r\n", 34, 100);
	}

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xCF;
		new_reg_val = cur_reg_val | (max_led_current_sel << 4);

		max86174_spi_write_byte_with_feedback(sensor, meas1_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS1 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xCF;
		new_reg_val = cur_reg_val | (max_led_current_sel << 4);

		max86174_spi_write_byte_with_feedback(sensor, meas2_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS2 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xCF;
		new_reg_val = cur_reg_val | (max_led_current_sel << 4);

		max86174_spi_write_byte_with_feedback(sensor, meas3_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS3 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xCF;
		new_reg_val = cur_reg_val | (max_led_current_sel << 4);

		max86174_spi_write_byte_with_feedback(sensor, meas4_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS4 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xCF;
		new_reg_val = cur_reg_val | (max_led_current_sel << 4);

		max86174_spi_write_byte_with_feedback(sensor, meas5_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS5 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xCF;
		new_reg_val = cur_reg_val | (max_led_current_sel << 4);

		max86174_spi_write_byte_with_feedback(sensor, meas6_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS6 Configuration 2", uart_feedback_flag);
	}
}

// set the ambient light correction method used for the measurement
void max86174_meas_set_alc_method(Max86174 *sensor, uint8_t meas_num, uint8_t alc_method, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (alc_method > 1) {
		HAL_UART_Transmit(uart_ptr, (uint8_t*) "Invalid ALC method selection\r\n", 29, 100);
	}

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xBF;
		new_reg_val = cur_reg_val | (alc_method << 6);

		max86174_spi_write_byte_with_feedback(sensor, meas1_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS1 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xBF;
		new_reg_val = cur_reg_val | (alc_method << 6);

		max86174_spi_write_byte_with_feedback(sensor, meas2_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS2 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xBF;
		new_reg_val = cur_reg_val | (alc_method << 6);

		max86174_spi_write_byte_with_feedback(sensor, meas3_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS3 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xBF;
		new_reg_val = cur_reg_val | (alc_method << 6);

		max86174_spi_write_byte_with_feedback(sensor, meas4_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS4 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xBF;
		new_reg_val = cur_reg_val | (alc_method << 6);

		max86174_spi_write_byte_with_feedback(sensor, meas5_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS5 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xBF;
		new_reg_val = cur_reg_val | (alc_method << 6);

		max86174_spi_write_byte_with_feedback(sensor, meas6_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS6 Configuration 2", uart_feedback_flag);
	}
}

/* configure local settings for the meas to use the 2nd order decimation
 * filter (global settings should be configured accordingly to activate) */
void max86174_meas_set_second_order_decimation_filter(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (meas_num == 1) {
		// MEASx_TINT set to 3
		max86174_meas_set_adc_integration_time(sensor, 1, 3, uart_ptr, uart_feedback_flag);

		max86174_spi_read_byte(sensor, meas1_config_2_reg_addr, &cur_reg_val);

		new_reg_val = cur_reg_val & 0x7F;

		// MEASx_SINC3_SEL is set to 0
		max86174_spi_write_byte_with_feedback(sensor, meas1_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS1 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 2) {
		// MEASx_TINT set to 3
		max86174_meas_set_adc_integration_time(sensor, 2, 3, uart_ptr, uart_feedback_flag);

		max86174_spi_read_byte(sensor, meas2_config_2_reg_addr, &cur_reg_val);

		new_reg_val = cur_reg_val & 0x7F;

		// MEASx_SINC3_SEL is set to 0
		max86174_spi_write_byte_with_feedback(sensor, meas2_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS2 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 3) {
		// MEASx_TINT set to 3
		max86174_meas_set_adc_integration_time(sensor, 3, 3, uart_ptr, uart_feedback_flag);

		max86174_spi_read_byte(sensor, meas3_config_2_reg_addr, &cur_reg_val);

		new_reg_val = cur_reg_val & 0x7F;

		// MEASx_SINC3_SEL is set to 0
		max86174_spi_write_byte_with_feedback(sensor, meas3_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS3 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 4) {
		// MEASx_TINT set to 3
		max86174_meas_set_adc_integration_time(sensor, 4, 3, uart_ptr, uart_feedback_flag);

		max86174_spi_read_byte(sensor, meas4_config_2_reg_addr, &cur_reg_val);

		new_reg_val = cur_reg_val & 0x7F;

		// MEASx_SINC3_SEL is set to 0
		max86174_spi_write_byte_with_feedback(sensor, meas4_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS4 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 5) {
		// MEASx_TINT set to 3
		max86174_meas_set_adc_integration_time(sensor, 5, 3, uart_ptr, uart_feedback_flag);

		max86174_spi_read_byte(sensor, meas5_config_2_reg_addr, &cur_reg_val);

		new_reg_val = cur_reg_val & 0x7F;

		// MEASx_SINC3_SEL is set to 0
		max86174_spi_write_byte_with_feedback(sensor, meas5_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS5 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 6) {
		// MEASx_TINT set to 3
		max86174_meas_set_adc_integration_time(sensor, 6, 3, uart_ptr, uart_feedback_flag);

		max86174_spi_read_byte(sensor, meas6_config_2_reg_addr, &cur_reg_val);

		new_reg_val = cur_reg_val & 0x7F;

		// MEASx_SINC3_SEL is set to 0
		max86174_spi_write_byte_with_feedback(sensor, meas6_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS6 Configuration 2", uart_feedback_flag);
	}
}

/* configure local settings for the meas to use the SINC3 filter
 * (global settings should be configured accordingly to activate) */
void max86174_meas_set_sinc3_decimation_filter(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (meas_num == 1) {
		// MEASx_TINT set to 3
		max86174_meas_set_adc_integration_time(sensor, 1, 3, uart_ptr, uart_feedback_flag);

		max86174_spi_read_byte(sensor, meas1_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x3F;
		new_reg_val = cur_reg_val | 0x80;

		// MEASx_SINC3_SEL is set to 1, MEASx_FILT_SEL set to 0
		max86174_spi_write_byte_with_feedback(sensor, meas1_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS1 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 2) {
		// MEASx_TINT set to 3
		max86174_meas_set_adc_integration_time(sensor, 2, 3, uart_ptr, uart_feedback_flag);

		max86174_spi_read_byte(sensor, meas2_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x3F;
		new_reg_val = cur_reg_val | 0x80;

		// MEASx_SINC3_SEL is set to 1, MEASx_FILT_SEL set to 0
		max86174_spi_write_byte_with_feedback(sensor, meas2_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS2 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 3) {
		// MEASx_TINT set to 3
		max86174_meas_set_adc_integration_time(sensor, 3, 3, uart_ptr, uart_feedback_flag);

		max86174_spi_read_byte(sensor, meas3_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x3F;
		new_reg_val = cur_reg_val | 0x80;

		// MEASx_SINC3_SEL is set to 1, MEASx_FILT_SEL set to 0
		max86174_spi_write_byte_with_feedback(sensor, meas3_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS3 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 4) {
		// MEASx_TINT set to 3
		max86174_meas_set_adc_integration_time(sensor, 4, 3, uart_ptr, uart_feedback_flag);

		max86174_spi_read_byte(sensor, meas4_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x3F;
		new_reg_val = cur_reg_val | 0x80;

		// MEASx_SINC3_SEL is set to 1, MEASx_FILT_SEL set to 0
		max86174_spi_write_byte_with_feedback(sensor, meas4_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS4 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 5) {
		// MEASx_TINT set to 3
		max86174_meas_set_adc_integration_time(sensor, 5, 3, uart_ptr, uart_feedback_flag);

		max86174_spi_read_byte(sensor, meas5_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x3F;
		new_reg_val = cur_reg_val | 0x80;

		// MEASx_SINC3_SEL is set to 1, MEASx_FILT_SEL set to 0
		max86174_spi_write_byte_with_feedback(sensor, meas5_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS5 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 6) {
		// MEASx_TINT set to 3
		max86174_meas_set_adc_integration_time(sensor, 6, 3, uart_ptr, uart_feedback_flag);

		max86174_spi_read_byte(sensor, meas6_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x3F;
		new_reg_val = cur_reg_val | 0x80;

		// MEASx_SINC3_SEL is set to 1, MEASx_FILT_SEL set to 0
		max86174_spi_write_byte_with_feedback(sensor, meas6_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS6 Configuration 2", uart_feedback_flag);
	}
}

/* set the number of exposures considered for a single measurement to
 * improve the SNR 0x0: 1 0x1: 2 0x2: 4 0x3: 8 0x4: 16 0x5: 32 0x6: 64 0x7:
 * 128 */
void max86174_meas_set_num_exposures_per_measurement(Max86174 *sensor, uint8_t meas_num, uint8_t num_exposure_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (num_exposure_sel > 7) {
		HAL_UART_Transmit(uart_ptr, (uint8_t*) "Invalid number of exposures selection\r\n", 37, 100);
	}

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_config_1_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xD8;
		new_reg_val = cur_reg_val | num_exposure_sel;

		max86174_spi_write_byte_with_feedback(sensor, meas1_config_1_reg_addr, new_reg_val, uart_ptr,
				"MEAS1 Configuration 1", uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_config_1_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xD8;
		new_reg_val = cur_reg_val | num_exposure_sel;

		max86174_spi_write_byte_with_feedback(sensor, meas2_config_1_reg_addr, new_reg_val, uart_ptr,
				"MEAS2 Configuration 1", uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_config_1_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xD8;
		new_reg_val = cur_reg_val | num_exposure_sel;

		max86174_spi_write_byte_with_feedback(sensor, meas3_config_1_reg_addr, new_reg_val, uart_ptr,
				"MEAS3 Configuration 1", uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_config_1_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xD8;
		new_reg_val = cur_reg_val | num_exposure_sel;

		max86174_spi_write_byte_with_feedback(sensor, meas4_config_1_reg_addr, new_reg_val, uart_ptr,
				"MEAS4 Configuration 1", uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_config_1_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xD8;
		new_reg_val = cur_reg_val | num_exposure_sel;

		max86174_spi_write_byte_with_feedback(sensor, meas5_config_1_reg_addr, new_reg_val, uart_ptr,
				"MEAS5 Configuration 1", uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_config_1_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xD8;
		new_reg_val = cur_reg_val | num_exposure_sel;

		max86174_spi_write_byte_with_feedback(sensor, meas6_config_1_reg_addr, new_reg_val, uart_ptr,
				"MEAS6 Configuration 1", uart_feedback_flag);
	}
}

/* set the integration time of ppg adc
 * 0: 14.6 us
 * 1: 29.2 us
 * 2: 58.6 us
 * 3: 117.1 us*/
void max86174_meas_set_adc_integration_time(Max86174 *sensor, uint8_t meas_num, uint8_t int_time_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (int_time_sel > 3) {
		HAL_UART_Transmit(uart_ptr, (uint8_t*) "Invalid integration time selection\r\n", 34, 100);
	}

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_config_1_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xC7;
		new_reg_val = cur_reg_val | (int_time_sel << 3);

		max86174_spi_write_byte_with_feedback(sensor, meas1_config_1_reg_addr, new_reg_val, uart_ptr,
				"MEAS1 Configuration 1", uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_config_1_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xC7;
		new_reg_val = cur_reg_val | (int_time_sel << 3);

		max86174_spi_write_byte_with_feedback(sensor, meas2_config_1_reg_addr, new_reg_val, uart_ptr,
				"MEAS2 Configuration 1", uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_config_1_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xC7;
		new_reg_val = cur_reg_val | (int_time_sel << 3);

		max86174_spi_write_byte_with_feedback(sensor, meas3_config_1_reg_addr, new_reg_val, uart_ptr,
				"MEAS3 Configuration 1", uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_config_1_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xC7;
		new_reg_val = cur_reg_val | (int_time_sel << 3);

		max86174_spi_write_byte_with_feedback(sensor, meas4_config_1_reg_addr, new_reg_val, uart_ptr,
				"MEAS4 Configuration 1", uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_config_1_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xC7;
		new_reg_val = cur_reg_val | (int_time_sel << 3);

		max86174_spi_write_byte_with_feedback(sensor, meas5_config_1_reg_addr, new_reg_val, uart_ptr,
				"MEAS5 Configuration 1", uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_config_1_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xC7;
		new_reg_val = cur_reg_val | (int_time_sel << 3);

		max86174_spi_write_byte_with_feedback(sensor, meas6_config_1_reg_addr, new_reg_val, uart_ptr,
				"MEAS6 Configuration 1", uart_feedback_flag);
	}
}

/* connect photodiodes to PPGs
 * pd_sel
 * 	0: PD1 + PD2 combined and connected to PPG1
 * 	1: PD2 connected to PPG1; PD1 connected to PPG2
 * 	2: PD1 connected to PPG1; PD2 connected to PPG2
 * 	3: PD1 + PD2 combined and connected to PPG2 */
void max86174_meas_set_photodiodes_config(Max86174 *sensor, uint8_t meas_num, uint8_t pd_sel,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (pd_sel > 3) {
		HAL_UART_Transmit(uart_ptr, (uint8_t*) "Invalid PD selection\r\n", 22, 100);
		return;
	}

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_config_1_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x1F;
		new_reg_val = cur_reg_val | (pd_sel << 6);

		max86174_spi_write_byte_with_feedback(sensor, meas1_config_1_reg_addr, new_reg_val, uart_ptr,
				"MEAS1 Configuration 1", uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_config_1_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x1F;
		new_reg_val = cur_reg_val | (pd_sel << 6);

		max86174_spi_write_byte_with_feedback(sensor, meas2_config_1_reg_addr, new_reg_val, uart_ptr,
				"MEAS2 Configuration 1", uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_config_1_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x1F;
		new_reg_val = cur_reg_val | (pd_sel << 6);

		max86174_spi_write_byte_with_feedback(sensor, meas3_config_1_reg_addr, new_reg_val, uart_ptr,
				"MEAS3 Configuration 1", uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_config_1_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x1F;
		new_reg_val = cur_reg_val | (pd_sel << 6);

		max86174_spi_write_byte_with_feedback(sensor, meas4_config_1_reg_addr, new_reg_val, uart_ptr,
				"MEAS4 Configuration 1", uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_config_1_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x1F;
		new_reg_val = cur_reg_val | (pd_sel << 6);

		max86174_spi_write_byte_with_feedback(sensor, meas5_config_1_reg_addr, new_reg_val, uart_ptr,
				"MEAS5 Configuration 1", uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_config_1_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x1F;
		new_reg_val = cur_reg_val | (pd_sel << 6);

		max86174_spi_write_byte_with_feedback(sensor, meas6_config_1_reg_addr, new_reg_val, uart_ptr,
				"MEAS6 Configuration 1", uart_feedback_flag);
	}
}

/*connects the led driver a to the ir led on measx (x = meas_num)
 * LED1_DRV = IR (0)
 * LED2_DRV = Green (1)
 * LED3_DRV = Red (2)
 * */
void max86174_meas_set_led_driver_a_to_ir(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x4C;
		new_reg_val = cur_reg_val | 0x00;

		max86174_spi_write_byte_with_feedback(sensor, meas1_selects_reg_addr, new_reg_val, uart_ptr, "MEAS1 Selects",
				uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x4C;
		new_reg_val = cur_reg_val | 0x00;

		max86174_spi_write_byte_with_feedback(sensor, meas2_selects_reg_addr, new_reg_val, uart_ptr, "MEAS2 Selects",
				uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x4C;
		new_reg_val = cur_reg_val | 0x00;

		max86174_spi_write_byte_with_feedback(sensor, meas3_selects_reg_addr, new_reg_val, uart_ptr, "MEAS3 Selects",
				uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x4C;
		new_reg_val = cur_reg_val | 0x00;

		max86174_spi_write_byte_with_feedback(sensor, meas4_selects_reg_addr, new_reg_val, uart_ptr, "MEAS4 Selects",
				uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x4C;
		new_reg_val = cur_reg_val | 0x00;

		max86174_spi_write_byte_with_feedback(sensor, meas5_selects_reg_addr, new_reg_val, uart_ptr, "MEAS5 Selects",
				uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x4C;
		new_reg_val = cur_reg_val | 0x00;

		max86174_spi_write_byte_with_feedback(sensor, meas6_selects_reg_addr, new_reg_val, uart_ptr, "MEAS6 Selects",
				uart_feedback_flag);
	}
}

// connects the led driver a to the green led on measx (x = meas_num)
void max86174_meas_set_led_driver_a_to_green(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x4C;
		new_reg_val = cur_reg_val | 0x01;

		max86174_spi_write_byte_with_feedback(sensor, meas1_selects_reg_addr, new_reg_val, uart_ptr, "MEAS1 Selects",
				uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x4C;
		new_reg_val = cur_reg_val | 0x01;

		max86174_spi_write_byte_with_feedback(sensor, meas2_selects_reg_addr, new_reg_val, uart_ptr, "MEAS2 Selects",
				uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x4C;
		new_reg_val = cur_reg_val | 0x01;

		max86174_spi_write_byte_with_feedback(sensor, meas3_selects_reg_addr, new_reg_val, uart_ptr, "MEAS3 Selects",
				uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x4C;
		new_reg_val = cur_reg_val | 0x01;

		max86174_spi_write_byte_with_feedback(sensor, meas4_selects_reg_addr, new_reg_val, uart_ptr, "MEAS4 Selects",
				uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x4C;
		new_reg_val = cur_reg_val | 0x01;

		max86174_spi_write_byte_with_feedback(sensor, meas5_selects_reg_addr, new_reg_val, uart_ptr, "MEAS5 Selects",
				uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x4C;
		new_reg_val = cur_reg_val | 0x01;

		max86174_spi_write_byte_with_feedback(sensor, meas6_selects_reg_addr, new_reg_val, uart_ptr, "MEAS6 Selects",
				uart_feedback_flag);
	}
}

// connects the led driver a to the red led on measx (x = meas_num)
void max86174_meas_set_led_driver_a_to_red(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x4C;
		new_reg_val = cur_reg_val | 0x02;

		max86174_spi_write_byte_with_feedback(sensor, meas1_selects_reg_addr, new_reg_val, uart_ptr, "MEAS1 Selects",
				uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x4C;
		new_reg_val = cur_reg_val | 0x02;

		max86174_spi_write_byte_with_feedback(sensor, meas2_selects_reg_addr, new_reg_val, uart_ptr, "MEAS2 Selects",
				uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x4C;
		new_reg_val = cur_reg_val | 0x02;

		max86174_spi_write_byte_with_feedback(sensor, meas3_selects_reg_addr, new_reg_val, uart_ptr, "MEAS3 Selects",
				uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x4C;
		new_reg_val = cur_reg_val | 0x02;

		max86174_spi_write_byte_with_feedback(sensor, meas4_selects_reg_addr, new_reg_val, uart_ptr, "MEAS4 Selects",
				uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x4C;
		new_reg_val = cur_reg_val | 0x02;

		max86174_spi_write_byte_with_feedback(sensor, meas5_selects_reg_addr, new_reg_val, uart_ptr, "MEAS5 Selects",
				uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x4C;
		new_reg_val = cur_reg_val | 0x02;

		max86174_spi_write_byte_with_feedback(sensor, meas6_selects_reg_addr, new_reg_val, uart_ptr, "MEAS6 Selects",
				uart_feedback_flag);
	}
}

/*connects the led driver b to the ir led on measx (x = meas_num)
 * LED1_DRV = IR
 * LED2_DRV = Green
 * LED3_DRV = Red
 * */
void max86174_meas_set_led_driver_b_to_ir(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x43;
		new_reg_val = cur_reg_val | 0x00;

		max86174_spi_write_byte_with_feedback(sensor, meas1_selects_reg_addr, new_reg_val, uart_ptr, "MEAS1 Selects",
				uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x43;
		new_reg_val = cur_reg_val | 0x00;

		max86174_spi_write_byte_with_feedback(sensor, meas2_selects_reg_addr, new_reg_val, uart_ptr, "MEAS2 Selects",
				uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x43;
		new_reg_val = cur_reg_val | 0x00;

		max86174_spi_write_byte_with_feedback(sensor, meas3_selects_reg_addr, new_reg_val, uart_ptr, "MEAS3 Selects",
				uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x43;
		new_reg_val = cur_reg_val | 0x00;

		max86174_spi_write_byte_with_feedback(sensor, meas4_selects_reg_addr, new_reg_val, uart_ptr, "MEAS4 Selects",
				uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x43;
		new_reg_val = cur_reg_val | 0x00;

		max86174_spi_write_byte_with_feedback(sensor, meas5_selects_reg_addr, new_reg_val, uart_ptr, "MEAS5 Selects",
				uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x43;
		new_reg_val = cur_reg_val | 0x00;

		max86174_spi_write_byte_with_feedback(sensor, meas6_selects_reg_addr, new_reg_val, uart_ptr, "MEAS6 Selects",
				uart_feedback_flag);
	}
}

// connects the led driver b to the green led on measx (x = meas_num)
void max86174_meas_set_led_driver_b_to_green(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x43;
		new_reg_val = cur_reg_val | 0x04;

		max86174_spi_write_byte_with_feedback(sensor, meas1_selects_reg_addr, new_reg_val, uart_ptr, "MEAS1 Selects",
				uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x43;
		new_reg_val = cur_reg_val | 0x04;

		max86174_spi_write_byte_with_feedback(sensor, meas2_selects_reg_addr, new_reg_val, uart_ptr, "MEAS2 Selects",
				uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x43;
		new_reg_val = cur_reg_val | 0x04;

		max86174_spi_write_byte_with_feedback(sensor, meas3_selects_reg_addr, new_reg_val, uart_ptr, "MEAS3 Selects",
				uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x43;
		new_reg_val = cur_reg_val | 0x04;

		max86174_spi_write_byte_with_feedback(sensor, meas4_selects_reg_addr, new_reg_val, uart_ptr, "MEAS4 Selects",
				uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x43;
		new_reg_val = cur_reg_val | 0x04;

		max86174_spi_write_byte_with_feedback(sensor, meas5_selects_reg_addr, new_reg_val, uart_ptr, "MEAS5 Selects",
				uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x43;
		new_reg_val = cur_reg_val | 0x04;

		max86174_spi_write_byte_with_feedback(sensor, meas6_selects_reg_addr, new_reg_val, uart_ptr, "MEAS6 Selects",
				uart_feedback_flag);
	}
}

// connects the led driver b to the red led on measx (x = meas_num)
void max86174_meas_set_led_driver_b_to_red(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x43;
		new_reg_val = cur_reg_val | 0x08;

		max86174_spi_write_byte_with_feedback(sensor, meas1_selects_reg_addr, new_reg_val, uart_ptr, "MEAS1 Selects",
				uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x43;
		new_reg_val = cur_reg_val | 0x08;

		max86174_spi_write_byte_with_feedback(sensor, meas2_selects_reg_addr, new_reg_val, uart_ptr, "MEAS2 Selects",
				uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x43;
		new_reg_val = cur_reg_val | 0x08;

		max86174_spi_write_byte_with_feedback(sensor, meas3_selects_reg_addr, new_reg_val, uart_ptr, "MEAS3 Selects",
				uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x43;
		new_reg_val = cur_reg_val | 0x08;

		max86174_spi_write_byte_with_feedback(sensor, meas4_selects_reg_addr, new_reg_val, uart_ptr, "MEAS4 Selects",
				uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x43;
		new_reg_val = cur_reg_val | 0x08;

		max86174_spi_write_byte_with_feedback(sensor, meas5_selects_reg_addr, new_reg_val, uart_ptr, "MEAS5 Selects",
				uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x43;
		new_reg_val = cur_reg_val | 0x08;

		max86174_spi_write_byte_with_feedback(sensor, meas6_selects_reg_addr, new_reg_val, uart_ptr, "MEAS6 Selects",
				uart_feedback_flag);
	}
}

// direct ambient measurement is enabled on meas_num
void max86174_meas_enable_direct_ambient_measurement(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x0F;
		new_reg_val = cur_reg_val | 0x40;

		max86174_spi_write_byte_with_feedback(sensor, meas1_selects_reg_addr, new_reg_val, uart_ptr, "MEAS1 Selects", uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x0F;
		new_reg_val = cur_reg_val | 0x40;

		max86174_spi_write_byte_with_feedback(sensor, meas2_selects_reg_addr, new_reg_val, uart_ptr, "MEAS2 Selects", uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x0F;
		new_reg_val = cur_reg_val | 0x40;

		max86174_spi_write_byte_with_feedback(sensor, meas3_selects_reg_addr, new_reg_val, uart_ptr, "MEAS3 Selects", uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x0F;
		new_reg_val = cur_reg_val | 0x40;

		max86174_spi_write_byte_with_feedback(sensor, meas4_selects_reg_addr, new_reg_val, uart_ptr, "MEAS4 Selects", uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x0F;
		new_reg_val = cur_reg_val | 0x40;

		max86174_spi_write_byte_with_feedback(sensor, meas5_selects_reg_addr, new_reg_val, uart_ptr, "MEAS5 Selects", uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_selects_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0x0F;
		new_reg_val = cur_reg_val | 0x40;

		max86174_spi_write_byte_with_feedback(sensor, meas6_selects_reg_addr, new_reg_val, uart_ptr, "MEAS6 Selects", uart_feedback_flag);
	}
}

// direct ambient measurement is disabled on meas_num
void max86174_meas_disable_direct_ambient_measurement(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_selects_reg_addr, &cur_reg_val);

		new_reg_val = cur_reg_val & 0x0F;

		max86174_spi_write_byte_with_feedback(sensor, meas1_selects_reg_addr, new_reg_val, uart_ptr, "MEAS1 Selects", uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_selects_reg_addr, &cur_reg_val);

		new_reg_val = cur_reg_val & 0x0F;

		max86174_spi_write_byte_with_feedback(sensor, meas2_selects_reg_addr, new_reg_val, uart_ptr, "MEAS2 Selects", uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_selects_reg_addr, &cur_reg_val);

		new_reg_val = cur_reg_val & 0x0F;

		max86174_spi_write_byte_with_feedback(sensor, meas3_selects_reg_addr, new_reg_val, uart_ptr, "MEAS3 Selects", uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_selects_reg_addr, &cur_reg_val);

		new_reg_val = cur_reg_val & 0x0F;

		max86174_spi_write_byte_with_feedback(sensor, meas4_selects_reg_addr, new_reg_val, uart_ptr, "MEAS4 Selects", uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_selects_reg_addr, &cur_reg_val);

		new_reg_val = cur_reg_val & 0x0F;

		max86174_spi_write_byte_with_feedback(sensor, meas5_selects_reg_addr, new_reg_val, uart_ptr, "MEAS5 Selects", uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_selects_reg_addr, &cur_reg_val);

		new_reg_val = cur_reg_val & 0x0F;

		max86174_spi_write_byte_with_feedback(sensor, meas6_selects_reg_addr, new_reg_val, uart_ptr, "MEAS6 Selects", uart_feedback_flag);
	}
}


// enable forward difference method
void max86174_meas_set_forward_diff_method(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xBF;
		new_reg_val = cur_reg_val | 0x40;

		max86174_spi_write_byte_with_feedback(sensor, meas1_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS1 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xBF;
		new_reg_val = cur_reg_val | 0x40;

		max86174_spi_write_byte_with_feedback(sensor, meas2_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS2 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xBF;
		new_reg_val = cur_reg_val | 0x40;

		max86174_spi_write_byte_with_feedback(sensor, meas3_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS3 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xBF;
		new_reg_val = cur_reg_val | 0x40;

		max86174_spi_write_byte_with_feedback(sensor, meas4_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS4 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xBF;
		new_reg_val = cur_reg_val | 0x40;

		max86174_spi_write_byte_with_feedback(sensor, meas5_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS5 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_config_2_reg_addr, &cur_reg_val);

		cur_reg_val = cur_reg_val & 0xBF;
		new_reg_val = cur_reg_val | 0x40;

		max86174_spi_write_byte_with_feedback(sensor, meas6_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS6 Configuration 2", uart_feedback_flag);
	}
}

// enable the central difference method
void max86174_meas_set_central_diff_method(Max86174 *sensor, uint8_t meas_num, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag){
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	if (meas_num == 1) {
		max86174_spi_read_byte(sensor, meas1_config_2_reg_addr, &cur_reg_val);

		new_reg_val = cur_reg_val & 0xBF;

		max86174_spi_write_byte_with_feedback(sensor, meas1_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS1 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 2) {
		max86174_spi_read_byte(sensor, meas2_config_2_reg_addr, &cur_reg_val);

		new_reg_val = cur_reg_val & 0xBF;

		max86174_spi_write_byte_with_feedback(sensor, meas2_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS2 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 3) {
		max86174_spi_read_byte(sensor, meas3_config_2_reg_addr, &cur_reg_val);

		new_reg_val = cur_reg_val & 0xBF;

		max86174_spi_write_byte_with_feedback(sensor, meas3_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS3 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 4) {
		max86174_spi_read_byte(sensor, meas4_config_2_reg_addr, &cur_reg_val);

		new_reg_val = cur_reg_val & 0xBF;

		max86174_spi_write_byte_with_feedback(sensor, meas4_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS4 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 5) {
		max86174_spi_read_byte(sensor, meas5_config_2_reg_addr, &cur_reg_val);

		new_reg_val = cur_reg_val & 0xBF;

		max86174_spi_write_byte_with_feedback(sensor, meas5_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS5 Configuration 2", uart_feedback_flag);
	} else if (meas_num == 6) {
		max86174_spi_read_byte(sensor, meas6_config_2_reg_addr, &cur_reg_val);

		new_reg_val = cur_reg_val & 0xBF;

		max86174_spi_write_byte_with_feedback(sensor, meas6_config_2_reg_addr, new_reg_val, uart_ptr,
				"MEAS6 Configuration 2", uart_feedback_flag);
	}
}

// set the bias of the second photodiode
void max86174_set_pd2_bias(Max86174 *sensor, uint8_t bias, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, pd_bias_reg_addr, &cur_reg_val);

	bias = bias & 0x03;
	cur_reg_val = cur_reg_val & 0x03;
	new_reg_val = cur_reg_val | (bias << 2);

	max86174_spi_write_byte_with_feedback(sensor, pd_bias_reg_addr, new_reg_val, uart_ptr, "Photodiode Bias",
			uart_feedback_flag);
}

// set the bias of the first photodiode
void max86174_set_pd1_bias(Max86174 *sensor, uint8_t bias, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, pd_bias_reg_addr, &cur_reg_val);

	bias = bias & 0x03;
	cur_reg_val = cur_reg_val & 0x0C;
	new_reg_val = cur_reg_val | bias;

	max86174_spi_write_byte_with_feedback(sensor, pd_bias_reg_addr, new_reg_val, uart_ptr, "Photodiode Bias",
			uart_feedback_flag);
}

// disables the digital filter
void max86174_disable_digital_filter_globally(Max86174 *sensor, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	max86174_spi_write_byte_with_feedback(sensor, ppg_filter_setup_reg_addr, 0x00, uart_ptr, "PPG Filter Setup",
			uart_feedback_flag);
}

/* configure the digital filter to be an IIR filter
 * cutoff_freq_sel
 * 	0: fCO = 11.5Hz
 * 	1: fCO = 12.07Hz
 *  */
void max86174_set_iir_filter_globally(Max86174 *sensor, uint8_t cutoff_freq_sel, uint8_t samples_averaged,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	if (samples_averaged < 4 && cutoff_freq_sel < 2) {
		uint8_t reg_val = 0x02 << 4 | 0x01 << 3 | samples_averaged;

		max86174_spi_write_byte_with_feedback(sensor, ppg_filter_setup_reg_addr, reg_val, uart_ptr, "PPG Filter Setup",
				uart_feedback_flag);
	}
}

/* configure to use the digital filter with decimation filters
 * filter type
 * 	0: 3rd order decimation filter
 * 	1: 2nd order decimation filter / SINC3 filter (the choice between the
 * two need to be configured separately for each MEASx)*/
void max86174_set_decimation_filter_globally(Max86174 *sensor, uint8_t filter_type, uint8_t samples_averaged,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	if (samples_averaged < 4) {
		uint8_t reg_val = 0x01 << 4 | samples_averaged;

		if (filter_type == 0) {
			max86174_spi_write_byte_with_feedback(sensor, ppg_filter_setup_reg_addr, reg_val, uart_ptr,
					"PPG Filter Setup", uart_feedback_flag);
		} else if (filter_type == 1) {
			reg_val = reg_val | 0x01 << 7;

			max86174_spi_write_byte_with_feedback(sensor, ppg_filter_setup_reg_addr, reg_val, uart_ptr,
					"PPG Filter Setup", uart_feedback_flag);
		}
	}
}

/* This is used to fine tune the internal 32.768kHz frame-rate clock. This
 * register can be used to compensate the internal oscillator for thermal
 * drift.*/
void max86174_fine_tune_fr_clock_frequency(Max86174 *sensor, uint8_t shift_freq, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	shift_freq = shift_freq & 0x1F;

	max86174_spi_write_byte_with_feedback(sensor, fr_clock_frequency_select_reg_addr, shift_freq, uart_ptr,
			"Shift Frequency", uart_feedback_flag);
}

void max86174_set_frame_rate(Max86174 *sensor, float frame_rate, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint16_t fr_clk_div = 32768 / frame_rate;

	if (fr_clk_div >= 0x7FFF) {
		fr_clk_div = 0x7FFE;
	}

	if (fr_clk_div < 0x0010) {
		fr_clk_div = 0x0010;
	}

	uint8_t fr_clk_div_lsb = fr_clk_div & 0xFF;
	uint8_t fr_clk_div_msb = (fr_clk_div >> 8) & 0xFF;

	max86174_spi_write_byte_with_feedback(sensor, fr_clock_divider_lsbs_reg_addr, fr_clk_div_lsb, uart_ptr,
			"Frame Rate Clock Divider LSB", uart_feedback_flag);
	max86174_spi_write_byte_with_feedback(sensor, fr_clock_divider_msbs_reg_addr, fr_clk_div_msb, uart_ptr,
			"Frame Rate Clock Divider MSB", uart_feedback_flag);
}

// enable all functioning PPG measurements to use the same configuration
// settings defined in MEAS1 setup registers (0x20 to 0x26)
void max86174_enable_meas1_settings_for_all_meas(Max86174 *sensor, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, system_config_3_reg_addr, &cur_reg_val);

	cur_reg_val = cur_reg_val & 0x1E;
	new_reg_val = cur_reg_val | 0x01;

	max86174_spi_write_byte_with_feedback(sensor, system_config_3_reg_addr, new_reg_val, uart_ptr, "System Config 3",
			uart_feedback_flag);
}

// disable all functioning PPG measurements to use the same configuration
// settings defined in MEAS1 setup registers (0x20 to 0x26)
void max86174_disable_meas1_settings_for_all_meas(Max86174 *sensor, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, system_config_3_reg_addr, &cur_reg_val);

	new_reg_val = cur_reg_val & 0x1E;

	max86174_spi_write_byte_with_feedback(sensor, system_config_3_reg_addr, new_reg_val, uart_ptr, "System Config 3",
			uart_feedback_flag);
}

/* enables pushing each ambient conversion and exposure conversion within a
 * PPG measurement separately to the FIFO (this automatically disables
 * digital ambient light cancellation) */
void max86174_enable_collect_raw_data(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, system_config_3_reg_addr, &cur_reg_val);

	cur_reg_val = cur_reg_val & 0x1D;
	new_reg_val = cur_reg_val | 0x02;

	max86174_spi_write_byte_with_feedback(sensor, system_config_3_reg_addr, new_reg_val, uart_ptr, "System Config 3",
			uart_feedback_flag);
}

// disables pushing each ambient conversion and exposure conversion within a
// PPG measurement separately to the FIFO
void max86174_disable_collect_raw_data(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, system_config_3_reg_addr, &cur_reg_val);

	new_reg_val = cur_reg_val & 0x1D;

	max86174_spi_write_byte_with_feedback(sensor, system_config_3_reg_addr, new_reg_val, uart_ptr, "System Config 3",
			uart_feedback_flag);
}

// enables the analog ALC
void max86174_enable_analog_alc(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, system_config_3_reg_addr, &cur_reg_val);

	new_reg_val = cur_reg_val & 0x0F;

	max86174_spi_write_byte_with_feedback(sensor, system_config_3_reg_addr, new_reg_val, uart_ptr, "System Config 3",
			uart_feedback_flag);
}

// disables the analog ALC
void max86174_disable_analog_alc(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, system_config_3_reg_addr, &cur_reg_val);

	cur_reg_val = cur_reg_val & 0x0F;
	new_reg_val = cur_reg_val | 0x10;

	max86174_spi_write_byte_with_feedback(sensor, system_config_3_reg_addr, new_reg_val, uart_ptr, "System Config 3",
			uart_feedback_flag);
}

// enables the measurements inside a single frame (do this after configuring
// PPG MEASx Setup registers)
void max86174_enable_measurements(Max86174 *sensor, uint8_t meas_to_enable, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	max86174_spi_write_byte_with_feedback(sensor, system_config_2_reg_addr, meas_to_enable, uart_ptr, "System Config 2",
			uart_feedback_flag);
}

// enables the I2C interface
void max86174_enable_i2c(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, system_config_1_reg_addr, &cur_reg_val);

	new_reg_val = cur_reg_val & 0x3F;

	max86174_spi_write_byte_with_feedback(sensor, system_config_1_reg_addr, new_reg_val, uart_ptr, "System Config 1", uart_feedback_flag);
}

// disables the I2C interface
void max86174_disable_i2c(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, system_config_1_reg_addr, &cur_reg_val);

	cur_reg_val = cur_reg_val & 0x3F;
	new_reg_val = cur_reg_val | 0x80;

	max86174_spi_write_byte_with_feedback(sensor, system_config_1_reg_addr, new_reg_val, uart_ptr, "System Config 1", uart_feedback_flag);
}

// resets register values to their default values
void max86174_reset_sensor(Max86174 *sensor) {
	max86174_spi_write_byte(sensor, system_config_1_reg_addr, 0x01);
}

// shutdowns the sensor by writing 1 to the SHDN bit of the system configuration 1 register
void max86174_shutdown_sensor(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag){
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, system_config_1_reg_addr, &cur_reg_val);

	cur_reg_val = cur_reg_val & 0xBD;
	new_reg_val = cur_reg_val | 0x02;

	max86174_spi_write_byte_with_feedback(sensor, system_config_1_reg_addr, new_reg_val, uart_ptr, "System Config 1", uart_feedback_flag);
}

// wakes up the sensor by writing 0 to the SHDN bit of the system configuration 1 register
void max86174_start_sensor(Max86174 *sensor, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag){
	uint8_t cur_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, system_config_1_reg_addr, &cur_reg_val);

	new_reg_val = cur_reg_val & 0xBD;

	max86174_spi_write_byte_with_feedback(sensor, system_config_1_reg_addr, new_reg_val, uart_ptr, "System Config 1", uart_feedback_flag);
}

// This enables threshold detect function and selects the PPG measurement
// for the second instance of the threshold function.
void max86174_set_threshold_meas(Max86174 *sensor, uint8_t thresh1_meas, uint8_t thresh2_meas,
		UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t reg_val = (thresh2_meas << 4 | thresh1_meas) & 0x77;

	max86174_spi_write_byte_with_feedback(sensor, threshold_meas_sel_reg_addr, reg_val, uart_ptr, "Threshold Meas Sel",
			uart_feedback_flag);
}

// This sets the threshold and hysteresis values for the threshold detect
// function.
void max86174_set_threshold_hyst(Max86174 *sensor, uint8_t thresh1_ppg, uint8_t thresh2_ppg, uint8_t time_hyst,
		uint8_t level_hyst, UART_HandleTypeDef *uart_ptr, uint8_t uart_feedback_flag) {
	uint8_t reg_val = (thresh2_ppg << 7 | thresh1_ppg << 6 | time_hyst << 3 | level_hyst) & 0xDF;

	max86174_spi_write_byte_with_feedback(sensor, threshold_hyst_reg_addr, reg_val, uart_ptr, "Threshold Hyst",
			uart_feedback_flag);
}

// This defines the upper threshold limit for the threshold 1 detect
// function.
void max86174_set_ppg_hi_threshold1(Max86174 *sensor, uint8_t thresh1_upper_, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	max86174_spi_write_byte_with_feedback(sensor, ppg_hi_thresh1_reg_addr, thresh1_upper_, uart_ptr, "PPG Hi Thresh1",
			uart_feedback_flag);
}

// This defines the lower threshold limit for the threshold 1 detect
// function.
void max86174_set_ppg_lo_threshold1(Max86174 *sensor, uint8_t thresh1_lower_, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	max86174_spi_write_byte_with_feedback(sensor, ppg_lo_thresh1_reg_addr, thresh1_lower_, uart_ptr, "PPG Lo Thresh1",
			uart_feedback_flag);
}

// This defines the upper threshold limit for the threshold 2 detect
// function.
void max86174_set_ppg_hi_threshold2(Max86174 *sensor, uint8_t thresh2_upper_, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	max86174_spi_write_byte_with_feedback(sensor, ppg_hi_thresh2_reg_addr, thresh2_upper_, uart_ptr, "PPG Hi Thresh2",
			uart_feedback_flag);
}

// This defines the lower threshold limit for the threshold 2 detect
// function.
void max86174_set_ppg_lo_threshold2(Max86174 *sensor, uint8_t thresh2_lower_, UART_HandleTypeDef *uart_ptr,
		uint8_t uart_feedback_flag) {
	max86174_spi_write_byte_with_feedback(sensor, ppg_lo_thresh2_reg_addr, thresh2_lower_, uart_ptr, "PPG Lo Thresh2",
			uart_feedback_flag);
}

/* FYP Group 27 change (see FYP_CHANGES.md): the SPI transport below is left out when the application supplies
 * its own register access (our board wires the MAX86174A for I2C). */
#ifndef MAX86174_EXTERNAL_TRANSPORT

// updates zeroes of a byte to a register and reads it back for verification
void max86174_spi_update_zeros_of_byte_with_feedback(Max86174 *sensor, uint8_t reg_addr, uint8_t data,
		UART_HandleTypeDef *uart_ptr, char *reg_name, uint8_t uart_feedback_flag) {
	uint8_t current_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, reg_addr, &current_reg_val);

	new_reg_val = current_reg_val & data;
	max86174_spi_write_byte_with_feedback(sensor, reg_addr, new_reg_val, uart_ptr, reg_name, uart_feedback_flag);
}

// updates ones of a byte to a register and reads it back for verification
void max86174_spi_update_ones_of_byte_with_feedback(Max86174 *sensor, uint8_t reg_addr, uint8_t data,
		UART_HandleTypeDef *uart_ptr, char *reg_name, uint8_t uart_feedback_flag) {
	uint8_t current_reg_val;
	uint8_t new_reg_val;

	max86174_spi_read_byte(sensor, reg_addr, &current_reg_val);

	new_reg_val = current_reg_val | data;
	max86174_spi_write_byte_with_feedback(sensor, reg_addr, new_reg_val, uart_ptr, reg_name, uart_feedback_flag);
}

// writes a byte to a register and reads it back for verification
void max86174_spi_write_byte_with_feedback(Max86174 *sensor, uint8_t reg_addr, uint8_t data,
		UART_HandleTypeDef *uart_ptr, char *reg_name, uint8_t uart_feedback_flag) {
	uint8_t rd_data;
	char uart_buf[100];
	int uart_buf_len;

	max86174_spi_write_byte(sensor, reg_addr, data);

	if (uart_feedback_flag > 0) {
		max86174_spi_read_byte(sensor, reg_addr, &rd_data);

		if (rd_data != data){
			uart_buf_len = sprintf(uart_buf, "[WRITE FAILED] %s: (Expected)0x%02X | (Got)0x%02X\r\n", reg_name, data, rd_data);
			HAL_UART_Transmit(uart_ptr, (uint8_t*) uart_buf, uart_buf_len, 100);
		}
	}
}

// writes a byte to a register
void max86174_spi_write_byte(Max86174 *sensor, uint8_t reg_addr, uint8_t data) {
	uint8_t spi_wr_cmd[3] = { reg_addr, 0x00, data };

	HAL_GPIO_WritePin(sensor->cs_port, sensor->cs_pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(sensor->spi_ptr, spi_wr_cmd, 3, SPI_TIMEOUT);
	HAL_GPIO_WritePin(sensor->cs_port, sensor->cs_pin, GPIO_PIN_SET);
}

// reads a byte from a register
void max86174_spi_read_byte(Max86174 *sensor, uint8_t reg_addr, uint8_t *rd_data_buf) {
	uint8_t spi_rd_cmd[2] = { reg_addr, 0x80 };

	HAL_GPIO_WritePin(sensor->cs_port, sensor->cs_pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(sensor->spi_ptr, spi_rd_cmd, 2, SPI_TIMEOUT);
	HAL_SPI_Receive(sensor->spi_ptr, rd_data_buf, 1, SPI_TIMEOUT);
	HAL_GPIO_WritePin(sensor->cs_port, sensor->cs_pin, GPIO_PIN_SET);
}

// reads a bytes from a register
void max86174_spi_read_bytes(Max86174 *sensor, uint8_t reg_addr, uint8_t *rd_data_buf, uint8_t num_bytes) {
	uint8_t spi_rd_cmd[2] = { reg_addr, 0x80 };

	HAL_GPIO_WritePin(sensor->cs_port, sensor->cs_pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(sensor->spi_ptr, spi_rd_cmd, 2, SPI_TIMEOUT);
	HAL_SPI_Receive(sensor->spi_ptr, rd_data_buf, num_bytes, SPI_TIMEOUT);
	HAL_GPIO_WritePin(sensor->cs_port, sensor->cs_pin, GPIO_PIN_SET);
}

#endif /* MAX86174_EXTERNAL_TRANSPORT */
