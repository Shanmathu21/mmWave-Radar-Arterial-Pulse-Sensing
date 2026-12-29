/**
 * @file    max86174_port.c
 * @brief   I2C transport for the 19-FYP-2023 max86174-stm32 library (see max86174_port.h).
 *
 * The library (lib/max86174-stm32, compiled with MAX86174_EXTERNAL_TRANSPORT) reaches the chip only through the six
 * functions below. Upstream they use SPI, but our board wires the MAX86174A for I2C (FYP_RADAR.pdf PPG sheet:
 * CSB/I2C_SEL = 1V8, ADDR = GND -> 0x6A, I2C2 PB10/PB11 through the TXS0104E). The names keep the library's "spi" so
 * the library compiles unchanged.
 *
 * Every write is read back and compared on the register's defined bits (bits shown "-" in the datasheet register
 * details may read back anything; e.g. 0x15 bits [7:4] read 0x5 on our part, observed 2026-11-22). The masks are
 * the ones the bring-up driver verified against the datasheet register map (DS 19-100999 Rev 1, p.43-84).
 *
 * The library's debug output goes to a UART, and this board has none. The HAL UART header is enabled only for the
 * type, and HAL_UART_Transmit() below discards the text (also safe for the NULL handle we pass).
 */
#include <string.h>
#include "stm32h7xx_hal.h"
#include "max86174.h"
#include "max86174_port.h"
#include "ppg.h"

extern I2C_HandleTypeDef g_ppg_i2c;
max86174_port_stats_t g_max86174_port;

void max86174_port_reset(void)
{
    memset(&g_max86174_port, 0, sizeof g_max86174_port);
}

/**
 * @brief Defined bits of a register for the read-back check.
 * @return Bit mask; 0 = do not check (self-clearing or command bits).
 */
static uint8_t defined_bits(uint8_t reg)
{
    if (reg >= 0x20u && reg <= 0x4Eu) {
        /* MEAS1..MEAS6 blocks: 0x20 + 8 (k-1) + 0..6 */
        static const uint8_t m[8] = {0x4F, 0xDF, 0xFF, 0xF8, 0x77, 0xFF, 0xFF, 0x00};
        return m[(reg - 0x20u) & 7u];
    }
    switch (reg) {
    case 0x09:
    case 0x10:
        return 0x00; /* FIFO flush / status clear self-clear; sync command */
    case 0x11:
        return 0xFE; /* bit 0 RESET self-clears */
    case 0x12:
        return 0x3F;
    case 0x13:
        return 0x1F;
    case 0x14:
        return 0xBF;
    case 0x15:
        return 0x0F;
    case 0x16:
    case 0x17:
        return 0x07;
    case 0x1B:
        return 0x7F;
    case 0x58:
        return 0xFE;
    case 0x59:
        return 0x8F;
    default:
        return 0xFF;
    }
}

/** Library transport: write one register (I2C errors are counted). */
void max86174_spi_write_byte(Max86174 *sensor, uint8_t reg_addr, uint8_t data)
{
    (void)sensor;
    g_max86174_port.writes++;
    if (HAL_I2C_Mem_Write(&g_ppg_i2c, MAX86174_I2C_ADDR7 << 1, reg_addr, I2C_MEMADD_SIZE_8BIT, &data, 1, 20) !=
        HAL_OK) {
        g_max86174_port.io_errors++;
    }
}

/** Library transport: read consecutive registers (zeros on an I2C error, which is counted). */
void max86174_spi_read_bytes(Max86174 *sensor, uint8_t reg_addr, uint8_t *rd_data_buf, uint8_t num_bytes)
{
    (void)sensor;
    if (HAL_I2C_Mem_Read(&g_ppg_i2c, MAX86174_I2C_ADDR7 << 1, reg_addr, I2C_MEMADD_SIZE_8BIT, rd_data_buf, num_bytes,
                         20u + num_bytes / 8u) != HAL_OK) {
        g_max86174_port.io_errors++;
        memset(rd_data_buf, 0, num_bytes);
    }
}

/** Library transport: read one register. */
void max86174_spi_read_byte(Max86174 *sensor, uint8_t reg_addr, uint8_t *rd_data_buf)
{
    max86174_spi_read_bytes(sensor, reg_addr, rd_data_buf, 1);
}

/** Library transport: write one register, read it back and count a mismatch on its defined bits. */
void max86174_spi_write_byte_with_feedback(Max86174 *sensor, uint8_t reg_addr, uint8_t data,
                                           UART_HandleTypeDef *uart_ptr, char *reg_name, uint8_t uart_feedback_flag)
{
    (void)uart_ptr;
    (void)reg_name;
    (void)uart_feedback_flag;
    max86174_spi_write_byte(sensor, reg_addr, data);
    uint8_t m = defined_bits(reg_addr);
    if (!m) {
        return;
    }
    uint8_t r = 0;
    max86174_spi_read_byte(sensor, reg_addr, &r);
    if ((r ^ data) & m) {
        if (g_max86174_port.mismatches == 0) {
            g_max86174_port.first_reg = reg_addr;
            g_max86174_port.first_wrote = data;
            g_max86174_port.first_read = r;
        }
        g_max86174_port.mismatches++;
    }
}

/** Library transport: read-modify-write that clears the bits that are 0 in @p data (register &= data). */
void max86174_spi_update_zeros_of_byte_with_feedback(Max86174 *sensor, uint8_t reg_addr, uint8_t data,
                                                     UART_HandleTypeDef *uart_ptr, char *reg_name,
                                                     uint8_t uart_feedback_flag)
{
    uint8_t cur = 0;
    max86174_spi_read_byte(sensor, reg_addr, &cur);
    max86174_spi_write_byte_with_feedback(sensor, reg_addr, cur & data, uart_ptr, reg_name, uart_feedback_flag);
}

/** Library transport: read-modify-write that sets the bits that are 1 in @p data (register |= data). */
void max86174_spi_update_ones_of_byte_with_feedback(Max86174 *sensor, uint8_t reg_addr, uint8_t data,
                                                    UART_HandleTypeDef *uart_ptr, char *reg_name,
                                                    uint8_t uart_feedback_flag)
{
    uint8_t cur = 0;
    max86174_spi_read_byte(sensor, reg_addr, &cur);
    max86174_spi_write_byte_with_feedback(sensor, reg_addr, cur | data, uart_ptr, reg_name, uart_feedback_flag);
}

/** Replaces the HAL UART driver (not compiled): the library's debug text has nowhere to go on this board. */
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size, uint32_t Timeout)
{
    (void)huart;
    (void)pData;
    (void)Size;
    (void)Timeout;
    return HAL_OK;
}
