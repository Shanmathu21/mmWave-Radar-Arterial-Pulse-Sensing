/**
 * @file    max86174_port.h
 * @brief   I2C transport for the 19-FYP-2023 max86174-stm32 library (see max86174_port.c and
 *          lib/max86174-stm32/FYP_CHANGES.md).
 *
 * Every library write is read back and compared on the register's defined bits; the counters below cover the
 * transfers since the last max86174_port_reset().
 */
#pragma once
#include <stdint.h>

/** Transfer statistics since the last max86174_port_reset(). */
typedef struct {
    uint32_t writes;     /**< Register writes. */
    uint32_t io_errors;  /**< I2C transfers that failed (NACK / timeout). */
    uint32_t mismatches; /**< Read-back differs from the written value on defined bits. */
    uint8_t first_reg;   /**< Register of the first mismatch. */
    uint8_t first_wrote; /**< Value written at the first mismatch. */
    uint8_t first_read;  /**< Value read back at the first mismatch. */
} max86174_port_stats_t;

/** Transfer statistics. */
extern max86174_port_stats_t g_max86174_port;

/** @brief Clear ::g_max86174_port. */
void max86174_port_reset(void);
