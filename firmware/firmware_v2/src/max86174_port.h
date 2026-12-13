#pragma once
#include <stdint.h>
/* I2C transport for the 19-FYP-2023 max86174-stm32 library (see max86174_port.c, lib/max86174-stm32/FYP_CHANGES.md).
   Counters since the last max86174_port_reset(): every library write is read back and compared on the register's
   defined bits. */
typedef struct {
    uint32_t writes;         /* register writes */
    uint32_t io_errors;      /* I2C transfers that failed (NACK / timeout) */
    uint32_t mismatches;     /* read-back differs from the written value on defined bits */
    uint8_t  first_reg, first_wrote, first_read;   /* first mismatch */
} max86174_port_stats_t;

extern max86174_port_stats_t g_max86174_port;
void max86174_port_reset(void);
