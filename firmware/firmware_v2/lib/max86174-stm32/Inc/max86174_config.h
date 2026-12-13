/*
 * max86174_config.h
 *
 * Per-project configuration for the MAX86174 driver.
 * Edit the defaults below, or override any of them with a global
 * compiler define (e.g. -DMAX86174_HAL_HEADER=\"stm32l4xx_hal.h\").
 */

#ifndef INC_MAX86174_CONFIG_H_
#define INC_MAX86174_CONFIG_H_

/* STM32 HAL header for your MCU family,
 * e.g. "stm32f4xx_hal.h", "stm32l4xx_hal.h", "stm32g0xx_hal.h", "stm32h7xx_hal.h" */
#ifndef MAX86174_HAL_HEADER
#define MAX86174_HAL_HEADER "stm32f4xx_hal.h"
#endif

/* Size in bytes of the FIFO buffer passed to the fifo functions
 * (3 bytes per sample). The library and the application must be
 * compiled with the same value. */
#ifndef FIFO_LEN
#define FIFO_LEN (256*3)
#endif

/* Timeout in ms for each HAL SPI transfer */
#ifndef SPI_TIMEOUT
#define SPI_TIMEOUT 2
#endif

#endif /* INC_MAX86174_CONFIG_H_ */
