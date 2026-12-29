/**
 * @file    board.h
 * @brief   FYP_RADAR board pin map for the BGT60TR13C radar.
 *
 * Source: MCU.SchDoc / BGT.SchDoc (FYP_RADAR.pdf dated 2026-10-16). The radar is connected through the level
 * shifters U5 (MCU -> radar) and U6 (radar -> MCU). Pins of the other peripherals are defined in their drivers
 * (ppg.c, imu.c, w25n.c, usbd_conf.c).
 *
 * | MCU pin | Function      | Path                      | Radar pin |
 * |---------|---------------|---------------------------|-----------|
 * | PA4     | GPIO (CS)     | SPI_CSN_1 -> U5 2A1       | CS_N (G1) |
 * | PA5     | SPI1_SCK AF5  | -> U5 1A1                 | CLK (B1)  |
 * | PA6     | SPI1_MISO AF5 | <- U6 1A1                 | DO (E1)   |
 * | PA7     | SPI1_MOSI AF5 | -> U5 1A2                 | DI (D1)   |
 * | PB0     | EXTI0 (IRQ)   | IRQ_1 <- U6 1A2           | IRQ (C1)  |
 * | PB1     | GPIO (reset)  | RST_1 -> U5 2A2           | DIO3/RST (F1) |
 * | PB2     | GPIO (OE)     | RADAR_OE, active low on U5/U6 1OE/2OE, R3 10k pull-up | - |
 */
#pragma once
#include "stm32h7xx_hal.h"

/* SPI1, mode 0, software chip select */
#define RADAR_SPI      SPI1
#define RADAR_SPI_AF   GPIO_AF5_SPI1
#define RADAR_CS_PORT  GPIOA
#define RADAR_CS_PIN   GPIO_PIN_4
#define RADAR_SCK_PIN  GPIO_PIN_5
#define RADAR_MISO_PIN GPIO_PIN_6
#define RADAR_MOSI_PIN GPIO_PIN_7

/* Interrupt (FIFO filled), reset (DIO3) and level-shifter output enable (active low) */
#define RADAR_IRQ_PORT GPIOB
#define RADAR_IRQ_PIN  GPIO_PIN_0
#define RADAR_RST_PORT GPIOB
#define RADAR_RST_PIN  GPIO_PIN_1
#define RADAR_OE_PORT  GPIOB
#define RADAR_OE_PIN   GPIO_PIN_2
