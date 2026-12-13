/* FYP_RADAR board pin map (MCU.SchDoc / BGT.SchDoc, FYP_RADAR.pdf dated 2026-10-16). */
#pragma once
#include "stm32h7xx_hal.h"

/* BGT60TR13C via level shifters U5 (MCU->radar) / U6 (radar->MCU) */
#define RADAR_SPI            SPI1
#define RADAR_CS_PORT        GPIOA      /* PA4  SPI_CSN_1 -> U5 2A1 -> CS_N (G1)   GPIO, software CS */
#define RADAR_CS_PIN         GPIO_PIN_4
#define RADAR_SCK_PIN        GPIO_PIN_5 /* PA5  SPI1_SCK  AF5 -> U5 1A1 -> CLK (B1) */
#define RADAR_MISO_PIN       GPIO_PIN_6 /* PA6  SPI1_MISO AF5 <- U6 1A1 <- DO (E1)  */
#define RADAR_MOSI_PIN       GPIO_PIN_7 /* PA7  SPI1_MOSI AF5 -> U5 1A2 -> DI (D1)  */
#define RADAR_SPI_AF         GPIO_AF5_SPI1
#define RADAR_IRQ_PORT       GPIOB      /* PB0  IRQ_1 <- U6 1A2 <- IRQ (C1) */
#define RADAR_IRQ_PIN        GPIO_PIN_0
#define RADAR_RST_PORT       GPIOB      /* PB1  RST_1 -> U5 2A2 -> DIO3/RST (F1) */
#define RADAR_RST_PIN        GPIO_PIN_1
#define RADAR_OE_PORT        GPIOB      /* PB2  RADAR_OE: active LOW on U5/U6 1OE/2OE, R3 10k pull-up */
#define RADAR_OE_PIN         GPIO_PIN_2
