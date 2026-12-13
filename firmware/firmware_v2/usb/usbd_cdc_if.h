#pragma once
#include <stdint.h>
#include "usbd_def.h"

extern USBD_HandleTypeDef g_usbd;
extern volatile uint32_t g_cdc_rx_bytes;
extern volatile uint8_t g_cdc_dtr;

int cdc_init(void);
int cdc_ready(void);                           /* configured by host and port opened (DTR) */
int cdc_transmit(uint8_t *buf, uint32_t len);  /* 0 = started, -1 = busy/not ready */
