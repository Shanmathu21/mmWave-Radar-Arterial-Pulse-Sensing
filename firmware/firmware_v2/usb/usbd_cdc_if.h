/**
 * @file    usbd_cdc_if.h
 * @brief   USB CDC-ACM interface: device -> host packet stream (transport.c) and host -> device commands (cmd.c).
 */
#pragma once
#include <stdint.h>
#include "usbd_def.h"

/** USB device handle. */
extern USBD_HandleTypeDef g_usbd;
/** Bytes received from the host since start-up. */
extern volatile uint32_t g_cdc_rx_bytes;
/** 1 while the host has the port open (DTR set). */
extern volatile uint8_t g_cdc_dtr;

/**
 * @brief Initialise the USB device library with the CDC class and start the device.
 * @return 0 on success; -1 init, -2 class registration, -3 interface registration, -4 start failed.
 */
int cdc_init(void);

/** @return 1 when the device is configured by the host and the port is open (DTR set). */
int cdc_ready(void);

/**
 * @brief Start one IN transfer.
 * @param buf Data (must stay valid until transport_tx_done() is called).
 * @param len Length in bytes.
 * @return 0 if started, -1 if busy or not ready.
 */
int cdc_transmit(uint8_t *buf, uint32_t len);
