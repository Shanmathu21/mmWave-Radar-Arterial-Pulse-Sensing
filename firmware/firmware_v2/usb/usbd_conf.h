/**
 * @file    usbd_conf.h
 * @brief   USB device library configuration (based on stm32-mw-usb-device Core/Inc/usbd_conf_template.h).
 */
#pragma once
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "stm32h7xx_hal.h"

#define USBD_MAX_NUM_INTERFACES       2U /* CDC: communication + data interface */
#define USBD_MAX_NUM_CONFIGURATION    1U
#define USBD_MAX_STR_DESC_SIZ         512U
#define USBD_SELF_POWERED             1U
#define USBD_DEBUG_LEVEL              0U
#define USBD_LPM_ENABLED              0U
#define USBD_CLASS_BOS_ENABLED        0U
#define USBD_CLASS_USER_STRING_DESC   0U
#define USBD_SUPPORT_USER_STRING_DESC 0U

#define DEVICE_FS 0 /* device ID of the OTG2_FS instance */

/* Memory management: one static block for the single CDC class instance (usbd_conf.c) */
#define USBD_malloc (void *)USBD_static_malloc
#define USBD_free   USBD_static_free
#define USBD_memset memset
#define USBD_memcpy memcpy
#define USBD_Delay  HAL_Delay

/* Library debug output disabled (no UART on this board) */
#define USBD_UsrLog(...) \
    do {                 \
    } while (0)
#define USBD_ErrLog(...) \
    do {                 \
    } while (0)
#define USBD_DbgLog(...) \
    do {                 \
    } while (0)

/** @brief Static allocator for the CDC class handle. @return The static block, or NULL if @p size is too big. */
void *USBD_static_malloc(uint32_t size);
/** @brief Static allocator counterpart (does nothing). */
void USBD_static_free(void *p);
