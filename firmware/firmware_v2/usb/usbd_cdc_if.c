/**
 * @file    usbd_cdc_if.c
 * @brief   USB CDC-ACM interface (see usbd_cdc_if.h).
 *
 * Device -> host streaming for transport.c, host -> device commands for cmd.c.
 * Based on stm32-mw-usb-device Class/CDC/Src/usbd_cdc_if_template.c (ST SLA0044).
 */
#include "cmd.h"
#include "usbd_cdc_if.h"
#include "usbd_core.h"
#include "usbd_desc.h"
#include "usbd_cdc.h"
#include "transport.h"

USBD_HandleTypeDef g_usbd;
static uint8_t rx_buf[CDC_DATA_FS_MAX_PACKET_SIZE];
static USBD_CDC_LineCodingTypeDef line = {115200, 0, 0, 8}; /**< reported back to the host; not used otherwise */
volatile uint32_t g_cdc_rx_bytes;
volatile uint8_t g_cdc_dtr; /**< host opened the port (DTR set) */

/** CDC class callback: interface initialised. */
static int8_t if_init(void)
{
    USBD_CDC_SetRxBuffer(&g_usbd, rx_buf);
    return USBD_OK;
}

/** CDC class callback: interface de-initialised. */
static int8_t if_deinit(void)
{
    return USBD_OK;
}

/** CDC class callback: class requests (line coding, control line state). */
static int8_t if_control(uint8_t cmd, uint8_t *pbuf, uint16_t len)
{
    (void)len;
    switch (cmd) {
    case CDC_SET_LINE_CODING:
        line.bitrate =
            (uint32_t)pbuf[0] | ((uint32_t)pbuf[1] << 8) | ((uint32_t)pbuf[2] << 16) | ((uint32_t)pbuf[3] << 24);
        line.format = pbuf[4];
        line.paritytype = pbuf[5];
        line.datatype = pbuf[6];
        break;
    case CDC_GET_LINE_CODING:
        pbuf[0] = (uint8_t)line.bitrate;
        pbuf[1] = (uint8_t)(line.bitrate >> 8);
        pbuf[2] = (uint8_t)(line.bitrate >> 16);
        pbuf[3] = (uint8_t)(line.bitrate >> 24);
        pbuf[4] = line.format;
        pbuf[5] = line.paritytype;
        pbuf[6] = line.datatype;
        break;
    case CDC_SET_CONTROL_LINE_STATE: {
        USBD_SetupReqTypedef *req = (USBD_SetupReqTypedef *)pbuf;
        g_cdc_dtr = (req->wValue & 0x0001U) ? 1U : 0U;
        break;
    }
    default:
        break;
    }
    return USBD_OK;
}

/** CDC class callback: OUT data received (USB interrupt); passed to the command parser. */
static int8_t if_receive(uint8_t *buf, uint32_t *len)
{
    g_cdc_rx_bytes += *len;
    cmd_rx(buf, *len); /* host -> device commands (cmd.c) */
    USBD_CDC_SetRxBuffer(&g_usbd, rx_buf);
    USBD_CDC_ReceivePacket(&g_usbd);
    return USBD_OK;
}

/** CDC class callback: IN transfer complete (USB interrupt). */
static int8_t if_tx_cplt(uint8_t *buf, uint32_t *len, uint8_t ep)
{
    (void)buf;
    (void)len;
    (void)ep;
    transport_tx_done();
    return USBD_OK;
}

static USBD_CDC_ItfTypeDef fops = {if_init, if_deinit, if_control, if_receive, if_tx_cplt};

int cdc_init(void)
{
    if (USBD_Init(&g_usbd, &Class_Desc, DEVICE_FS) != USBD_OK) {
        return -1;
    }
    if (USBD_RegisterClass(&g_usbd, USBD_CDC_CLASS) != USBD_OK) {
        return -2;
    }
    if (USBD_CDC_RegisterInterface(&g_usbd, &fops) != USBD_OK) {
        return -3;
    }
    if (USBD_Start(&g_usbd) != USBD_OK) {
        return -4;
    }
    return 0;
}

int cdc_ready(void)
{
    return g_usbd.dev_state == USBD_STATE_CONFIGURED && g_cdc_dtr;
}

int cdc_transmit(uint8_t *buf, uint32_t len)
{
    USBD_CDC_HandleTypeDef *h = (USBD_CDC_HandleTypeDef *)g_usbd.pClassData;
    if (h == NULL || h->TxState != 0U) {
        return -1;
    }
    USBD_CDC_SetTxBuffer(&g_usbd, buf, len);
    return USBD_CDC_TransmitPacket(&g_usbd) == USBD_OK ? 0 : -1;
}
