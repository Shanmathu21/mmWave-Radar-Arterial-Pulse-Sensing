/**
 * @file    usbd_conf.c
 * @brief   USB device low-level glue: OTG2_FS (PA11 = DM, PA12 = DP, AF10) <-> ST USB device library.
 *
 * Based on stm32-mw-usb-device Core/Src/usbd_conf_template.c and the HAL PCD driver API.
 * - VBUS sensing is disabled: PA9 is not connected on this board (MCU.SchDoc netlist).
 * - FIFO budget of OTG_FS = 1.25 kB = 320 words (RM0433 §57.11): RX 128 + EP0 32 + EP1 128 + EP2 32 = 320.
 */
#include "usbd_conf.h"
#include "usbd_core.h"
#include "usbd_cdc.h"

PCD_HandleTypeDef hpcd_fs;

/** HAL MSP callback: pins, clock and interrupt of OTG2_FS. */
void HAL_PCD_MspInit(PCD_HandleTypeDef *hpcd)
{
    if (hpcd->Instance != USB_OTG_FS) {
        return;
    }
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Pin = GPIO_PIN_11 | GPIO_PIN_12;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF10_OTG2_FS;
    HAL_GPIO_Init(GPIOA, &g);
    __HAL_RCC_USB2_OTG_FS_CLK_ENABLE();
    /* No external ULPI PHY on this board: keep the ULPI clock off in Sleep mode, otherwise OTG_FS stops working while
       the CPU sleeps in WFI (RCC_AHB1LPENR USB2OTGFSULPILPEN, reset value 1; RM0433 RCC section). */
    __HAL_RCC_USB2_OTG_FS_ULPI_CLK_SLEEP_DISABLE();
    HAL_NVIC_SetPriority(OTG_FS_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
}

/** HAL MSP callback: release the OTG2_FS clock, pins and interrupt. */
void HAL_PCD_MspDeInit(PCD_HandleTypeDef *hpcd)
{
    if (hpcd->Instance != USB_OTG_FS) {
        return;
    }
    __HAL_RCC_USB2_OTG_FS_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_11 | GPIO_PIN_12);
    HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
}

/* ---- HAL PCD callbacks -> USB device library ---- */

void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *hpcd)
{
    USBD_LL_SetupStage(hpcd->pData, (uint8_t *)hpcd->Setup);
}

void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *hpcd, uint8_t ep)
{
    USBD_LL_DataOutStage(hpcd->pData, ep, hpcd->OUT_ep[ep].xfer_buff);
}

void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *hpcd, uint8_t ep)
{
    USBD_LL_DataInStage(hpcd->pData, ep, hpcd->IN_ep[ep].xfer_buff);
}

void HAL_PCD_SOFCallback(PCD_HandleTypeDef *hpcd)
{
    USBD_LL_SOF(hpcd->pData);
}

void HAL_PCD_ResetCallback(PCD_HandleTypeDef *hpcd)
{
    USBD_LL_SetSpeed(hpcd->pData, USBD_SPEED_FULL);
    USBD_LL_Reset(hpcd->pData);
}

void HAL_PCD_SuspendCallback(PCD_HandleTypeDef *hpcd)
{
    USBD_LL_Suspend(hpcd->pData);
}

void HAL_PCD_ResumeCallback(PCD_HandleTypeDef *hpcd)
{
    USBD_LL_Resume(hpcd->pData);
}

void HAL_PCD_ISOOUTIncompleteCallback(PCD_HandleTypeDef *hpcd, uint8_t ep)
{
    USBD_LL_IsoOUTIncomplete(hpcd->pData, ep);
}

void HAL_PCD_ISOINIncompleteCallback(PCD_HandleTypeDef *hpcd, uint8_t ep)
{
    USBD_LL_IsoINIncomplete(hpcd->pData, ep);
}

void HAL_PCD_ConnectCallback(PCD_HandleTypeDef *hpcd)
{
    USBD_LL_DevConnected(hpcd->pData);
}

void HAL_PCD_DisconnectCallback(PCD_HandleTypeDef *hpcd)
{
    USBD_LL_DevDisconnected(hpcd->pData);
}

/** Map a HAL status to a USB device library status. */
static USBD_StatusTypeDef st(HAL_StatusTypeDef s)
{
    return s == HAL_OK ? USBD_OK : (s == HAL_BUSY ? USBD_BUSY : USBD_FAIL);
}

/* ---- USB device library low-level interface -> HAL PCD ---- */

USBD_StatusTypeDef USBD_LL_Init(USBD_HandleTypeDef *pdev)
{
    hpcd_fs.pData = pdev;
    pdev->pData = &hpcd_fs;
    hpcd_fs.Instance = USB_OTG_FS;
    hpcd_fs.Init.dev_endpoints = 9;
    hpcd_fs.Init.speed = PCD_SPEED_FULL;
    hpcd_fs.Init.dma_enable = DISABLE;
    hpcd_fs.Init.phy_itface = PCD_PHY_EMBEDDED;
    hpcd_fs.Init.Sof_enable = DISABLE;
    hpcd_fs.Init.low_power_enable = DISABLE;
    hpcd_fs.Init.lpm_enable = DISABLE;
    hpcd_fs.Init.battery_charging_enable = DISABLE;
    hpcd_fs.Init.vbus_sensing_enable = DISABLE; /* PA9 not connected */
    hpcd_fs.Init.use_dedicated_ep1 = DISABLE;
    if (HAL_PCD_Init(&hpcd_fs) != HAL_OK) {
        return USBD_FAIL;
    }
    /* FIFO sizes in 32-bit words (see the budget in the file header) */
    HAL_PCDEx_SetRxFiFo(&hpcd_fs, 0x80);
    HAL_PCDEx_SetTxFiFo(&hpcd_fs, 0, 0x20);
    HAL_PCDEx_SetTxFiFo(&hpcd_fs, 1, 0x80);
    HAL_PCDEx_SetTxFiFo(&hpcd_fs, 2, 0x20);
    return USBD_OK;
}

USBD_StatusTypeDef USBD_LL_DeInit(USBD_HandleTypeDef *pdev)
{
    return st(HAL_PCD_DeInit(pdev->pData));
}

USBD_StatusTypeDef USBD_LL_Start(USBD_HandleTypeDef *pdev)
{
    return st(HAL_PCD_Start(pdev->pData));
}

USBD_StatusTypeDef USBD_LL_Stop(USBD_HandleTypeDef *pdev)
{
    return st(HAL_PCD_Stop(pdev->pData));
}

USBD_StatusTypeDef USBD_LL_OpenEP(USBD_HandleTypeDef *pdev, uint8_t ep, uint8_t type, uint16_t mps)
{
    return st(HAL_PCD_EP_Open(pdev->pData, ep, mps, type));
}

USBD_StatusTypeDef USBD_LL_CloseEP(USBD_HandleTypeDef *pdev, uint8_t ep)
{
    return st(HAL_PCD_EP_Close(pdev->pData, ep));
}

USBD_StatusTypeDef USBD_LL_FlushEP(USBD_HandleTypeDef *pdev, uint8_t ep)
{
    return st(HAL_PCD_EP_Flush(pdev->pData, ep));
}

USBD_StatusTypeDef USBD_LL_StallEP(USBD_HandleTypeDef *pdev, uint8_t ep)
{
    return st(HAL_PCD_EP_SetStall(pdev->pData, ep));
}

USBD_StatusTypeDef USBD_LL_ClearStallEP(USBD_HandleTypeDef *pdev, uint8_t ep)
{
    return st(HAL_PCD_EP_ClrStall(pdev->pData, ep));
}

uint8_t USBD_LL_IsStallEP(USBD_HandleTypeDef *pdev, uint8_t ep)
{
    PCD_HandleTypeDef *h = pdev->pData;
    return (ep & 0x80U) ? h->IN_ep[ep & 0x7FU].is_stall : h->OUT_ep[ep & 0x7FU].is_stall;
}

USBD_StatusTypeDef USBD_LL_SetUSBAddress(USBD_HandleTypeDef *pdev, uint8_t addr)
{
    return st(HAL_PCD_SetAddress(pdev->pData, addr));
}

USBD_StatusTypeDef USBD_LL_Transmit(USBD_HandleTypeDef *pdev, uint8_t ep, uint8_t *buf, uint32_t size)
{
    return st(HAL_PCD_EP_Transmit(pdev->pData, ep, buf, size));
}

USBD_StatusTypeDef USBD_LL_PrepareReceive(USBD_HandleTypeDef *pdev, uint8_t ep, uint8_t *buf, uint32_t size)
{
    return st(HAL_PCD_EP_Receive(pdev->pData, ep, buf, size));
}

uint32_t USBD_LL_GetRxDataSize(USBD_HandleTypeDef *pdev, uint8_t ep)
{
    return HAL_PCD_EP_GetRxCount(pdev->pData, ep);
}

void USBD_LL_Delay(uint32_t ms)
{
    HAL_Delay(ms);
}

/* ---- Static allocation for the single CDC class instance ---- */

void *USBD_static_malloc(uint32_t size)
{
    static uint32_t mem[(sizeof(USBD_CDC_HandleTypeDef) / 4U) + 1U];
    return (size <= sizeof(mem)) ? mem : NULL;
}

void USBD_static_free(void *p)
{
    (void)p;
}
