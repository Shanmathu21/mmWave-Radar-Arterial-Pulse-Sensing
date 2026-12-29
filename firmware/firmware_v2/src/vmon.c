/**
 * @file    vmon.c
 * @brief   Supply monitor: VDDA (3V3 rail) from VREFINT, and the PVD on VDD (see vmon.h).
 *
 * Why: the board has no battery-voltage pin (MCU.SchDoc: VBAT tied to VDD_MCU). The 3V3 rail is made by an NCP161
 * 3.3 V LDO straight from the battery (power.SchDoc U3), so once the LDO drops out the rail follows the battery. The
 * MCU's VDDA is that rail through ferrite FB8, so measuring VDDA measures what the NAND (2.7 V min) and the radar's
 * VDDLF (>= 3.3 V for the full 5.5 GHz chirp, BGT60TR13C DS v2.4.9 Table 54) actually get.
 *
 * Method (RM0433 "Calculating the actual VDDA voltage using the internal reference voltage"; HAL macro
 * __HAL_ADC_CALC_VREFANALOG_VOLTAGE): VDDA = 3300 mV * VREFINT_CAL / VREFINT_DATA, with VREFINT_CAL the factory
 * 16-bit reading at VDDA = 3.3 V (0x1FF1E860, stm32h7xx_ll_adc.h). VREFINT is an ADC3 channel.
 * - ADC3 kernel clock: per_ck = HSI 64 MHz (CKPERSEL; nothing else on this board uses per_ck), async prescaler /4.
 * - VREFINT needs a long sampling time (DS12110 tS_vrefint); 810.5 cycles at <= 16 MHz is >= 50 us.
 * - PVD level 6 = 2.85 V (stm32h7xx_hal_pwr.h), normal mode (no interrupt), polled through PWR_FLAG_PVDO.
 */
#include "stm32h7xx_hal.h"
#include "vmon.h"
#include "log.h"

static ADC_HandleTypeDef hadc3;
static int ready, init_tried; /**< ADC set up; vmon_init() has run at least once (PVD configured) */

int vmon_init(void)
{
    if (ready) {
        return 0;
    }
    init_tried = 1;
    if (!__HAL_RCC_GET_FLAG(RCC_FLAG_HSIRDY)) {
        /* HSI is on from reset; make sure */
        __HAL_RCC_HSI_ENABLE();
        uint32_t t = HAL_GetTick();
        while (!__HAL_RCC_GET_FLAG(RCC_FLAG_HSIRDY) && HAL_GetTick() - t < 5u) {
        }
    }
    RCC_PeriphCLKInitTypeDef pc = {0};
    pc.PeriphClockSelection = RCC_PERIPHCLK_CKPER | RCC_PERIPHCLK_ADC;
    pc.CkperClockSelection = RCC_CLKPSOURCE_HSI;
    pc.AdcClockSelection = RCC_ADCCLKSOURCE_CLKP;
    int rc = HAL_RCCEx_PeriphCLKConfig(&pc) != HAL_OK;
    __HAL_RCC_ADC3_CLK_ENABLE();

    hadc3.Instance = ADC3;
    hadc3.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4;
    hadc3.Init.Resolution = ADC_RESOLUTION_16B;
    hadc3.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc3.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    hadc3.Init.LowPowerAutoWait = DISABLE;
    hadc3.Init.ContinuousConvMode = DISABLE;
    hadc3.Init.NbrOfConversion = 1;
    hadc3.Init.DiscontinuousConvMode = DISABLE;
    hadc3.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc3.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc3.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
    hadc3.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    hadc3.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
    hadc3.Init.OversamplingMode = DISABLE;
    if (!rc) {
        rc = HAL_ADC_Init(&hadc3) != HAL_OK;
    }
    if (!rc) {
        rc = HAL_ADCEx_Calibration_Start(&hadc3, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED) != HAL_OK;
    }
    ADC_ChannelConfTypeDef ch = {0};
    ch.Channel = ADC_CHANNEL_VREFINT; /* the HAL also sets VREFEN in the ADC3 common CCR */
    ch.Rank = ADC_REGULAR_RANK_1;
    ch.SamplingTime = ADC_SAMPLETIME_810CYCLES_5;
    ch.SingleDiff = ADC_SINGLE_ENDED;
    ch.OffsetNumber = ADC_OFFSET_NONE;
    if (!rc) {
        rc = HAL_ADC_ConfigChannel(&hadc3, &ch) != HAL_OK;
    }

    PWR_PVDTypeDef pvd = {PWR_PVDLEVEL_6, PWR_PVD_MODE_NORMAL}; /* 2.85 V */
    HAL_PWR_ConfigPVD(&pvd);
    HAL_PWR_EnablePVD();

    ready = !rc;
    if (ready) {
        (void)vmon_read_mv(); /* first conversion after VREFEN: discard */
    } else {
        log_printf("PWR monitor init failed (ADC3/VREFINT) - supply not checked");
    }
    return ready ? 0 : -1;
}

int vmon_read_mv(void)
{
    if (!ready) {
        return -1;
    }
    uint32_t sum = 0;
    for (int i = 0; i < 4; i++) {
        if (HAL_ADC_Start(&hadc3) != HAL_OK || HAL_ADC_PollForConversion(&hadc3, 5) != HAL_OK) {
            return -1;
        }
        sum += HAL_ADC_GetValue(&hadc3);
    }
    uint32_t raw = sum / 4u;
    if (raw == 0u) {
        return -1;
    }
    return (int)__HAL_ADC_CALC_VREFANALOG_VOLTAGE(raw, ADC_RESOLUTION_16B);
}

int vmon_pvd_low(void)
{
    return init_tried && __HAL_PWR_GET_FLAG(PWR_FLAG_PVDO) ? 1 : 0;
}

void vmon_deinit(void)
{
    if (!ready) {
        return;
    }
    HAL_ADC_DeInit(&hadc3);
    ready = 0;
}
