/**
 * @file    clock.c
 * @brief   System clock and USB clock for the STM32H743VIT6 (see clock.h).
 *
 * Silicon revision V (DBGMCU_IDCODE = 0x20036450 read from the chip).
 *
 * Target: SYSCLK 400 MHz at voltage scale VOS1 (DS12110 Rev 10 Table 23: fCPU max 400 MHz at VOS1; revision V
 * allows 480 MHz only at VOS0, which is not used, to keep margin).
 * - PLL1 source HSE 25 MHz (Y2 ECS-250-12-33Q, MCU.SchDoc):
 *   - DIVM1 = 5   -> reference 5 MHz (PLL1RGE 4..8 MHz range, RM0433 §8.7.9 RCC_PLLCFGR)
 *   - DIVN1 = 160 -> VCO 800 MHz (wide VCO 192..836 MHz, RM0433 §8.5.6)
 *   - DIVP1 = 2   -> 400 MHz SYSCLK; DIVQ1 = 4 -> 200 MHz (SPI123 kernel clock option); DIVR1 = 2
 * - Fallback when the HSE does not start: PLL1 from HSI 64 MHz, DIVM1 = 4 -> 16 MHz (8..16 MHz range),
 *   DIVN1 = 50 -> 800 MHz, same dividers -> identical bus clocks.
 * - Buses: D1CPRE /1 (CPU 400 MHz), HPRE /2 (AXI/AHB 200 MHz), D1PPRE/D2PPRE1/D2PPRE2/D3PPRE /2 (APBx 100 MHz).
 * - Flash: 2 wait states for AXI 185..210 MHz at VOS1 (RM0433 Table 17).
 * - APB1 timer clock = 2 x PCLK1 = 200 MHz because D2PPRE1 != 1 (RM0433 §8.5.11).
 *
 * USB (OTG2_FS on PA11/PA12) clock: HSI48 trimmed by the CRS, locked to the USB start-of-frame
 * (RCC_CRS_SYNC_SOURCE_USB2, RM0433 §9 CRS; RCC D2CCIP2R.USBSEL = HSI48).
 *
 * Build option FYP_DIAG_NO_PLL (CMake): diagnostic build that stays on HSI 64 MHz at the reset voltage scale and
 * only starts HSI48 for USB.
 */
#include "clock.h"
#include "stm32h7xx_hal.h"

clock_info_t g_clock;

/**
 * @brief Start PLL1 (and HSI48) from the given source.
 * @param src RCC_PLLSOURCE_HSE or RCC_PLLSOURCE_HSI.
 * @return 1 if the oscillators and the PLL started, 0 otherwise.
 */
static int pll_from(uint32_t src)
{
    RCC_OscInitTypeDef osc = {0};
    osc.OscillatorType =
        RCC_OSCILLATORTYPE_HSI48 | (src == RCC_PLLSOURCE_HSE ? RCC_OSCILLATORTYPE_HSE : RCC_OSCILLATORTYPE_HSI);
    osc.HSI48State = RCC_HSI48_ON;
    if (src == RCC_PLLSOURCE_HSE) {
        osc.HSEState = RCC_HSE_ON;
        osc.PLL.PLLM = 5;
        osc.PLL.PLLN = 160;
        osc.PLL.PLLRGE = RCC_PLL1VCIRANGE_2; /* 4..8 MHz */
    } else {
        osc.HSIState = RCC_HSI_DIV1;
        osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
        osc.PLL.PLLM = 4;
        osc.PLL.PLLN = 50;
        osc.PLL.PLLRGE = RCC_PLL1VCIRANGE_3; /* 8..16 MHz */
    }
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = src;
    osc.PLL.PLLP = 2;
    osc.PLL.PLLQ = 4;
    osc.PLL.PLLR = 2;
    osc.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
    osc.PLL.PLLFRACN = 0;
    return HAL_RCC_OscConfig(&osc) == HAL_OK;
}

int clock_init(void)
{
    /* Supply: internal LDO (the H743 has no SMPS; VCAP capacitors C35/C36). Same as the reset setting. */
    if (HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY) != HAL_OK) {
        return -1;
    }
#ifdef FYP_DIAG_NO_PLL
    /* Diagnostic build: stay on HSI 64 MHz at the reset voltage scale, only start HSI48 for USB. */
    {
        RCC_OscInitTypeDef o = {0};
        o.OscillatorType = RCC_OSCILLATORTYPE_HSI48;
        o.HSI48State = RCC_HSI48_ON;
        o.PLL.PLLState = RCC_PLL_NONE;
        if (HAL_RCC_OscConfig(&o) != HAL_OK) {
            return -5;
        }
        g_clock.source = CLOCK_SRC_HSI;
        goto usb_clock;
    }
#endif
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {
    }

    g_clock.source = CLOCK_SRC_HSE;
    if (!pll_from(RCC_PLLSOURCE_HSE)) {
        g_clock.hse_failed = 1;
        g_clock.source = CLOCK_SRC_HSI;
        if (!pll_from(RCC_PLLSOURCE_HSI)) {
            return -2; /* stays on HSI 64 MHz, reported through g_clock */
        }
    }

    RCC_ClkInitTypeDef clk = {0};
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 |
                    RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.SYSCLKDivider = RCC_SYSCLK_DIV1;
    clk.AHBCLKDivider = RCC_HCLK_DIV2;
    clk.APB3CLKDivider = RCC_APB3_DIV2;
    clk.APB1CLKDivider = RCC_APB1_DIV2;
    clk.APB2CLKDivider = RCC_APB2_DIV2;
    clk.APB4CLKDivider = RCC_APB4_DIV2;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) {
        return -3;
    }

#ifdef FYP_DIAG_NO_PLL
usb_clock:
#endif
    /* USB kernel clock = HSI48, trimmed by the CRS from the USB start-of-frame (1 kHz) */
    RCC_PeriphCLKInitTypeDef pclk = {0};
    pclk.PeriphClockSelection = RCC_PERIPHCLK_USB;
    pclk.UsbClockSelection = RCC_USBCLKSOURCE_HSI48;
    if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) {
        return -4;
    }
    __HAL_RCC_CRS_CLK_ENABLE();
    RCC_CRSInitTypeDef crs = {0};
    crs.Prescaler = RCC_CRS_SYNC_DIV1;
    crs.Source = RCC_CRS_SYNC_SOURCE_USB2; /* OTG2_FS SOF */
    crs.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
    crs.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000U, 1000U);
    crs.ErrorLimitValue = RCC_CRS_ERRORLIMIT_DEFAULT;
    crs.HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT;
    HAL_RCCEx_CRSConfig(&crs);

    HAL_PWREx_EnableUSBVoltageDetector(); /* VDD33USB detector, required before USB on the H7 */

    SystemCoreClockUpdate();
    g_clock.sysclk_hz = HAL_RCC_GetSysClockFreq();
    g_clock.hclk_hz = HAL_RCC_GetHCLKFreq();
    g_clock.pclk1_hz = HAL_RCC_GetPCLK1Freq();
    return 0;
}
