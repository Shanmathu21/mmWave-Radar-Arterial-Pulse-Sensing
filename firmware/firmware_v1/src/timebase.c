/* Shared 1 MHz, 32-bit free-running timestamp: TIM2 (32-bit timer on APB1, RM0433 §39).
 * Used by every data source (radar, PPG, logs) so all packets share one clock.
 * Timer kernel clock = 2 x PCLK1 when the APB1 prescaler != 1 (RM0433 §8.5.11 "timer clocks").
 * Wraps every 2^32 us = 71.6 min; the host unwraps.
 */
#include "timebase.h"
#include "stm32h7xx_hal.h"

void timebase_init(void)
{
    __HAL_RCC_TIM2_CLK_ENABLE();
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    uint32_t d2ppre1 = (RCC->D2CFGR & RCC_D2CFGR_D2PPRE1) >> RCC_D2CFGR_D2PPRE1_Pos;
    uint32_t tim_clk = (d2ppre1 >= 4u) ? 2u * pclk1 : pclk1;   /* D2PPRE1 >= 0b100 means divided */
    TIM2->CR1 = 0;
    TIM2->PSC = tim_clk / 1000000u - 1u;
    TIM2->ARR = 0xFFFFFFFFu;
    TIM2->CNT = 0;
    TIM2->EGR = TIM_EGR_UG;          /* load PSC */
    TIM2->SR = 0;
    TIM2->CR1 = TIM_CR1_CEN;
}

uint32_t timebase_us(void)
{
    return TIM2->CNT;
}
