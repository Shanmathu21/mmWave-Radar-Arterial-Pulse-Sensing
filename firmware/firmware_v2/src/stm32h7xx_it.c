#include "stm32h7xx_hal.h"
#include "fault.h"
#include "bgt60.h"
#include "board.h"

extern PCD_HandleTypeDef hpcd_fs;

void SysTick_Handler(void) { HAL_IncTick(); }
volatile uint32_t g_usb_irq_cycles;          /* PERF: CPU cycles spent in the USB interrupt (main.c reports it) */
void OTG_FS_IRQHandler(void)
{
    uint32_t c0 = DWT->CYCCNT;
    HAL_PCD_IRQHandler(&hpcd_fs);
    g_usb_irq_cycles += DWT->CYCCNT - c0;
}
void SPI1_IRQHandler(void) { bgt60_spi_irq(); }
void DMA1_Stream0_IRQHandler(void) { bgt60_dma_rx_irq(); }
void DMA1_Stream1_IRQHandler(void) { bgt60_dma_tx_irq(); }
void EXTI0_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(RADAR_IRQ_PIN); }
void EXTI9_5_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_7); }     /* PB7 IMU INT1 */
void EXTI15_10_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_15); }   /* PE15 PPG INTB */

/* Faults: record where we died so the debugger can read it (no LED/UART on this board). */
volatile fault_record_t g_fault;

__attribute__((used)) void fault_capture(uint32_t *sp, uint32_t kind)
{
    g_fault.magic = 0xDEADFA17u;
    g_fault.kind = kind;
    g_fault.pc = sp[6];
    g_fault.lr = sp[5];
    g_fault.cfsr = SCB->CFSR;
    g_fault.hfsr = SCB->HFSR;
    g_fault.bfar = SCB->BFAR;
    g_fault.mmfar = SCB->MMFAR;
    for (;;) { }
}

#define FAULT_HANDLER(name, k)                                   \
    __attribute__((naked)) void name(void)                       \
    {                                                            \
        __asm volatile("tst lr, #4\n ite eq\n mrseq r0, msp\n"   \
                       " mrsne r0, psp\n movs r1, #" #k "\n"     \
                       " b fault_capture\n");                    \
    }

FAULT_HANDLER(HardFault_Handler, 1)
FAULT_HANDLER(MemManage_Handler, 2)
FAULT_HANDLER(BusFault_Handler, 3)
FAULT_HANDLER(UsageFault_Handler, 4)
