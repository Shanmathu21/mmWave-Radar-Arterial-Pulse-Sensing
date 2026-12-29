/**
 * @file    stm32h7xx_it.c
 * @brief   Interrupt and fault handlers.
 *
 * Each peripheral interrupt is forwarded to its driver (HAL handler or module function). The four Cortex-M7 fault
 * handlers record the faulting context in ::g_fault (fault.h) and halt, so a debugger can read where the firmware
 * stopped.
 */
#include "stm32h7xx_hal.h"
#include "fault.h"
#include "bgt60.h"
#include "board.h"

extern PCD_HandleTypeDef hpcd_fs;

/** CPU cycles spent in the USB interrupt (reported by the PERF line in main.c). */
volatile uint32_t g_usb_irq_cycles;

/** SysTick: 1 ms HAL time base. */
void SysTick_Handler(void)
{
    HAL_IncTick();
}

/** USB OTG2_FS interrupt (also measures its own CPU time). */
void OTG_FS_IRQHandler(void)
{
    uint32_t c0 = DWT->CYCCNT;
    HAL_PCD_IRQHandler(&hpcd_fs);
    g_usb_irq_cycles += DWT->CYCCNT - c0;
}

/** SPI1 (radar) interrupt. */
void SPI1_IRQHandler(void)
{
    bgt60_spi_irq();
}

/** DMA1 stream 0: SPI1 RX (radar FIFO burst). */
void DMA1_Stream0_IRQHandler(void)
{
    bgt60_dma_rx_irq();
}

/** DMA1 stream 1: SPI1 TX (radar FIFO burst). */
void DMA1_Stream1_IRQHandler(void)
{
    bgt60_dma_tx_irq();
}

/** EXTI line 0: radar IRQ (PB0). */
void EXTI0_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(RADAR_IRQ_PIN);
}

/** EXTI lines 9..5: IMU INT1 (PB7). */
void EXTI9_5_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_7);
}

/** EXTI lines 15..10: PPG INTB (PE15). */
void EXTI15_10_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_15);
}

/* ---------------------------------------------------------------------------------------------------------------
 * Fault capture
 * --------------------------------------------------------------------------------------------------------------- */

volatile fault_record_t g_fault;

/**
 * @brief Record the stacked context of a fault in ::g_fault and halt.
 * @param sp   Stack pointer at fault entry (MSP or PSP), pointing at the hardware-stacked frame
 *             (r0, r1, r2, r3, r12, lr, pc, xPSR).
 * @param kind FAULT_KIND_* value.
 */
__attribute__((used)) void fault_capture(uint32_t *sp, uint32_t kind)
{
    g_fault.magic = FAULT_MAGIC;
    g_fault.kind = kind;
    g_fault.pc = sp[6];
    g_fault.lr = sp[5];
    g_fault.cfsr = SCB->CFSR;
    g_fault.hfsr = SCB->HFSR;
    g_fault.bfar = SCB->BFAR;
    g_fault.mmfar = SCB->MMFAR;
    for (;;) {
    }
}

/**
 * Define a naked fault handler that passes the active stack pointer (bit 2 of EXC_RETURN in lr selects MSP or PSP)
 * and the fault kind @p k to fault_capture().
 */
#define FAULT_HANDLER(name, k)                                 \
    __attribute__((naked)) void name(void)                     \
    {                                                          \
        __asm volatile("tst lr, #4\n ite eq\n mrseq r0, msp\n" \
                       " mrsne r0, psp\n movs r1, #" #k "\n"   \
                       " b fault_capture\n");                  \
    }

FAULT_HANDLER(HardFault_Handler, 1)  /* FAULT_KIND_HARD */
FAULT_HANDLER(MemManage_Handler, 2)  /* FAULT_KIND_MEMMANAGE */
FAULT_HANDLER(BusFault_Handler, 3)   /* FAULT_KIND_BUS */
FAULT_HANDLER(UsageFault_Handler, 4) /* FAULT_KIND_USAGE */
