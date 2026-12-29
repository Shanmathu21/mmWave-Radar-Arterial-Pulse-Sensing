/**
 * @file    fault.h
 * @brief   Fault record written by the Cortex-M7 fault handlers (stm32h7xx_it.c).
 *
 * The board has no UART or debug LED, so a fault is recorded in RAM and the core then halts in a loop.
 * Read ::g_fault with a debugger to see where and why the firmware stopped.
 */
#pragma once
#include <stdint.h>

#define FAULT_MAGIC 0xDEADFA17u /**< fault_record_t::magic value once a fault was captured. */

/** Kind of fault captured (fault_record_t::kind). */
enum {
    FAULT_KIND_HARD = 1,      /**< HardFault. */
    FAULT_KIND_MEMMANAGE = 2, /**< MemManage fault. */
    FAULT_KIND_BUS = 3,       /**< BusFault. */
    FAULT_KIND_USAGE = 4      /**< UsageFault. */
};

/** Snapshot of the core state at the moment of a fault. */
typedef struct {
    uint32_t magic; /**< ::FAULT_MAGIC when a fault was captured. */
    uint32_t kind;  /**< FAULT_KIND_* value. */
    uint32_t pc;    /**< Stacked program counter (faulting instruction). */
    uint32_t lr;    /**< Stacked link register. */
    uint32_t cfsr;  /**< SCB->CFSR: configurable fault status. */
    uint32_t hfsr;  /**< SCB->HFSR: HardFault status. */
    uint32_t bfar;  /**< SCB->BFAR: BusFault address. */
    uint32_t mmfar; /**< SCB->MMFAR: MemManage fault address. */
} fault_record_t;

/** Last captured fault (see stm32h7xx_it.c). */
extern volatile fault_record_t g_fault;
