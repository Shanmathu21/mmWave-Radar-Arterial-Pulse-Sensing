#pragma once
#include <stdint.h>

typedef struct {
    uint32_t magic;    /* 0xDEADFA17 when a fault was captured */
    uint32_t kind;     /* 1 hard, 2 memmanage, 3 bus, 4 usage */
    uint32_t pc, lr, cfsr, hfsr, bfar, mmfar;
} fault_record_t;

extern volatile fault_record_t g_fault;
