/**
 * @file    log.c
 * @brief   printf-style log lines sent to the host as PKT_LOG packets (see log.h).
 */
#include <stdarg.h>
#include <stdio.h>
#include "log.h"
#include "timebase.h"
#include "transport.h"

void log_printf(const char *fmt, ...)
{
    char buf[200];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n < 0) {
        return;
    }
    if (n > (int)sizeof buf - 1) {
        n = sizeof buf - 1;
    }
    transport_send(PKT_LOG, timebase_us(), buf, (uint32_t)n);
}
