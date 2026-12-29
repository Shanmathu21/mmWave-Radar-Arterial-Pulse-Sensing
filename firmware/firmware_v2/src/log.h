/**
 * @file    log.h
 * @brief   printf-style log lines sent to the host as PKT_LOG packets.
 *
 * Log lines are the firmware's only text output. They travel in the same packet stream as the sensor data, so
 * every line is also recorded in the flash while a recording runs; the host tools parse many of them
 * ("REC ...", "CFG ...", "PHASE ...", "PWR ...").
 */
#pragma once

/**
 * @brief Format a log line and send it as a PKT_LOG packet with the current timestamp.
 *
 * Lines longer than 199 characters are truncated. The packet is dropped (and counted) if the transport ring is full.
 *
 * @param fmt printf format string, followed by its arguments.
 */
void log_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
