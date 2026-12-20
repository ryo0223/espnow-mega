// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Non-blocking asynchronous telemetry log ring for TX hot loops.
 *
 * On single-core ESP32-C6 / ESP32-S3 with USB-Serial-JTAG (64 B HW TX FIFO),
 * synchronous ESP_LOGI() + printf("CSV,...") inside the high-priority TX task
 * can block on USB CDC writes and drain the Wi-Fi MAC TX queue.
 *
 * This module decouples formatting/enqueueing (~us, non-blocking) from stdout
 * flushing on a low-priority FreeRTOS task (priority 2). If the ring is full,
 * new telemetry lines are dropped cleanly instead of stalling packet refills.
 */

#define ASYNC_LOG_RING_SLOTS 8U   /* Power of 2; holds 4 full TX+CSV epochs */
#define ASYNC_LOG_LINE_MAX   320U /* Max bytes per line including NUL terminator */

typedef struct {
    char     slots[ASYNC_LOG_RING_SLOTS][ASYNC_LOG_LINE_MAX];
    uint32_t head;    /* Next write index (monotonic) */
    uint32_t tail;    /* Next read index (monotonic) */
    uint32_t dropped; /* Count of lines dropped when ring was full */
} async_log_ring_t;

/* Pure-C SPSC ring operations (host-testable). */
void   async_log_ring_init(async_log_ring_t *r);
bool   async_log_ring_push(async_log_ring_t *r, const char *line);
bool   async_log_ring_pop(async_log_ring_t *r, char *out, size_t out_len);
size_t async_log_ring_count(const async_log_ring_t *r);

#ifdef ESP_PLATFORM
/* Start low-priority stdout drain task (idempotent). */
void async_log_start(void);

/* Format and enqueue a raw line (e.g. "CSV,...\n"). Non-blocking; returns false if dropped. */
bool async_log_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/* Format and enqueue an ESP_LOGI-compatible line: "I (<ms>) <tag>: <msg>\n". Non-blocking. */
bool async_log_info(const char *tag, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

/* Total lines dropped due to ring overflow since boot. */
uint32_t async_log_dropped_count(void);
#endif

#ifdef __cplusplus
}
#endif
