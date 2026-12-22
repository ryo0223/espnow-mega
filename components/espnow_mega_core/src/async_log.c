// SPDX-License-Identifier: Apache-2.0
#include "async_log.h"

#include <string.h>

void async_log_ring_init(async_log_ring_t *r) {
    if (!r) return;
    memset(r, 0, sizeof(*r));
}

size_t async_log_ring_count(const async_log_ring_t *r) {
    if (!r) return 0U;
    return (size_t)(r->head - r->tail);
}

bool async_log_ring_push(async_log_ring_t *r, const char *line) {
    if (!r || !line) return false;
    if ((uint32_t)(r->head - r->tail) >= ASYNC_LOG_RING_SLOTS) {
        r->dropped++;
        return false;
    }
    uint32_t idx = r->head & (ASYNC_LOG_RING_SLOTS - 1U);
    size_t len = strnlen(line, ASYNC_LOG_LINE_MAX - 1U);
    memcpy(r->slots[idx], line, len);
    r->slots[idx][len] = '\0';
    r->head++;
    return true;
}

bool async_log_ring_pop(async_log_ring_t *r, char *out, size_t out_len) {
    if (!r || !out || out_len == 0U) return false;
    if (r->head == r->tail) return false;
    uint32_t idx = r->tail & (ASYNC_LOG_RING_SLOTS - 1U);
    size_t len = strnlen(r->slots[idx], out_len - 1U);
    memcpy(out, r->slots[idx], len);
    out[len] = '\0';
    r->tail++;
    return true;
}

#ifdef ESP_PLATFORM

#include <stdarg.h>
#include <stdio.h>
#include "esp_log.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static async_log_ring_t s_ring;
static portMUX_TYPE     s_ring_mux = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t     s_log_task = NULL;
static bool             s_log_started = false;

static void async_log_task(void *arg) {
    (void)arg;
    static char line[ASYNC_LOG_LINE_MAX];
    while (1) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
        bool wrote = false;
        while (1) {
            bool got = false;
            portENTER_CRITICAL(&s_ring_mux);
            got = async_log_ring_pop(&s_ring, line, sizeof(line));
            portEXIT_CRITICAL(&s_ring_mux);
            if (!got) break;
            fputs(line, stdout);
            wrote = true;
        }
        if (wrote) {
            fflush(stdout);
        }
    }
}

void async_log_start(void) {
    if (s_log_started) {
        return;
    }
    portENTER_CRITICAL(&s_ring_mux);
    async_log_ring_init(&s_ring);
    portEXIT_CRITICAL(&s_ring_mux);
    BaseType_t rc = xTaskCreate(async_log_task, "async_log", 3072, NULL, 2, &s_log_task);
    if (rc == pdPASS) {
        s_log_started = true;
    } else {
        s_log_task = NULL;
        ESP_LOGE("async_log", "FATAL: async_log task create failed (rc=%d, free=%lu B, largest_8bit=%lu B); staying on stdout fallback",
                 (int)rc, (unsigned long)esp_get_free_heap_size(),
                 (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    }
}

static bool async_log_enqueue(const char *buf) {
    if (!s_log_started) {
        fputs(buf, stdout);
        return true;
    }
    bool ok = false;
    portENTER_CRITICAL(&s_ring_mux);
    ok = async_log_ring_push(&s_ring, buf);
    portEXIT_CRITICAL(&s_ring_mux);
    if (ok && s_log_task) {
        xTaskNotifyGive(s_log_task);
    }
    return ok;
}

bool async_log_printf(const char *fmt, ...) {
    if (!fmt) return false;
    char buf[ASYNC_LOG_LINE_MAX];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return false;
    /* Ensure truncated lines still end with '\n' for line-oriented host parsers */
    if ((size_t)n >= sizeof(buf)) {
        buf[sizeof(buf) - 2U] = '\n';
        buf[sizeof(buf) - 1U] = '\0';
    }
    return async_log_enqueue(buf);
}

bool async_log_info(const char *tag, const char *fmt, ...) {
    if (!fmt) return false;
    const char *t = tag ? tag : "app";
    char buf[ASYNC_LOG_LINE_MAX];
    int hdr = snprintf(buf, sizeof(buf), "I (%lu) %s: ",
                       (unsigned long)esp_log_timestamp(), t);
    if (hdr < 0 || (size_t)hdr >= sizeof(buf) - 2U) {
        return false;
    }
    va_list ap;
    va_start(ap, fmt);
    int body = vsnprintf(buf + hdr, sizeof(buf) - (size_t)hdr - 1U, fmt, ap);
    va_end(ap);
    if (body < 0) return false;
    size_t pos = (size_t)hdr + (size_t)body;
    if (pos >= sizeof(buf) - 1U) {
        pos = sizeof(buf) - 2U;
    }
    if (pos == 0U || buf[pos - 1U] != '\n') {
        buf[pos++] = '\n';
    }
    buf[pos] = '\0';
    return async_log_enqueue(buf);
}

uint32_t async_log_dropped_count(void) {
    uint32_t d = 0U;
    portENTER_CRITICAL(&s_ring_mux);
    d = s_ring.dropped;
    portEXIT_CRITICAL(&s_ring_mux);
    return d;
}

#endif /* ESP_PLATFORM */
