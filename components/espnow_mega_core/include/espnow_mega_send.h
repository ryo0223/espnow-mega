// SPDX-License-Identifier: Apache-2.0
#ifndef ESPNOW_MEGA_SEND_H
#define ESPNOW_MEGA_SEND_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Send an ESP-NOW frame, optionally serialized with ESP-IDF's internal
 * g_wifi_global_lock recursive mutex when CONFIG_ESPNOW_MEGA_WIFI_GLOBAL_LOCK_WA
 * is enabled (workaround for espressif/esp-idf#19405 and #19783).
 *
 * ALL esp_now_send() callers in the application must use this wrapper to avoid
 * AB-BA lock-order inversion between g_wifi_global_lock and g_espnow_lock.
 *
 * Must only be called from FreeRTOS task context: never from an ISR and never
 * while holding a spinlock or critical section.
 */
esp_err_t espnow_mega_send(const uint8_t *peer_addr, const uint8_t *data, size_t len);

/** True when the workaround is enabled AND g_wifi_global_lock is non-NULL. */
bool espnow_mega_send_global_lock_active(void);

/** Returns g_wifi_global_lock when the workaround is enabled, else NULL. */
const void *espnow_mega_send_lock_ptr(void);

#ifdef __cplusplus
}
#endif

#endif /* ESPNOW_MEGA_SEND_H */
