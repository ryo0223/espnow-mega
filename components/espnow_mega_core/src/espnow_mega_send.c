// SPDX-License-Identifier: Apache-2.0
#include "espnow_mega_send.h"

#include "sdkconfig.h"
#include "soc/soc_caps.h"
#include "esp_now.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#if defined(CONFIG_ESPNOW_MEGA_WIFI_GLOBAL_LOCK_WA) && CONFIG_ESPNOW_MEGA_WIFI_GLOBAL_LOCK_WA && defined(SOC_WIFI_SUPPORTED) && SOC_WIFI_SUPPORTED
#define MEGA_SEND_USE_GLOBAL_LOCK 1
#else
#define MEGA_SEND_USE_GLOBAL_LOCK 0
#endif

#if MEGA_SEND_USE_GLOBAL_LOCK
extern void *g_wifi_global_lock;
#endif

bool espnow_mega_send_global_lock_active(void) {
#if MEGA_SEND_USE_GLOBAL_LOCK
    return g_wifi_global_lock != NULL;
#else
    return false;
#endif
}

const void *espnow_mega_send_lock_ptr(void) {
#if MEGA_SEND_USE_GLOBAL_LOCK
    return g_wifi_global_lock;
#else
    return NULL;
#endif
}

esp_err_t espnow_mega_send(const uint8_t *peer_addr, const uint8_t *data, size_t len) {
#if MEGA_SEND_USE_GLOBAL_LOCK
    void *lock_raw = g_wifi_global_lock;
    if (lock_raw == NULL) {
        return esp_now_send(peer_addr, data, len);
    }
    SemaphoreHandle_t lock = (SemaphoreHandle_t)lock_raw;
    if (xSemaphoreTakeRecursive(lock, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = esp_now_send(peer_addr, data, len);
    xSemaphoreGiveRecursive(lock);
    return err;
#else
    return esp_now_send(peer_addr, data, len);
#endif
}
