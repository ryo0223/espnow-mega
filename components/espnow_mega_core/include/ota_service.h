// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Shared ESP-NOW OTA sender & receiver service for bench, video, and still apps.
 *
 * - Pure-C frame classifier (`ota_service_is_ota_frame`) is host-testable and adds
 *   only a 4-byte magic check to app `esp_now_recv_cb` hot paths.
 * - On ESP-IDF, `ota_service_start()` launches the shared OTA RX worker task
 *   (ring + ACK coalescing + overflow NACK + verified reboot) and registers all
 *   `rt_cfg` console OTA TX hooks (`ota send/abort/push/bpush`).
 * - Coordinates cleanly with binary USB-Serial-JTAG apps (Video RX / Still RX):
 *   when `ota_service_tx_active()` is true, apps pause binary JPEG writes so
 *   `OTA_HOST_*` lines never collide with binary framing.
 */

/* Return true if `data[0..len)` carries ESPNOW_OTA_MAGIC; optionally outputs msg_type. */
bool ota_service_is_ota_frame(const uint8_t *data, int len, uint8_t *msg_type_out);

#ifdef ESP_PLATFORM

typedef struct {
    bool    (*get_peer_mac)(uint8_t out_mac[6]); /* Target peer MAC for OTA TX (NULL if RX-only) */
    uint8_t (*get_channel)(void);                /* Active Wi-Fi channel hint (0 -> query driver) */
    void    (*on_activity)(void);                /* Optional keepalive hook on OTA RX/TX activity */
    void    (*before_tx_alloc)(void);            /* Optional hook to release app buffers before OTA TX window alloc */
    void    (*after_tx_done)(void);              /* Optional hook to restore app buffers after OTA TX finishes/fails */
    void    (*restore_peer_rate)(void);          /* Optional hook to restore negotiated data rate after BEGIN ctrl fallback */
    bool     enable_rx;                          /* Enable OTA RX worker task & packet intake */
    bool     enable_tx;                          /* Register rt_cfg console OTA TX/bpush hooks */
} ota_service_cfg_t;

/* Initialize and start the shared OTA service (idempotent). */
void ota_service_start(const ota_service_cfg_t *cfg);

/*
 * Inspect an incoming ESP-NOW frame from `esp_now_recv_cb`.
 * Returns true if the frame was an OTA packet (handled by ota_service), false otherwise.
 */
bool ota_service_on_rx_frame(const uint8_t *src_mac, const uint8_t *data, int len);

/* State queries for app hot loops, watchdogs, idle_sleep, and USB binary framing pause. */
bool ota_service_tx_active(void);
bool ota_service_rx_active(void);
bool ota_service_is_busy(void);

/* Abort an in-progress OTA RX session (e.g. on link-timeout watchdog). */
void ota_service_rx_abort(void);

#endif /* ESP_PLATFORM */

#ifdef __cplusplus
}
#endif
