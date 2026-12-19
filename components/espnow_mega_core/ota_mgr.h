// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef ESP_PLATFORM
#include "esp_err.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_now.h"
#include "ota_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Dual-partition ESP-NOW OTA receiver & rollback manager (bench first; reusable
 * by video/still).
 *
 * Fail-safe contract:
 * - Writes strictly to esp_ota_get_next_update_partition(NULL).
 * - Validates BEGIN (size, chunk_size, chip_id), first-chunk ESP-IDF magic,
 *   per-chunk CRC-32, and full SHA-256 over the written partition BEFORE calling
 *   esp_ota_set_boot_partition().
 * - On any error, aborts OTA handle without touching otadata (never bricks).
 * - Callers invoke ota_mgr_confirm_boot_health() once steady-state health passes;
 *   otherwise bootloader/rollback reverts to previous slot.
 */

typedef struct {
    bool                     active;
    bool                     first_chunk_checked;
    esp_ota_handle_t         handle;
    const esp_partition_t   *target_part;
    uint16_t                 local_chip_id;
    uint32_t                 expected_size;
    uint32_t                 written_bytes;
    uint32_t                 expected_seq;
    uint32_t                 total_chunks;
    uint8_t                  expected_sha256[ESPNOW_OTA_SHA256_LEN];
} ota_mgr_rx_state_t;

void ota_mgr_init_boot_health(void);
esp_err_t ota_mgr_confirm_boot_health(void);
esp_err_t ota_mgr_rollback_now(void);
void ota_mgr_log_partition_status(const char *tag);
void ota_mgr_rx_abort(ota_mgr_rx_state_t *st);

/* Reliable ESP-NOW OTA TX streamer state (reads active/running partition or buffer). */
typedef struct {
    volatile bool          active;
    volatile bool          abort_requested;
    volatile bool          got_ack;
    espnow_ota_ack_pkt_t   last_ack;
    uint8_t                peer_mac[6];
    uint16_t               chip_id;
    uint16_t               chunk_size;
    uint32_t               image_size;
    uint32_t               total_chunks;
    uint32_t               sent_bytes;
    uint32_t               next_seq;
    uint8_t                sha256[ESPNOW_OTA_SHA256_LEN];
    char                   version[ESPNOW_OTA_VER_LEN];
} ota_mgr_tx_state_t;

void ota_mgr_tx_on_ack(ota_mgr_tx_state_t *st, const uint8_t *data, int len);
void ota_mgr_tx_request_abort(ota_mgr_tx_state_t *st);

/* Step-by-step TX primitives (shared by same-chip 'ota send' and cross-chip host 'ota push'). */
esp_err_t ota_mgr_tx_begin(ota_mgr_tx_state_t *st,
                           const uint8_t peer_mac[6],
                           uint16_t target_chip_id,
                           uint32_t image_size,
                           uint16_t chunk_size,
                           const uint8_t sha256[ESPNOW_OTA_SHA256_LEN],
                           const char *version_label);
esp_err_t ota_mgr_tx_send_chunk(ota_mgr_tx_state_t *st,
                                uint32_t seq,
                                const uint8_t *payload,
                                uint16_t payload_len,
                                uint32_t *next_offset_out);
esp_err_t ota_mgr_tx_commit(ota_mgr_tx_state_t *st);
void ota_mgr_tx_abort(ota_mgr_tx_state_t *st);

/* Same-chip convenience helper: sends this node's running partition to peer_mac. */
esp_err_t ota_mgr_tx_send_running_image(ota_mgr_tx_state_t *st,
                                        const uint8_t peer_mac[6],
                                        const char *version_label);

/* Handle incoming OTA control/data packet from ESP-NOW RX callback; fills `ack_out`. */
void ota_mgr_rx_on_packet(ota_mgr_rx_state_t *st,
                          const uint8_t *peer_mac,
                          const uint8_t *data,
                          int len,
                          espnow_ota_ack_pkt_t *ack_out,
                          bool *send_ack_out,
                          bool *reboot_requested_out);

#ifdef __cplusplus
}
#endif
#endif /* ESP_PLATFORM */
