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
 * Dual-partition ESP-NOW OTA receiver & pipelined TX manager.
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
    bool                     direct_write;    /* true when flash encryption is off & 64KB smart-erase is used */
    esp_ota_handle_t         handle;
    const esp_partition_t   *target_part;
    uint16_t                 local_chip_id;
    uint8_t                  peer_win_size;
    uint32_t                 expected_size;
    uint32_t                 written_bytes;
    uint32_t                 part_write_off;
    uint32_t                 expected_seq;
    uint32_t                 total_chunks;
    uint16_t                 wbuf_len;
    uint64_t                 auth_nonce; /* Session nonce bound to authenticated BEGIN/COMMIT/ABORT/ACK */
    uint8_t                  expected_sha256[ESPNOW_OTA_SHA256_LEN];
} ota_mgr_rx_state_t;

/* Smart 64 KB block pre-erase of inactive OTA slot (skips already-0xFF blocks). Pass max_bytes=0 for full slot. */
esp_err_t ota_mgr_preerase_inactive(uint32_t max_bytes, uint32_t *erased_blocks_out, uint32_t *skipped_blocks_out);
/* Enable/disable one-time post-OTA pre-erase of the inactive slot (default: true). */
void      ota_mgr_set_preerase_enabled(bool enabled);

/* Configure optional HMAC-SHA256 authentication for OTA control packets (NULL disables). */
void      ota_mgr_set_auth(const mega_auth_state_t *auth);
bool      ota_mgr_auth_enabled(void);
/* Optionally sign an outgoing OTA ACK packet when auth is enabled. Returns wire length. */
size_t    ota_mgr_sign_ack_nonce(uint64_t nonce, const espnow_ota_ack_pkt_t *ack, uint8_t *out_buf, size_t out_cap);

void      ota_mgr_init_boot_health(void);
esp_err_t ota_mgr_confirm_boot_health(void);
esp_err_t ota_mgr_rollback_now(void);
void      ota_mgr_format_partition_status(char *out, size_t out_len);
void      ota_mgr_log_partition_status(const char *tag);
void      ota_mgr_rx_abort(ota_mgr_rx_state_t *st);

/*
 * Handle incoming OTA control/data packet from worker task; fills `ack_out`.
 * `coalesce_ok_out` (optional) is set to true for normal in-order mid-stream DATA chunks
 * so the worker task can coalesce ACKs across bursts while still ACKing immediately on
 * BEGIN, COMMIT, ABORT, errors, duplicates, out-of-order, or the final chunk.
 */
void ota_mgr_rx_on_packet(ota_mgr_rx_state_t *st,
                          const uint8_t *peer_mac,
                          const uint8_t *data,
                          int len,
                          espnow_ota_ack_pkt_t *ack_out,
                          bool *send_ack_out,
                          bool *reboot_requested_out,
                          bool *coalesce_ok_out);

/* Reliable pipelined ESP-NOW OTA TX state (window buffer heap-allocated while active). */
typedef struct {
    volatile bool          active;
    volatile bool          abort_requested;
    volatile bool          got_ack;
    bool                   used_ctrl_fallback;
    bool                   data_rate_fallback;
    espnow_ota_ack_pkt_t   last_ack;
    uint8_t                peer_mac[6];
    uint16_t               chip_id;
    uint16_t               chunk_size;
    uint8_t                window_size;
    uint16_t               rx_free;
    uint32_t               image_size;
    uint32_t               total_chunks;
    uint32_t               sent_bytes;
    uint32_t               next_seq;
    uint32_t               acked_bytes;
    uint32_t               acked_seq;
    uint32_t               retransmits;
    uint64_t               auth_nonce; /* Session nonce for authenticated BEGIN/COMMIT/ABORT */
    uint8_t                sha256[ESPNOW_OTA_SHA256_LEN];
    char                   version[ESPNOW_OTA_VER_LEN];
    espnow_ota_tx_win_t   *win;
} ota_mgr_tx_state_t;

void ota_mgr_tx_on_ack(ota_mgr_tx_state_t *st, const uint8_t *data, int len);
void ota_mgr_tx_request_abort(ota_mgr_tx_state_t *st);

/* Pipelined TX primitives (shared by same-chip 'ota send' and cross-chip 'ota bpush'). */
esp_err_t ota_mgr_tx_begin_ex(ota_mgr_tx_state_t *st,
                              const uint8_t peer_mac[6],
                              uint16_t target_chip_id,
                              uint32_t image_size,
                              uint16_t chunk_size,
                              uint8_t window_size,
                              const uint8_t sha256[ESPNOW_OTA_SHA256_LEN],
                              const char *version_label);

/* Legacy stop-and-wait BEGIN (window_size = 1). */
esp_err_t ota_mgr_tx_begin(ota_mgr_tx_state_t *st,
                           const uint8_t peer_mac[6],
                           uint16_t target_chip_id,
                           uint32_t image_size,
                           uint16_t chunk_size,
                           const uint8_t sha256[ESPNOW_OTA_SHA256_LEN],
                           const char *version_label);

/* Non-blocking poll: drains pending RF ACKs, handles NACKs & RTO retransmits. */
esp_err_t ota_mgr_tx_poll(ota_mgr_tx_state_t *st,
                          uint32_t *acked_seq_out,
                          uint32_t *acked_off_out,
                          bool *advanced_out);

/* Pipelined send: waits only if window is full, then enqueues & transmits immediately. */
esp_err_t ota_mgr_tx_send_pipelined(ota_mgr_tx_state_t *st,
                                    uint32_t seq,
                                    const uint8_t *payload,
                                    uint16_t payload_len,
                                    uint32_t crc32,
                                    uint32_t *acked_seq_out,
                                    uint32_t *acked_off_out,
                                    bool *advanced_out);

/* Wait until all in-flight chunks in the TX window are acknowledged. */
esp_err_t ota_mgr_tx_flush(ota_mgr_tx_state_t *st,
                           uint32_t *acked_seq_out,
                           uint32_t *acked_off_out);

/* Legacy stop-and-wait single-chunk send (used by base64 'ota chunk'). */
esp_err_t ota_mgr_tx_send_chunk(ota_mgr_tx_state_t *st,
                                uint32_t seq,
                                const uint8_t *payload,
                                uint16_t payload_len,
                                uint32_t *next_offset_out);

esp_err_t ota_mgr_tx_commit(ota_mgr_tx_state_t *st);
void      ota_mgr_tx_abort(ota_mgr_tx_state_t *st);

/* Same-chip convenience helper: sends this node's running partition using pipelined OTA. */
esp_err_t ota_mgr_tx_send_running_image(ota_mgr_tx_state_t *st,
                                        const uint8_t peer_mac[6],
                                        const char *version_label);

#ifdef __cplusplus
}
#endif
#endif /* ESP_PLATFORM */
