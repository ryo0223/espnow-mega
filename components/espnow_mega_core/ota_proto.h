// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Reusable ESP-NOW OTA protocol & pure-C validator (bench first; video/still can reuse).
 *
 * Wire framing (fits ESP-NOW v2.0 1470B MTU and v1.0 250B with chunking):
 * - OTA_BEGIN:  magic, msg_type=1, chip_id (esp_image_chip_id_t), image_size, sha256[32],
 *               chunk_size, total_chunks, version_str[32]
 * - OTA_DATA:   magic, msg_type=2, offset, seq, payload_len, crc32, payload[<=1024]
 * - OTA_ACK:    magic, msg_type=3, status (0=ok, 1=retry, 2=reject), ack_seq/next_offset, err_code
 * - OTA_COMMIT: magic, msg_type=4, image_size, sha256[32]
 *
 * Safety invariants:
 * - Never switch boot partition until ALL chunks are written, full image SHA-256 matches,
 *   and chip_id + ESP-IDF app magic match.
 * - On boot, callers mark pending OTA image valid only after health check; otherwise rollback.
 */

#define ESPNOW_OTA_MAGIC         0x4F544131U /* "OTA1" */
#define ESPNOW_OTA_SHA256_LEN    32U
#define ESPNOW_OTA_VER_LEN       32U
#define ESPNOW_OTA_CHUNK_MAX     1024U
#define ESPNOW_OTA_HOST_CHUNK    1024U       /* Matches ESPNOW_OTA_CHUNK_MAX (halves serial+RF round trips) */
#define ESPNOW_OTA_APP_MAGIC     0xE9U       /* ESP-IDF image header magic */

typedef enum {
    ESPNOW_OTA_MSG_BEGIN  = 1,
    ESPNOW_OTA_MSG_DATA   = 2,
    ESPNOW_OTA_MSG_ACK    = 3,
    ESPNOW_OTA_MSG_COMMIT = 4,
    ESPNOW_OTA_MSG_ABORT  = 5,
} espnow_ota_msg_type_t;

typedef enum {
    ESPNOW_OTA_STATUS_OK     = 0,
    ESPNOW_OTA_STATUS_RETRY  = 1,
    ESPNOW_OTA_STATUS_REJECT = 2,
} espnow_ota_status_t;

typedef enum {
    ESPNOW_OTA_ERR_NONE       = 0,
    ESPNOW_OTA_ERR_MAGIC      = 1,
    ESPNOW_OTA_ERR_SIZE       = 2,
    ESPNOW_OTA_ERR_CHIP       = 3,
    ESPNOW_OTA_ERR_APP_MAGIC  = 4,
    ESPNOW_OTA_ERR_HASH       = 5,
    ESPNOW_OTA_ERR_FLASH      = 6,
    ESPNOW_OTA_ERR_OFFSET     = 7,
    ESPNOW_OTA_ERR_STATE      = 8,
} espnow_ota_err_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint8_t  msg_type;
    uint8_t  reserved[3];
    uint16_t chip_id;
    uint16_t chunk_size;
    uint32_t image_size;
    uint32_t total_chunks;
    uint8_t  sha256[ESPNOW_OTA_SHA256_LEN];
    char     version[ESPNOW_OTA_VER_LEN];
} espnow_ota_begin_pkt_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint8_t  msg_type;
    uint8_t  reserved;
    uint16_t payload_len;
    uint32_t seq;
    uint32_t offset;
    uint32_t crc32;
    uint8_t  payload[ESPNOW_OTA_CHUNK_MAX];
} espnow_ota_data_pkt_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint8_t  msg_type;
    uint8_t  status;
    uint8_t  err_code;
    uint8_t  reserved;
    uint32_t seq;
    uint32_t next_offset;
} espnow_ota_ack_pkt_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint8_t  msg_type;
    uint8_t  reserved[3];
    uint32_t image_size;
    uint8_t  sha256[ESPNOW_OTA_SHA256_LEN];
} espnow_ota_commit_pkt_t;

/* Pure-C IEEE 802.3 CRC-32 for chunk integrity checks (host-testable). */
uint32_t espnow_ota_crc32(const uint8_t *data, size_t len);

/* Validate BEGIN metadata against partition capacity and target chip_id. */
espnow_ota_err_t espnow_ota_validate_begin(const espnow_ota_begin_pkt_t *pkt,
                                           uint32_t partition_size,
                                           uint16_t local_chip_id);

/* Validate first-chunk ESP-IDF image header magic & chip_id (when offset == 0). */
espnow_ota_err_t espnow_ota_validate_first_chunk(const uint8_t *data,
                                                 size_t len,
                                                 uint16_t expected_chip_id);

/* Constant-time-style 32-byte digest comparison (returns true if equal). */
bool espnow_ota_sha256_equal(const uint8_t a[ESPNOW_OTA_SHA256_LEN],
                             const uint8_t b[ESPNOW_OTA_SHA256_LEN]);

/* Pure-C base64 decoder for serial host-push chunks. Returns decoded length or -1 on error. */
int espnow_ota_b64_decode(const char *in, uint8_t *out, size_t out_max);

/* Parse 64-char hex SHA-256 string into 32 bytes. Returns true on success. */
bool espnow_ota_parse_sha256_hex(const char *hex, uint8_t out[ESPNOW_OTA_SHA256_LEN]);

const char *espnow_ota_err_name(espnow_ota_err_t err);

/* Fixed-depth FIFO ring buffer for offloading OTA RX packets out of Wi-Fi callback. */
#define ESPNOW_OTA_RX_RING_DEPTH 4U

typedef struct {
    uint8_t  src_mac[6];
    uint16_t len;
    uint8_t  data[sizeof(espnow_ota_data_pkt_t)];
} espnow_ota_rx_item_t;

typedef struct {
    espnow_ota_rx_item_t items[ESPNOW_OTA_RX_RING_DEPTH];
    uint8_t              head;
    uint8_t              tail;
    uint8_t              count;
    uint32_t             dropped;
} espnow_ota_rx_ring_t;

void espnow_ota_rx_ring_init(espnow_ota_rx_ring_t *r);
bool espnow_ota_rx_ring_push(espnow_ota_rx_ring_t *r, const uint8_t src_mac[6], const uint8_t *data, size_t len);
bool espnow_ota_rx_ring_pop(espnow_ota_rx_ring_t *r, espnow_ota_rx_item_t *out);

#ifdef __cplusplus
}
#endif
