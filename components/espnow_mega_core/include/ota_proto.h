// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "mega_auth.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Reusable ESP-NOW OTA protocol, sliding-window TX tracker, RX ring buffer,
 * and pure-C validators (bench first; video/still can reuse).
 *
 * Wire framing (fits ESP-NOW v2.0 1470B MTU: 20B header + 1440B payload = 1460B):
 * - OTA_BEGIN:  magic, msg_type=1, window_size, chip_id, chunk_size, image_size,
 *               total_chunks, sha256[32], version[32]
 * - OTA_DATA:   magic, msg_type=2, payload_len, seq, offset, crc32, payload[<=1440]
 * - OTA_ACK:    magic, msg_type=3, status, err_code, seq, next_offset, sack_mask, rx_free
 * - OTA_COMMIT: magic, msg_type=4, image_size, sha256[32]
 * - OTA_ABORT:  magic, msg_type=5
 *
 * Binary serial host-push framing ("OTB1", 16B header + raw payload):
 * - Entered explicitly via console command `ota bpush <size> <chip_id> <sha256> [win]`.
 * - Always exits back to text console on COMMIT, ABORT, error, or inactivity timeout.
 *
 * Safety invariants:
 * - Never switch boot partition until ALL chunks are written, full image SHA-256 matches,
 *   and chip_id + ESP-IDF app magic match.
 * - On boot, callers mark pending OTA image valid only after health check; otherwise rollback.
 */

#define ESPNOW_OTA_MAGIC          0x4F544131U /* "OTA1" */
#define ESPNOW_OTA_SHA256_LEN     32U
#define ESPNOW_OTA_VER_LEN        32U
#define ESPNOW_OTA_CHUNK_MAX      1440U       /* 20B hdr + 1440B = 1460B <= 1470B ESP-NOW v2 MTU */
#define ESPNOW_OTA_HOST_CHUNK     1440U       /* Binary host-push chunk size */
#define ESPNOW_OTA_B64_CHUNK      1024U       /* Legacy base64 text-console chunk size */
#define ESPNOW_OTA_APP_MAGIC      0xE9U       /* ESP-IDF image header magic */
#define ESPNOW_OTA_FLASH_SEC_SZ   4096U       /* SPI NOR erase sector size */
#define ESPNOW_OTA_WRITE_BUF_SZ   16384U      /* DRAM write staging size (16 KB, cuts flash cache-disable cycles 4x) */

#define ESPNOW_OTA_WIN_DEFAULT    8U          /* Default pipelined window (faster AIMD start) */
#define ESPNOW_OTA_WIN_MAX        16U         /* Hard upper bound on pipelined window */
#define ESPNOW_OTA_RX_RING_DEPTH  16U         /* >= WIN_MAX to absorb bursts during flash erase */

/* Control handshake (BEGIN / COMMIT) retry cadence & wall-clock budgets */
#define ESPNOW_OTA_BEGIN_RETRY_US       600000LL   /* 600 ms cadence -> >=6 retries inside 4 s RX link watchdog */
#define ESPNOW_OTA_BEGIN_FALLBACK_AT    5U         /* Fall back to 6 Mbps at 3.0 s (>2.8 s dirty erase, <4 s RX watchdog) */
#define ESPNOW_OTA_BEGIN_ERASE_DEFER_US 4000000LL  /* Defer BEGIN retries when RX confirms pre-erase in progress */
#define ESPNOW_OTA_BEGIN_TIMEOUT_US     15000000LL /* 15 s total wall-clock budget (dirty flash pre-erase + RF RTT) */
#define ESPNOW_OTA_COMMIT_RETRY_US      1000000LL  /* 1 s COMMIT retry cadence (covers SHA-256 verification) */
#define ESPNOW_OTA_COMMIT_TIMEOUT_US    12500000LL /* 12.5 s total COMMIT wall-clock budget */

/* Control-packet authentication flag (stored in reserved[0] / reserved) & trailer size */
#define ESPNOW_OTA_FLAG_AUTH      0x01U
#define ESPNOW_OTA_AUTH_TRAILER_LEN MEGA_AUTH_TRAILER_LEN /* 8B nonce + 16B truncated HMAC-SHA256 */

/* Binary serial framing for host-push (`ota bpush`) */
#define ESPNOW_OTA_BIN_MAGIC_0    0x4FU       /* 'O' */
#define ESPNOW_OTA_BIN_MAGIC_1    0x54U       /* 'T' */
#define ESPNOW_OTA_BIN_MAGIC_2    0x42U       /* 'B' */
#define ESPNOW_OTA_BIN_MAGIC_3    0x31U       /* '1' */
#define ESPNOW_OTA_BIN_MAGIC      0x3142544FU /* "OTB1" LE */

typedef enum {
    ESPNOW_OTA_BIN_OP_DATA   = 1,
    ESPNOW_OTA_BIN_OP_COMMIT = 2,
    ESPNOW_OTA_BIN_OP_ABORT  = 3,
} espnow_ota_bin_op_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;       /* ESPNOW_OTA_BIN_MAGIC ("OTB1") */
    uint8_t  op;          /* espnow_ota_bin_op_t */
    uint8_t  flags;       /* 0 */
    uint16_t payload_len; /* <= ESPNOW_OTA_CHUNK_MAX */
    uint32_t seq;         /* Chunk sequence number (DATA) */
    uint32_t crc32;       /* IEEE 802.3 CRC-32 of payload[0..payload_len] */
} espnow_ota_bin_hdr_t;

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
    uint8_t  window_size; /* Requested pipelined window (0 or 1 = stop-and-wait, 2..16 = pipelined) */
    uint8_t  reserved[2];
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
    uint32_t seq;         /* Acked seq (OK) or next expected seq (RETRY/cumulative) */
    uint32_t next_offset; /* Cumulative written_bytes on RX */
    uint16_t sack_mask;   /* Optional SACK bitmap for chunks beyond next_offset */
    uint16_t rx_free;     /* Free RX ring slots advertised for flow control */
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

/* Round image_size up to 4 KB SPI flash sector boundary (0 on overflow/zero). */
uint32_t espnow_ota_aligned_erase_size(uint32_t image_size);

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

/* Pure-C base64 decoder for legacy serial host-push chunks. Returns decoded length or -1 on error. */
int espnow_ota_b64_decode(const char *in, uint8_t *out, size_t out_max);

/* Parse 64-char hex SHA-256 string into 32 bytes. Returns true on success. */
bool espnow_ota_parse_sha256_hex(const char *hex, uint8_t out[ESPNOW_OTA_SHA256_LEN]);

const char *espnow_ota_err_name(espnow_ota_err_t err);

/* Clamp requested window size into [1, ESPNOW_OTA_WIN_MAX]. */
uint8_t espnow_ota_clamp_window(uint32_t requested);

/* Fixed-depth FIFO ring buffer for offloading OTA RX packets out of Wi-Fi callback. */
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

void     espnow_ota_rx_ring_init(espnow_ota_rx_ring_t *r);
bool     espnow_ota_rx_ring_push(espnow_ota_rx_ring_t *r, const uint8_t src_mac[6], const uint8_t *data, size_t len);
bool     espnow_ota_rx_ring_pop(espnow_ota_rx_ring_t *r, espnow_ota_rx_item_t *out);
uint16_t espnow_ota_rx_ring_free(const espnow_ota_rx_ring_t *r);

/* Bounded sliding-window TX tracker for pipelined ESP-NOW OTA (pure C, host-testable). */
typedef struct {
    bool     occupied;
    bool     acked;
    uint8_t  retries;
    uint16_t payload_len;
    uint32_t seq;
    uint32_t offset;
    uint32_t crc32;
    int64_t  last_tx_us;
    uint8_t  payload[ESPNOW_OTA_CHUNK_MAX];
} espnow_ota_tx_slot_t;

typedef struct {
    uint16_t             chunk_size;
    uint8_t              win_size;         /* Upper ceiling (max_win, 1..ESPNOW_OTA_WIN_MAX) */
    uint8_t              cwnd;             /* AIMD congestion window (starts <= ESPNOW_OTA_WIN_DEFAULT) */
    uint8_t              ssthresh;         /* AIMD threshold */
    uint16_t             clean_acks;       /* Consecutive clean retired chunks since last cwnd growth */
    uint16_t             rx_free;          /* Peer RX ring free slots */
    uint32_t             base_seq;
    uint32_t             next_seq;
    uint32_t             loss_recover_seq; /* Prevents multiple cwnd halves within one loss burst */
    int64_t              last_loss_us;     /* Timestamp of last NACK/RTO for fast post-loss recovery */
    uint32_t             acked_bytes;
    uint32_t             pushed_bytes;
    espnow_ota_tx_slot_t slots[ESPNOW_OTA_WIN_MAX];
} espnow_ota_tx_win_t;

void     espnow_ota_tx_win_init(espnow_ota_tx_win_t *w, uint16_t chunk_size, uint8_t win_size);
void     espnow_ota_tx_win_set_rx_free(espnow_ota_tx_win_t *w, uint16_t rx_free);
uint32_t espnow_ota_tx_win_eff_window(const espnow_ota_tx_win_t *w);
uint32_t espnow_ota_tx_win_in_flight(const espnow_ota_tx_win_t *w);
bool     espnow_ota_tx_win_can_push(const espnow_ota_tx_win_t *w);

/* AIMD multiplicative decrease on NACK or RTO (at most once per loss recovery epoch). */
void     espnow_ota_tx_win_on_loss(espnow_ota_tx_win_t *w, int64_t now_us);

/* Push next sequential chunk into window; returns pointer to populated slot or NULL if full/invalid. */
espnow_ota_tx_slot_t *espnow_ota_tx_win_push(espnow_ota_tx_win_t *w,
                                             uint32_t seq,
                                             const uint8_t *payload,
                                             uint16_t payload_len,
                                             uint32_t crc32,
                                             int64_t now_us);

/*
 * Process a cumulative ACK (`next_offset`) + optional `sack_mask` (bit i = base_seq + 1 + i).
 * Advances `base_seq` and `acked_bytes`; returns number of newly-retired slots.
 */
uint32_t espnow_ota_tx_win_on_ack(espnow_ota_tx_win_t *w,
                                  uint32_t next_offset,
                                  uint16_t sack_mask);

/*
 * Find earliest unacked slot needing retransmission.
 * If `force_immediate` is true (e.g. RX sent RETRY NACK), returns the earliest unacked slot
 * whose `last_tx_us` is at least `min_gap_us` old; otherwise requires `(now_us - last_tx_us) >= rto_us`.
 */
espnow_ota_tx_slot_t *espnow_ota_tx_win_next_retry(espnow_ota_tx_win_t *w,
                                                   int64_t now_us,
                                                   int64_t rto_us,
                                                   bool force_immediate,
                                                   int64_t min_gap_us);

/*
 * Control-frame HMAC-SHA256 authentication helpers (BEGIN / COMMIT / ABORT / ACK).
 * Authenticated wire frame = base struct (with ESPNOW_OTA_FLAG_AUTH set in reserved byte)
 *                          + 8B LE nonce + 16B truncated HMAC-SHA256 tag.
 *
 * `domain` must separate message types ("OTA1-BEGIN", "OTA1-COMMIT", "OTA1-ABORT", "OTA1-ACK").
 * Binding `image_size` + `sha256` + `nonce` in BEGIN & COMMIT cryptographically protects the
 * entire firmware image with zero per-chunk HMAC overhead on OTA_DATA.
 */
size_t espnow_ota_auth_append(const uint8_t psk[MEGA_AUTH_PSK_LEN],
                              const char *domain,
                              uint8_t *buf, size_t base_len, size_t buf_cap,
                              uint64_t nonce);
bool   espnow_ota_auth_verify(const uint8_t psk[MEGA_AUTH_PSK_LEN],
                              const char *domain,
                              const uint8_t *buf, size_t total_len, size_t base_len,
                              uint64_t *nonce_out);

/*
 * Pure-C wall-clock retry & deadline scheduler for OTA control frames (BEGIN / COMMIT).
 * Decouples fast retransmission cadence (e.g. 600 ms, keeping peers inside the 4 s RX
 * link watchdog even if the first frame drops) from the long total erase/verify budget
 * (15 s), and never discards late ACKs across retry boundaries.
 */
typedef struct {
    int64_t  start_us;
    int64_t  last_tx_us;
    int64_t  next_tx_us;
    int64_t  retry_interval_us;
    int64_t  timeout_us;
    uint32_t attempts;
    bool     fallback_suppressed; /* True once peer confirms receipt (e.g. pre-erase progress ACK) */
} espnow_ota_ctrl_retry_t;

void     espnow_ota_ctrl_retry_init(espnow_ota_ctrl_retry_t *r,
                                    int64_t now_us,
                                    int64_t retry_interval_us,
                                    int64_t timeout_us);
bool     espnow_ota_ctrl_retry_expired(const espnow_ota_ctrl_retry_t *r, int64_t now_us);
bool     espnow_ota_ctrl_retry_should_tx(const espnow_ota_ctrl_retry_t *r, int64_t now_us);
bool     espnow_ota_ctrl_retry_should_fallback(const espnow_ota_ctrl_retry_t *r, uint32_t fallback_at);
void     espnow_ota_ctrl_retry_mark_tx(espnow_ota_ctrl_retry_t *r, int64_t now_us);
/* Defer next retry by `defer_us` and suppress rate fallback when peer acknowledges receipt (erasing). */
void     espnow_ota_ctrl_retry_defer(espnow_ota_ctrl_retry_t *r, int64_t now_us, int64_t defer_us);
uint32_t espnow_ota_ctrl_retry_wait_ms(const espnow_ota_ctrl_retry_t *r, int64_t now_us);

/* Typed control-packet auth wrappers. */
static inline bool espnow_ota_pkt_has_auth(const uint8_t *buf, size_t len, size_t base_len) {
    if (!buf || len < (base_len + ESPNOW_OTA_AUTH_TRAILER_LEN)) return false;
    uint8_t msg_type = buf[4];
    size_t flag_off;
    if (msg_type == (uint8_t)ESPNOW_OTA_MSG_BEGIN) {
        flag_off = offsetof(espnow_ota_begin_pkt_t, reserved);
    } else if (msg_type == (uint8_t)ESPNOW_OTA_MSG_COMMIT) {
        flag_off = offsetof(espnow_ota_commit_pkt_t, reserved);
    } else {
        flag_off = offsetof(espnow_ota_ack_pkt_t, reserved);
    }
    return (buf[flag_off] & ESPNOW_OTA_FLAG_AUTH) != 0U;
}

#ifdef __cplusplus
}
#endif
