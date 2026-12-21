// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Lightweight pure-C authentication & anti-replay module for control-plane protocols
 * (remote_cfg and ota_proto).
 *
 * - Uses standard FIPS 180-4 SHA-256 and RFC 2104 HMAC-SHA256 (no external deps;
 *   identical bit-for-bit on host unit tests, ESP32-C6, ESP32-S3, ESP32-P4, ESP32-C5).
 * - Truncated 16-byte (128-bit) tag balances strong cryptographic authenticity with
 *   compact ESP-NOW control frames.
 * - Zero impact on bulk data-plane throughput (never called on video/bench frames).
 */

#define MEGA_AUTH_PSK_LEN     32U
#define MEGA_AUTH_SHA256_LEN  32U
#define MEGA_AUTH_TAG_LEN     16U  /* 128-bit truncated HMAC-SHA256 */
#define MEGA_AUTH_NONCE_LEN   8U   /* 64-bit anti-replay nonce */
#define MEGA_AUTH_TRAILER_LEN (MEGA_AUTH_NONCE_LEN + MEGA_AUTH_TAG_LEN) /* 24 B */

/* 64-entry sliding anti-replay window for strictly increasing or slightly reordered 64-bit nonces. */
typedef struct {
    bool     initialized;
    uint64_t max_nonce;
    uint64_t seen_mask; /* bit i (0..63) corresponds to (max_nonce - i) */
} mega_replay_win_t;

typedef struct {
    bool              enabled;
    bool              required; /* When true, reject unauthenticated legacy frames */
    uint8_t           psk[MEGA_AUTH_PSK_LEN];
    uint64_t          tx_nonce;
    mega_replay_win_t rx_win;
} mega_auth_state_t;

/* Pure-C FIPS 180-4 SHA-256. */
void mega_sha256(const uint8_t *data, size_t len, uint8_t out[MEGA_AUTH_SHA256_LEN]);

/* Pure-C RFC 2104 HMAC-SHA256. */
void mega_hmac_sha256(const uint8_t *key, size_t key_len,
                      const uint8_t *data, size_t data_len,
                      uint8_t out[MEGA_AUTH_SHA256_LEN]);

/*
 * Domain-separated truncated HMAC-SHA256 tag:
 *   tag = HMAC-SHA256(psk, domain || '\0' || part1 || part2)[0..MEGA_AUTH_TAG_LEN]
 */
void mega_auth_compute_tag(const uint8_t psk[MEGA_AUTH_PSK_LEN],
                           const char *domain,
                           const uint8_t *part1, size_t len1,
                           const uint8_t *part2, size_t len2,
                           uint8_t out_tag[MEGA_AUTH_TAG_LEN]);

/* Constant-time byte comparison. Returns true if equal. */
bool mega_auth_ct_equal(const uint8_t *a, const uint8_t *b, size_t len);

/* Parse 64-char hex PSK into 32 bytes. Returns false if length != 64 or invalid hex. */
bool mega_auth_parse_psk_hex(const char *hex, uint8_t out_psk[MEGA_AUTH_PSK_LEN]);

/* Replay window helpers (returns true iff nonce is fresh and records it). */
void mega_replay_win_reset(mega_replay_win_t *w);
bool mega_replay_win_check_only(const mega_replay_win_t *w, uint64_t nonce);
bool mega_replay_win_check_and_update(mega_replay_win_t *w, uint64_t nonce);

/* Auth state helpers. */
void     mega_auth_init(mega_auth_state_t *st);
bool     mega_auth_set_psk(mega_auth_state_t *st, const uint8_t psk[MEGA_AUTH_PSK_LEN], bool required);
bool     mega_auth_set_psk_hex(mega_auth_state_t *st, const char *hex, bool required);
uint64_t mega_auth_next_nonce(mega_auth_state_t *st);

#ifdef __cplusplus
}
#endif
