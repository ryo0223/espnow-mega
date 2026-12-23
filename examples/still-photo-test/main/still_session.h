// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "still_proto.h"
#include "fec_rs2.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 2-slot sliding active-block RS(K,M) (M<=4) parity cache.
 * Supports D=1 and D=2 inter-block packet interleaving while keeping parity RAM
 * to 2 * 4 * 1446 B (~11.3 KB), leaving ample ESP32-C6 internal SRAM alongside
 * the 192 KB 2048x1536 JPEG buffer. */
#define STILL_FEC_WINDOW_BLKS 2

typedef struct {
    int32_t  block_id;                                      /* -1 = unused */
    uint8_t  p_mask;                                        /* bit0..3: P0..P3 valid */
    bool     is_rs4;                                        /* true=Cauchy RS(K,M), false=legacy RS(K,2) */
    uint8_t  parity[FEC_RS_MAX_M][STILL_CHUNK_PAYLOAD_MAX]; /* up to 4 parity chunks */
} still_fec_slot_t;

typedef struct {
    uint8_t          *photo_buf;      /* Caller-provided buffer of >= STILL_MAX_PHOTO_BYTES */
    size_t            photo_buf_cap;
    still_fec_slot_t  fec_slots[STILL_FEC_WINDOW_BLKS];
    uint8_t           present[STILL_MAX_CHUNKS];
    uint32_t          photo_id;
    uint32_t          frame_len;
    uint16_t          total_chunks;
    uint16_t          received_chunks;
    uint16_t          fec_recovered;
    uint8_t           fec_k;
    uint8_t           fec_m;
    int64_t           start_us;
    bool              active;
    bool              completed;
} still_reasm_t;

void     still_reasm_init(still_reasm_t *r, uint8_t *photo_buf, size_t cap);
void     still_reasm_reset(still_reasm_t *r);
bool     still_reasm_begin(still_reasm_t *r, uint32_t photo_id, uint32_t frame_len,
                           uint16_t total_chunks, uint8_t fec_k, uint8_t fec_m,
                           int64_t now_us);
bool     still_reasm_on_chunk(still_reasm_t *r, const still_chunk_hdr_t *hdr,
                              const uint8_t *payload, size_t payload_len,
                              int64_t now_us);
bool     still_reasm_finalize(still_reasm_t *r);

/* Last-delivered PHOTO_ACK cache so RX can reply to late/retried PHOTO_DONE packets
 * after early completion on data chunks (e.g., while TX is finishing RS parity). */
typedef struct {
    bool             valid;
    uint32_t         photo_id;
    still_ctrl_pkt_t pkt;
} still_ack_cache_t;

void     still_ack_cache_init(still_ack_cache_t *c);
void     still_ack_cache_store(still_ack_cache_t *c, uint32_t photo_id, const still_ctrl_pkt_t *ack);
bool     still_ack_cache_lookup(const still_ack_cache_t *c, uint32_t photo_id, still_ctrl_pkt_t *out);
bool     still_tx_photo_ack_matches(bool got_ack, const still_ctrl_pkt_t *ack, uint32_t photo_id);
/* True when Still TX must leave the current session and re-handshake on Rendezvous Ch 11. */
bool     still_tx_rehandshake_needed(bool ota_completed, bool peer_rebooted,
                                     bool got_ack, float per_pct, uint32_t consec_no_ack);

/* Session scheduling helpers (30s capture interval, 5-min RX stop timer) */
bool     still_session_should_stop(int64_t start_us, int64_t now_us, uint16_t duration_sec);
int64_t  still_session_next_capture_us(int64_t start_us, uint32_t photo_idx, uint16_t interval_sec);

#ifdef __cplusplus
}
#endif
