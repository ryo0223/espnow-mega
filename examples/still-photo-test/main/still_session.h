// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "still_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Streaming single-block RS(K,2) FEC photo reassembler.
 * Keeps parity RAM at just 2 * 1446 B (~2.9 KB) instead of holding all blocks,
 * leaving ample ESP32-C6 internal SRAM for a 192 KB 2048x1536 JPEG buffer. */
typedef struct {
    uint8_t  *photo_buf;      /* Caller-provided buffer of >= STILL_MAX_PHOTO_BYTES */
    size_t    photo_buf_cap;
    uint8_t   p0[STILL_CHUNK_PAYLOAD_MAX];
    uint8_t   p1[STILL_CHUNK_PAYLOAD_MAX];
    uint8_t   present[STILL_MAX_CHUNKS];
    uint32_t  photo_id;
    uint32_t  frame_len;
    uint16_t  total_chunks;
    uint16_t  received_chunks;
    uint16_t  fec_recovered;
    uint8_t   fec_k;
    uint8_t   fec_m;
    int32_t   cur_blk;
    uint8_t   cur_p_mask;     /* bit0: p0 valid, bit1: p1 valid */
    int64_t   start_us;
    bool      active;
    bool      completed;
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

/* Session scheduling helpers (30s capture interval, 5-min RX stop timer) */
bool     still_session_should_stop(int64_t start_us, int64_t now_us, uint16_t duration_sec);
int64_t  still_session_next_capture_us(int64_t start_us, uint32_t photo_idx, uint16_t interval_sec);

#ifdef __cplusplus
}
#endif
