// SPDX-License-Identifier: Apache-2.0
#include "still_session.h"
#include "fec_rs2.h"

#include <string.h>

static void try_decode_cur_block(still_reasm_t *r) {
    if (!r->active || r->cur_blk < 0 || r->fec_k == 0 || r->fec_m == 0 || r->cur_p_mask == 0) {
        return;
    }
    uint16_t blk_start = (uint16_t)((uint32_t)r->cur_blk * r->fec_k);
    if (blk_start >= r->total_chunks) {
        return;
    }
    uint16_t blk_len = r->total_chunks - blk_start;
    if (blk_len > r->fec_k) {
        blk_len = r->fec_k;
    }
    if (blk_len == 0 || blk_len > FEC_RS2_MAX_K) {
        return;
    }

    uint8_t *ptrs[FEC_RS2_MAX_K];
    bool pres[FEC_RS2_MAX_K];
    uint16_t missing = 0;
    uint8_t tail_scratch[STILL_CHUNK_PAYLOAD_MAX];
    int tail_idx = -1;

    for (uint16_t bi = 0; bi < blk_len; bi++) {
        uint16_t ci = blk_start + bi;
        size_t off = (size_t)ci * STILL_CHUNK_PAYLOAD_MAX;
        size_t clen = (off < r->frame_len) ? (r->frame_len - off) : 0;
        if (clen > STILL_CHUNK_PAYLOAD_MAX) {
            clen = STILL_CHUNK_PAYLOAD_MAX;
        }
        pres[bi] = (r->present[ci] != 0);
        if (!pres[bi]) {
            missing++;
        }
        if (clen < STILL_CHUNK_PAYLOAD_MAX) {
            /* Last chunk of frame is zero-padded during FEC encoding */
            tail_idx = (int)bi;
            memset(tail_scratch, 0, sizeof(tail_scratch));
            if (pres[bi] && clen > 0) {
                memcpy(tail_scratch, r->photo_buf + off, clen);
            }
            ptrs[bi] = tail_scratch;
        } else {
            ptrs[bi] = r->photo_buf + off;
        }
    }

    if (missing == 0 || missing > 2) {
        return;
    }
    const uint8_t *p0_ptr = (r->cur_p_mask & 1U) ? r->p0 : NULL;
    const uint8_t *p1_ptr = (r->cur_p_mask & 2U) ? r->p1 : NULL;
    int rec = fec_rs2_decode(ptrs, pres, blk_len, STILL_CHUNK_PAYLOAD_MAX, p0_ptr, p1_ptr);
    if (rec > 0) {
        for (uint16_t bi = 0; bi < blk_len; bi++) {
            uint16_t ci = blk_start + bi;
            if (!r->present[ci] && pres[bi]) {
                if ((int)bi == tail_idx) {
                    size_t off = (size_t)ci * STILL_CHUNK_PAYLOAD_MAX;
                    size_t clen = (off < r->frame_len) ? (r->frame_len - off) : 0;
                    if (clen > STILL_CHUNK_PAYLOAD_MAX) {
                        clen = STILL_CHUNK_PAYLOAD_MAX;
                    }
                    if (clen > 0) {
                        memcpy(r->photo_buf + off, tail_scratch, clen);
                    }
                }
                r->present[ci] = 1;
                r->received_chunks++;
                r->fec_recovered++;
            }
        }
    }
}

void still_reasm_init(still_reasm_t *r, uint8_t *photo_buf, size_t cap) {
    memset(r, 0, sizeof(*r));
    r->photo_buf = photo_buf;
    r->photo_buf_cap = cap;
    r->cur_blk = -1;
}

void still_reasm_reset(still_reasm_t *r) {
    uint8_t *buf = r->photo_buf;
    size_t cap = r->photo_buf_cap;
    still_reasm_init(r, buf, cap);
}

bool still_reasm_begin(still_reasm_t *r, uint32_t photo_id, uint32_t frame_len,
                       uint16_t total_chunks, uint8_t fec_k, uint8_t fec_m,
                       int64_t now_us) {
    if (!r || !r->photo_buf || frame_len == 0 || frame_len > r->photo_buf_cap) {
        return false;
    }
    uint16_t expected_chunks = (uint16_t)((frame_len + STILL_CHUNK_PAYLOAD_MAX - 1U) / STILL_CHUNK_PAYLOAD_MAX);
    if (total_chunks == 0 || total_chunks > STILL_MAX_CHUNKS || total_chunks != expected_chunks) {
        return false;
    }
    if (fec_k > FEC_RS2_MAX_K || fec_m > FEC_RS2_MAX_M) {
        return false;
    }

    memset(r->present, 0, sizeof(r->present));
    r->photo_id = photo_id;
    r->frame_len = frame_len;
    r->total_chunks = total_chunks;
    r->received_chunks = 0;
    r->fec_recovered = 0;
    r->fec_k = fec_k;
    r->fec_m = fec_m;
    r->cur_blk = -1;
    r->cur_p_mask = 0;
    r->start_us = now_us;
    r->active = true;
    r->completed = false;
    return true;
}

bool still_reasm_on_chunk(still_reasm_t *r, const still_chunk_hdr_t *hdr,
                          const uint8_t *payload, size_t payload_len,
                          int64_t now_us) {
    if (!r || !hdr || !payload || hdr->magic != STILL_CHUNK_MAGIC) {
        return false;
    }
    if (payload_len > STILL_CHUNK_PAYLOAD_MAX) {
        return false;
    }
    if (!r->active || r->photo_id != hdr->photo_id) {
        if (!still_reasm_begin(r, hdr->photo_id, hdr->frame_len,
                               hdr->total_chunks, hdr->fec_k, hdr->fec_m, now_us)) {
            return false;
        }
    }
    if (r->completed) {
        return true;
    }

    if (hdr->flags & STILL_FLAG_PARITY) {
        if (r->fec_k == 0 || r->fec_m == 0 || payload_len != STILL_CHUNK_PAYLOAD_MAX) {
            return false;
        }
        int32_t blk_id = (int32_t)(hdr->chunk_idx >> 2);
        uint8_t pidx = (uint8_t)(hdr->chunk_idx & 0x3U);
        if (pidx >= FEC_RS2_MAX_M) {
            return false;
        }
        if (r->cur_blk != blk_id) {
            try_decode_cur_block(r);
            r->cur_blk = blk_id;
            r->cur_p_mask = 0;
        }
        if (pidx == 0) {
            memcpy(r->p0, payload, STILL_CHUNK_PAYLOAD_MAX);
            r->cur_p_mask |= 1U;
        } else {
            memcpy(r->p1, payload, STILL_CHUNK_PAYLOAD_MAX);
            r->cur_p_mask |= 2U;
        }
        try_decode_cur_block(r);
    } else {
        uint16_t ci = hdr->chunk_idx;
        if (ci >= r->total_chunks) {
            return false;
        }
        if (r->fec_k > 0) {
            int32_t blk_id = (int32_t)(ci / r->fec_k);
            if (r->cur_blk >= 0 && r->cur_blk != blk_id) {
                try_decode_cur_block(r);
                r->cur_blk = blk_id;
                r->cur_p_mask = 0;
            } else if (r->cur_blk < 0) {
                r->cur_blk = blk_id;
                r->cur_p_mask = 0;
            }
        }
        if (!r->present[ci]) {
            size_t off = (size_t)ci * STILL_CHUNK_PAYLOAD_MAX;
            size_t max_copy = r->frame_len - off;
            size_t copy_len = (payload_len < max_copy) ? payload_len : max_copy;
            memcpy(r->photo_buf + off, payload, copy_len);
            r->present[ci] = 1;
            r->received_chunks++;
        }
    }

    if (r->received_chunks >= r->total_chunks) {
        r->completed = true;
    }
    return r->completed;
}

bool still_reasm_finalize(still_reasm_t *r) {
    if (!r || !r->active) {
        return false;
    }
    if (!r->completed) {
        try_decode_cur_block(r);
        if (r->received_chunks >= r->total_chunks) {
            r->completed = true;
        }
    }
    return r->completed;
}

bool still_session_should_stop(int64_t start_us, int64_t now_us, uint16_t duration_sec) {
    if (duration_sec == 0 || now_us < start_us) {
        return false;
    }
    int64_t dur_us = (int64_t)duration_sec * 1000000LL;
    return (now_us - start_us) >= dur_us;
}

int64_t still_session_next_capture_us(int64_t start_us, uint32_t photo_idx, uint16_t interval_sec) {
    return start_us + ((int64_t)photo_idx * (int64_t)interval_sec * 1000000LL);
}
