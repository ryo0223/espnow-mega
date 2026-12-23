// SPDX-License-Identifier: Apache-2.0
#include "still_session.h"
#include "fec_rs2.h"

#include <string.h>

static bool block_is_complete(const still_reasm_t *r, int32_t block_id) {
    if (block_id < 0 || r->fec_k == 0) {
        return true;
    }
    uint16_t blk_start = (uint16_t)((uint32_t)block_id * r->fec_k);
    if (blk_start >= r->total_chunks) {
        return true;
    }
    uint16_t blk_len = r->total_chunks - blk_start;
    if (blk_len > r->fec_k) {
        blk_len = r->fec_k;
    }
    for (uint16_t bi = 0; bi < blk_len; bi++) {
        if (!r->present[blk_start + bi]) {
            return false;
        }
    }
    return true;
}

static void try_decode_slot(still_reasm_t *r, still_fec_slot_t *slot) {
    if (!r->active || !slot || slot->block_id < 0 || r->fec_k == 0 ||
        r->fec_m == 0 || slot->p_mask == 0) {
        return;
    }
    uint16_t blk_start = (uint16_t)((uint32_t)slot->block_id * r->fec_k);
    if (blk_start >= r->total_chunks) {
        return;
    }
    uint16_t blk_len = r->total_chunks - blk_start;
    if (blk_len > r->fec_k) {
        blk_len = r->fec_k;
    }
    if (blk_len == 0 || blk_len > FEC_RS_MAX_K) {
        return;
    }

    uint8_t *ptrs[FEC_RS_MAX_K];
    bool pres[FEC_RS_MAX_K];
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

    if (missing == 0) {
        return;
    }

    uint8_t avail_p = 0;
    const uint8_t *p_ptrs[FEC_RS_MAX_M] = { NULL, NULL, NULL, NULL };
    uint8_t max_m = slot->is_rs4 ? FEC_RS_MAX_M : FEC_RS2_MAX_M;
    for (uint8_t pi = 0; pi < max_m; pi++) {
        if (slot->p_mask & (1U << pi)) {
            p_ptrs[pi] = slot->parity[pi];
            avail_p++;
        }
    }
    if (missing > avail_p) {
        return;
    }

    int rec = slot->is_rs4
        ? fec_rs_decode(ptrs, pres, blk_len, max_m, STILL_CHUNK_PAYLOAD_MAX, p_ptrs)
        : fec_rs2_decode(ptrs, pres, blk_len, STILL_CHUNK_PAYLOAD_MAX, p_ptrs[0], p_ptrs[1]);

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

static still_fec_slot_t *find_slot(still_reasm_t *r, int32_t block_id) {
    for (int i = 0; i < STILL_FEC_WINDOW_BLKS; i++) {
        if (r->fec_slots[i].block_id == block_id) {
            return &r->fec_slots[i];
        }
    }
    return NULL;
}

static still_fec_slot_t *find_or_alloc_slot(still_reasm_t *r, int32_t block_id) {
    still_fec_slot_t *existing = find_slot(r, block_id);
    if (existing) {
        return existing;
    }
    /* Prefer an unused slot or one whose block is already fully complete */
    for (int i = 0; i < STILL_FEC_WINDOW_BLKS; i++) {
        if (r->fec_slots[i].block_id < 0 || block_is_complete(r, r->fec_slots[i].block_id)) {
            r->fec_slots[i].block_id = block_id;
            r->fec_slots[i].p_mask = 0;
            r->fec_slots[i].is_rs4 = false;
            return &r->fec_slots[i];
        }
    }
    /* Otherwise evict the oldest (lowest block_id) slot if incoming block_id is newer */
    int oldest = 0;
    for (int i = 1; i < STILL_FEC_WINDOW_BLKS; i++) {
        if (r->fec_slots[i].block_id < r->fec_slots[oldest].block_id) {
            oldest = i;
        }
    }
    if (block_id < r->fec_slots[oldest].block_id) {
        return NULL;
    }
    try_decode_slot(r, &r->fec_slots[oldest]);
    r->fec_slots[oldest].block_id = block_id;
    r->fec_slots[oldest].p_mask = 0;
    r->fec_slots[oldest].is_rs4 = false;
    return &r->fec_slots[oldest];
}

void still_reasm_init(still_reasm_t *r, uint8_t *photo_buf, size_t cap) {
    memset(r, 0, sizeof(*r));
    r->photo_buf = photo_buf;
    r->photo_buf_cap = cap;
    for (int i = 0; i < STILL_FEC_WINDOW_BLKS; i++) {
        r->fec_slots[i].block_id = -1;
    }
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
    if (fec_k > FEC_RS_MAX_K || fec_m > FEC_RS_MAX_M) {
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
    for (int i = 0; i < STILL_FEC_WINDOW_BLKS; i++) {
        r->fec_slots[i].block_id = -1;
        r->fec_slots[i].p_mask = 0;
        r->fec_slots[i].is_rs4 = false;
    }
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
        bool is_rs4 = (hdr->flags & STILL_FLAG_RS4) != 0;
        uint8_t pidx = is_rs4
            ? (uint8_t)(hdr->chunk_idx & 0x3U)
            : ((hdr->flags & STILL_FLAG_PARITY_P1) ? 1U : 0U);
        uint8_t max_p = is_rs4 ? FEC_RS_MAX_M : FEC_RS2_MAX_M;
        if (pidx >= max_p) {
            return false;
        }
        still_fec_slot_t *slot = find_or_alloc_slot(r, blk_id);
        if (slot) {
            memcpy(slot->parity[pidx], payload, STILL_CHUNK_PAYLOAD_MAX);
            slot->p_mask |= (uint8_t)(1U << pidx);
            slot->is_rs4 = is_rs4;
            try_decode_slot(r, slot);
        }
    } else {
        uint16_t ci = hdr->chunk_idx;
        if (ci >= r->total_chunks) {
            return false;
        }
        if (!r->present[ci]) {
            size_t off = (size_t)ci * STILL_CHUNK_PAYLOAD_MAX;
            size_t max_copy = r->frame_len - off;
            size_t copy_len = (payload_len < max_copy) ? payload_len : max_copy;
            memcpy(r->photo_buf + off, payload, copy_len);
            r->present[ci] = 1;
            r->received_chunks++;
            if (r->fec_k > 0 && r->fec_m > 0) {
                int32_t blk_id = (int32_t)(ci / r->fec_k);
                still_fec_slot_t *slot = find_slot(r, blk_id);
                if (slot) {
                    try_decode_slot(r, slot);
                }
            }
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
        for (int i = 0; i < STILL_FEC_WINDOW_BLKS; i++) {
            try_decode_slot(r, &r->fec_slots[i]);
        }
        if (r->received_chunks >= r->total_chunks) {
            r->completed = true;
        }
    }
    return r->completed;
}

void still_ack_cache_init(still_ack_cache_t *c) {
    if (!c) return;
    memset(c, 0, sizeof(*c));
}

void still_ack_cache_store(still_ack_cache_t *c, uint32_t photo_id, const still_ctrl_pkt_t *ack) {
    if (!c || !ack) return;
    c->valid = true;
    c->photo_id = photo_id;
    c->pkt = *ack;
}

bool still_ack_cache_lookup(const still_ack_cache_t *c, uint32_t photo_id, still_ctrl_pkt_t *out) {
    if (!c || !c->valid || c->photo_id != photo_id) {
        return false;
    }
    if (out) {
        *out = c->pkt;
    }
    return true;
}

bool still_tx_photo_ack_matches(bool got_ack, const still_ctrl_pkt_t *ack, uint32_t photo_id) {
    if (!got_ack || !ack) {
        return false;
    }
    return (ack->magic == STILL_CTRL_MAGIC &&
            ack->msg_type == (uint8_t)STILL_MSG_PHOTO_ACK &&
            ack->photo_id == (uint16_t)photo_id);
}

bool still_tx_rehandshake_needed(bool ota_completed, bool peer_rebooted,
                                 bool got_ack, float per_pct, uint32_t consec_no_ack) {
    if (ota_completed || peer_rebooted) {
        return true;
    }
    if (!got_ack && (per_pct >= 90.0f || consec_no_ack >= 2U)) {
        return true;
    }
    return false;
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
