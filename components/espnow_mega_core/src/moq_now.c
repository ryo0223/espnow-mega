// SPDX-License-Identifier: Apache-2.0
#include "moq_now.h"
#include <string.h>

typedef struct __attribute__((packed)) {
    uint32_t magic;       /* MOQ_NOW_CATALOG_MAGIC */
    uint8_t  catalog_ver;
    uint8_t  primary_ch;
    uint8_t  second_ch;
    uint8_t  bw_ht40;
    uint8_t  rung;
    uint8_t  num_tracks;
    uint8_t  rsv[2];
} moq_now_catalog_wire_hdr_t;

static inline bool moq_seq_is_newer(uint32_t g_new, uint16_t o_new,
                                    uint32_t g_cur, uint16_t o_cur) {
    int32_t dg = (int32_t)(g_new - g_cur);
    if (dg > 0) return true;
    if (dg < 0) return false;
    return (int16_t)(o_new - o_cur) > 0;
}

static inline bool moq_seq_is_older(uint32_t g_new, uint16_t o_new,
                                    uint32_t g_cur, uint16_t o_cur) {
    int32_t dg = (int32_t)(g_new - g_cur);
    if (dg < 0) return true;
    if (dg > 0) return false;
    return (int16_t)(o_new - o_cur) < 0;
}

static uint16_t moq_compute_sym_len(size_t obj_len, uint16_t total_frags) {
    if (total_frags <= 1U) {
        return (obj_len > 0U) ? (uint16_t)obj_len : 1U;
    }
    return (uint16_t)MOQ_NOW_MAX_PAYLOAD;
}

static size_t moq_frag_actual_len(size_t obj_len, uint16_t frag_idx) {
    size_t off = (size_t)frag_idx * MOQ_NOW_MAX_PAYLOAD;
    if (off >= obj_len) return 0U;
    size_t rem = obj_len - off;
    return (rem > MOQ_NOW_MAX_PAYLOAD) ? MOQ_NOW_MAX_PAYLOAD : rem;
}

static uint8_t moq_block_k(uint16_t total_frags, uint8_t fec_k, uint8_t block_id) {
    uint16_t start = (uint16_t)block_id * fec_k;
    if (start >= total_frags) return 0U;
    uint16_t rem = (uint16_t)(total_frags - start);
    return (rem > fec_k) ? fec_k : (uint8_t)rem;
}

/* ---------- Catalog encode / decode ---------- */

size_t moq_now_catalog_encode(const moq_now_catalog_t *cat, uint8_t *out, size_t out_cap) {
    if (!cat || !out || cat->num_tracks > MOQ_NOW_MAX_TRACKS) return 0U;
    size_t need = sizeof(moq_now_catalog_wire_hdr_t) +
                  (size_t)cat->num_tracks * sizeof(moq_now_track_desc_t);
    if (need > out_cap || need > MOQ_NOW_MAX_PAYLOAD) return 0U;

    moq_now_catalog_wire_hdr_t wh;
    memset(&wh, 0, sizeof(wh));
    wh.magic       = MOQ_NOW_CATALOG_MAGIC;
    wh.catalog_ver = cat->catalog_ver;
    wh.primary_ch  = cat->primary_ch;
    wh.second_ch   = cat->second_ch;
    wh.bw_ht40     = cat->bw_ht40;
    wh.rung        = cat->rung;
    wh.num_tracks  = cat->num_tracks;

    memcpy(out, &wh, sizeof(wh));
    if (cat->num_tracks > 0U) {
        memcpy(out + sizeof(wh), cat->tracks,
               (size_t)cat->num_tracks * sizeof(moq_now_track_desc_t));
    }
    return need;
}

bool moq_now_catalog_decode(const uint8_t *in, size_t in_len, moq_now_catalog_t *out) {
    if (!in || !out || in_len < sizeof(moq_now_catalog_wire_hdr_t)) return false;

    moq_now_catalog_wire_hdr_t wh;
    memcpy(&wh, in, sizeof(wh));
    if (wh.magic != MOQ_NOW_CATALOG_MAGIC || wh.num_tracks > MOQ_NOW_MAX_TRACKS) return false;

    size_t need = sizeof(wh) + (size_t)wh.num_tracks * sizeof(moq_now_track_desc_t);
    if (in_len < need) return false;

    memset(out, 0, sizeof(*out));
    out->catalog_ver = wh.catalog_ver;
    out->primary_ch  = wh.primary_ch;
    out->second_ch   = wh.second_ch;
    out->bw_ht40     = wh.bw_ht40;
    out->rung        = wh.rung;
    out->num_tracks  = wh.num_tracks;
    if (wh.num_tracks > 0U) {
        memcpy(out->tracks, in + sizeof(wh),
               (size_t)wh.num_tracks * sizeof(moq_now_track_desc_t));
    }
    return true;
}

/* ---------- TX Scheduler & Packetizer ---------- */

static void tx_release_slot(moq_now_tx_t *tx, int idx, bool completed) {
    moq_now_tx_slot_t *s = &tx->slots[idx];
    if (!s->active) return;
    uint8_t tid  = s->track_id;
    uint32_t gid = s->group_id;
    uint16_t oid = s->object_id;
    s->active = false;
    if (tx->cache_slot_idx == idx) {
        tx->cache_slot_idx = -1;
    }
    if (tx->release_cb) {
        tx->release_cb(tx->release_ctx, tid, gid, oid, completed);
    }
}

void moq_now_tx_init(moq_now_tx_t *tx, moq_now_tx_release_cb_t release_cb, void *release_ctx) {
    if (!tx) return;
    memset(tx, 0, sizeof(*tx));
    tx->release_cb     = release_cb;
    tx->release_ctx    = release_ctx;
    tx->cache_slot_idx = -1;
}

void moq_now_tx_cancel(moq_now_tx_t *tx) {
    if (!tx) return;
    for (int i = 0; i < (int)MOQ_NOW_TX_QUEUE_CAP; i++) {
        if (tx->slots[i].active) {
            tx_release_slot(tx, i, false);
        }
    }
    tx->cache_slot_idx = -1;
}

static bool slot_is_expired(const moq_now_tx_slot_t *s, uint32_t now_ms) {
    if (s->ttl_10ms == 0U) return false;
    uint32_t age_ms = now_ms - s->tx_ts_ms;
    return age_ms > (uint32_t)s->ttl_10ms * 10U;
}

static void tx_purge_expired(moq_now_tx_t *tx, uint32_t now_ms) {
    for (int i = 0; i < (int)MOQ_NOW_TX_QUEUE_CAP; i++) {
        if (tx->slots[i].active && slot_is_expired(&tx->slots[i], now_ms)) {
            tx->stats.objs_expired++;
            tx_release_slot(tx, i, false);
        }
    }
}

bool moq_now_tx_enqueue(moq_now_tx_t *tx, const moq_now_obj_desc_t *desc, uint32_t now_ms) {
    if (!tx || !desc) return false;
    if (desc->track_id >= MOQ_NOW_MAX_TRACKS) return false;
    if (desc->len > 0U && !desc->data) return false;

    uint16_t total_frags = (desc->len == 0U)
        ? 1U
        : (uint16_t)((desc->len + MOQ_NOW_MAX_PAYLOAD - 1U) / MOQ_NOW_MAX_PAYLOAD);
    if (total_frags > MOQ_NOW_MAX_FRAGS) return false;

    uint8_t fec_k = desc->fec_k;
    uint8_t fec_m = desc->fec_m;
    uint8_t fec_d = (desc->fec_d >= 2U) ? 2U : 1U;
    if (fec_m == 0U || fec_k == 0U) {
        fec_k = 0U;
        fec_m = 0U;
        fec_d = 1U;
    } else {
        if (fec_k > MOQ_NOW_MAX_FEC_K) fec_k = MOQ_NOW_MAX_FEC_K;
        if (fec_m > MOQ_NOW_MAX_FEC_M) fec_m = MOQ_NOW_MAX_FEC_M;
    }

    uint8_t num_blocks = 1U;
    if (fec_k > 0U) {
        uint16_t nb = (uint16_t)((total_frags + fec_k - 1U) / fec_k);
        if (nb > MOQ_NOW_MAX_FEC_BLOCKS) return false;
        num_blocks = (uint8_t)nb;
    }

    tx_purge_expired(tx, now_ms);

    /* Optionally replace an older queued object on the same track */
    int target_idx = -1;
    if (desc->replace_older_on_track) {
        for (int i = 0; i < (int)MOQ_NOW_TX_QUEUE_CAP; i++) {
            if (tx->slots[i].active && tx->slots[i].track_id == desc->track_id) {
                tx->stats.objs_dropped_replaced++;
                tx_release_slot(tx, i, false);
                target_idx = i;
                break;
            }
        }
    }

    /* Find free slot */
    if (target_idx < 0) {
        for (int i = 0; i < (int)MOQ_NOW_TX_QUEUE_CAP; i++) {
            if (!tx->slots[i].active) {
                target_idx = i;
                break;
            }
        }
    }

    /* If still full, evict lowest-priority (highest priority number) slot if strictly lower priority */
    if (target_idx < 0) {
        int worst_idx = -1;
        uint8_t worst_prio = desc->priority;
        for (int i = 0; i < (int)MOQ_NOW_TX_QUEUE_CAP; i++) {
            if (tx->slots[i].active && tx->slots[i].priority > worst_prio) {
                worst_prio = tx->slots[i].priority;
                worst_idx = i;
            }
        }
        if (worst_idx >= 0) {
            tx->stats.objs_dropped_full++;
            tx_release_slot(tx, worst_idx, false);
            target_idx = worst_idx;
        } else {
            tx->stats.objs_dropped_full++;
            return false;
        }
    }

    moq_now_tx_slot_t *s = &tx->slots[target_idx];
    memset(s, 0, sizeof(*s));
    s->active      = true;
    s->track_id    = desc->track_id;
    s->group_id    = desc->group_id;
    s->object_id   = desc->object_id;
    s->priority    = desc->priority;
    s->ttl_10ms    = desc->ttl_10ms;
    s->flags       = desc->flags & (MOQ_FLAG_KEY_OBJ | MOQ_FLAG_END_OF_GROUP);
    s->fec_k       = fec_k;
    s->fec_m       = fec_m;
    s->fec_d       = fec_d;
    s->tx_ts_ms    = now_ms;
    s->data        = desc->data;
    s->obj_len     = desc->len;
    s->total_frags = total_frags;
    s->sym_len     = moq_compute_sym_len(desc->len, total_frags);
    s->num_blocks  = num_blocks;

    if (tx->cache_slot_idx == target_idx) {
        tx->cache_slot_idx = -1;
    }

    tx->stats.objs_enqueued++;
    return true;
}

bool moq_now_tx_maybe_enqueue_catalog(moq_now_tx_t *tx,
                                      const moq_now_catalog_t *cat,
                                      uint32_t now_ms,
                                      uint32_t interval_ms,
                                      uint8_t fec_m) {
    if (!tx || !cat) return false;
    if (tx->catalog_group_id > 0U && interval_ms > 0U &&
        (uint32_t)(now_ms - tx->last_catalog_ms) < interval_ms) {
        return false;
    }
    size_t len = moq_now_catalog_encode(cat, tx->catalog_wire, sizeof(tx->catalog_wire));
    if (len == 0U) return false;

    tx->catalog_ver      = cat->catalog_ver;
    tx->catalog_wire_len = len;
    tx->last_catalog_ms  = now_ms;
    tx->catalog_group_id++;

    moq_now_obj_desc_t desc;
    memset(&desc, 0, sizeof(desc));
    desc.track_id               = MOQ_TRACK_CATALOG;
    desc.group_id               = tx->catalog_group_id;
    desc.object_id              = 0U;
    desc.priority               = MOQ_PRIO_CATALOG;
    desc.ttl_10ms               = (interval_ms >= 10U && interval_ms <= 2550U)
                                    ? (uint8_t)(interval_ms / 10U)
                                    : 25U;
    desc.flags                  = MOQ_FLAG_KEY_OBJ | MOQ_FLAG_END_OF_GROUP;
    desc.fec_k                  = (fec_m > 0U) ? 1U : 0U;
    desc.fec_m                  = (fec_m > MOQ_NOW_MAX_FEC_M) ? MOQ_NOW_MAX_FEC_M : fec_m;
    desc.fec_d                  = 1U;
    desc.data                   = tx->catalog_wire;
    desc.len                    = tx->catalog_wire_len;
    desc.replace_older_on_track = true;

    bool ok = moq_now_tx_enqueue(tx, &desc, now_ms);
    if (ok) {
        tx->stats.catalog_sent++;
    }
    return ok;
}

static int tx_pick_best_slot(const moq_now_tx_t *tx) {
    int best = -1;
    for (int i = 0; i < (int)MOQ_NOW_TX_QUEUE_CAP; i++) {
        const moq_now_tx_slot_t *s = &tx->slots[i];
        if (!s->active) continue;
        if (best < 0) {
            best = i;
            continue;
        }
        const moq_now_tx_slot_t *b = &tx->slots[best];
        if (s->priority < b->priority) {
            best = i;
        } else if (s->priority == b->priority) {
            /* Newest Group First, then lowest object_id within the same group */
            int32_t dg = (int32_t)(s->group_id - b->group_id);
            if (dg > 0 || (dg == 0 && s->object_id < b->object_id)) {
                best = i;
            }
        }
    }
    return best;
}

static void tx_ensure_parity_cache(moq_now_tx_t *tx, int slot_idx, uint8_t d_actual) {
    moq_now_tx_slot_t *s = &tx->slots[slot_idx];
    if (tx->cache_slot_idx == slot_idx && tx->cache_b0 == s->cur_b0) {
        return;
    }
    for (uint8_t lane = 0U; lane < d_actual; lane++) {
        uint8_t blk = (uint8_t)(s->cur_b0 + lane);
        uint8_t bk  = moq_block_k(s->total_frags, s->fec_k, blk);
        const uint8_t *dptrs[MOQ_NOW_MAX_FEC_K];
        uint8_t *pptrs[MOQ_NOW_MAX_FEC_M];
        for (uint8_t j = 0U; j < bk; j++) {
            uint16_t fidx = (uint16_t)blk * s->fec_k + j;
            size_t flen = moq_frag_actual_len(s->obj_len, fidx);
            if (flen == s->sym_len) {
                dptrs[j] = s->data + (size_t)fidx * MOQ_NOW_MAX_PAYLOAD;
            } else {
                if (flen > 0U) {
                    memcpy(tx->pad_scratch, s->data + (size_t)fidx * MOQ_NOW_MAX_PAYLOAD, flen);
                }
                memset(tx->pad_scratch + flen, 0, (size_t)s->sym_len - flen);
                dptrs[j] = tx->pad_scratch;
            }
        }
        for (uint8_t r = 0U; r < s->fec_m; r++) {
            pptrs[r] = tx->parity_cache[lane][r];
        }
        fec_rs_encode(dptrs, bk, s->fec_m, s->sym_len, pptrs);
    }
    tx->cache_slot_idx = slot_idx;
    tx->cache_b0       = s->cur_b0;
}

size_t moq_now_tx_next_pkt(moq_now_tx_t *tx,
                           uint32_t now_ms,
                           uint8_t *out_pkt,
                           size_t out_cap,
                           uint8_t *out_priority) {
    if (!tx || !out_pkt || out_cap < MOQ_NOW_HDR_LEN) return 0U;

    tx_purge_expired(tx, now_ms);
    int idx = tx_pick_best_slot(tx);
    if (idx < 0) return 0U;

    moq_now_tx_slot_t *s = &tx->slots[idx];
    moq_now_hdr_t hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.magic       = MOQ_NOW_MAGIC;
    hdr.track_id    = s->track_id;
    hdr.group_id    = s->group_id;
    hdr.object_id   = s->object_id;
    hdr.priority    = s->priority;
    hdr.ttl_10ms    = s->ttl_10ms;
    hdr.tx_ts_ms    = s->tx_ts_ms;
    hdr.obj_len     = (uint32_t)s->obj_len;
    hdr.total_frags = s->total_frags;
    hdr.fec_k       = s->fec_k;
    hdr.fec_m       = s->fec_m;
    hdr.catalog_ver = tx->catalog_ver;

    if (out_priority) {
        *out_priority = s->priority;
    }

    /* Fast path: no FEC (sequential data fragments) */
    if (s->fec_m == 0U || s->fec_k == 0U) {
        uint16_t fidx = s->cur_step;
        size_t flen = moq_frag_actual_len(s->obj_len, fidx);
        if (MOQ_NOW_HDR_LEN + flen > out_cap) return 0U;

        hdr.ver_flags = moq_now_make_ver_flags(s->flags, 1U);
        hdr.frag_idx  = fidx;
        memcpy(out_pkt, &hdr, MOQ_NOW_HDR_LEN);
        if (flen > 0U) {
            memcpy(out_pkt + MOQ_NOW_HDR_LEN, s->data + (size_t)fidx * MOQ_NOW_MAX_PAYLOAD, flen);
        }
        tx->stats.pkts_data++;

        s->cur_step++;
        if (s->cur_step >= s->total_frags) {
            tx->stats.objs_completed++;
            tx_release_slot(tx, idx, true);
        }
        return MOQ_NOW_HDR_LEN + flen;
    }

    /* FEC path with D=1 or D=2 interleave */
    uint8_t d_actual = (s->fec_d >= 2U && (uint8_t)(s->cur_b0 + 1U) < s->num_blocks) ? 2U : 1U;
    uint8_t max_k = 0U;
    for (uint8_t lane = 0U; lane < d_actual; lane++) {
        uint8_t bk = moq_block_k(s->total_frags, s->fec_k, (uint8_t)(s->cur_b0 + lane));
        if (bk > max_k) max_k = bk;
    }

    /* Advance past any missing (step, lane) in uneven tail blocks */
    while (s->cur_phase == 0U) {
        if (s->cur_step >= max_k) {
            s->cur_phase = 1U;
            s->cur_step  = 0U;
            s->cur_lane  = 0U;
            break;
        }
        uint8_t blk = (uint8_t)(s->cur_b0 + s->cur_lane);
        uint8_t bk  = moq_block_k(s->total_frags, s->fec_k, blk);
        if (s->cur_step < bk) {
            uint16_t fidx = (uint16_t)blk * s->fec_k + s->cur_step;
            size_t flen = moq_frag_actual_len(s->obj_len, fidx);
            if (MOQ_NOW_HDR_LEN + flen > out_cap) return 0U;

            hdr.ver_flags = moq_now_make_ver_flags(s->flags, s->fec_d);
            hdr.frag_idx  = fidx;
            memcpy(out_pkt, &hdr, MOQ_NOW_HDR_LEN);
            if (flen > 0U) {
                memcpy(out_pkt + MOQ_NOW_HDR_LEN,
                       s->data + (size_t)fidx * MOQ_NOW_MAX_PAYLOAD, flen);
            }
            tx->stats.pkts_data++;

            s->cur_lane++;
            if (s->cur_lane >= d_actual) {
                s->cur_lane = 0U;
                s->cur_step++;
            }
            return MOQ_NOW_HDR_LEN + flen;
        }
        s->cur_lane++;
        if (s->cur_lane >= d_actual) {
            s->cur_lane = 0U;
            s->cur_step++;
        }
    }

    /* Parity phase */
    tx_ensure_parity_cache(tx, idx, d_actual);
    uint8_t lane = s->cur_lane;
    uint8_t pidx = s->cur_step;
    uint8_t blk  = (uint8_t)(s->cur_b0 + lane);
    if (MOQ_NOW_HDR_LEN + s->sym_len > out_cap) return 0U;

    hdr.ver_flags = moq_now_make_ver_flags((uint8_t)(s->flags | MOQ_FLAG_PARITY), s->fec_d);
    hdr.frag_idx  = (uint16_t)(((uint16_t)blk << 2) | (pidx & 0x03U));
    memcpy(out_pkt, &hdr, MOQ_NOW_HDR_LEN);
    memcpy(out_pkt + MOQ_NOW_HDR_LEN, tx->parity_cache[lane][pidx], s->sym_len);
    tx->stats.pkts_parity++;

    s->cur_lane++;
    if (s->cur_lane >= d_actual) {
        s->cur_lane = 0U;
        s->cur_step++;
        if (s->cur_step >= s->fec_m) {
            s->cur_b0    = (uint8_t)(s->cur_b0 + d_actual);
            s->cur_phase = 0U;
            s->cur_step  = 0U;
            s->cur_lane  = 0U;
            if (s->cur_b0 >= s->num_blocks) {
                tx->stats.objs_completed++;
                tx_release_slot(tx, idx, true);
            }
        }
    }
    return MOQ_NOW_HDR_LEN + s->sym_len;
}

size_t moq_now_tx_pending_count(const moq_now_tx_t *tx) {
    if (!tx) return 0U;
    size_t n = 0U;
    for (size_t i = 0; i < MOQ_NOW_TX_QUEUE_CAP; i++) {
        if (tx->slots[i].active) n++;
    }
    return n;
}

uint32_t moq_now_tx_pacing_us(uint8_t pkt_priority,
                              int rung,
                              float per_pct,
                              uint32_t base_pace_us,
                              uint32_t base_pkt_us) {
    uint32_t us = vid_pacing_compute_bcast_us(rung, per_pct, base_pace_us, base_pkt_us);
    /* High-priority Catalog/Telemetry packets get halved pacing delay for lowest latency */
    if (pkt_priority <= MOQ_PRIO_TELEMETRY) {
        return us / 2U;
    }
    return us;
}

/* ---------- RX Multi-Track Reassembler + RS Decoder ---------- */

static void rx_reset_track_meta(moq_now_rx_track_t *t, const moq_now_hdr_t *h) {
    t->has_cur         = true;
    t->delivered       = false;
    t->cur_group_id    = h->group_id;
    t->cur_object_id   = h->object_id;
    t->cur_priority    = h->priority;
    t->cur_flags       = h->ver_flags & (MOQ_FLAG_KEY_OBJ | MOQ_FLAG_END_OF_GROUP);
    t->cur_tx_ts_ms    = h->tx_ts_ms;
    t->cur_obj_len     = h->obj_len;
    t->cur_total_frags = h->total_frags;
    t->cur_sym_len     = moq_compute_sym_len(h->obj_len, h->total_frags);
    t->cur_fec_k       = h->fec_k;
    t->cur_fec_m       = h->fec_m;
    t->cur_num_blocks  = (h->fec_k > 0U && h->fec_m > 0U)
                           ? (uint8_t)((h->total_frags + h->fec_k - 1U) / h->fec_k)
                           : 0U;
    t->data_rcvd       = 0U;
    /* Metadata-only clear (never memset the payload/parity buffers) */
    memset(t->present, 0, sizeof(t->present));
    memset(t->parity_mask, 0, sizeof(t->parity_mask));
    memset(t->block_data_rcvd, 0, sizeof(t->block_data_rcvd));
    memset(t->block_parity_rcvd, 0, sizeof(t->block_parity_rcvd));
}

void moq_now_rx_init(moq_now_rx_t *rx, moq_now_rx_obj_cb_t obj_cb, void *obj_ctx) {
    if (!rx) return;
    memset(rx, 0, sizeof(*rx));
    rx->obj_cb  = obj_cb;
    rx->obj_ctx = obj_ctx;
    /* Auto-bind Track 0 (Catalog) to internal lightweight buffers */
    moq_now_rx_bind_track(rx, MOQ_TRACK_CATALOG,
                          rx->catalog_buf, sizeof(rx->catalog_buf),
                          rx->catalog_parity, sizeof(rx->catalog_parity),
                          false);
}

bool moq_now_rx_bind_track(moq_now_rx_t *rx,
                           uint8_t track_id,
                           uint8_t *obj_buf,
                           size_t obj_cap,
                           uint8_t *parity_buf,
                           size_t parity_cap,
                           bool require_key_sync) {
    if (!rx || track_id >= MOQ_NOW_MAX_TRACKS || !obj_buf || obj_cap == 0U) return false;
    moq_now_rx_track_t *t = &rx->tracks[track_id];
    memset(t, 0, sizeof(*t));
    t->bound            = true;
    t->require_key_sync = require_key_sync;
    t->synced           = !require_key_sync;
    t->buf              = obj_buf;
    t->buf_cap          = obj_cap;
    t->parity_buf       = parity_buf;
    t->parity_cap       = parity_cap;
    return true;
}

void moq_now_rx_reset(moq_now_rx_t *rx) {
    if (!rx) return;
    rx->has_catalog = false;
    for (size_t i = 0; i < MOQ_NOW_MAX_TRACKS; i++) {
        moq_now_rx_track_t *t = &rx->tracks[i];
        if (!t->bound) continue;
        t->has_cur   = false;
        t->delivered = false;
        t->synced    = !t->require_key_sync;
    }
}

static bool rx_try_complete_track(moq_now_rx_t *rx, uint8_t track_id) {
    moq_now_rx_track_t *t = &rx->tracks[track_id];
    if (t->delivered) return false;

    uint16_t recovered = 0U;

    if (t->data_rcvd < t->cur_total_frags) {
        /* Need FEC recovery */
        if (t->cur_fec_k == 0U || t->cur_fec_m == 0U || !t->parity_buf) {
            return false;
        }
        /* Verify every block is recoverable before running RS decode */
        for (uint8_t b = 0U; b < t->cur_num_blocks; b++) {
            uint8_t bk = moq_block_k(t->cur_total_frags, t->cur_fec_k, b);
            if ((uint16_t)t->block_data_rcvd[b] + (uint16_t)t->block_parity_rcvd[b] < bk) {
                return false;
            }
        }
        /* Decode each block that has missing data fragments */
        for (uint8_t b = 0U; b < t->cur_num_blocks; b++) {
            uint8_t bk = moq_block_k(t->cur_total_frags, t->cur_fec_k, b);
            if (t->block_data_rcvd[b] >= bk) continue;

            uint8_t *dptrs[MOQ_NOW_MAX_FEC_K];
            bool     pres[MOQ_NOW_MAX_FEC_K];
            const uint8_t *pptrs[MOQ_NOW_MAX_FEC_M];
            int tail_j = -1;
            size_t tail_flen = 0U;

            for (uint8_t j = 0U; j < bk; j++) {
                uint16_t fidx = (uint16_t)b * t->cur_fec_k + j;
                size_t flen = moq_frag_actual_len(t->cur_obj_len, fidx);
                pres[j] = t->present[fidx];
                if (flen == t->cur_sym_len) {
                    dptrs[j] = t->buf + (size_t)fidx * MOQ_NOW_MAX_PAYLOAD;
                } else {
                    tail_j    = (int)j;
                    tail_flen = flen;
                    if (pres[j] && flen > 0U) {
                        memcpy(rx->pad_scratch, t->buf + (size_t)fidx * MOQ_NOW_MAX_PAYLOAD, flen);
                    }
                    if (pres[j]) {
                        memset(rx->pad_scratch + flen, 0, (size_t)t->cur_sym_len - flen);
                    }
                    dptrs[j] = rx->pad_scratch;
                }
            }
            for (uint8_t r = 0U; r < t->cur_fec_m; r++) {
                if ((t->parity_mask[b] & (1U << r)) != 0U) {
                    size_t pslot = ((size_t)b * t->cur_fec_m + r) * t->cur_sym_len;
                    pptrs[r] = t->parity_buf + pslot;
                } else {
                    pptrs[r] = NULL;
                }
            }

            int dec = fec_rs_decode(dptrs, pres, bk, t->cur_fec_m, t->cur_sym_len, pptrs);
            if (dec < 0) return false;
            recovered = (uint16_t)(recovered + (uint16_t)dec);

            if (tail_j >= 0 && !t->present[(uint16_t)b * t->cur_fec_k + (uint16_t)tail_j] &&
                tail_flen > 0U) {
                uint16_t fidx = (uint16_t)b * t->cur_fec_k + (uint16_t)tail_j;
                memcpy(t->buf + (size_t)fidx * MOQ_NOW_MAX_PAYLOAD, rx->pad_scratch, tail_flen);
            }
            for (uint8_t j = 0U; j < bk; j++) {
                uint16_t fidx = (uint16_t)b * t->cur_fec_k + j;
                t->present[fidx] = true;
            }
            t->block_data_rcvd[b] = bk;
        }
        t->data_rcvd = t->cur_total_frags;
    }

    t->delivered = true;
    rx->stats.objs_delivered++;
    rx->stats.fec_recovered += recovered;
    rx->stats.data_frags_lost += recovered;

    /* Auto-decode Track 0 Catalog */
    if (track_id == MOQ_TRACK_CATALOG) {
        moq_now_catalog_t cat;
        if (moq_now_catalog_decode(t->buf, t->cur_obj_len, &cat)) {
            if (!rx->has_catalog || rx->catalog.catalog_ver != cat.catalog_ver) {
                rx->stats.catalog_updates++;
            }
            rx->catalog     = cat;
            rx->has_catalog = true;
        }
    }

    if (rx->obj_cb) {
        moq_now_rx_obj_t obj;
        obj.track_id      = track_id;
        obj.group_id      = t->cur_group_id;
        obj.object_id     = t->cur_object_id;
        obj.priority      = t->cur_priority;
        obj.flags         = t->cur_flags;
        obj.tx_ts_ms      = t->cur_tx_ts_ms;
        obj.data          = t->buf;
        obj.len           = t->cur_obj_len;
        obj.fec_recovered = recovered;
        rx->obj_cb(rx->obj_ctx, &obj);
    }
    return true;
}

bool moq_now_rx_on_pkt(moq_now_rx_t *rx, const uint8_t *pkt, size_t len) {
    if (!rx || !pkt || len < MOQ_NOW_HDR_LEN || len > MOQ_NOW_MAX_PKT_LEN) {
        if (rx) rx->stats.pkts_bad++;
        return false;
    }

    moq_now_hdr_t h;
    memcpy(&h, pkt, MOQ_NOW_HDR_LEN);
    if (h.magic != MOQ_NOW_MAGIC || moq_now_hdr_version(&h) != MOQ_NOW_VERSION) {
        rx->stats.pkts_bad++;
        return false;
    }
    if (h.track_id >= MOQ_NOW_MAX_TRACKS || h.total_frags == 0U ||
        h.total_frags > MOQ_NOW_MAX_FRAGS) {
        rx->stats.pkts_bad++;
        return false;
    }

    moq_now_rx_track_t *t = &rx->tracks[h.track_id];
    if (!t->bound || h.obj_len > t->buf_cap) {
        rx->stats.pkts_bad++;
        return false;
    }
    if (h.fec_m > MOQ_NOW_MAX_FEC_M || h.fec_k > MOQ_NOW_MAX_FEC_K) {
        rx->stats.pkts_bad++;
        return false;
    }
    if (h.fec_k > 0U && h.fec_m > 0U) {
        uint16_t nb = (uint16_t)((h.total_frags + h.fec_k - 1U) / h.fec_k);
        if (nb > MOQ_NOW_MAX_FEC_BLOCKS) {
            rx->stats.pkts_bad++;
            return false;
        }
    }

    /* Late-join key-object gate for delta-coded tracks (e.g., H.264 GOPs) */
    if (!t->synced) {
        if ((h.ver_flags & MOQ_FLAG_KEY_OBJ) == 0U) {
            rx->stats.pkts_stale++;
            return true;
        }
        t->synced = true;
    }

    /* Check object sequence */
    if (!t->has_cur ||
        h.group_id != t->cur_group_id ||
        h.object_id != t->cur_object_id) {
        if (t->has_cur && moq_seq_is_older(h.group_id, h.object_id,
                                           t->cur_group_id, t->cur_object_id)) {
            rx->stats.pkts_stale++;
            return true;
        }
        if (t->has_cur && !t->delivered) {
            rx->stats.objs_incomplete++;
            rx->stats.data_frags_lost += (uint32_t)(t->cur_total_frags - t->data_rcvd);
        }
        rx_reset_track_meta(t, &h);
    }

    rx->stats.pkts_ok++;
    if (t->delivered) {
        return true;
    }

    const uint8_t *payload = pkt + MOQ_NOW_HDR_LEN;
    size_t pay_len = len - MOQ_NOW_HDR_LEN;
    bool is_parity = (h.ver_flags & MOQ_FLAG_PARITY) != 0U;

    if (!is_parity) {
        if (h.frag_idx >= t->cur_total_frags) {
            rx->stats.pkts_bad++;
            return false;
        }
        size_t expected = moq_frag_actual_len(t->cur_obj_len, h.frag_idx);
        if (pay_len != expected) {
            rx->stats.pkts_bad++;
            return false;
        }
        if (!t->present[h.frag_idx]) {
            if (pay_len > 0U) {
                memcpy(t->buf + (size_t)h.frag_idx * MOQ_NOW_MAX_PAYLOAD, payload, pay_len);
            }
            t->present[h.frag_idx] = true;
            t->data_rcvd++;
            rx->stats.data_frags_ok++;
            if (t->cur_fec_k > 0U && t->cur_fec_m > 0U) {
                uint8_t blk = (uint8_t)(h.frag_idx / t->cur_fec_k);
                t->block_data_rcvd[blk]++;
            }
        }
    } else {
        if (t->cur_fec_k == 0U || t->cur_fec_m == 0U || !t->parity_buf) {
            return true;
        }
        uint8_t blk  = (uint8_t)(h.frag_idx >> 2);
        uint8_t pidx = (uint8_t)(h.frag_idx & 0x03U);
        if (blk >= t->cur_num_blocks || pidx >= t->cur_fec_m || pay_len != t->cur_sym_len) {
            rx->stats.pkts_bad++;
            return false;
        }
        size_t pslot = ((size_t)blk * t->cur_fec_m + pidx) * t->cur_sym_len;
        if (pslot + t->cur_sym_len > t->parity_cap) {
            return true;
        }
        if ((t->parity_mask[blk] & (1U << pidx)) == 0U) {
            memcpy(t->parity_buf + pslot, payload, t->cur_sym_len);
            t->parity_mask[blk] |= (uint8_t)(1U << pidx);
            t->block_parity_rcvd[blk]++;
        }
    }

    rx_try_complete_track(rx, h.track_id);
    return true;
}
