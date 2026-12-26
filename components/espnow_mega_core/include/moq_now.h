// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "fec_rs2.h"
#include "vid_pacing.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * MoQ-Now Lite: IP-less Media-over-QUIC-inspired broadcast protocol for ESP-NOW v2.0.
 *
 * Design highlights:
 *  - Fits strictly within ESP-NOW v2.0 1470B MTU (28B header + up to 1442B payload).
 *  - Track / Group / Object / Priority / Delivery Timeout (TTL) / Catalog model.
 *  - Preemptive priority scheduling (zero cross-track Head-of-Line blocking).
 *  - Reuses espnow_mega_core Cauchy RS(K,M) (fec_rs2.h / mega_vec SIMD) + D=1..2 interleave.
 *  - 0-RTT Late Join via periodic Track 0 Catalog carousel + KEY_OBJ sync points.
 *  - Zero heap allocation in hot TX/RX paths; metadata-only reset on new objects.
 */

#define MOQ_NOW_MAGIC          0x4D51U /* "MQ" */
#define MOQ_NOW_CATALOG_MAGIC  0x4D434154U /* "MCAT" */
#define MOQ_NOW_VERSION        1U

#define MOQ_NOW_MAX_PKT_LEN    1470U
#define MOQ_NOW_HDR_LEN        28U
#define MOQ_NOW_MAX_PAYLOAD    (MOQ_NOW_MAX_PKT_LEN - MOQ_NOW_HDR_LEN) /* 1442 bytes */

#define MOQ_NOW_MAX_TRACKS     8U
#define MOQ_NOW_MAX_FRAGS      80U /* 80 * 1442 = 115,360 B (> 104 KB max frame) */
#define MOQ_NOW_MAX_FEC_BLOCKS 20U
#define MOQ_NOW_MAX_FEC_K      FEC_RS_MAX_K /* 16 */
#define MOQ_NOW_MAX_FEC_M      FEC_RS_MAX_M /* 4 */
#define MOQ_NOW_MAX_FEC_D      2U
#define MOQ_NOW_TX_QUEUE_CAP   8U

/* ver_flags bit layout: [7:6]=ver(1), [5]=PARITY, [4]=KEY_OBJ, [3]=EOG, [2:0]=fec_d */
#define MOQ_VER_SHIFT          6U
#define MOQ_VER_MASK           0xC0U
#define MOQ_FLAG_PARITY        (1U << 5)
#define MOQ_FLAG_KEY_OBJ       (1U << 4)
#define MOQ_FLAG_END_OF_GROUP  (1U << 3)
#define MOQ_FEC_D_MASK         0x07U

/* Well-known Track IDs */
typedef enum {
    MOQ_TRACK_CATALOG   = 0,
    MOQ_TRACK_TELEMETRY = 1,
    MOQ_TRACK_VIDEO     = 2,
    MOQ_TRACK_AUDIO     = 3,
    MOQ_TRACK_STILL     = 4,
} moq_now_track_id_t;

/* Well-known Publisher Priorities (0 = highest, 255 = lowest) */
typedef enum {
    MOQ_PRIO_CATALOG     = 0,
    MOQ_PRIO_TELEMETRY   = 16,
    MOQ_PRIO_VIDEO_KEY   = 64,
    MOQ_PRIO_AUDIO       = 80,
    MOQ_PRIO_VIDEO_DELTA = 128,
    MOQ_PRIO_STILL       = 200,
} moq_now_priority_t;

/* Track codec identifiers carried in Catalog */
typedef enum {
    MOQ_CODEC_CATALOG   = 0,
    MOQ_CODEC_TELEMETRY = 1,
    MOQ_CODEC_MJPEG     = 2,
    MOQ_CODEC_H264      = 3,
    MOQ_CODEC_OPUS      = 4,
    MOQ_CODEC_STILL_JPG = 5,
    MOQ_CODEC_RAW_BIN   = 6,
} moq_now_codec_t;

typedef struct __attribute__((packed)) {
    uint16_t magic;        /* MOQ_NOW_MAGIC (0x4D51) */
    uint8_t  ver_flags;    /* [7:6]=ver, [5]=PARITY, [4]=KEY_OBJ, [3]=EOG, [2:0]=fec_d */
    uint8_t  track_id;     /* 0..MOQ_NOW_MAX_TRACKS-1 */
    uint32_t group_id;     /* Monotonic per-track group counter */
    uint16_t object_id;    /* Object index within group (0 = key/first) */
    uint8_t  priority;     /* 0 (highest) .. 255 (lowest) */
    uint8_t  ttl_10ms;     /* Delivery timeout in 10ms units (0 = no expiry) */
    uint32_t tx_ts_ms;     /* Object creation timestamp in ms */
    uint32_t obj_len;      /* Total object payload length in bytes */
    uint16_t frag_idx;     /* Data: 0..total_frags-1; Parity: (block_id << 2) | pidx */
    uint16_t total_frags;  /* Total data fragments in this object */
    uint8_t  fec_k;        /* Data frags per RS block (0=off, 1..16) */
    uint8_t  fec_m;        /* Parity frags per RS block (0..4) */
    uint8_t  catalog_ver;  /* Active Catalog version */
    uint8_t  rsv;          /* Reserved (0) */
} moq_now_hdr_t;

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(moq_now_hdr_t) == MOQ_NOW_HDR_LEN, "moq_now_hdr_t must be 28 bytes");
#endif

static inline uint8_t moq_now_make_ver_flags(uint8_t flags, uint8_t fec_d) {
    uint8_t d = (fec_d >= 2U) ? 2U : 1U;
    return (uint8_t)(((MOQ_NOW_VERSION << MOQ_VER_SHIFT) & MOQ_VER_MASK) |
                     (flags & (MOQ_FLAG_PARITY | MOQ_FLAG_KEY_OBJ | MOQ_FLAG_END_OF_GROUP)) |
                     (d & MOQ_FEC_D_MASK));
}

static inline uint8_t moq_now_hdr_version(const moq_now_hdr_t *h) {
    return (uint8_t)((h->ver_flags & MOQ_VER_MASK) >> MOQ_VER_SHIFT);
}

static inline uint8_t moq_now_hdr_fec_d(const moq_now_hdr_t *h) {
    uint8_t d = (uint8_t)(h->ver_flags & MOQ_FEC_D_MASK);
    return (d >= 2U) ? 2U : 1U;
}

/* ---------- Catalog (Track 0) for 0-RTT Late Join ---------- */

typedef struct __attribute__((packed)) {
    uint8_t  track_id;
    uint8_t  codec_type;       /* moq_now_codec_t */
    uint8_t  default_priority;
    uint8_t  default_fec_k;
    uint8_t  default_fec_m;
    uint8_t  default_fec_d;
    uint8_t  default_ttl_10ms;
    uint8_t  flags;            /* bit0: require_key_sync */
    uint16_t width;            /* Video/Still width (0 if N/A) */
    uint16_t height;           /* Video/Still height (0 if N/A) */
    uint16_t fps_x10;          /* Target FPS * 10 (0 if N/A) */
    uint16_t reserved;
    uint32_t latest_group_id;  /* Latest active group_id on this track */
} moq_now_track_desc_t;

typedef struct {
    uint8_t              catalog_ver;
    uint8_t              primary_ch;
    uint8_t              second_ch;
    uint8_t              bw_ht40;
    uint8_t              rung;
    uint8_t              num_tracks;
    moq_now_track_desc_t tracks[MOQ_NOW_MAX_TRACKS];
} moq_now_catalog_t;

/* Encode catalog into wire buffer; returns encoded byte length, or 0 on error. */
size_t moq_now_catalog_encode(const moq_now_catalog_t *cat, uint8_t *out, size_t out_cap);

/* Decode catalog from wire buffer; returns true on success. */
bool moq_now_catalog_decode(const uint8_t *in, size_t in_len, moq_now_catalog_t *out);

/* ---------- TX Priority Scheduler + Interleaved Cauchy RS Packetizer ---------- */

typedef void (*moq_now_tx_release_cb_t)(void *user_ctx,
                                        uint8_t track_id,
                                        uint32_t group_id,
                                        uint16_t object_id,
                                        bool completed);

typedef struct {
    uint8_t        track_id;
    uint32_t       group_id;
    uint16_t       object_id;
    uint8_t        priority;
    uint8_t        ttl_10ms;
    uint8_t        flags;        /* MOQ_FLAG_KEY_OBJ | MOQ_FLAG_END_OF_GROUP */
    uint8_t        fec_k;        /* 0=off, 1..16 */
    uint8_t        fec_m;        /* 0..4 */
    uint8_t        fec_d;        /* 1..2 */
    const uint8_t *data;
    size_t         len;
    bool           replace_older_on_track; /* Drop older queued obj on same track if present */
} moq_now_obj_desc_t;

typedef struct {
    uint32_t objs_enqueued;
    uint32_t objs_completed;
    uint32_t objs_expired;
    uint32_t objs_dropped_replaced;
    uint32_t objs_dropped_full;
    uint32_t pkts_data;
    uint32_t pkts_parity;
    uint32_t catalog_sent;
} moq_now_tx_stats_t;

typedef struct {
    bool           active;
    uint8_t        track_id;
    uint32_t       group_id;
    uint16_t       object_id;
    uint8_t        priority;
    uint8_t        ttl_10ms;
    uint8_t        flags;
    uint8_t        fec_k;
    uint8_t        fec_m;
    uint8_t        fec_d;
    uint32_t       tx_ts_ms;
    const uint8_t *data;
    size_t         obj_len;
    uint16_t       total_frags;
    uint16_t       sym_len;
    uint8_t        num_blocks;
    /* Interleaved emission cursor */
    uint8_t        cur_b0;       /* Super-block start block index */
    uint8_t        cur_phase;    /* 0 = data, 1 = parity */
    uint8_t        cur_step;     /* Data frag offset within block, or parity idx 0..fec_m-1 */
    uint8_t        cur_lane;     /* Interleave lane 0..d_actual-1 */
} moq_now_tx_slot_t;

typedef struct {
    moq_now_tx_slot_t       slots[MOQ_NOW_TX_QUEUE_CAP];
    moq_now_tx_release_cb_t release_cb;
    void                   *release_ctx;
    uint8_t                 catalog_ver;
    uint32_t                last_catalog_ms;
    uint32_t                catalog_group_id;
    uint8_t                 catalog_wire[256];
    size_t                  catalog_wire_len;
    /* Shared single super-block parity cache to avoid per-slot 11KB RAM */
    int                     cache_slot_idx;
    uint8_t                 cache_b0;
    uint8_t                 parity_cache[MOQ_NOW_MAX_FEC_D][MOQ_NOW_MAX_FEC_M][MOQ_NOW_MAX_PAYLOAD];
    uint8_t                 pad_scratch[MOQ_NOW_MAX_PAYLOAD];
    moq_now_tx_stats_t      stats;
} moq_now_tx_t;

void moq_now_tx_init(moq_now_tx_t *tx, moq_now_tx_release_cb_t release_cb, void *release_ctx);

/* Cancel all active queued objects (e.g., on frame deadline/OTA preemption); releases slots
 * with completed=false and resets the internal parity cache cursor. */
void moq_now_tx_cancel(moq_now_tx_t *tx);

/* Enqueue an object for prioritized delivery. Returns true if accepted. */
bool moq_now_tx_enqueue(moq_now_tx_t *tx, const moq_now_obj_desc_t *desc, uint32_t now_ms);

/* Periodically enqueue Track 0 Catalog if interval_ms has elapsed. */
bool moq_now_tx_maybe_enqueue_catalog(moq_now_tx_t *tx,
                                      const moq_now_catalog_t *cat,
                                      uint32_t now_ms,
                                      uint32_t interval_ms,
                                      uint8_t fec_m);

/*
 * Generate the next highest-priority ESP-NOW packet (<= 1470B) into `out_pkt`.
 * Automatically purges expired objects (Delivery Timeout) and preempts lower-priority
 * tracks when higher-priority objects arrive.
 * Returns packet length in bytes (> 0), or 0 if no packets are pending.
 */
size_t moq_now_tx_next_pkt(moq_now_tx_t *tx,
                           uint32_t now_ms,
                           uint8_t *out_pkt,
                           size_t out_cap,
                           uint8_t *out_priority);

/* Number of currently active objects in the TX queue. */
size_t moq_now_tx_pending_count(const moq_now_tx_t *tx);

/* Compute broadcast inter-packet pacing (us) using vid_pacing; boosts high-priority tracks. */
uint32_t moq_now_tx_pacing_us(uint8_t pkt_priority,
                              int rung,
                              float per_pct,
                              uint32_t base_pace_us,
                              uint32_t base_pkt_us);

/* ---------- RX Multi-Track Reassembler + RS Decoder + Late-Join ---------- */

typedef struct {
    uint8_t        track_id;
    uint32_t       group_id;
    uint16_t       object_id;
    uint8_t        priority;
    uint8_t        flags;
    uint32_t       tx_ts_ms;
    const uint8_t *data;
    size_t         len;
    uint16_t       fec_recovered;
} moq_now_rx_obj_t;

typedef void (*moq_now_rx_obj_cb_t)(void *user_ctx, const moq_now_rx_obj_t *obj);

typedef struct {
    bool     bound;
    bool     require_key_sync;
    bool     synced;
    bool     has_cur;
    bool     delivered;
    uint8_t *buf;
    size_t   buf_cap;
    uint8_t *parity_buf;
    size_t   parity_cap;
    uint32_t cur_group_id;
    uint16_t cur_object_id;
    uint8_t  cur_priority;
    uint8_t  cur_flags;
    uint32_t cur_tx_ts_ms;
    uint32_t cur_obj_len;
    uint16_t cur_total_frags;
    uint16_t cur_sym_len;
    uint8_t  cur_fec_k;
    uint8_t  cur_fec_m;
    uint8_t  cur_num_blocks;
    uint16_t data_rcvd;
    bool     present[MOQ_NOW_MAX_FRAGS];
    uint8_t  parity_mask[MOQ_NOW_MAX_FEC_BLOCKS];
    uint8_t  block_data_rcvd[MOQ_NOW_MAX_FEC_BLOCKS];
    uint8_t  block_parity_rcvd[MOQ_NOW_MAX_FEC_BLOCKS];
} moq_now_rx_track_t;

typedef struct {
    uint32_t pkts_ok;
    uint32_t pkts_bad;
    uint32_t pkts_stale;
    uint32_t objs_delivered;
    uint32_t objs_incomplete;
    uint32_t fec_recovered;
    uint32_t catalog_updates;
    uint32_t data_frags_ok;     /* Unique data fragments accepted on air */
    uint32_t data_frags_lost;   /* Declared data fragments missing on air (incl. FEC-recovered) */
} moq_now_rx_stats_t;

typedef struct {
    moq_now_rx_track_t  tracks[MOQ_NOW_MAX_TRACKS];
    moq_now_rx_obj_cb_t obj_cb;
    void               *obj_ctx;
    bool                has_catalog;
    moq_now_catalog_t   catalog;
    uint8_t             catalog_buf[256];
    uint8_t             catalog_parity[MOQ_NOW_MAX_FEC_M * 256];
    uint8_t             pad_scratch[MOQ_NOW_MAX_PAYLOAD];
    moq_now_rx_stats_t  stats;
} moq_now_rx_t;

void moq_now_rx_init(moq_now_rx_t *rx, moq_now_rx_obj_cb_t obj_cb, void *obj_ctx);

/*
 * Bind caller-managed reassembly buffers to a track (track_id 1..7; Track 0 Catalog is auto-bound).
 * `parity_buf` may be NULL if FEC decoding is not needed on that track.
 */
bool moq_now_rx_bind_track(moq_now_rx_t *rx,
                           uint8_t track_id,
                           uint8_t *obj_buf,
                           size_t obj_cap,
                           uint8_t *parity_buf,
                           size_t parity_cap,
                           bool require_key_sync);

/* Feed an incoming raw ESP-NOW packet. Returns true if valid MoQ-Now Lite packet. */
bool moq_now_rx_on_pkt(moq_now_rx_t *rx, const uint8_t *pkt, size_t len);

/* Reset all track sync states (e.g. on channel switch or restart). */
void moq_now_rx_reset(moq_now_rx_t *rx);

#ifdef __cplusplus
}
#endif
