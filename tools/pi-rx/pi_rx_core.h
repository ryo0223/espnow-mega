// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "fec_rs2.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Wire protocol constants matching espnow-live-video/main/video_proto.h & bcast_beacon.h */
#define PI_RX_FVI2_MAGIC          0x46564932U /* "FVI2" */
#define PI_RX_BCAST_BEACON_MAGIC  0x42435354U /* "BCST" (BCAST_BEACON_MAGIC) */
#define PI_RX_BCAST_BEACON_VER1   1U
#define PI_RX_BCAST_BEACON_VER2   2U
#define PI_RX_BCAST_AUTH_TRAILER  24U         /* 8B nonce + 16B HMAC-SHA256 tag */

#define PI_RX_BW_HT20             1U          /* BCAST_BW_HT20 */
#define PI_RX_BW_HT40             2U          /* BCAST_BW_HT40 */

#define PI_RX_VID_FLAG_PARITY     (1U << 0)   /* VID_FLAG_PARITY */
#define PI_RX_VID_FLAG_PARITY_P1  (1U << 1)   /* VID_FLAG_PARITY_P1 */
#define PI_RX_VID_FLAG_RS4        (1U << 2)   /* VID_FLAG_RS4 (Cauchy RS(K,M), M<=4) */

#define PI_RX_ESPNOW_MAX_PAYLOAD  1470U       /* ESP_NOW_MAX_DATA_LEN_V2 */
#define PI_RX_CHUNK_PAYLOAD_MAX   1446U       /* ESP_NOW_MAX_DATA_LEN_V2 - 24 */
#define PI_RX_MAX_FRAME_BYTES     (128U * 1024U)
#define PI_RX_MAX_CHUNKS          ((PI_RX_MAX_FRAME_BYTES + PI_RX_CHUNK_PAYLOAD_MAX - 1U) / PI_RX_CHUNK_PAYLOAD_MAX)
#define PI_RX_FRAME_BUF_BYTES     (PI_RX_MAX_CHUNKS * PI_RX_CHUNK_PAYLOAD_MAX)

#define PI_RX_FEC_MAX_K           FEC_RS_MAX_K
#define PI_RX_FEC_MAX_M           FEC_RS_MAX_M
#define PI_RX_MAX_FEC_BLOCKS      24U         /* Covers >= 91 chunks even at K=4 */

/* Fragment-level macro-diversity settings */
#define PI_RX_FRAME_SLOTS         2U          /* 2-frame sliding window tolerates inter-RX skew */
#define PI_RX_MAX_NODES           8U          /* Up to 8 independent RX nodes (bitmask 0..7) */
#define PI_RX_RESYNC_THRESHOLD    4U          /* Consecutive clustered backward packets to trigger TX-reboot resync */
#define PI_RX_BLOCKED_MACS_MAX    4U          /* Cache of TX MACs advertising non-matching group/stream beacons */

/* UDP chunk-forwarding envelope ("DIV1") sent from RX forwarder nodes to aggregator hub */
#define PI_RX_DIV_MAGIC           0x44495631U /* "DIV1" */
#define PI_RX_DIV_VERSION         1U
#define PI_RX_DIV_DEFAULT_PORT    5700

typedef struct __attribute__((packed)) {
    uint32_t magic;            /* PI_RX_FVI2_MAGIC ("FVI2") */
    uint32_t frame_id;         /* Monotonic video frame counter */
    uint32_t frame_len;        /* Total JPEG size in bytes */
    uint32_t tx_ts_ms;         /* TX capture timestamp in ms */
    uint16_t chunk_idx;        /* Data: 0..total_chunks-1; Parity: (block_id<<2)|pidx */
    uint16_t total_chunks;     /* Total data chunks in this frame */
    uint8_t  fec_k;            /* Data chunks per FEC block (4..16; 0=off) */
    uint8_t  fec_m;            /* Parity chunks per FEC block (0..4) */
    uint8_t  flags;            /* PI_RX_VID_FLAG_* */
    uint8_t  reserved;         /* Low 8-bit broadcast group tag (0 = legacy/untagged) */
} pi_rx_fvi2_hdr_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;            /* PI_RX_BCAST_BEACON_MAGIC ("BCST") */
    uint8_t  version;          /* 1 (plain) or 2 (24B mega_auth trailer follows) */
    uint8_t  flags;            /* BCAST_BEACON_FLAG_* */
    uint16_t group_id;         /* Broadcast group ID (1..65535) */
    uint16_t stream_id;        /* Stream ID (1=video) */
    uint8_t  channel;          /* Primary Wi-Fi channel (1..13 JP) */
    uint8_t  second_ch;        /* 0=NONE, 1=ABOVE, 2=BELOW */
    uint8_t  bw;               /* PI_RX_BW_HT20 (1) or PI_RX_BW_HT40 (2) */
    uint8_t  rung;             /* Active rate ladder index */
    uint8_t  fec_k;            /* FEC data chunks per block */
    uint8_t  fec_m;            /* FEC parity chunks per block */
    uint8_t  fec_d;            /* FEC inter-block interleave depth (1..2) */
    uint8_t  reserved;         /* 0 */
    uint16_t pace_us;          /* Current broadcast inter-packet pacing (us) */
    uint32_t seq;              /* Monotonic beacon sequence number */
    uint32_t crc32;            /* IEEE 802.3 CRC-32 over preceding 24 bytes */
} pi_rx_beacon_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;            /* PI_RX_DIV_MAGIC ("DIV1") */
    uint8_t  version;          /* PI_RX_DIV_VERSION (1) */
    uint8_t  rx_node_id;       /* Source RX node index (0..PI_RX_MAX_NODES-1) */
    uint8_t  channel;          /* Wi-Fi channel on which packet was captured */
    int8_t   rssi_dbm;         /* Measured RSSI (dBm; 0 if unavailable) */
    uint8_t  src_mac[6];       /* TX source MAC address */
    uint16_t payload_len;      /* Length of raw ESP-NOW payload immediately following */
    uint32_t rx_ts_ms;         /* RX node local monotonic timestamp (ms) */
} pi_rx_div_hdr_t;

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(pi_rx_fvi2_hdr_t) == 24U, "pi_rx_fvi2_hdr_t must match 24B vid_chunk_hdr_t");
_Static_assert(sizeof(pi_rx_beacon_t) == 28U, "pi_rx_beacon_t must match 28B bcast_beacon_t");
_Static_assert(sizeof(pi_rx_div_hdr_t) == 20U, "pi_rx_div_hdr_t must be 20B");
#endif

typedef struct {
    uint16_t group_id;         /* 0 = wildcard */
    uint16_t stream_id;        /* 0 = wildcard */
    bool     enabled;
} pi_rx_group_filter_t;

typedef struct {
    uint8_t  p_mask;           /* Bitmask of received parity indices (0..3) */
    bool     is_rs4;           /* True if Cauchy RS(K,M), false if legacy RS(K,2) */
    uint8_t  p_seen_mask[PI_RX_FEC_MAX_M]; /* Bitmask of rx_node_id that received each parity */
    uint8_t  parity[PI_RX_FEC_MAX_M][PI_RX_CHUNK_PAYLOAD_MAX];
} pi_rx_fec_slot_t;

typedef struct {
    bool     in_use;
    bool     complete;
    bool     stats_finalized;
    bool     has_src_mac;
    uint8_t  src_mac[6];
    uint8_t  group_tag;        /* FVI2.reserved low-8-bit group tag */
    uint32_t frame_id;
    uint32_t frame_len;
    uint32_t tx_ts_ms;
    uint16_t total_chunks;
    uint16_t got_chunks;       /* Unique data chunks present (raw + FEC-recovered) */
    uint16_t raw_chunks;       /* Unique raw on-air data chunks */
    uint16_t fec_recovered;    /* Data chunks recovered via RS decode */
    uint8_t  fec_k;
    uint8_t  fec_m;
    uint8_t  bitmap[(PI_RX_MAX_CHUNKS + 7U) / 8U];     /* Present data chunks (raw + FEC) */
    uint8_t  raw_bitmap[(PI_RX_MAX_CHUNKS + 7U) / 8U]; /* Raw on-air data chunks only */
    uint8_t  data_seen_mask[PI_RX_MAX_CHUNKS];         /* Bitmask of rx_node_id per data chunk */
    pi_rx_fec_slot_t fec[PI_RX_MAX_FEC_BLOCKS];
    uint8_t  buf[PI_RX_FRAME_BUF_BYTES];
} pi_rx_frame_slot_t;

typedef struct {
    bool     active;
    uint8_t  node_id;
    int8_t   last_rssi_dbm;
    uint32_t pkts_rx;               /* Total valid FVI2 packets (data + parity) from this RX node */
    uint32_t data_unique;           /* First-arrival data chunks contributed by this node */
    uint32_t data_dup;              /* Duplicate data chunks already present in bitmap */
    uint32_t parity_unique;         /* First-arrival parity chunks contributed by this node */
    uint32_t parity_dup;            /* Duplicate parity chunks already present in p_mask */
    uint32_t exclusive_chunks;      /* Data + parity chunks received ONLY by this node */
    uint32_t frames_completed;      /* Completed frames finished by a chunk/parity from this node */
    uint32_t solo_decodable_frames; /* Finalized frames this node could have decoded alone */
    uint32_t fec_triggered;         /* Data chunks recovered by RS decode triggered by this node */
} pi_rx_node_stats_t;

typedef struct {
    uint8_t  src_mac[6];
    bool     has_peer_mac;
    bool     has_frame_id;
    uint32_t newest_frame_id;
    uint32_t resync_anchor_id;
    uint8_t  resync_streak;
    bool     has_emitted_frame;
    uint32_t last_emitted_frame_id;
    uint8_t  channel;
    uint8_t  bw;
    uint16_t pace_us;
    uint32_t beacons_rx;
    uint32_t frames_ok;
    uint32_t frames_drop;
    uint32_t frames_diversity_saved; /* Completed frames NO single RX node could decode alone */
    uint32_t frames_stale_dropped;   /* Out-of-order completed frames suppressed by monotonic output gate */
    uint32_t stream_resyncs;         /* TX reboot / frame_id reset stream resyncs */
    uint32_t malformed_packets;      /* Inconsistent FVI2 header / slot metadata mismatches */
    uint32_t chunks_ok;              /* Merged unique on-air data chunks */
    uint32_t chunks_lost;            /* Merged missing on-air data chunks (before FEC) */
    uint32_t chunks_dup;             /* Duplicate data + parity chunks suppressed by dedup bitmap */
    uint32_t fec_recovered;          /* Total data chunks recovered by merged RS decode */
    uint32_t filtered_out;
    uint32_t late_packets;           /* Packets older than the 2-frame sliding window */
    uint8_t  max_loss_run;
    uint8_t  blocked_macs[PI_RX_BLOCKED_MACS_MAX][6];
    uint8_t  blocked_mac_cnt;
    uint8_t  blocked_mac_next;
    pi_rx_group_filter_t filter;
    pi_rx_node_stats_t   nodes[PI_RX_MAX_NODES];
    pi_rx_frame_slot_t   slots[PI_RX_FRAME_SLOTS];
} pi_rx_state_t;

/* Lightweight (~48 B) per-radio local RF chunk-loss tracker (used by forward-only & hybrid RX nodes) */
typedef struct {
    bool     has_frame;
    uint32_t cur_frame_id;
    uint16_t cur_total_chunks;
    uint16_t cur_raw_chunks;
    uint8_t  cur_bitmap[(PI_RX_MAX_CHUNKS + 7U) / 8U];
    uint32_t win_ok;
    uint32_t win_lost;
    uint16_t loss_x10;
} pi_rx_rf_loss_tracker_t;

/* Pure-C IEEE 802.3 CRC-32 helper (matches bcast_beacon_crc32 / espnow_ota_crc32). */
uint32_t pi_rx_crc32(const uint8_t *data, size_t len);

/*
 * Extract ESP-NOW v1/v2 payload from an 802.11 Management Action frame (with optional Radiotap header).
 * Reassembles 1..6 chained 0xDD vendor-specific elements (up to 1470 B) into `payload_buf`,
 * ignoring trailing 802.11 FCS bytes.
 */
bool pi_rx_extract_espnow_payload(const uint8_t *frame, size_t len,
                                  uint8_t src_mac_out[6],
                                  int8_t *rssi_out,
                                  uint8_t *payload_buf, size_t payload_buf_cap,
                                  size_t *payload_len_out);

/* Encode / decode UDP chunk-forwarding envelope ("DIV1"). */
size_t pi_rx_div_encode(uint8_t *out, size_t out_cap,
                        uint8_t rx_node_id, uint8_t channel, int8_t rssi_dbm,
                        const uint8_t src_mac[6], uint32_t rx_ts_ms,
                        const uint8_t *payload, size_t payload_len);

bool pi_rx_div_decode(const uint8_t *pkt, size_t pkt_len,
                      pi_rx_div_hdr_t *hdr_out,
                      const uint8_t **payload_out, size_t *payload_len_out);

/* Initialize macro-diversity RX state (note: struct is ~550 KB; allocate static or on heap). */
void pi_rx_init(pi_rx_state_t *st, uint16_t group_id, uint16_t stream_id, bool filter_enabled);

/* Parse & CRC-validate a BCST v1/v2 broadcast beacon (v2 requires full 52 B length). */
bool pi_rx_parse_beacon(const uint8_t *payload, size_t len, pi_rx_beacon_t *out);

/* Return true if `bcn` matches `st->filter` (group_id and stream_id; 0 = wildcard). */
bool pi_rx_beacon_matches_filter(const pi_rx_state_t *st, const pi_rx_beacon_t *bcn);

/*
 * Parse, filter, and apply a BCST beacon to `st`.
 * - Beacons failing group_id/stream_id filter increment `st->filtered_out` and add `src_mac`
 *   to `st->blocked_macs` so FVI2 chunks from that non-matching stream TX are also filtered out.
 * - Matching beacons unblock `src_mac`, update `st->channel`/`bw`/`pace_us`/`beacons_rx`, and return true.
 */
bool pi_rx_feed_beacon(pi_rx_state_t *st, const uint8_t src_mac[6],
                       const uint8_t *payload, size_t len,
                       pi_rx_beacon_t *out);

/*
 * Feed one FVI2 data or parity chunk from `rx_node_id` (0..PI_RX_MAX_NODES-1) into the
 * macro-diversity aggregator (dedup bitmap + merged Cauchy RS(K,M) / RS(K,2) decode).
 * Returns true on the exact arrival that completes the frame and sets `*completed_out`
 * to a zero-copy pointer inside `st->slots` (valid until the next `pi_rx_feed_*` or `pi_rx_flush`).
 */
bool pi_rx_feed_fvi2_from_node(pi_rx_state_t *st,
                               uint8_t rx_node_id,
                               int8_t rssi_dbm,
                               const uint8_t src_mac[6],
                               const uint8_t *payload, size_t len,
                               const pi_rx_frame_slot_t **completed_out);

/* Single-receiver convenience wrapper (rx_node_id = 0, rssi_dbm = 0). */
bool pi_rx_feed_fvi2(pi_rx_state_t *st, const uint8_t src_mac[6],
                     const uint8_t *payload, size_t len,
                     const pi_rx_frame_slot_t **completed_out);

/*
 * Monotonic output gate for completed frames (handles 2-frame window out-of-order completion
 * and `--latest-only`): returns true and advances `last_emitted_frame_id` iff `frame_id` is
 * strictly newer; returns false and increments `st->frames_stale_dropped` for late older frames.
 */
bool pi_rx_accept_output_frame(pi_rx_state_t *st, uint32_t frame_id);

/* Finalize per-RX contribution / diversity-saved stats for any open frame slots in the window. */
void pi_rx_flush(pi_rx_state_t *st);

/* Reset rolling window loss/duplicate/FEC counters (keeps cumulative frame & node totals). */
void pi_rx_reset_window_stats(pi_rx_state_t *st);

/* Per-radio local RF chunk-loss tracker (feeds accurate rx_loss_x10 into DIV_HB on all modes). */
void     pi_rx_rf_loss_init(pi_rx_rf_loss_tracker_t *tr);
void     pi_rx_rf_loss_observe(pi_rx_rf_loss_tracker_t *tr,
                               const uint8_t *payload, size_t len,
                               uint16_t group_id, bool filter_enabled);
uint16_t pi_rx_rf_loss_get_x10(const pi_rx_rf_loss_tracker_t *tr);

#ifdef __cplusplus
}
#endif
