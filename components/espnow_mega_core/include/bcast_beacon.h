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
 * Open-loop multi-receiver broadcast beacon ("BCST" v1/v2) & group filtering.
 *
 * Allows one ESP-NOW broadcaster (e.g. FPV camera TX) to serve N passive
 * receivers simultaneously without per-receiver HELLO/ACK handshakes:
 * - TX emits a 1 Hz BCAST_BEACON carrying group_id, stream_id, channel/BW,
 *   active rung, FEC (K, M, D), and pacing interval.
 * - Passive receivers join on-channel or by scanning for matching beacons,
 *   filter FVI2 data chunks by group tag, and decode with zero RF transmission.
 * - Optional designated leader receiver may send unicast FEEDBACK to drive
 *   TX rate/FEC/TPC while all other receivers remain silent.
 * - Optional v2 envelope appends a 24-byte mega_auth trailer (8B monotonic
 *   nonce + 16B truncated RFC 2104 HMAC-SHA256, domain "BCST-BCN").
 */

#define BCAST_BEACON_MAGIC        0x42435354U /* "BCST" */
#define BCAST_BEACON_VERSION      1U
#define BCAST_BEACON_VERSION_AUTH 2U

#define BCAST_BEACON_DOMAIN       "BCST-BCN"

/* Matches ESP-IDF wifi_bandwidth_t values (WIFI_BW_HT20=1, WIFI_BW_HT40=2) without IDF header dep */
#define BCAST_BW_HT20             1U
#define BCAST_BW_HT40             2U

/* Stream type hints for bcast_beacon_t.stream_id (0 reserved as wildcard on RX filter) */
#define BCAST_STREAM_ANY          0U
#define BCAST_STREAM_VIDEO        1U
#define BCAST_STREAM_STILL        2U
#define BCAST_STREAM_BENCH        3U

#define BCAST_GROUP_ANY           0U

/* Beacon flags */
#define BCAST_BEACON_FLAG_LEADER_FB (1U << 0) /* TX has active leader feedback */
#define BCAST_BEACON_FLAG_HT40      (1U << 1) /* Operating channel uses HT40 */
#define BCAST_BEACON_FLAG_AUTH      (1U << 2) /* v2 mega_auth trailer present */

typedef struct __attribute__((packed)) {
    uint32_t magic;      /* BCAST_BEACON_MAGIC ("BCST") */
    uint8_t  version;    /* BCAST_BEACON_VERSION (1) or BCAST_BEACON_VERSION_AUTH (2) */
    uint8_t  flags;      /* BCAST_BEACON_FLAG_* */
    uint16_t group_id;   /* Broadcast group identifier (1..65535; low 8 bits carried in FVI2.reserved) */
    uint16_t stream_id;  /* Stream identifier (e.g. BCAST_STREAM_VIDEO=1) */
    uint8_t  channel;    /* Primary Wi-Fi channel (1..13 JP) */
    uint8_t  second_ch;  /* chan_sec_t (0=NONE, 1=ABOVE, 2=BELOW) */
    uint8_t  bw;         /* BCAST_BW_HT20 (1) or BCAST_BW_HT40 (2) */
    uint8_t  rung;       /* Active rate ladder index (0..12) */
    uint8_t  fec_k;      /* FEC data chunks per block (0=off, 4..16) */
    uint8_t  fec_m;      /* FEC parity chunks per block (0..4) */
    uint8_t  fec_d;      /* FEC inter-block interleave depth (1..2) */
    uint8_t  reserved;   /* 0 */
    uint16_t pace_us;    /* Current broadcast inter-packet pacing (us) */
    uint32_t seq;        /* Monotonic beacon sequence number */
    uint32_t crc32;      /* IEEE 802.3 CRC-32 over preceding 24 bytes */
} bcast_beacon_t;

typedef struct __attribute__((packed)) {
    bcast_beacon_t beacon;                    /* 28 B, version = BCAST_BEACON_VERSION_AUTH */
    uint64_t       nonce;                     /* Monotonic anti-replay nonce (LE) */
    uint8_t        tag[MEGA_AUTH_TAG_LEN];    /* HMAC-SHA256(psk, "BCST-BCN\0" || beacon || nonce)[0..16] */
} bcast_beacon_auth_t;

typedef struct {
    uint16_t group_id;         /* 0 = BCAST_GROUP_ANY (wildcard) */
    uint16_t stream_id;        /* 0 = BCAST_STREAM_ANY (wildcard) */
} bcast_group_filter_t;

/* Pure-C IEEE 802.3 CRC-32 helper. */
uint32_t bcast_beacon_crc32(const uint8_t *data, size_t len);

/* Validate beacon field ranges (channel 1..13, bw HT20/HT40, second_ch, rung, FEC). */
bool bcast_beacon_fields_valid(const bcast_beacon_t *bcn);

/* Encode unauthenticated v1 beacon into `buf`. Returns sizeof(bcast_beacon_t) or 0 on error. */
size_t bcast_beacon_encode(uint8_t *buf, size_t buf_len, const bcast_beacon_t *bcn);

/* Decode & validate unauthenticated v1 beacon. */
bool bcast_beacon_decode(const uint8_t *buf, size_t len, bcast_beacon_t *out);

/* Encode authenticated v2 beacon (28 B + 24 B mega_auth trailer = 52 B). Returns 52 or 0 on error. */
size_t bcast_beacon_encode_auth(uint8_t *buf, size_t buf_len,
                                const bcast_beacon_t *bcn,
                                uint64_t nonce,
                                const uint8_t psk[MEGA_AUTH_PSK_LEN]);

/*
 * Decode beacon with optional mega_auth verification and anti-replay protection.
 * - Accepts v2 signed beacons when auth->enabled and HMAC + replay window pass.
 * - Accepts v1 plain beacons only when !auth || !auth->enabled || !auth->required.
 * - If `nonce_out` is non-NULL, receives the verified nonce (0 for v1 plain).
 */
bool bcast_beacon_decode_ex(const uint8_t *buf, size_t len,
                            mega_auth_state_t *auth,
                            bcast_beacon_t *out,
                            uint64_t *nonce_out);

/* Initialize a receiver group/stream filter (0 = wildcard). */
void bcast_group_filter_init(bcast_group_filter_t *flt, uint16_t group_id, uint16_t stream_id);

/* Return true if `bcn` matches `flt` (0 in filter matches any). */
bool bcast_beacon_matches_filter(const bcast_beacon_t *bcn, const bcast_group_filter_t *flt);

/* Low 8-bit group tag carried in FVI2 vid_chunk_hdr_t.reserved (0 = legacy/untagged). */
uint8_t bcast_group_chunk_tag(uint16_t group_id);

/*
 * Return true if an FVI2 chunk's `reserved` group tag matches `flt`.
 * - If flt == NULL or flt->group_id == BCAST_GROUP_ANY: always true.
 * - Otherwise requires chunk_group_tag == bcast_group_chunk_tag(flt->group_id).
 */
bool bcast_chunk_group_matches(uint8_t chunk_group_tag, const bcast_group_filter_t *flt);


/*
 * Optional low-rate (<=1 Hz) passive/null-sink RX performance stats packet ("BSTS" v1/v2).
 * Designed for headless/disconnected receivers (e.g. ESP32-C3 without USB host during test)
 * to report counters over ESP-NOW to TX and/or a USB-connected RX, or to persist in NVS.
 * Wire size: 52 B plain (v1) or 76 B signed (v2 with 24 B mega_auth trailer, domain "BCST-STS").
 */
#define BCAST_STATS_MAGIC         0x42535453U /* "BSTS" */
#define BCAST_STATS_VERSION       1U
#define BCAST_STATS_VERSION_AUTH  2U
#define BCAST_STATS_DOMAIN        "BCST-STS"

#define BCAST_STATS_JOIN_NONE     0xFFFFFFFFU

#define BCAST_STATS_FLAG_NULL_SINK (1U << 0)
#define BCAST_STATS_FLAG_PASSIVE   (1U << 1)
#define BCAST_STATS_FLAG_AUTH      (1U << 2)

typedef struct __attribute__((packed)) {
    uint32_t magic;         /* BCAST_STATS_MAGIC ("BSTS") */
    uint8_t  version;       /* BCAST_STATS_VERSION (1) or BCAST_STATS_VERSION_AUTH (2) */
    uint8_t  flags;         /* BCAST_STATS_FLAG_* */
    uint16_t group_id;      /* Broadcast group ID */
    uint16_t stream_id;     /* Stream ID */
    uint8_t  channel;       /* Active Wi-Fi channel (1..13) */
    int8_t   rssi_dbm;      /* Latest RSSI (dBm) */
    uint16_t fps_x10;       /* Recent interval FPS * 10 */
    uint16_t reasm_avg_ms;  /* Session/interval mean reassembly latency (ms) */
    uint16_t reasm_p95_ms;  /* Rolling 2 s p95 reassembly latency (ms) */
    uint16_t reasm_max_ms;  /* Max reassembly latency observed (ms) */
    uint32_t join_ms;       /* Listen-start to first complete frame (ms; BCAST_STATS_JOIN_NONE if unjoined) */
    uint32_t frames_ok;     /* Cumulative complete frames decoded */
    uint32_t frames_drop;   /* Cumulative incomplete frames dropped */
    uint32_t chunks_ok;     /* Cumulative on-air data chunks received */
    uint32_t chunks_lost;   /* Cumulative missing data chunks detected */
    uint32_t fec_recovered; /* Cumulative data chunks recovered by FEC */
    uint32_t uptime_s;      /* Receiver uptime (s) */
    uint32_t crc32;         /* IEEE 802.3 CRC-32 over preceding 48 bytes */
} bcast_rx_stats_t;

typedef struct __attribute__((packed)) {
    bcast_rx_stats_t stats;                /* 52 B, version = BCAST_STATS_VERSION_AUTH */
    uint64_t         nonce;                /* Monotonic anti-replay nonce (LE) */
    uint8_t          tag[MEGA_AUTH_TAG_LEN]; /* HMAC-SHA256(psk, "BCST-STS\0" || stats || nonce)[0..16] */
} bcast_rx_stats_auth_t;

size_t bcast_rx_stats_encode(uint8_t *buf, size_t buf_len, const bcast_rx_stats_t *st);
bool   bcast_rx_stats_decode(const uint8_t *buf, size_t len, bcast_rx_stats_t *out);
size_t bcast_rx_stats_encode_auth(uint8_t *buf, size_t buf_len,
                                  const bcast_rx_stats_t *st,
                                  uint64_t nonce,
                                  const uint8_t psk[MEGA_AUTH_PSK_LEN]);
bool   bcast_rx_stats_decode_ex(const uint8_t *buf, size_t len,
                                mega_auth_state_t *auth,
                                bcast_rx_stats_t *out,
                                uint64_t *nonce_out);

#ifdef __cplusplus
}
#endif
