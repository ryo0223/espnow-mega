// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "esp_wifi_types.h"
#include "esp_now.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FAST_ESPNOW_RENDEZVOUS_CH   11
#define FAST_ESPNOW_CTRL_MAGIC      0x464E4F57U /* "FNOW" */
#define FAST_ESPNOW_DATA_MAGIC      0x46444154U /* "FDAT" */
#define FAST_ESPNOW_MAX_PAYLOAD     (ESP_NOW_MAX_DATA_LEN_V2 - 12) /* 1458 bytes */

/* Chip model identifiers exchanged during HELLO / HELLO_ACK */
typedef enum {
    FAST_CHIP_UNKNOWN = 0,
    FAST_CHIP_ESP32   = 1,
    FAST_CHIP_ESP32S2 = 2,
    FAST_CHIP_ESP32S3 = 3,
    FAST_CHIP_ESP32C3 = 4,
    FAST_CHIP_ESP32C6 = 5,
    FAST_CHIP_ESP32C5 = 6,
} fast_chip_model_t;

/* Capability bitmask */
#define FAST_CAP_HT40       (1U << 0)
#define FAST_CAP_11AX_HE    (1U << 1)
#define FAST_CAP_5GHZ       (1U << 2)
#define FAST_CAP_LR         (1U << 3)
#define FAST_CAP_RTT_PROBE  (1U << 4) /* Supports FAST_MSG_RTT_PING / PONG echo */
#define FAST_CAP_FEC        (1U << 5) /* Supports streaming Cauchy RS(K,M) FEC (bench_fec) */

typedef enum {
    FAST_MSG_HELLO     = 1,
    FAST_MSG_HELLO_ACK = 2,
    FAST_MSG_FEEDBACK  = 3,
    FAST_MSG_RTT_PING  = 4,
    FAST_MSG_RTT_PONG  = 5,
    FAST_MSG_CH_SWITCH = 6, /* TX -> RX: synchronized runtime channel retreat */
} fast_msg_type_t;

typedef struct __attribute__((packed)) {
    uint8_t  chip_model;
    uint8_t  espnow_ver;     /* 2 = v2.0 (1470B), 1 = v1.0 (250B) */
    uint16_t max_mtu;        /* 1470 or 250 */
    uint32_t cap_flags;      /* FAST_CAP_* bitmask */
} fast_espnow_caps_t;

typedef struct __attribute__((packed)) {
    uint32_t           magic;            /* FAST_ESPNOW_CTRL_MAGIC */
    uint8_t            msg_type;         /* fast_msg_type_t (1..6) */
    uint8_t            primary_ch;       /* Agreed or target channel */
    uint8_t            second_ch;        /* wifi_second_chan_t */
    uint8_t            agreed_rung;      /* Initial rate ladder index (0..12) */
    int8_t             tx_pwr_qdbm;      /* Current TX power (HELLO) or target TX power (ACK/FB) in 0.25 dBm */
    int8_t             measured_rssi;    /* RX measured RSSI (dBm) */
    int8_t             noise_floor;      /* RX noise floor (dBm) */
    uint8_t            agreed_bw;        /* WIFI_BW20 or WIFI_BW40 */
    uint16_t           rx_mbps_x100;     /* Live RX goodput * 100 (FEEDBACK) */
    uint16_t           rx_drops;         /* Drops in last 500ms window (FEEDBACK) */
    uint16_t           ch_scores[6];     /* Per-candidate interference: [Ch1+, Ch6+, Ch6-, Ch11-, Ch12-, Ch13-] */
    fast_espnow_caps_t caps;
    uint8_t            max_burst_drop;   /* Max consecutive drop burst in window (FEEDBACK) */
    uint8_t            rec_fec_k;        /* Recommended FEC block data count K (4..12) */
    uint16_t           rx_fec_recov;     /* Data packets recovered by FEC in last 500ms (FEEDBACK) */
    uint16_t           rx_pkts;          /* Data packets delivered in this feedback interval (FEEDBACK) */
} fast_ctrl_pkt_t;

#define FAST_CTRL_PKT_MIN_LEN offsetof(fast_ctrl_pkt_t, max_burst_drop)
_Static_assert(sizeof(fast_ctrl_pkt_t) == 42, "fast_ctrl_pkt_t wire size must stay 42 bytes");

/* Out-of-band nonce-correlated RTT probe (16 bytes; ignored by legacy v1 RX) */
typedef struct __attribute__((packed)) {
    uint32_t magic;                      /* FAST_ESPNOW_CTRL_MAGIC ("FNOW") */
    uint8_t  msg_type;                   /* FAST_MSG_RTT_PING (4) or FAST_MSG_RTT_PONG (5) */
    uint8_t  reserved[3];                /* 0 */
    uint32_t nonce;                      /* Monotonic probe nonce echoed verbatim */
    uint32_t tx_ts_us;                   /* Low 32 bits of TX esp_timer_get_time() */
} fast_rtt_pkt_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;                      /* FAST_ESPNOW_DATA_MAGIC */
    uint32_t seq;
    uint32_t tx_ts_us;                   /* Low 32 bits of TX timestamp in us */
} fast_data_hdr_t;

/* Set configured peer MAC for remote config validation/commands (used on RX before start_rx). */
void fast_espnow_set_configured_peer(const uint8_t peer_mac[6]);
void fast_espnow_set_configured_peer_ex(const uint8_t peer_mac[6], bool from_nvs);

/* Start the self-negotiating RX node (listens on rendezvous ch, negotiates, receives & sends feedback) */
void fast_espnow_start_rx(void);

/* Start the self-negotiating TX node (auto-scans quietest ch, handshakes with peer_mac, streams with Watermark+Adaptive Rate+TPC) */
void fast_espnow_start_tx(const uint8_t peer_mac[6]);

#ifdef __cplusplus
}
#endif
