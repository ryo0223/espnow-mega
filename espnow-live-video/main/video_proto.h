// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_now.h"

#define VID_RENDEZVOUS_CH     11
#define VID_CTRL_MAGIC        0x464E4F57U /* "FNOW" */
#define VID_CHUNK_MAGIC_V1    0x46564944U /* "FVID" (legacy 16B header) */
#define VID_CHUNK_MAGIC       0x46564932U /* "FVI2" (v2 24B header with FEC + tx_ts_ms) */
#define VID_USB_SYNC_MAGIC_V1 0xEDFE55AAU /* legacy 16B USB header */
#define VID_USB_SYNC_MAGIC    0xEDFE55ABU /* v2 24B USB header (bytes: AB 55 FE ED) */

#define VID_FLAG_PARITY       (1U << 0)
#define VID_FLAG_PARITY_P1    (1U << 1)
#define VID_FLAG_RS4          (1U << 2) /* Cauchy RS(K,M) parity (pidx = chunk_idx & 0x3, M <= 4) */
#define VID_FB_FLAG_RECORDING (1U << 0) /* RX is recording to flash (lift USB 5.7 Mbps dynamic-Q cap) */
#define VID_FB_FLAG_HIGH_RATE (1U << 1) /* RX is null-sink/no-USB (lift dynamic-Q cap to high-rate band) */

#define VID_CHUNK_PAYLOAD_MAX (ESP_NOW_MAX_DATA_LEN_V2 - 24) /* 1446 bytes */
#define VID_MAX_FRAME_BYTES   (104 * 1024)
#define VID_MAX_CHUNKS        ((VID_MAX_FRAME_BYTES + VID_CHUNK_PAYLOAD_MAX - 1) / VID_CHUNK_PAYLOAD_MAX)
#define VID_MAX_FEC_BLOCKS    20

typedef enum {
    VID_MSG_HELLO     = 1,
    VID_MSG_HELLO_ACK = 2,
    VID_MSG_FEEDBACK  = 3,
    VID_MSG_CH_SWITCH = 4, /* TX -> RX: synchronized runtime channel retreat */
    VID_MSG_DIAG      = 5, /* TX -> RX: test-only cap/tx timing diag (VIDEO_TX_TIMING_DIAG) */
} vid_msg_type_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;            /* VID_CTRL_MAGIC */
    uint8_t  msg_type;         /* vid_msg_type_t */
    uint8_t  primary_ch;       /* Agreed or target channel */
    uint8_t  second_ch;        /* wifi_second_chan_t */
    uint8_t  agreed_rung;      /* 0..12 */
    int8_t   tx_pwr_qdbm;      /* 0.25 dBm units */
    int8_t   measured_rssi;    /* dBm */
    int8_t   noise_floor;      /* dBm */
    uint8_t  agreed_bw;        /* WIFI_BW20 / HT40 */
    uint16_t ch_scores[6];     /* Dual-end scores: [Ch1+, Ch6+, Ch6-, Ch11-, Ch12-, Ch13-] */
    uint16_t rx_fps_x10;       /* Live RX FPS * 10 */
    uint16_t rx_fec_recovered; /* Chunks recovered by FEC in last 500ms */
    uint16_t rx_frames_dropped;/* Incomplete frames dropped in last 500ms */
    uint16_t rx_reasm_p95_ms;  /* 95th percentile RX reassembly latency (ms) */
    uint16_t rx_chunks_ok;     /* Data chunks received on-air in last 500ms (for broadcast PER) */
    uint16_t rx_chunks_lost;   /* Missing data chunks detected by RX in last 500ms */
    uint8_t  fb_flags;         /* VID_FB_FLAG_* (e.g. flash recording active on RX) */
    uint8_t  rx_max_loss_run;  /* Max consecutive missing chunks in last 500ms (burstiness) */
} vid_ctrl_pkt_t;

/* Test-only cap/tx diag (removal: grep VID_MSG_DIAG / VIDEO_TX_TIMING_DIAG) */
typedef struct __attribute__((packed)) {
    uint32_t magic;            /* VID_CTRL_MAGIC */
    uint8_t  msg_type;         /* VID_MSG_DIAG */
    uint16_t cap_avg_x10;      /* esp_camera_fb_get avg ms * 10 (500 ms epoch) */
    uint16_t cap_max_x10;
    uint16_t tx_avg_x10;       /* chunk+FEC+send avg ms * 10 */
    uint16_t tx_max_x10;
    uint16_t frames_epoch;     /* frames sent in epoch */
    uint16_t stale_epoch;
    uint32_t avg_frame_bytes;
    uint8_t  rung;
    uint8_t  fec_m;
} vid_diag_pkt_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;            /* VID_CHUNK_MAGIC ("FVI2") */
    uint32_t frame_id;         /* Monotonic video frame counter */
    uint32_t frame_len;        /* Total JPEG size in bytes */
    uint32_t tx_ts_ms;         /* TX capture timestamp in ms (G2G latency) */
    uint16_t chunk_idx;        /* Data: 0..total_chunks-1; Parity: (block_id<<2)|pidx */
    uint16_t total_chunks;     /* Total data chunks in this frame */
    uint8_t  fec_k;            /* Data chunks per FEC block (4..12; 0=off; RX max 16) */
    uint8_t  fec_m;            /* Parity chunks per FEC block (0..4) */
    uint8_t  flags;            /* VID_FLAG_* */
    uint8_t  reserved;         /* Reserved for future hop_count/crypto (0) */
} vid_chunk_hdr_t;

/* Binary frame header (24 bytes) sent over USB-Serial/JTAG from ESP32-C6 RX to viewer.py */
typedef struct __attribute__((packed)) {
    uint32_t sync;             /* VID_USB_SYNC_MAGIC (0xEDFE55AB) */
    uint32_t frame_id;
    uint32_t frame_len;
    int8_t   rssi;
    uint8_t  channel;
    uint16_t fps_x10;
    uint32_t tx_ts_ms;
    uint16_t fec_recovered;
    uint16_t rx_reasm_ms;
} vid_usb_hdr_t;
