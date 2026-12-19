// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifndef STILL_ESPNOW_MAX_DATA_LEN_V2
#define STILL_ESPNOW_MAX_DATA_LEN_V2 1470U
#endif

#define STILL_RENDEZVOUS_CH      11
#define STILL_CTRL_MAGIC         0x54435453U /* "STCT" (LE) */
#define STILL_CHUNK_MAGIC        0x32495453U /* "STI2" (LE) */
#define STILL_USB_SYNC_MAGIC     0x4C495453U /* "STIL" (LE) */

#define STILL_FLAG_PARITY        (1U << 0)
#define STILL_FLAG_PARITY_P1     (1U << 1)
#define STILL_FLAG_RS4           (1U << 2) /* Cauchy RS(K,M) parity (pidx = chunk_idx & 0x3, M <= 4) */

#define STILL_CHUNK_PAYLOAD_MAX  (STILL_ESPNOW_MAX_DATA_LEN_V2 - 24U) /* 1446 bytes */
/* 192 KB single-buffer fits safely in ESP32-C6 internal SRAM (~280 KB free)
 * and holds OV3660 2048x1536 (QXGA) JPEG at Q=14 (typically 80-160 KB). */
#define STILL_MAX_PHOTO_BYTES    (192U * 1024U)
#define STILL_MAX_CHUNKS         ((STILL_MAX_PHOTO_BYTES + STILL_CHUNK_PAYLOAD_MAX - 1U) / STILL_CHUNK_PAYLOAD_MAX) /* 136 */

typedef enum {
    STILL_MSG_READY      = 1, /* TX -> RX (Ch 11): peer ready + channel scan scores */
    STILL_MSG_START      = 2, /* RX -> TX (Ch 11): start signal + negotiated link + schedule */
    STILL_MSG_PHOTO_DONE = 3, /* TX -> RX (op ch): end-of-photo marker + TX stats */
    STILL_MSG_PHOTO_ACK  = 4, /* RX -> TX (op ch): photo delivery status + RSSI/NF/TPC */
    STILL_MSG_STOP       = 5, /* RX -> TX (op ch): 5-minute test complete stop signal */
    STILL_MSG_CH_SWITCH  = 6, /* TX -> RX (op ch): synchronized runtime channel retreat */
} still_msg_type_t;

typedef enum {
    STILL_STATUS_OK         = 0,
    STILL_STATUS_INCOMPLETE = 1,
    STILL_STATUS_TOO_LARGE  = 2,
    STILL_STATUS_TIMEOUT    = 3,
} still_photo_status_t;

typedef enum {
    STILL_USB_TYPE_PHOTO = 1, /* Payload = frame_len JPEG bytes */
    STILL_USB_TYPE_FAIL  = 2, /* Payload = 0 bytes (failed/incomplete photo log) */
    STILL_USB_TYPE_DONE  = 3, /* Payload = 0 bytes (5-min session finished) */
} still_usb_type_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;         /* STILL_CTRL_MAGIC */
    uint8_t  msg_type;      /* still_msg_type_t */
    uint8_t  primary_ch;    /* Requested fixed ch (READY) or agreed/target ch (START/CH_SWITCH) */
    uint8_t  second_ch;     /* wifi_second_chan_t */
    uint8_t  agreed_bw;     /* WIFI_BW_HT20 / WIFI_BW_HT40 */
    uint8_t  agreed_rung;   /* 0..12 */
    int8_t   tx_pwr_qdbm;   /* 0.25 dBm units */
    int8_t   measured_rssi; /* dBm */
    int8_t   noise_floor;   /* dBm */
    uint16_t ch_scores[6];  /* [Ch1+, Ch6+, Ch6-, Ch11-, Ch12-, Ch13-] */
    uint32_t session_id;    /* Session nonce */
    uint16_t interval_sec;  /* Capture interval (default 30s) */
    uint16_t duration_sec;  /* Session duration (default 300s) */
    uint8_t  jpeg_quality;  /* OV3660 JPEG quality */
    uint8_t  status;        /* still_photo_status_t (for PHOTO_ACK) */
    uint16_t photo_id;      /* Photo sequence index (0, 1, ...) */
    uint32_t frame_len;     /* Photo size in bytes */
    uint32_t elapsed_ms;    /* Transfer time or total session ms */
    uint16_t fec_recovered; /* Chunks recovered by RS(K,M) FEC */
    uint16_t metric_ok;     /* tx_ok (PHOTO_DONE), rx_chunks_ok (PHOTO_ACK), or total_ok (STOP) */
    uint16_t metric_fail;   /* tx_fail (PHOTO_DONE), rx_chunks_lost (PHOTO_ACK), or total_fail (STOP) */
} still_ctrl_pkt_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;         /* STILL_CHUNK_MAGIC ("STI2") */
    uint32_t photo_id;      /* Monotonic photo index (0, 1, ...) */
    uint32_t frame_len;     /* Total JPEG size in bytes */
    uint32_t tx_ts_ms;      /* TX capture start timestamp (ms) */
    uint16_t chunk_idx;     /* Data: 0..total_chunks-1; Parity: (block_id<<2)|pidx */
    uint16_t total_chunks;  /* Total data chunks in this photo */
    uint8_t  fec_k;         /* Data chunks per FEC block (4..12; 0=off) */
    uint8_t  fec_m;         /* Parity chunks per FEC block (0..4) */
    uint8_t  flags;         /* STILL_FLAG_* */
    uint8_t  reserved;      /* 0 */
} still_chunk_hdr_t;

/* 32-byte binary frame header sent over USB-Serial/JTAG from C6 RX to receiver.py */
typedef struct __attribute__((packed)) {
    uint32_t sync;          /* STILL_USB_SYNC_MAGIC ("STIL") */
    uint8_t  type;          /* still_usb_type_t */
    uint8_t  status;        /* still_photo_status_t */
    uint8_t  channel;       /* Operating Wi-Fi channel */
    int8_t   rssi;          /* Last measured RX RSSI (dBm) */
    uint32_t photo_id;      /* Photo index (or session_id for DONE) */
    uint32_t frame_len;     /* Payload bytes following this header (0 for FAIL/DONE) */
    uint32_t expected_len;  /* Original JPEG length (or total_ok for DONE) */
    uint32_t transfer_ms;   /* Air transfer duration (or session duration for DONE) */
    uint16_t fec_recovered; /* FEC recovered chunks (or total_fail for DONE) */
    uint16_t chunks_rx;     /* Data chunks received/recovered */
    uint16_t total_chunks;  /* Total expected data chunks */
    uint16_t reserved;      /* 0 */
} still_usb_hdr_t;
