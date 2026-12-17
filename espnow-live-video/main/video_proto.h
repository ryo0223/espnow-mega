// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_now.h"

#define VID_RENDEZVOUS_CH     11
#define VID_CTRL_MAGIC        0x464E4F57U /* "FNOW" */
#define VID_CHUNK_MAGIC       0x46564944U /* "FVID" */
#define VID_USB_SYNC_MAGIC    0xEDFE55AAU /* bytes: AA 55 FE ED */

#define VID_CHUNK_PAYLOAD_MAX (ESP_NOW_MAX_DATA_LEN_V2 - 16) /* 1454 bytes */
#define VID_MAX_FRAME_BYTES   (104 * 1024)
#define VID_MAX_CHUNKS        ((VID_MAX_FRAME_BYTES + VID_CHUNK_PAYLOAD_MAX - 1) / VID_CHUNK_PAYLOAD_MAX)

typedef enum {
    VID_MSG_HELLO     = 1,
    VID_MSG_HELLO_ACK = 2,
    VID_MSG_FEEDBACK  = 3,
} vid_msg_type_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;            /* VID_CTRL_MAGIC */
    uint8_t  msg_type;         /* vid_msg_type_t */
    uint8_t  primary_ch;       /* Agreed channel */
    uint8_t  second_ch;        /* wifi_second_chan_t */
    uint8_t  agreed_rung;      /* 0..5 */
    int8_t   tx_pwr_qdbm;      /* 0.25 dBm units */
    int8_t   measured_rssi;    /* dBm */
    int8_t   noise_floor;      /* dBm */
    uint8_t  agreed_bw;        /* WIFI_BW_HT20 / HT40 */
    uint16_t ch_scores[4];     /* NAN dual-end scores: [Ch1+, Ch6+, Ch6-, Ch11-] */
    uint16_t rx_fps_x10;       /* Live RX FPS * 10 */
} vid_ctrl_pkt_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;            /* VID_CHUNK_MAGIC */
    uint32_t frame_id;         /* Monotonic video frame counter */
    uint32_t frame_len;        /* Total JPEG size in bytes */
    uint16_t chunk_idx;        /* 0 .. total_chunks-1 */
    uint16_t total_chunks;     /* Total chunks in this frame */
} vid_chunk_hdr_t;

/* Binary frame header sent over USB-Serial/JTAG from ESP32-C6 RX to Linux viewer.py */
typedef struct __attribute__((packed)) {
    uint32_t sync;             /* VID_USB_SYNC_MAGIC */
    uint32_t frame_id;
    uint32_t frame_len;
    int8_t   rssi;
    uint8_t  channel;
    uint16_t fps_x10;
} vid_usb_hdr_t;
