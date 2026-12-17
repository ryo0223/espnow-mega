// SPDX-License-Identifier: Apache-2.0
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "soc/soc_caps.h"
#include "driver/gpio.h"

#include "video_proto.h"

#if CONFIG_VIDEO_ROLE_TX
#include "esp_camera.h"
#else
#include "driver/usb_serial_jtag.h"
#endif

#if CONFIG_VIDEO_ROLE_TX
static const char *TAG = "espnow_vid";

/* Target RX MAC parsed from CONFIG_PEER_MAC (menuconfig) */
static uint8_t C6_RX_MAC[6] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x01 };

static bool parse_mac_str(const char *str, uint8_t out[6]) {
    unsigned int b[6];
    if (sscanf(str, "%2x:%2x:%2x:%2x:%2x:%2x",
               &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) != 6) {
        return false;
    }
    for (int i = 0; i < 6; i++) {
        out[i] = (uint8_t)b[i];
    }
    return true;
}

typedef struct {
    const char      *name;
    wifi_phy_mode_t  mode;
    wifi_phy_rate_t  rate;
} rate_rung_t;

static const rate_rung_t s_ladder[] = {
    { "HT20 MCS0 ", WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS0_LGI },
    { "11G  24M  ", WIFI_PHY_MODE_11G,  WIFI_PHY_RATE_24M      },
    { "11G  36M  ", WIFI_PHY_MODE_11G,  WIFI_PHY_RATE_36M      },
    { "11G  48M  ", WIFI_PHY_MODE_11G,  WIFI_PHY_RATE_48M      },
    { "HT20 MCS7S", WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS7_SGI },
    { "HT40 MCS7S", WIFI_PHY_MODE_HT40, WIFI_PHY_RATE_MCS7_SGI },
};
#define LADDER_LEN ((int)(sizeof(s_ladder) / sizeof(s_ladder[0])))
#endif

typedef struct {
    uint8_t            ch;
    wifi_second_chan_t sec;
    int                sec_ch_num;
} ch_cand_t;

static const ch_cand_t s_ch_cands[4] = {
    {  1, WIFI_SECOND_CHAN_ABOVE,  5 },
    {  6, WIFI_SECOND_CHAN_ABOVE, 10 },
    {  6, WIFI_SECOND_CHAN_BELOW,  2 },
    { 11, WIFI_SECOND_CHAN_BELOW,  7 },
};

static void wifi_init_common(void) {
#if CONFIG_IDF_TARGET_ESP32C6 && CONFIG_XIAO_C6_RF_SWITCH
    /* Seeed XIAO ESP32C6 RF switch: GPIO3=LOW enable, GPIO14=HIGH external u.FL antenna */
    gpio_config_t rf_io = {
        .pin_bit_mask = (1ULL << GPIO_NUM_3) | (1ULL << GPIO_NUM_14),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&rf_io);
    gpio_set_level(GPIO_NUM_3, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(GPIO_NUM_14, 1);
#endif
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    esp_netif_create_default_wifi_sta();
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40));
    ESP_ERROR_CHECK(esp_wifi_set_channel(VID_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW));
}

static void add_or_update_peer(const uint8_t mac[6], uint8_t ch, wifi_phy_mode_t mode, wifi_phy_rate_t rate) {
    esp_now_peer_info_t p = {
        .channel = ch,
        .ifidx = WIFI_IF_STA,
        .encrypt = false,
    };
    memcpy(p.peer_addr, mac, 6);
    if (esp_now_is_peer_exist(mac)) {
        esp_now_mod_peer(&p);
    } else {
        esp_now_add_peer(&p);
    }
    esp_now_rate_config_t rc = {
        .phymode = mode,
        .rate = rate,
        .ersu = false,
        .dcm = false,
    };
    esp_now_set_peer_rate_config(mac, &rc);
}

static void scan_channel_scores(uint16_t out_scores[4]) {
    memset(out_scores, 0, sizeof(uint16_t) * 4);
    wifi_scan_config_t scan_cfg = {
        .scan_type = WIFI_SCAN_TYPE_ACTIVE,
        .scan_time.active = { .min = 10, .max = 25 },
    };
    if (esp_wifi_scan_start(&scan_cfg, true) != ESP_OK) return;

    uint16_t ap_cnt = 0;
    esp_wifi_scan_get_ap_num(&ap_cnt);
    if (ap_cnt > 32) ap_cnt = 32;
    wifi_ap_record_t *aps = calloc(ap_cnt > 0 ? ap_cnt : 1, sizeof(wifi_ap_record_t));
    if (ap_cnt > 0) esp_wifi_scan_get_ap_records(&ap_cnt, aps);

    for (uint16_t i = 0; i < ap_cnt; i++) {
        int ap_ch = aps[i].primary;
        int weight = aps[i].rssi + 100;
        if (weight < 1) weight = 1;
        for (size_t c = 0; c < 4; c++) {
            int d1 = abs(ap_ch - (int)s_ch_cands[c].ch);
            int d2 = abs(ap_ch - s_ch_cands[c].sec_ch_num);
            uint32_t add = 0;
            if (d1 <= 2) add += (uint32_t)weight * (3 - d1);
            if (d2 <= 2) add += (uint32_t)weight * (3 - d2);
            uint32_t sum = out_scores[c] + add;
            out_scores[c] = sum > 65535U ? 65535U : (uint16_t)sum;
        }
    }
    free(aps);
}

static int8_t compute_damped_tpc(int8_t cur_pwr_qdbm, int8_t rx_rssi_dbm) {
    /* 0.5x damped 802.11k TPC targeting -35 dBm RX RSSI (zero oscillation!) */
    int delta_db = -35 - (int)rx_rssi_dbm;
    int target = (int)cur_pwr_qdbm + (delta_db * 2); /* 0.5 * delta_db * 4 */
    if (target < 40) target = 40; /* 10 dBm min */
    if (target > 78) target = 78; /* 19.5 dBm max */
    return (int8_t)target;
}

static uint8_t choose_rung_from_snr(int snr_db, bool allow_ht40) {
    if (allow_ht40 && snr_db >= 28) return 5;
    if (snr_db >= 22)               return 4;
    if (snr_db >= 18)               return 3;
    if (snr_db >= 15)               return 2;
    if (snr_db >= 10)               return 1;
    return 0;
}

/* ============================================================================
 * ROLE 1: CAMERA TX (Seeed XIAO ESP32S3 Sense)
 * ============================================================================ */
#if CONFIG_VIDEO_ROLE_TX

static volatile bool     s_tx_got_ack = false;
static volatile bool     s_tx_got_fb  = false;
static vid_ctrl_pkt_t    s_tx_ack;
static vid_ctrl_pkt_t    s_tx_fb;
static TaskHandle_t      s_tx_task    = NULL;
static atomic_int        s_inflight   = 0;
static atomic_bool       s_waiting    = false;
static volatile int      s_low_wm     = 6;
static atomic_int        s_olla_cdb   = 0;
static volatile uint32_t s_cb_ok      = 0;
static volatile uint32_t s_cb_fail    = 0;

static esp_err_t init_xiao_s3_camera(void) {
    camera_config_t config = {
        .pin_pwdn     = -1,
        .pin_reset    = -1,
        .pin_xclk     = 10,
        .pin_sccb_sda = 40,
        .pin_sccb_scl = 39,
        .pin_d7       = 48,
        .pin_d6       = 11,
        .pin_d5       = 12,
        .pin_d4       = 14,
        .pin_d3       = 16,
        .pin_d2       = 18,
        .pin_d1       = 17,
        .pin_d0       = 15,
        .pin_vsync    = 38,
        .pin_href     = 47,
        .pin_pclk     = 13,
        .xclk_freq_hz = 24000000,
        .ledc_timer   = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size   = FRAMESIZE_FHD, /* 1920x1080 1080p */
        .jpeg_quality = 16,            /* ~45-85 KB/frame */
        .fb_count     = 2,
        .fb_location  = CAMERA_FB_IN_PSRAM,
        .grab_mode    = CAMERA_GRAB_LATEST,
    };
    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Camera init failed: 0x%x", err);
        return err;
    }
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        s->set_vflip(s, 0);
        s->set_hmirror(s, 0);
    }
    ESP_LOGI(TAG, "XIAO ESP32S3 Sense Camera initialized (1920x1080 1080p JPEG)");
    return ESP_OK;
}

static void tx_recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    if (len < (int)sizeof(vid_ctrl_pkt_t)) return;
    const vid_ctrl_pkt_t *cp = (const vid_ctrl_pkt_t *)data;
    if (cp->magic != VID_CTRL_MAGIC) return;
    if (cp->msg_type == VID_MSG_HELLO_ACK) {
        memcpy(&s_tx_ack, cp, sizeof(vid_ctrl_pkt_t));
        s_tx_got_ack = true;
    } else if (cp->msg_type == VID_MSG_FEEDBACK) {
        memcpy(&s_tx_fb, cp, sizeof(vid_ctrl_pkt_t));
        s_tx_got_fb = true;
    }
}

static void tx_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status) {
    if (status == ESP_NOW_SEND_SUCCESS) {
        s_cb_ok++;
        int off = atomic_load_explicit(&s_olla_cdb, memory_order_relaxed);
        if (off < 400) atomic_fetch_add_explicit(&s_olla_cdb, 1, memory_order_relaxed);
    } else {
        s_cb_fail++;
        int off = atomic_load_explicit(&s_olla_cdb, memory_order_relaxed);
        if (off > -2000) atomic_fetch_sub_explicit(&s_olla_cdb, 99, memory_order_relaxed);
    }
    int cur = atomic_fetch_sub_explicit(&s_inflight, 1, memory_order_acq_rel) - 1;
    if (cur <= s_low_wm && atomic_exchange_explicit(&s_waiting, false, memory_order_acq_rel)) {
        xTaskNotifyGive(s_tx_task);
    }
}

static void camera_tx_task(void *arg) {
    s_tx_task = xTaskGetCurrentTaskHandle();
    if (!parse_mac_str(CONFIG_PEER_MAC, C6_RX_MAC)) {
        ESP_LOGE(TAG, "Invalid CONFIG_PEER_MAC '%s' (expected AA:BB:CC:DD:EE:FF)", CONFIG_PEER_MAC);
        vTaskDelete(NULL);
        return;
    }
    ESP_ERROR_CHECK(init_xiao_s3_camera());

    uint8_t *pkt = malloc(ESP_NOW_MAX_DATA_LEN_V2);
    uint32_t frame_id = 0;

    while (1) {
        /* 1. NAN-style channel scan */
        uint16_t tx_scores[4] = {0};
        scan_channel_scores(tx_scores);

        /* 2. Rendezvous handshake on Ch 11 */
        esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40);
        esp_wifi_set_channel(VID_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);
        int8_t hello_pwr = 64; /* 16 dBm */
        esp_wifi_set_max_tx_power(hello_pwr);
        add_or_update_peer(C6_RX_MAC, VID_RENDEZVOUS_CH, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);

        vid_ctrl_pkt_t hello = {
            .magic       = VID_CTRL_MAGIC,
            .msg_type    = VID_MSG_HELLO,
            .tx_pwr_qdbm = hello_pwr,
        };
        memcpy(hello.ch_scores, tx_scores, sizeof(tx_scores));

        s_tx_got_ack = false;
        ESP_LOGI(TAG, "Camera TX: Sending HELLO to C6 RX on Ch %d...", VID_RENDEZVOUS_CH);
        while (!s_tx_got_ack) {
            esp_now_send(C6_RX_MAC, (const uint8_t *)&hello, sizeof(hello));
            vTaskDelay(pdMS_TO_TICKS(150));
        }

        /* 3. Apply negotiated link config */
        vid_ctrl_pkt_t ack = s_tx_ack;
        int rung = ack.agreed_rung < LADDER_LEN ? ack.agreed_rung : (LADDER_LEN - 1);
        int max_rung = (ack.agreed_bw == WIFI_BW_HT40) ? (LADDER_LEN - 1) : (LADDER_LEN - 2);
        int8_t tx_pwr = ack.tx_pwr_qdbm;
        int base_snr = (int)ack.measured_rssi - (int)(ack.noise_floor ? ack.noise_floor : -95);
        atomic_store(&s_olla_cdb, 0);

        ESP_LOGI(TAG, "LINK UP! Ch %u (%s) | Rate=%s | TX=%.1fdBm | RX_RSSI=%ddBm",
                 ack.primary_ch, ack.agreed_bw == WIFI_BW_HT40 ? "HT40" : "HT20",
                 s_ladder[rung].name, tx_pwr / 4.0f, ack.measured_rssi);

        vTaskDelay(pdMS_TO_TICKS(45));
        esp_wifi_set_bandwidth(WIFI_IF_STA, (wifi_bandwidth_t)ack.agreed_bw);
        esp_wifi_set_channel(ack.primary_ch, (wifi_second_chan_t)ack.second_ch);
        esp_wifi_set_max_tx_power(tx_pwr);
        add_or_update_peer(C6_RX_MAC, ack.primary_ch, s_ladder[rung].mode, s_ladder[rung].rate);

        /* 4. Live Video Streaming Loop (Core 1) */
        atomic_store(&s_inflight, 0);
        atomic_store(&s_waiting, false);
        ulTaskNotifyTake(pdTRUE, 0);
        int high_wm = 16;
        s_low_wm = 6;
        int consec_fail_sec = 0;
        uint32_t frames_sent = 0;
        uint64_t bytes_sent = 0;
        int64_t last_log = esp_timer_get_time();

        while (1) {
            camera_fb_t *fb = esp_camera_fb_get();
            if (!fb) {
                vTaskDelay(pdMS_TO_TICKS(5));
                continue;
            }
            if (fb->len > 0 && fb->len <= VID_MAX_FRAME_BYTES) {
                uint16_t total_chunks = (uint16_t)((fb->len + VID_CHUNK_PAYLOAD_MAX - 1) / VID_CHUNK_PAYLOAD_MAX);
                for (uint16_t ci = 0; ci < total_chunks; ci++) {
                    /* Watermark backpressure */
                    while (atomic_load_explicit(&s_inflight, memory_order_acquire) >= high_wm) {
                        atomic_store_explicit(&s_waiting, true, memory_order_release);
                        if (atomic_load_explicit(&s_inflight, memory_order_acquire) > s_low_wm) {
                            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(15));
                        }
                        atomic_store_explicit(&s_waiting, false, memory_order_release);
                    }

                    size_t off = (size_t)ci * VID_CHUNK_PAYLOAD_MAX;
                    size_t clen = fb->len - off;
                    if (clen > VID_CHUNK_PAYLOAD_MAX) clen = VID_CHUNK_PAYLOAD_MAX;

                    vid_chunk_hdr_t *h = (vid_chunk_hdr_t *)pkt;
                    h->magic        = VID_CHUNK_MAGIC;
                    h->frame_id     = frame_id;
                    h->frame_len    = fb->len;
                    h->chunk_idx    = ci;
                    h->total_chunks = total_chunks;
                    memcpy(pkt + sizeof(vid_chunk_hdr_t), fb->buf + off, clen);

                    atomic_fetch_add_explicit(&s_inflight, 1, memory_order_acq_rel);
                    esp_err_t err = esp_now_send(C6_RX_MAC, pkt, sizeof(vid_chunk_hdr_t) + clen);
                    if (err != ESP_OK) {
                        atomic_fetch_sub_explicit(&s_inflight, 1, memory_order_acq_rel);
                        vTaskDelay(1);
                    }
                }
                frame_id++;
                frames_sent++;
                bytes_sent += fb->len;
            }
            esp_camera_fb_return(fb);

            /* Apply RX feedback (damped TPC + SNR context) */
            if (s_tx_got_fb) {
                s_tx_got_fb = false;
                base_snr = (int)s_tx_fb.measured_rssi - (int)(s_tx_fb.noise_floor ? s_tx_fb.noise_floor : -95);
                if (abs((int)s_tx_fb.tx_pwr_qdbm - (int)tx_pwr) >= 4) {
                    tx_pwr = s_tx_fb.tx_pwr_qdbm;
                    esp_wifi_set_max_tx_power(tx_pwr);
                }
            }

            /* 1-second OLLA + ContRA + Watchdog */
            int64_t now = esp_timer_get_time();
            if (now - last_log >= 1000000) {
                uint32_t ok = s_cb_ok;
                uint32_t fail = s_cb_fail;
                s_cb_ok = 0;
                s_cb_fail = 0;

                if (ok == 0 && fail > 0) {
                    consec_fail_sec++;
                    if (consec_fail_sec >= 2) {
                        ESP_LOGW(TAG, "Lost C6 RX (>2s) -> re-negotiating on Ch %d", VID_RENDEZVOUS_CH);
                        break;
                    }
                } else {
                    consec_fail_sec = 0;
                }

                int olla_cdb = atomic_load_explicit(&s_olla_cdb, memory_order_relaxed);
                int eff_snr = base_snr + (olla_cdb / 100);
                int target_rung = (int)choose_rung_from_snr(eff_snr, ack.agreed_bw == WIFI_BW_HT40);
                if (target_rung > max_rung) target_rung = max_rung;
                if (target_rung != rung) {
                    rung = target_rung;
                    add_or_update_peer(C6_RX_MAC, ack.primary_ch, s_ladder[rung].mode, s_ladder[rung].rate);
                }

                double mbps = ((double)bytes_sent * 8.0) / 1e6;
                ESP_LOGI(TAG, "CAM TX [%s Ch%u]: %lu FPS | %.2f Mbps | ok=%lu fail=%lu | pwr=%.1fdBm | rx_fps=%.1f",
                         s_ladder[rung].name, ack.primary_ch,
                         (unsigned long)frames_sent, mbps,
                         (unsigned long)ok, (unsigned long)fail,
                         tx_pwr / 4.0f, s_tx_fb.rx_fps_x10 / 10.0f);
                frames_sent = 0;
                bytes_sent = 0;
                last_log = now;
            }
        }
    }
}

/* ============================================================================
 * ROLE 2: USB VIDEO RX BRIDGE (Seeed XIAO ESP32C6)
 * ============================================================================ */
#else

/* Double-buffered 64KB JPEG reassembly so Wi-Fi RX task never stalls on USB */
static uint8_t  *s_rx_buf[2];
static volatile int      s_wr_idx       = 0;
static uint32_t          s_cur_frame_id = 0xFFFFFFFFU;
static uint32_t          s_cur_frame_len = 0;
static uint16_t          s_cur_total    = 0;
static uint16_t          s_cur_got      = 0;
static uint8_t           s_chunk_bitmap[(VID_MAX_CHUNKS + 7) / 8];

static volatile int      s_usb_ready_idx = -1;
static volatile uint32_t s_usb_frame_id  = 0;
static volatile uint32_t s_usb_frame_len = 0;
static TaskHandle_t      s_usb_task      = NULL;

static volatile bool     s_rx_linked     = false;
static volatile bool     s_rx_pending_hop = false;
static uint8_t           s_peer_mac[6];
static uint8_t           s_agreed_ch     = VID_RENDEZVOUS_CH;
static wifi_second_chan_t s_agreed_sec   = WIFI_SECOND_CHAN_BELOW;
static uint8_t           s_agreed_bw     = WIFI_BW_HT40;
static uint8_t           s_agreed_rung   = 5;
static int8_t            s_target_pwr    = 56;
static volatile int      s_last_rssi     = -40;
static volatile int      s_last_nf       = -95;
static volatile int64_t  s_last_rx_us    = 0;
static volatile uint32_t s_rx_frames_ok  = 0;
static volatile uint16_t s_rx_fps_x10    = 0;
static uint16_t          s_local_scores[4];

static void rx_espnow_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    int64_t now = esp_timer_get_time();

    if (len >= (int)sizeof(vid_chunk_hdr_t)) {
        const vid_chunk_hdr_t *h = (const vid_chunk_hdr_t *)data;
        if (h->magic == VID_CHUNK_MAGIC && h->frame_len <= VID_MAX_FRAME_BYTES &&
            h->total_chunks > 0 && h->total_chunks <= VID_MAX_CHUNKS &&
            h->chunk_idx < h->total_chunks) {

            s_last_rx_us = now;
            if (info && info->rx_ctrl) {
                s_last_rssi = info->rx_ctrl->rssi;
                s_last_nf   = info->rx_ctrl->noise_floor;
            }

            if (h->frame_id != s_cur_frame_id) {
                s_cur_frame_id  = h->frame_id;
                s_cur_frame_len = h->frame_len;
                s_cur_total     = h->total_chunks;
                s_cur_got       = 0;
                memset(s_chunk_bitmap, 0, sizeof(s_chunk_bitmap));
            }

            size_t bidx = h->chunk_idx >> 3;
            uint8_t bmask = (uint8_t)(1U << (h->chunk_idx & 7));
            if (!(s_chunk_bitmap[bidx] & bmask)) {
                size_t off = (size_t)h->chunk_idx * VID_CHUNK_PAYLOAD_MAX;
                size_t clen = (size_t)len - sizeof(vid_chunk_hdr_t);
                if (off + clen <= VID_MAX_FRAME_BYTES) {
                    memcpy(s_rx_buf[s_wr_idx] + off, data + sizeof(vid_chunk_hdr_t), clen);
                    s_chunk_bitmap[bidx] |= bmask;
                    s_cur_got++;
                }
            }

            if (s_cur_got == s_cur_total && s_usb_ready_idx < 0) {
                /* Complete JPEG frame! Swap buffers and notify USB writer */
                s_usb_frame_id  = s_cur_frame_id;
                s_usb_frame_len = s_cur_frame_len;
                s_usb_ready_idx = s_wr_idx;
                s_wr_idx ^= 1;
                s_rx_frames_ok++;
                if (s_usb_task) {
                    xTaskNotifyGive(s_usb_task);
                }
            }
            return;
        }
    }

    if (len >= (int)sizeof(vid_ctrl_pkt_t)) {
        const vid_ctrl_pkt_t *cp = (const vid_ctrl_pkt_t *)data;
        if (cp->magic == VID_CTRL_MAGIC && cp->msg_type == VID_MSG_HELLO) {
            int8_t rssi = info && info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : -45;
            int8_t nf   = info && info->rx_ctrl ? (int8_t)info->rx_ctrl->noise_floor : -95;
            if (nf == 0) nf = -95;
            int snr = (int)rssi - (int)nf;
            bool allow_ht40 = (snr >= 25);

            /* Joint NAN dual-end channel selection */
            uint16_t tx_sc[4];
            memcpy(tx_sc, cp->ch_scores, sizeof(tx_sc));
            size_t best = 0;
            uint32_t best_sum = (uint32_t)tx_sc[0] + s_local_scores[0];
            for (size_t c = 1; c < 4; c++) {
                uint32_t s = (uint32_t)tx_sc[c] + s_local_scores[c];
                if (s < best_sum) { best_sum = s; best = c; }
            }

            memcpy(s_peer_mac, info->src_addr, 6);
            s_agreed_ch      = s_ch_cands[best].ch;
            s_agreed_sec     = allow_ht40 ? s_ch_cands[best].sec : WIFI_SECOND_CHAN_NONE;
            s_agreed_bw      = allow_ht40 ? WIFI_BW_HT40 : WIFI_BW_HT20;
            s_agreed_rung    = choose_rung_from_snr(snr, allow_ht40);
            s_target_pwr     = compute_damped_tpc(cp->tx_pwr_qdbm, rssi);
            s_last_rssi      = rssi;
            s_last_nf        = nf;
            s_last_rx_us     = now;
            s_rx_pending_hop = true;
        }
    }
}

static void usb_video_tx_task(void *arg) {
    s_usb_task = xTaskGetCurrentTaskHandle();

    /* Silence ESP_LOG on stdout so USB-Serial/JTAG carries clean binary JPEG frames */
    esp_log_level_set("*", ESP_LOG_NONE);

    usb_serial_jtag_driver_config_t ucfg = {
        .rx_buffer_size = 256,
        .tx_buffer_size = 8192,
    };
    usb_serial_jtag_driver_install(&ucfg);

    while (1) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        int idx = s_usb_ready_idx;
        if (idx >= 0) {
            vid_usb_hdr_t hdr = {
                .sync      = VID_USB_SYNC_MAGIC,
                .frame_id  = s_usb_frame_id,
                .frame_len = s_usb_frame_len,
                .rssi      = (int8_t)s_last_rssi,
                .channel   = s_agreed_ch,
                .fps_x10   = s_rx_fps_x10,
            };
            const uint8_t *buf = s_rx_buf[idx];
            size_t flen = hdr.frame_len;

            usb_serial_jtag_write_bytes((const char *)&hdr, sizeof(hdr), pdMS_TO_TICKS(50));
            size_t sent = 0;
            while (sent < flen) {
                size_t chunk = flen - sent;
                if (chunk > 4096) chunk = 4096;
                int w = usb_serial_jtag_write_bytes((const char *)(buf + sent), chunk, pdMS_TO_TICKS(50));
                if (w <= 0) break;
                sent += (size_t)w;
            }
            s_usb_ready_idx = -1;
        }
    }
}

static void rx_ctrl_task(void *arg) {
    scan_channel_scores(s_local_scores);
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40);
    esp_wifi_set_channel(VID_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);

    int64_t last_fb_us = esp_timer_get_time();
    uint32_t last_frames = 0;

    while (1) {
        if (s_rx_pending_hop) {
            s_rx_pending_hop = false;
            add_or_update_peer(s_peer_mac, VID_RENDEZVOUS_CH, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
            vid_ctrl_pkt_t ack = {
                .magic         = VID_CTRL_MAGIC,
                .msg_type      = VID_MSG_HELLO_ACK,
                .primary_ch    = s_agreed_ch,
                .second_ch     = (uint8_t)s_agreed_sec,
                .agreed_rung   = s_agreed_rung,
                .tx_pwr_qdbm   = s_target_pwr,
                .measured_rssi = (int8_t)s_last_rssi,
                .noise_floor   = (int8_t)s_last_nf,
                .agreed_bw     = s_agreed_bw,
            };
            esp_now_send(s_peer_mac, (const uint8_t *)&ack, sizeof(ack));
            vTaskDelay(pdMS_TO_TICKS(35));

            esp_wifi_set_bandwidth(WIFI_IF_STA, (wifi_bandwidth_t)s_agreed_bw);
            esp_wifi_set_channel(s_agreed_ch, s_agreed_sec);
            add_or_update_peer(s_peer_mac, s_agreed_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);

            s_rx_linked = true;
            s_last_rx_us = esp_timer_get_time();
        }

        int64_t now = esp_timer_get_time();
        if (s_rx_linked && (now - s_last_rx_us > 2000000)) {
            s_rx_linked = false;
            esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40);
            esp_wifi_set_channel(VID_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);
        }

        if (s_rx_linked && (now - last_fb_us >= 500000)) {
            uint32_t f = s_rx_frames_ok;
            double fps = ((double)(f - last_frames) * 1e6) / (double)(now - last_fb_us);
            s_rx_fps_x10 = (uint16_t)(fps * 10.0);
            last_frames = f;

            s_target_pwr = compute_damped_tpc(s_target_pwr, (int8_t)s_last_rssi);
            vid_ctrl_pkt_t fb = {
                .magic         = VID_CTRL_MAGIC,
                .msg_type      = VID_MSG_FEEDBACK,
                .tx_pwr_qdbm   = s_target_pwr,
                .measured_rssi = (int8_t)s_last_rssi,
                .noise_floor   = (int8_t)s_last_nf,
                .rx_fps_x10    = s_rx_fps_x10,
            };
            esp_now_send(s_peer_mac, (const uint8_t *)&fb, sizeof(fb));
            last_fb_us = now;
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
#endif

void app_main(void) {
    wifi_init_common();
    ESP_ERROR_CHECK(esp_now_init());

#if CONFIG_VIDEO_ROLE_TX
    ESP_ERROR_CHECK(esp_now_register_recv_cb(tx_recv_cb));
    ESP_ERROR_CHECK(esp_now_register_send_cb(tx_send_cb));
    xTaskCreatePinnedToCore(camera_tx_task, "cam_tx", 8192, NULL, 18, NULL, 1);
#else
    s_rx_buf[0] = malloc(VID_MAX_FRAME_BYTES);
    s_rx_buf[1] = malloc(VID_MAX_FRAME_BYTES);
    ESP_ERROR_CHECK(esp_now_register_recv_cb(rx_espnow_cb));
    xTaskCreate(usb_video_tx_task, "usb_vid", 4096, NULL, 10, NULL);
    xTaskCreate(rx_ctrl_task, "rx_ctrl", 4096, NULL, 6, NULL);
#endif
}
