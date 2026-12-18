// SPDX-License-Identifier: Apache-2.0
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "nvs_flash.h"
#include "soc/soc_caps.h"
#include "driver/gpio.h"

#include "video_proto.h"
#include "fec_rs2.h"
#include "vid_adapt.h"
#include "vid_pacing.h"
#include "hw_debug_stats.h"
#include "chan_select.h"

#if CONFIG_VIDEO_ROLE_TX
#include "esp_camera.h"
#else
#include "driver/usb_serial_jtag.h"
#endif

static const char *TAG = "espnow_vid";

typedef struct {
    const char      *name;
    wifi_phy_mode_t  mode;
    wifi_phy_rate_t  rate;
    bool             is_ht40;
    uint32_t         pkt_us;
    int              min_snr_db;
} vid_rate_rung_t;

static const vid_rate_rung_t s_ladder[] = {
    { "HT20 MCS0 ", WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS0_LGI, false, 2300,  0 },
    { "HT20 MCS1 ", WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS1_LGI, false, 1350,  8 },
    { "HT20 MCS2 ", WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS2_LGI, false, 1050, 12 },
    { "HT20 MCS3 ", WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS3_LGI, false,  850, 16 },
    { "HT20 MCS4 ", WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS4_LGI, false,  700, 21 },
    { "HT20 MCS5 ", WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS5_LGI, false,  600, 26 },
    { "HT20 MCS7S", WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS7_SGI, false,  520, 31 },
    { "HT40 MCS5 ", WIFI_PHY_MODE_HT40, WIFI_PHY_RATE_MCS5_LGI, true,   460, 35 },
    { "HT40 MCS7S", WIFI_PHY_MODE_HT40, WIFI_PHY_RATE_MCS7_SGI, true,   420, 38 },
};
#define LADDER_LEN    ((int)(sizeof(s_ladder) / sizeof(s_ladder[0])))
#define MAX_HT20_RUNG 6

#if CONFIG_VIDEO_ROLE_TX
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
#endif

_Static_assert((int)CHAN_SEC_NONE == (int)WIFI_SECOND_CHAN_NONE &&
               (int)CHAN_SEC_ABOVE == (int)WIFI_SECOND_CHAN_ABOVE &&
               (int)CHAN_SEC_BELOW == (int)WIFI_SECOND_CHAN_BELOW,
               "chan_sec_t must match wifi_second_chan_t");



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
    wifi_country_t jp_country = {
        .cc = "JP",
        .schan = 1,
        .nchan = 13,
        .max_tx_power = 20, /* dBm (omitting leaves 0 -> clamps PHY TX/ACK power to 2 dBm!) */
        .policy = WIFI_COUNTRY_POLICY_MANUAL,
    };
    ESP_ERROR_CHECK(esp_wifi_set_country(&jp_country));
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(78)); /* 19.5 dBm TELEC-compliant ceiling for TX & RX ACKs */
    int8_t actual_pwr = 0;
    if (esp_wifi_get_max_tx_power(&actual_pwr) == ESP_OK) {
        ESP_LOGI(TAG, "Country JP (ch 1..13, max=%d dBm) | Wi-Fi TX power=%.2f dBm (raw=%d)",
                 (int)jp_country.max_tx_power, actual_pwr / 4.0f, (int)actual_pwr);
    }
    hw_debug_stats_init();
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40));
    ESP_ERROR_CHECK(esp_wifi_set_channel(VID_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW));
}

static void set_peer_rate_only(const uint8_t mac[6], wifi_phy_mode_t mode, wifi_phy_rate_t rate) {
    esp_now_rate_config_t rc = {
        .phymode = mode,
        .rate = rate,
        .ersu = false,
        .dcm = false,
    };
    esp_err_t err = esp_now_set_peer_rate_config(mac, &rc);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_now_set_peer_rate_config(mode=%d, rate=%d) failed: %s",
                 (int)mode, (int)rate, esp_err_to_name(err));
    }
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
    set_peer_rate_only(mac, mode, rate);
}

#if CONFIG_FIXED_CHANNEL == 0
typedef struct {
    uint8_t            ch;
    wifi_second_chan_t sec;
} ch_cand_t;

static const ch_cand_t s_ch_cands[4] = {
    {  1, WIFI_SECOND_CHAN_ABOVE },
    {  6, WIFI_SECOND_CHAN_ABOVE },
    {  6, WIFI_SECOND_CHAN_BELOW },
    { 11, WIFI_SECOND_CHAN_BELOW },
};

static portMUX_TYPE       s_airtime_mux    = portMUX_INITIALIZER_UNLOCKED;
static chan_airtime_acc_t s_airtime_acc;
static volatile bool      s_airtime_active = false;

static void airtime_promisc_cb(void *buf, wifi_promiscuous_pkt_type_t type) {
    if (!s_airtime_active || !buf || type == WIFI_PKT_MISC) {
        return;
    }
    const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
    if (pkt->rx_ctrl.rx_state != 0) {
        return;
    }
    int64_t now_us = esp_timer_get_time();
    uint16_t sig_len = (uint16_t)pkt->rx_ctrl.sig_len;
    bool is_11b = false;
#if !SOC_WIFI_HE_SUPPORT
    bool is_ht = (pkt->rx_ctrl.sig_mode == 1);
    uint32_t rate_kbps = chan_airtime_rate_kbps(
        (uint8_t)pkt->rx_ctrl.rate, is_ht, (uint8_t)pkt->rx_ctrl.mcs,
        pkt->rx_ctrl.cwb != 0, &is_11b);
#else
    uint32_t rate_kbps = chan_airtime_rate_kbps(
        (uint8_t)pkt->rx_ctrl.rate, false, 0, false, &is_11b);
#endif
    uint32_t frame_us = chan_airtime_frame_us(sig_len, rate_kbps, is_11b);
    size_t plen = (sig_len > 4U) ? (size_t)(sig_len - 4U) : (size_t)sig_len;
    uint32_t nav_us = chan_airtime_parse_nav_us(pkt->payload, plen);
    portENTER_CRITICAL(&s_airtime_mux);
    if (s_airtime_active) {
        chan_airtime_on_frame(&s_airtime_acc, now_us, frame_us, nav_us,
                              (int8_t)pkt->rx_ctrl.rssi,
                              (type == WIFI_PKT_MGMT) ? pkt->payload : NULL,
                              (type == WIFI_PKT_MGMT) ? plen : 0U);
    }
    portEXIT_CRITICAL(&s_airtime_mux);
}

static void scan_channel_scores(uint16_t out_scores[4]) {
    memset(out_scores, 0, sizeof(uint16_t) * 4);
    chan_airtime_summary_t sums[4];
    memset(sums, 0, sizeof(sums));

    wifi_promiscuous_filter_t filt = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT |
                       WIFI_PROMIS_FILTER_MASK_CTRL |
                       WIFI_PROMIS_FILTER_MASK_DATA,
    };
    esp_wifi_set_promiscuous_filter(&filt);
    esp_wifi_set_promiscuous_rx_cb(airtime_promisc_cb);
    if (esp_wifi_set_promiscuous(true) != ESP_OK) {
        esp_wifi_set_promiscuous_rx_cb(NULL);
        ESP_LOGW(TAG, "scan_channel_scores: promiscuous enable failed, using default scores");
        return;
    }

    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40);
    for (size_t c = 0; c < 4; c++) {
        esp_wifi_set_channel(s_ch_cands[c].ch, s_ch_cands[c].sec);
        int64_t t0 = esp_timer_get_time();
        portENTER_CRITICAL(&s_airtime_mux);
        chan_airtime_init(&s_airtime_acc, t0);
        s_airtime_active = true;
        portEXIT_CRITICAL(&s_airtime_mux);

        vTaskDelay(pdMS_TO_TICKS(CHAN_AIRTIME_DWELL_MS));

        chan_airtime_acc_t snap;
        int64_t t1 = esp_timer_get_time();
        portENTER_CRITICAL(&s_airtime_mux);
        s_airtime_active = false;
        snap = s_airtime_acc;
        portEXIT_CRITICAL(&s_airtime_mux);

        uint64_t dwell_us = (t1 > t0) ? (uint64_t)(t1 - t0) : ((uint64_t)CHAN_AIRTIME_DWELL_MS * 1000ULL);
        sums[c] = chan_airtime_finalize(&snap, dwell_us);
        out_scores[c] = sums[c].score;
    }

    esp_wifi_set_promiscuous(false);
    esp_wifi_set_promiscuous_rx_cb(NULL);

    ESP_LOGI(TAG, "Airtime scan (%ums/ch): Ch1+=%u(%.1f%%/bss%.1f%%,%luf) Ch6+=%u(%.1f%%/bss%.1f%%,%luf) Ch6-=%u(%.1f%%/bss%.1f%%,%luf) Ch11-=%u(%.1f%%/bss%.1f%%,%luf)",
             (unsigned)CHAN_AIRTIME_DWELL_MS,
             sums[0].score, sums[0].promisc_busy_pm / 10.0f, sums[0].bss_load_pm / 10.0f, (unsigned long)sums[0].frame_count,
             sums[1].score, sums[1].promisc_busy_pm / 10.0f, sums[1].bss_load_pm / 10.0f, (unsigned long)sums[1].frame_count,
             sums[2].score, sums[2].promisc_busy_pm / 10.0f, sums[2].bss_load_pm / 10.0f, (unsigned long)sums[2].frame_count,
             sums[3].score, sums[3].promisc_busy_pm / 10.0f, sums[3].bss_load_pm / 10.0f, (unsigned long)sums[3].frame_count);
}
#endif /* CONFIG_FIXED_CHANNEL == 0 */

#if !CONFIG_VIDEO_ROLE_TX
static int8_t compute_damped_tpc(int8_t cur_pwr_qdbm, int8_t rx_rssi_dbm) {
    /* RSSI-feedback damped TPC (802.11k-inspired) targeting -35 dBm RX RSSI */
    int delta_db = -35 - (int)rx_rssi_dbm;
    int target = (int)cur_pwr_qdbm + (delta_db * 2);
    if (target < 40) target = 40; /* 10 dBm min */
    if (target > 78) target = 78; /* 19.5 dBm max (TELEC-safe cap) */
    return (int8_t)target;
}

static uint8_t choose_rung_from_snr(int snr_db, bool allow_ht40) {
    /* Match bench: near-range (>=44 dB) starts immediately at HT40 MCS7S/MCS5;
     * mid-range (<44 dB, e.g. 5m) caps startup at HT20 MCS2 to avoid startup collapse. */
    if (snr_db >= 44) {
        if (!allow_ht40) {
            return (uint8_t)MAX_HT20_RUNG;
        }
        return (uint8_t)((snr_db >= 50) ? (LADDER_LEN - 1) : (MAX_HT20_RUNG + 1));
    }
    if (snr_db >= 18) return 2; /* HT20 MCS2 */
    if (snr_db >= 12) return 1; /* HT20 MCS1 */
    return 0;                   /* HT20 MCS0 */
}
#endif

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

static framesize_t tier_to_framesize(vid_res_tier_t tier) {
    switch (tier) {
        case VID_TIER_FHD: return FRAMESIZE_FHD;
        case VID_TIER_HD:  return FRAMESIZE_HD;
        case VID_TIER_VGA:
        default:           return FRAMESIZE_VGA;
    }
}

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
        .frame_size   = FRAMESIZE_FHD,
        .jpeg_quality = 16,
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
    ESP_LOGI(TAG, "Camera initialized (initial 1080p JPEG, dynamic_q=%d, FEC=%d+%d)",
             CONFIG_VIDEO_DYNAMIC_QUALITY, CONFIG_VIDEO_FEC_K, CONFIG_VIDEO_FEC_M);
    return ESP_OK;
}

static void tx_recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    (void)info;
    if (len < (int)offsetof(vid_ctrl_pkt_t, rx_fec_recovered)) return;
    const vid_ctrl_pkt_t *cp = (const vid_ctrl_pkt_t *)data;
    if (cp->magic != VID_CTRL_MAGIC) return;
    if (cp->msg_type == VID_MSG_HELLO_ACK) {
        memset(&s_tx_ack, 0, sizeof(s_tx_ack));
        memcpy(&s_tx_ack, cp, len < (int)sizeof(s_tx_ack) ? len : (int)sizeof(s_tx_ack));
        s_tx_got_ack = true;
    } else if (cp->msg_type == VID_MSG_FEEDBACK) {
        memset(&s_tx_fb, 0, sizeof(s_tx_fb));
        memcpy(&s_tx_fb, cp, len < (int)sizeof(s_tx_fb) ? len : (int)sizeof(s_tx_fb));
        s_tx_got_fb = true;
    }
}

static void tx_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status) {
    (void)mac_addr;
    if (status == ESP_NOW_SEND_SUCCESS) {
        s_cb_ok++;
        int off = atomic_load_explicit(&s_olla_cdb, memory_order_relaxed);
        if (off < 400) atomic_fetch_add_explicit(&s_olla_cdb, 1, memory_order_relaxed);
    } else {
        s_cb_fail++;
        int off = atomic_load_explicit(&s_olla_cdb, memory_order_relaxed);
        int next_off = off - 99; if (next_off < -1000) next_off = -1000; atomic_store_explicit(&s_olla_cdb, next_off, memory_order_relaxed);
    }
    int cur = atomic_fetch_sub_explicit(&s_inflight, 1, memory_order_acq_rel) - 1;
    if (cur <= s_low_wm && atomic_exchange_explicit(&s_waiting, false, memory_order_acq_rel)) {
        xTaskNotifyGive(s_tx_task);
    }
}

static void vid_watermarks(int rung, int *high_wm, int *low_wm) {
    int hi, lo;
    if (rung >= 3)      { hi = 16; lo = 6; }
    else if (rung >= 1) { hi =  8; lo = 3; }
    else                { hi =  4; lo = 2; }
    if (high_wm) *high_wm = hi;
    if (low_wm)  *low_wm  = lo;
}

static uint32_t compute_adaptive_pace_us(int rung, float per_pct) {
#if CONFIG_VIDEO_TX_PACING_ADAPTIVE
    const bool adaptive = true;
#else
    const bool adaptive = false;
#endif
    return vid_pacing_compute_us(rung, per_pct, adaptive, s_ladder[rung].pkt_us);
}

static bool send_paced_packet(const uint8_t *pkt, size_t pkt_len, int high_wm,
                              int64_t *next_pace_us, uint32_t pace_us, int64_t deadline_us) {
    int64_t now = esp_timer_get_time();
    if (now > deadline_us) {
        return false; /* Stale frame: abort immediately */
    }
    if (pace_us > 0 && now < *next_pace_us) {
        int64_t wait_us = *next_pace_us - now;
        if (wait_us > 1500) {
            vTaskDelay(pdMS_TO_TICKS((uint32_t)(wait_us / 1000)));
        } else if (wait_us > 20) {
            esp_rom_delay_us((uint32_t)wait_us);
        }
        if (esp_timer_get_time() > deadline_us) {
            return false; /* Re-check deadline immediately after pacing wait */
        }
    }

    while (atomic_load_explicit(&s_inflight, memory_order_acquire) >= high_wm) {
        if (esp_timer_get_time() > deadline_us) {
            return false;
        }
        atomic_store_explicit(&s_waiting, true, memory_order_release);
        if (atomic_load_explicit(&s_inflight, memory_order_acquire) > s_low_wm) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
        }
        atomic_store_explicit(&s_waiting, false, memory_order_release);
    }

    if (esp_timer_get_time() > deadline_us) {
        return false; /* Final deadline check right before air enqueue */
    }

    atomic_fetch_add_explicit(&s_inflight, 1, memory_order_acq_rel);
    esp_err_t err = esp_now_send(C6_RX_MAC, pkt, pkt_len);
    if (err != ESP_OK) {
        atomic_fetch_sub_explicit(&s_inflight, 1, memory_order_acq_rel);
        vTaskDelay(1);
    }
    if (pace_us > 0) {
        int64_t sent_at = esp_timer_get_time();
        *next_pace_us += (int64_t)pace_us;
        if (*next_pace_us < sent_at - (int64_t)(pace_us * 2U)) {
            *next_pace_us = sent_at;
        }
    }
    return true;
}

static void camera_tx_task(void *arg) {
    (void)arg;
    s_tx_task = xTaskGetCurrentTaskHandle();
    if (!parse_mac_str(CONFIG_PEER_MAC, C6_RX_MAC)) {
        ESP_LOGE(TAG, "Invalid CONFIG_PEER_MAC '%s' (expected AA:BB:CC:DD:EE:FF)", CONFIG_PEER_MAC);
        vTaskDelete(NULL);
        return;
    }
    ESP_ERROR_CHECK(init_xiao_s3_camera());

    uint8_t fec_k = (uint8_t)CONFIG_VIDEO_FEC_K;
    uint8_t fec_m = (uint8_t)CONFIG_VIDEO_FEC_M;

    uint8_t *pkt = malloc(ESP_NOW_MAX_DATA_LEN_V2);
    uint8_t *pad_tail = malloc(VID_CHUNK_PAYLOAD_MAX);
    uint8_t *fec_p0 = (fec_m >= 1) ? malloc(VID_CHUNK_PAYLOAD_MAX) : NULL;
    uint8_t *fec_p1 = (fec_m >= 2) ? malloc(VID_CHUNK_PAYLOAD_MAX) : NULL;
    if (!pkt || !pad_tail) {
        ESP_LOGE(TAG, "TX buffer OOM (free=%lu largest=%lu)",
                 (unsigned long)esp_get_free_heap_size(),
                 (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        free(pkt);
        free(pad_tail);
        free(fec_p0);
        free(fec_p1);
        vTaskDelete(NULL);
        return;
    }
    if (fec_m >= 1 && !fec_p0) {
        ESP_LOGW(TAG, "TX FEC P0 OOM -> degrading to FEC-off (M=0)");
        free(fec_p1);
        fec_p1 = NULL;
        fec_m = 0;
    } else if (fec_m >= 2 && !fec_p1) {
        ESP_LOGW(TAG, "TX FEC P1 OOM -> degrading to M=1");
        fec_m = 1;
    }
    ESP_LOGI(TAG, "TX heap ready: free=%lu B, largest_8bit=%lu B (FEC=%u+%u)",
             (unsigned long)esp_get_free_heap_size(),
             (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
             (unsigned)fec_k, (unsigned)fec_m);

    uint32_t frame_id = 0;

    vid_adapt_state_t vid_st;
    vid_adapt_init(&vid_st, VID_TIER_FHD, 16);

    while (1) {
        /* 1. NAN-style channel scan (skipped when CONFIG_FIXED_CHANNEL > 0) */
        uint16_t tx_scores[4] = {0};
#if CONFIG_FIXED_CHANNEL > 0
        ESP_LOGI(TAG, "Camera TX fixed channel mode: requesting Ch %d (skipping active scan)", CONFIG_FIXED_CHANNEL);
#else
        scan_channel_scores(tx_scores);
#endif

        /* 2. Rendezvous handshake on Ch 11 */
        esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40);
        esp_wifi_set_channel(VID_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);
        int8_t hello_pwr = 64; /* 16 dBm */
        esp_wifi_set_max_tx_power(hello_pwr);
        add_or_update_peer(C6_RX_MAC, VID_RENDEZVOUS_CH, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);

        vid_ctrl_pkt_t hello = {
            .magic       = VID_CTRL_MAGIC,
            .msg_type    = VID_MSG_HELLO,
            .primary_ch  = (uint8_t)CONFIG_FIXED_CHANNEL,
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
        bool allow_ht40 = (ack.agreed_bw == WIFI_BW_HT40);
        int max_rung = allow_ht40 ? (LADDER_LEN - 1) : MAX_HT20_RUNG;
        int rung = ack.agreed_rung <= max_rung ? ack.agreed_rung : max_rung;
        int8_t tx_pwr = ack.tx_pwr_qdbm;
        int base_snr = (int)ack.measured_rssi - (int)(ack.noise_floor ? ack.noise_floor : -95);
        atomic_store(&s_olla_cdb, 0);

#if CONFIG_FIXED_CHANNEL > 0
        if (ack.primary_ch != (uint8_t)CONFIG_FIXED_CHANNEL) {
            ESP_LOGW(TAG, "Camera TX requested fixed Ch %d, RX selected Ch %u -> following RX Ch %u",
                     CONFIG_FIXED_CHANNEL, ack.primary_ch, ack.primary_ch);
        }
#endif
        ESP_LOGI(TAG, "LINK UP! Ch %u (%s, sec=%u) | Rate=%s | TX=%.1fdBm | RX_RSSI=%ddBm",
                 ack.primary_ch, s_ladder[rung].is_ht40 ? "HT40" : "HT20",
                 (unsigned)ack.second_ch, s_ladder[rung].name, tx_pwr / 4.0f, ack.measured_rssi);

        vTaskDelay(pdMS_TO_TICKS(45));
        wifi_bandwidth_t cur_bw = s_ladder[rung].is_ht40 ? WIFI_BW_HT40 : WIFI_BW_HT20;
        wifi_second_chan_t cur_sec = (cur_bw == WIFI_BW_HT40) ? (wifi_second_chan_t)ack.second_ch : WIFI_SECOND_CHAN_NONE;
        esp_wifi_set_bandwidth(WIFI_IF_STA, cur_bw);
        esp_wifi_set_channel(ack.primary_ch, cur_sec);
        esp_wifi_set_max_tx_power(tx_pwr);
        add_or_update_peer(C6_RX_MAC, ack.primary_ch, s_ladder[rung].mode, s_ladder[rung].rate);

        /* 4. Live Video Streaming Loop with Intra-Frame RS(K,M) FEC + Pacing + Stale Drop */
        atomic_store(&s_inflight, 0);
        atomic_store(&s_waiting, false);
        ulTaskNotifyTake(pdTRUE, 0);
        int high_wm = 16, low_wm = 6;
        vid_watermarks(rung, &high_wm, &low_wm);
        s_low_wm = low_wm;
        int consec_fail_sec = 0;
        int clean_rate_epochs = 0;
        int holdoff_rate_epochs = 0;
        bool just_stepped_up = false;
        int pre_probe_olla_cdb = 0;
        uint8_t probe_fail_cnt[LADDER_LEN] = {0};
        uint8_t probe_cooldown[LADDER_LEN] = {0};
        uint32_t cur_pace_us = compute_adaptive_pace_us(rung, 0.0f);
        uint32_t epoch_cnt = 0;
        uint32_t frames_sent = 0;
        uint32_t stale_drops = 0;
        uint64_t bytes_sent = 0;
        int64_t last_log = esp_timer_get_time();
        int64_t next_pace_us = last_log;

        while (1) {
            camera_fb_t *fb = esp_camera_fb_get();
            if (!fb) {
                vTaskDelay(pdMS_TO_TICKS(5));
                continue;
            }
            if (fb->len > 0 && fb->len <= VID_MAX_FRAME_BYTES) {
                int64_t frame_start_us = esp_timer_get_time();
                int64_t deadline_us = frame_start_us + ((int64_t)CONFIG_VIDEO_FRAME_DEADLINE_MS * 1000LL);
                uint32_t tx_ts_ms = (uint32_t)(frame_start_us / 1000LL);
                uint16_t total_chunks = (uint16_t)((fb->len + VID_CHUNK_PAYLOAD_MAX - 1) / VID_CHUNK_PAYLOAD_MAX);
                uint32_t pace_us = cur_pace_us;
                bool aborted = false;

                uint16_t block_id = 0;
                for (uint16_t blk_start = 0; blk_start < total_chunks && !aborted; blk_start += fec_k, block_id++) {
                    uint16_t blk_len = total_chunks - blk_start;
                    if (blk_len > fec_k) blk_len = fec_k;
                    const uint8_t *blk_ptrs[FEC_RS2_MAX_K];

                    for (uint16_t bi = 0; bi < blk_len && !aborted; bi++) {
                        uint16_t ci = blk_start + bi;
                        size_t off = (size_t)ci * VID_CHUNK_PAYLOAD_MAX;
                        size_t clen = fb->len - off;
                        if (clen > VID_CHUNK_PAYLOAD_MAX) clen = VID_CHUNK_PAYLOAD_MAX;

                        if (clen < VID_CHUNK_PAYLOAD_MAX) {
                            memcpy(pad_tail, fb->buf + off, clen);
                            memset(pad_tail + clen, 0, VID_CHUNK_PAYLOAD_MAX - clen);
                            blk_ptrs[bi] = pad_tail;
                        } else {
                            blk_ptrs[bi] = fb->buf + off;
                        }

                        vid_chunk_hdr_t *h = (vid_chunk_hdr_t *)pkt;
                        h->magic        = VID_CHUNK_MAGIC;
                        h->frame_id     = frame_id;
                        h->frame_len    = fb->len;
                        h->tx_ts_ms     = tx_ts_ms;
                        h->chunk_idx    = ci;
                        h->total_chunks = total_chunks;
                        h->fec_k        = (fec_m > 0) ? fec_k : 0;
                        h->fec_m        = fec_m;
                        h->flags        = 0;
                        h->reserved     = 0;
                        memcpy(pkt + sizeof(vid_chunk_hdr_t), fb->buf + off, clen);

                        if (!send_paced_packet(pkt, sizeof(vid_chunk_hdr_t) + clen,
                                               high_wm, &next_pace_us, pace_us, deadline_us)) {
                            aborted = true;
                            break;
                        }
                    }

                    if (!aborted && fec_m > 0 && blk_len > 0) {
                        fec_rs2_encode(blk_ptrs, blk_len, VID_CHUNK_PAYLOAD_MAX,
                                       fec_p0, (fec_m >= 2) ? fec_p1 : NULL);

                        for (uint8_t pi = 0; pi < fec_m && !aborted; pi++) {
                            vid_chunk_hdr_t *h = (vid_chunk_hdr_t *)pkt;
                            h->magic        = VID_CHUNK_MAGIC;
                            h->frame_id     = frame_id;
                            h->frame_len    = fb->len;
                            h->tx_ts_ms     = tx_ts_ms;
                            h->chunk_idx    = (uint16_t)((block_id << 2) | pi);
                            h->total_chunks = total_chunks;
                            h->fec_k        = fec_k;
                            h->fec_m        = fec_m;
                            h->flags        = (uint8_t)(VID_FLAG_PARITY | (pi == 1 ? VID_FLAG_PARITY_P1 : 0));
                            h->reserved     = 0;
                            memcpy(pkt + sizeof(vid_chunk_hdr_t),
                                   (pi == 0) ? fec_p0 : fec_p1, VID_CHUNK_PAYLOAD_MAX);

                            if (!send_paced_packet(pkt, sizeof(vid_chunk_hdr_t) + VID_CHUNK_PAYLOAD_MAX,
                                                   high_wm, &next_pace_us, pace_us, deadline_us)) {
                                aborted = true;
                                break;
                            }
                        }
                    }
                }

                frame_id++;
                if (aborted) {
                    stale_drops++;
                } else {
                    frames_sent++;
                    bytes_sent += fb->len;
                }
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

            /* 500 ms Adaptive MCS/HT20-HT40 + Adaptive Pacing + Dynamic Video Quality + Watchdog */
            int64_t now = esp_timer_get_time();
            if (now - last_log >= 500000) {
                epoch_cnt++;
                uint32_t ok = s_cb_ok;
                uint32_t fail = s_cb_fail;
                s_cb_ok = 0;
                s_cb_fail = 0;

                if (ok == 0 && fail > 0) {
                    consec_fail_sec++;
                    if (consec_fail_sec >= 8) { /* 8 * 500ms = 4.0s */
                        ESP_LOGW(TAG, "Lost C6 RX (>4s) -> re-negotiating on Ch %d", VID_RENDEZVOUS_CH);
                        break;
                    }
                } else {
                    consec_fail_sec = 0;
                }

                uint32_t total = ok + fail;
                float per_pct = total > 0 ? (100.0f * (float)fail / (float)total) : 0.0f;
                int olla_cdb = atomic_load_explicit(&s_olla_cdb, memory_order_relaxed);
                int eff_snr = base_snr + (olla_cdb / 100);
                uint16_t rx_p95_ms = s_tx_fb.rx_reasm_p95_ms;
                uint16_t p95_hi_ms = (uint16_t)((CONFIG_VIDEO_FRAME_DEADLINE_MS * 3) / 4);

                /* Fast-down / slow-up adaptive MCS + HT20/HT40 with probe-revert & backoff (500ms epoch).
                 * Slow-up is driven strictly by PER (<2%) + SNR margin so slow MCS
                 * air time (long rx_reasm_p95_ms) never deadlocks upward recovery. */
                int prev_rung = rung;
                bool was_probe = just_stepped_up;
                just_stepped_up = false;
                bool probe_reverted = false;
                for (int r = 0; r < LADDER_LEN; r++) {
                    if (probe_cooldown[r] > 0) probe_cooldown[r]--;
                }
                bool any_down = (per_pct >= 15.0f) || (eff_snr < s_ladder[rung].min_snr_db) ||
                                (per_pct >= 10.0f && rx_p95_ms > p95_hi_ms);
                if (was_probe) {
                    if (any_down && rung > 0) {
                        if (probe_fail_cnt[rung] < 3) probe_fail_cnt[rung]++;
                        probe_cooldown[rung] = (uint8_t)(8U << (probe_fail_cnt[rung] - 1U));
                        rung--;
                        clean_rate_epochs = 0;
                        holdoff_rate_epochs = 1;
                        probe_reverted = true;
                    } else {
                        probe_fail_cnt[rung] = 0;
                        probe_cooldown[rung] = 0;
                    }
                }
                if (!probe_reverted) {
                    if (per_pct >= 35.0f && rung >= 5) {
                        rung -= 2;
                        clean_rate_epochs = 0;
                        holdoff_rate_epochs = 2;
                    } else if (any_down && rung > 0) {
                        rung--;
                        clean_rate_epochs = 0;
                        holdoff_rate_epochs = 2;
                    } else if (holdoff_rate_epochs > 0) {
                        holdoff_rate_epochs--;
                        clean_rate_epochs = 0;
                    } else if (rung < max_rung && probe_cooldown[rung + 1] == 0 &&
                               per_pct < 2.0f && eff_snr >= (s_ladder[rung + 1].min_snr_db + 3)) {
                        clean_rate_epochs++;
                        if (clean_rate_epochs >= 4) {
                            pre_probe_olla_cdb = olla_cdb;
                            rung++;
                            clean_rate_epochs = 0;
                            just_stepped_up = true;
                        }
                    } else {
                        clean_rate_epochs = 0;
                    }
                }
                if (probe_reverted) {
                    atomic_store_explicit(&s_olla_cdb, pre_probe_olla_cdb, memory_order_relaxed);
                }
                cur_pace_us = compute_adaptive_pace_us(rung, per_pct);
                if ((epoch_cnt & 3U) == 0) {
                    hw_debug_stats_dump(TAG, "VID_TX");
                }

                if (rung != prev_rung) {
                    int new_low_wm = 6;
                    vid_watermarks(rung, &high_wm, &new_low_wm);
                    s_low_wm = new_low_wm;
                    /* Update only TX rate config (avoid esp_now_mod_peer while frames are in-flight) */
                    set_peer_rate_only(C6_RX_MAC, s_ladder[rung].mode, s_ladder[rung].rate);
                }

#if CONFIG_VIDEO_DYNAMIC_QUALITY
                vid_adapt_action_t vact = vid_adapt_update(&vid_st, per_pct, s_tx_fb.rx_fps_x10, stale_drops, rung);
                if (vact.changed_tier || vact.changed_quality) {
                    sensor_t *s = esp_camera_sensor_get();
                    if (s) {
                        if (vact.changed_tier) {
                            s->set_framesize(s, tier_to_framesize(vact.new_tier));
                        }
                        if (vact.changed_quality) {
                            s->set_quality(s, vact.new_quality);
                        }
                    }
                }
#endif

                double mbps = ((double)bytes_sent * 8.0) / 1e6;
                ESP_LOGI(TAG, "CAM TX [%s Ch%u %s Q%d]: %lu FPS (stale=%lu) | %.2f Mbps | PER=%.1f%% | pwr=%.1fdBm | rx_fps=%.1f fec=%u reasm_p95=%ums",
                         s_ladder[prev_rung].name, ack.primary_ch,
                         vid_adapt_tier_name(vid_st.tier), vid_st.jpeg_quality,
                         (unsigned long)frames_sent, (unsigned long)stale_drops,
                         mbps, per_pct, tx_pwr / 4.0f,
                         s_tx_fb.rx_fps_x10 / 10.0f, (unsigned)s_tx_fb.rx_fec_recovered,
                         (unsigned)rx_p95_ms);
                frames_sent = 0;
                stale_drops = 0;
                bytes_sent = 0;
                last_log = now;
            }
        }
    }
}

/* ============================================================================
 * ROLE 2: USB VIDEO RX BRIDGE (Seeed XIAO ESP32C6) with Intra-Frame RS(K,2) FEC
 * ============================================================================ */
#else

#define RX_FRAME_BUF_SIZE (VID_MAX_CHUNKS * VID_CHUNK_PAYLOAD_MAX)
#define RX_FEC_BLOCKS     ((VID_MAX_CHUNKS + 3) / 4) /* ceil(74 / 4) = 19 <= VID_MAX_FEC_BLOCKS */
#define RX_LAT_RING_CAP   64
#define RX_LAT_WINDOW_US  2000000LL /* 2.0 s rolling window aligned with bench Control RTT */
#define RX_LAT_MIN_FRAMES 8

typedef struct {
    uint16_t ms;
    int64_t  ts_us;
} rx_reasm_sample_t;

static uint8_t  *s_rx_buf[2];
static uint8_t  *s_fec_p0_buf = NULL; /* RX_FEC_BLOCKS * VID_CHUNK_PAYLOAD_MAX (when FEC_M >= 1) */
static uint8_t  *s_fec_p1_buf = NULL; /* RX_FEC_BLOCKS * VID_CHUNK_PAYLOAD_MAX (when FEC_M >= 2) */
static bool      s_rx_fec_enabled = false;
static uint8_t   s_fec_p_mask[VID_MAX_FEC_BLOCKS]; /* bit0: P0, bit1: P1 */

static volatile int      s_wr_idx        = 0;
static uint32_t          s_cur_frame_id  = 0xFFFFFFFFU;
static uint32_t          s_cur_frame_len = 0;
static uint32_t          s_cur_tx_ts_ms  = 0;
static int64_t           s_cur_first_us  = 0;
static uint16_t          s_cur_total     = 0;
static uint16_t          s_cur_got       = 0;
static uint16_t          s_cur_fec_rec   = 0;
static uint8_t           s_cur_fec_k     = 0;
static bool              s_cur_delivered = false;
static uint8_t           s_chunk_bitmap[(VID_MAX_CHUNKS + 7) / 8];

static volatile int      s_usb_ready_idx  = -1;
static volatile uint32_t s_usb_frame_id   = 0;
static volatile uint32_t s_usb_frame_len  = 0;
static volatile uint32_t s_usb_tx_ts_ms   = 0;
static volatile uint16_t s_usb_fec_rec    = 0;
static volatile uint16_t s_usb_reasm_ms   = 0;
static TaskHandle_t      s_usb_task       = NULL;

static volatile bool     s_rx_linked      = false;
static volatile bool     s_rx_pending_hop = false;
static uint8_t           s_peer_mac[6];
static uint8_t           s_agreed_ch      = VID_RENDEZVOUS_CH;
static wifi_second_chan_t s_agreed_sec    = WIFI_SECOND_CHAN_BELOW;
static uint8_t           s_agreed_bw      = WIFI_BW_HT40;
static uint8_t           s_agreed_rung    = 7;
static int8_t            s_target_pwr     = 56;
static volatile int      s_last_rssi      = -40;
static volatile int      s_last_nf        = -95;
static volatile int64_t  s_last_rx_us     = 0;
static volatile uint32_t s_rx_frames_ok   = 0;
static volatile uint32_t s_rx_frames_drop = 0;
static volatile uint32_t s_rx_fec_total   = 0;
static volatile uint16_t s_rx_fps_x10     = 0;
static uint16_t          s_local_scores[4];

static rx_reasm_sample_t s_reasm_ring[RX_LAT_RING_CAP];
static uint8_t           s_reasm_cnt      = 0;
static uint8_t           s_reasm_widx     = 0;
static portMUX_TYPE      s_reasm_mux      = portMUX_INITIALIZER_UNLOCKED;

static inline bool chunk_is_present(uint16_t ci) {
    return (s_chunk_bitmap[ci >> 3] & (1U << (ci & 7))) != 0;
}

static inline void chunk_mark_present(uint16_t ci) {
    s_chunk_bitmap[ci >> 3] |= (uint8_t)(1U << (ci & 7));
}

static void try_fec_recover_block(uint16_t block_id) {
    if (!s_rx_fec_enabled || s_cur_fec_k == 0 || s_cur_fec_k > FEC_RS2_MAX_K || block_id >= RX_FEC_BLOCKS) {
        return;
    }
    uint8_t pmask = s_fec_p_mask[block_id];
    if (pmask == 0) return;

    uint16_t blk_start = (uint16_t)(block_id * s_cur_fec_k);
    if (blk_start >= s_cur_total) return;
    uint16_t blk_len = s_cur_total - blk_start;
    if (blk_len > s_cur_fec_k) blk_len = s_cur_fec_k;

    uint8_t *ptrs[FEC_RS2_MAX_K];
    bool present[FEC_RS2_MAX_K];
    int missing = 0;
    for (uint16_t bi = 0; bi < blk_len; bi++) {
        uint16_t ci = blk_start + bi;
        ptrs[bi] = s_rx_buf[s_wr_idx] + ((size_t)ci * VID_CHUNK_PAYLOAD_MAX);
        present[bi] = chunk_is_present(ci);
        if (!present[bi]) missing++;
    }
    if (missing == 0) return;

    const uint8_t *p0 = ((pmask & 1U) && s_fec_p0_buf)
        ? (s_fec_p0_buf + (size_t)block_id * VID_CHUNK_PAYLOAD_MAX) : NULL;
    const uint8_t *p1 = ((pmask & 2U) && s_fec_p1_buf)
        ? (s_fec_p1_buf + (size_t)block_id * VID_CHUNK_PAYLOAD_MAX) : NULL;
    int avail_p = (p0 ? 1 : 0) + (p1 ? 1 : 0);
    if (missing > avail_p) return;

    int rec = fec_rs2_decode(ptrs, present, blk_len, VID_CHUNK_PAYLOAD_MAX, p0, p1);
    if (rec > 0) {
        for (uint16_t bi = 0; bi < blk_len; bi++) {
            uint16_t ci = blk_start + bi;
            if (present[bi] && !chunk_is_present(ci)) {
                chunk_mark_present(ci);
                s_cur_got++;
            }
        }
        s_cur_fec_rec += (uint16_t)rec;
        s_rx_fec_total += (uint32_t)rec;
    }
}

static uint16_t compute_reasm_p95(int64_t now_us) {
    uint16_t tmp[RX_LAT_RING_CAP];
    uint8_t n = 0;
    portENTER_CRITICAL(&s_reasm_mux);
    for (uint8_t i = 0; i < s_reasm_cnt; i++) {
        int64_t age = now_us - s_reasm_ring[i].ts_us;
        if (age >= 0 && age <= RX_LAT_WINDOW_US) {
            tmp[n++] = s_reasm_ring[i].ms;
        }
    }
    portEXIT_CRITICAL(&s_reasm_mux);

    if (n < RX_LAT_MIN_FRAMES) return 0;
    for (uint8_t i = 1; i < n; i++) {
        uint16_t k = tmp[i];
        uint8_t j = i;
        while (j > 0 && tmp[j - 1] > k) {
            tmp[j] = tmp[j - 1];
            j--;
        }
        tmp[j] = k;
    }
    uint8_t idx = (uint8_t)(((unsigned)95 * (n - 1) + 50) / 100);
    if (idx >= n) idx = n - 1;
    return tmp[idx];
}

static void rx_espnow_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    int64_t now = esp_timer_get_time();

    if (len >= (int)sizeof(vid_chunk_hdr_t)) {
        const vid_chunk_hdr_t *h = (const vid_chunk_hdr_t *)data;
        size_t clen_chk = (size_t)len - sizeof(vid_chunk_hdr_t);
        if (h->magic == VID_CHUNK_MAGIC && h->frame_len <= VID_MAX_FRAME_BYTES &&
            h->total_chunks > 0 && h->total_chunks <= VID_MAX_CHUNKS &&
            h->fec_k <= FEC_RS2_MAX_K && h->fec_m <= FEC_RS2_MAX_M &&
            clen_chk <= VID_CHUNK_PAYLOAD_MAX) {

            s_last_rx_us = now;
            if (info && info->rx_ctrl) {
                s_last_rssi = info->rx_ctrl->rssi;
                s_last_nf   = info->rx_ctrl->noise_floor;
            }

            if (h->frame_id != s_cur_frame_id) {
                if (s_cur_frame_id != 0xFFFFFFFFU && !s_cur_delivered) {
                    s_rx_frames_drop++;
                }
                s_cur_frame_id  = h->frame_id;
                s_cur_frame_len = h->frame_len;
                s_cur_tx_ts_ms  = h->tx_ts_ms;
                s_cur_first_us  = now;
                s_cur_total     = h->total_chunks;
                s_cur_got       = 0;
                s_cur_fec_rec   = 0;
                s_cur_fec_k     = h->fec_k;
                s_cur_delivered = false;
                memset(s_chunk_bitmap, 0, sizeof(s_chunk_bitmap));
                memset(s_fec_p_mask, 0, sizeof(s_fec_p_mask));
            }

            if (s_cur_delivered) {
                return;
            }

            size_t clen = (size_t)len - sizeof(vid_chunk_hdr_t);
            if (h->flags & VID_FLAG_PARITY) {
                if (s_rx_fec_enabled) {
                    uint16_t block_id = h->chunk_idx >> 2;
                    uint8_t pidx = (h->flags & VID_FLAG_PARITY_P1) ? 1 : 0;
                    uint8_t *base = (pidx == 0) ? s_fec_p0_buf : s_fec_p1_buf;
                    if (base && block_id < RX_FEC_BLOCKS && clen == VID_CHUNK_PAYLOAD_MAX) {
                        uint8_t *dst = base + (size_t)block_id * VID_CHUNK_PAYLOAD_MAX;
                        memcpy(dst, data + sizeof(vid_chunk_hdr_t), VID_CHUNK_PAYLOAD_MAX);
                        s_fec_p_mask[block_id] |= (uint8_t)(1U << pidx);
                        try_fec_recover_block(block_id);
                    }
                }
            } else if (h->chunk_idx < h->total_chunks) {
                if (!chunk_is_present(h->chunk_idx)) {
                    size_t off = (size_t)h->chunk_idx * VID_CHUNK_PAYLOAD_MAX;
                    if (off + clen <= RX_FRAME_BUF_SIZE) {
                        uint8_t *dst = s_rx_buf[s_wr_idx] + off;
                        memcpy(dst, data + sizeof(vid_chunk_hdr_t), clen);
                        if (clen < VID_CHUNK_PAYLOAD_MAX) {
                            memset(dst + clen, 0, VID_CHUNK_PAYLOAD_MAX - clen);
                        }
                        chunk_mark_present(h->chunk_idx);
                        s_cur_got++;
                        if (s_rx_fec_enabled && s_cur_fec_k > 0) {
                            try_fec_recover_block(h->chunk_idx / s_cur_fec_k);
                        }
                    }
                }
            }

            if (s_cur_got == s_cur_total && s_usb_ready_idx < 0) {
                uint16_t reasm_ms = (uint16_t)((now - s_cur_first_us) / 1000LL);
                portENTER_CRITICAL(&s_reasm_mux);
                s_reasm_ring[s_reasm_widx].ms = reasm_ms;
                s_reasm_ring[s_reasm_widx].ts_us = now;
                s_reasm_widx = (uint8_t)((s_reasm_widx + 1) % RX_LAT_RING_CAP);
                if (s_reasm_cnt < RX_LAT_RING_CAP) s_reasm_cnt++;
                portEXIT_CRITICAL(&s_reasm_mux);

                s_usb_frame_id  = s_cur_frame_id;
                s_usb_frame_len = s_cur_frame_len;
                s_usb_tx_ts_ms  = s_cur_tx_ts_ms;
                s_usb_fec_rec   = s_cur_fec_rec;
                s_usb_reasm_ms  = reasm_ms;
                s_usb_ready_idx = s_wr_idx;
                s_wr_idx ^= 1;
                s_cur_delivered = true;
                s_rx_frames_ok++;
                if (s_usb_task) {
                    xTaskNotifyGive(s_usb_task);
                }
            }
            return;
        }
    }

    if (len >= (int)offsetof(vid_ctrl_pkt_t, rx_fec_recovered)) {
        const vid_ctrl_pkt_t *cp = (const vid_ctrl_pkt_t *)data;
        if (cp->magic == VID_CTRL_MAGIC && cp->msg_type == VID_MSG_HELLO) {
            int8_t rssi = info && info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : -45;
            int8_t nf   = info && info->rx_ctrl ? (int8_t)info->rx_ctrl->noise_floor : -95;
            if (nf == 0) nf = -95;
            int snr = (int)rssi - (int)nf;

            uint16_t tx_sc[4];
            memcpy(tx_sc, cp->ch_scores, sizeof(tx_sc));
            uint8_t init_rung = choose_rung_from_snr(snr, true);
            bool use_ht40 = s_ladder[init_rung].is_ht40;
            chan_select_result_t ch_res = chan_select_resolve(
                (uint8_t)CONFIG_FIXED_CHANNEL, cp->primary_ch,
                tx_sc, s_local_scores, use_ht40);

            memcpy(s_peer_mac, info->src_addr, 6);
            s_agreed_ch      = ch_res.primary_ch;
            s_agreed_rung    = init_rung;
            s_agreed_sec     = (wifi_second_chan_t)ch_res.second_ch;
            s_agreed_bw      = use_ht40 ? WIFI_BW_HT40 : WIFI_BW_HT20;
            s_target_pwr     = compute_damped_tpc(cp->tx_pwr_qdbm, rssi);
            s_last_rssi      = rssi;
            s_last_nf        = nf;
            s_last_rx_us     = now;
            s_rx_pending_hop = true;
        }
    }
}

static void usb_video_tx_task(void *arg) {
    (void)arg;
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
                .sync          = VID_USB_SYNC_MAGIC,
                .frame_id      = s_usb_frame_id,
                .frame_len     = s_usb_frame_len,
                .rssi          = (int8_t)s_last_rssi,
                .channel       = s_agreed_ch,
                .fps_x10       = s_rx_fps_x10,
                .tx_ts_ms      = s_usb_tx_ts_ms,
                .fec_recovered = s_usb_fec_rec,
                .rx_reasm_ms   = s_usb_reasm_ms,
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
    (void)arg;
#if CONFIG_FIXED_CHANNEL > 0
    memset(s_local_scores, 0, sizeof(s_local_scores));
#else
    scan_channel_scores(s_local_scores);
#endif
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40);
    esp_wifi_set_channel(VID_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);

    int64_t last_fb_us = esp_timer_get_time();
    uint32_t last_frames = 0;
    uint32_t last_drops = 0;
    uint32_t last_fec = 0;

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
        if (s_rx_linked && (now - s_last_rx_us > 4000000)) {
            s_rx_linked = false;
            esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40);
            esp_wifi_set_channel(VID_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);
        }

        if (s_rx_linked && (now - last_fb_us >= 500000)) {
            uint32_t f = s_rx_frames_ok;
            uint32_t d = s_rx_frames_drop;
            uint32_t r = s_rx_fec_total;
            double fps = ((double)(f - last_frames) * 1e6) / (double)(now - last_fb_us);
            s_rx_fps_x10 = (uint16_t)(fps * 10.0);
            last_frames = f;

            s_target_pwr = compute_damped_tpc(s_target_pwr, (int8_t)s_last_rssi);
            vid_ctrl_pkt_t fb = {
                .magic             = VID_CTRL_MAGIC,
                .msg_type          = VID_MSG_FEEDBACK,
                .tx_pwr_qdbm       = s_target_pwr,
                .measured_rssi     = (int8_t)s_last_rssi,
                .noise_floor       = (int8_t)s_last_nf,
                .rx_fps_x10        = s_rx_fps_x10,
                .rx_fec_recovered  = (uint16_t)(r - last_fec),
                .rx_frames_dropped = (uint16_t)(d - last_drops),
                .rx_reasm_p95_ms   = compute_reasm_p95(now),
            };
            last_drops = d;
            last_fec = r;
            esp_now_send(s_peer_mac, (const uint8_t *)&fb, sizeof(fb));
            static uint32_t s_rx_hw_cnt = 0;
            if ((++s_rx_hw_cnt & 3U) == 0) hw_debug_stats_dump(TAG, "VID_RX");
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
    ESP_LOGI(TAG, "RX boot heap before alloc: free=%lu B, largest_8bit=%lu B (FEC_M=%d)",
             (unsigned long)esp_get_free_heap_size(),
             (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
             CONFIG_VIDEO_FEC_M);

    s_rx_buf[0] = calloc(1, RX_FRAME_BUF_SIZE);
    s_rx_buf[1] = calloc(1, RX_FRAME_BUF_SIZE);
    if (!s_rx_buf[0] || !s_rx_buf[1]) {
        ESP_LOGE(TAG, "FATAL: RX double-frame buffer OOM (%u B x2, free=%lu B)",
                 (unsigned)RX_FRAME_BUF_SIZE, (unsigned long)esp_get_free_heap_size());
        free(s_rx_buf[0]);
        free(s_rx_buf[1]);
        s_rx_buf[0] = s_rx_buf[1] = NULL;
        abort();
    }

#if CONFIG_VIDEO_FEC_M >= 1
    s_fec_p0_buf = calloc(RX_FEC_BLOCKS, VID_CHUNK_PAYLOAD_MAX);
    if (!s_fec_p0_buf) {
        ESP_LOGW(TAG, "RX FEC P0 OOM -> degrading to FEC-off (free=%lu B)",
                 (unsigned long)esp_get_free_heap_size());
        s_rx_fec_enabled = false;
    } else {
        s_rx_fec_enabled = true;
#if CONFIG_VIDEO_FEC_M >= 2
        s_fec_p1_buf = calloc(RX_FEC_BLOCKS, VID_CHUNK_PAYLOAD_MAX);
        if (!s_fec_p1_buf) {
            ESP_LOGW(TAG, "RX FEC P1 OOM -> degrading to P0-only FEC (free=%lu B)",
                     (unsigned long)esp_get_free_heap_size());
        }
#endif
    }
#else
    s_rx_fec_enabled = false;
#endif

    ESP_LOGI(TAG, "RX heap after alloc: free=%lu B, largest_8bit=%lu B, fec=%s (P0=%d P1=%d)",
             (unsigned long)esp_get_free_heap_size(),
             (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
             s_rx_fec_enabled ? "ON" : "OFF",
             s_fec_p0_buf != NULL, s_fec_p1_buf != NULL);

    ESP_ERROR_CHECK(esp_now_register_recv_cb(rx_espnow_cb));
    xTaskCreate(usb_video_tx_task, "usb_vid", 4096, NULL, 10, NULL);
    xTaskCreate(rx_ctrl_task, "rx_ctrl", 4096, NULL, 6, NULL);
#endif
}
