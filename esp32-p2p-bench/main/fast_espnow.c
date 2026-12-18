// SPDX-License-Identifier: Apache-2.0
#include "fast_espnow.h"
#include "rate_ctrl.h"
#include "latency_stats.h"
#include "tx_probe_acct.h"
#include "hw_debug_stats.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "soc/soc_caps.h"
#include "driver/gpio.h"

static const char *TAG = "fast_espnow";

typedef struct {
    wifi_phy_mode_t mode;
    wifi_phy_rate_t rate;
} phy_rung_t;

static const phy_rung_t s_phy_ladder[RATE_CTRL_LADDER_LEN] = {
    { WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS0_LGI }, /* 0: HT20 MCS0 */
    { WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS1_LGI }, /* 1: HT20 MCS1 */
    { WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS3_LGI }, /* 2: HT20 MCS3 */
    { WIFI_PHY_MODE_11G,  WIFI_PHY_RATE_36M      }, /* 3: 11G  36M  */
    { WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS5_LGI }, /* 4: HT20 MCS5 */
    { WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS7_SGI }, /* 5: HT20 MCS7S */
    { WIFI_PHY_MODE_HT40, WIFI_PHY_RATE_MCS5_LGI }, /* 6: HT40 MCS5 */
    { WIFI_PHY_MODE_HT40, WIFI_PHY_RATE_MCS7_SGI }, /* 7: HT40 MCS7S */
};

static const char *chip_model_name(uint8_t m) {
    switch (m) {
        case FAST_CHIP_ESP32:   return "ESP32";
        case FAST_CHIP_ESP32S2: return "ESP32-S2";
        case FAST_CHIP_ESP32S3: return "ESP32-S3";
        case FAST_CHIP_ESP32C3: return "ESP32-C3";
        case FAST_CHIP_ESP32C6: return "ESP32-C6";
        case FAST_CHIP_ESP32C5: return "ESP32-C5";
        default:                return "UNKNOWN";
    }
}

static fast_espnow_caps_t get_local_caps(void) {
    fast_espnow_caps_t c = {0};
#if CONFIG_IDF_TARGET_ESP32S3
    c.chip_model = FAST_CHIP_ESP32S3;
#elif CONFIG_IDF_TARGET_ESP32C6
    c.chip_model = FAST_CHIP_ESP32C6;
#elif CONFIG_IDF_TARGET_ESP32C5
    c.chip_model = FAST_CHIP_ESP32C5;
#elif CONFIG_IDF_TARGET_ESP32C3
    c.chip_model = FAST_CHIP_ESP32C3;
#elif CONFIG_IDF_TARGET_ESP32S2
    c.chip_model = FAST_CHIP_ESP32S2;
#elif CONFIG_IDF_TARGET_ESP32
    c.chip_model = FAST_CHIP_ESP32;
#else
    c.chip_model = FAST_CHIP_UNKNOWN;
#endif

    uint32_t ver = 1;
    if (esp_now_get_version(&ver) == ESP_OK && ver >= 2) {
        c.espnow_ver = 2;
        c.max_mtu = ESP_NOW_MAX_DATA_LEN_V2;
    } else {
        c.espnow_ver = 1;
        c.max_mtu = ESP_NOW_MAX_DATA_LEN;
    }

    c.cap_flags = FAST_CAP_HT40 | FAST_CAP_LR | FAST_CAP_RTT_PROBE;
#if SOC_WIFI_HE_SUPPORT
    c.cap_flags |= FAST_CAP_11AX_HE;
#endif
#if defined(SOC_WIFI_SUPPORT_5G) && SOC_WIFI_SUPPORT_5G
    c.cap_flags |= FAST_CAP_5GHZ;
#endif
    return c;
}

static int8_t compute_target_tx_pwr(int8_t cur_tx_pwr_qdbm, int8_t rx_rssi_dbm) {
    /* RSSI-feedback damped TPC (802.11k-inspired) targeting -35 dBm RX RSSI within TELEC cap */
    int delta_db = -35 - (int)rx_rssi_dbm;
    int target = (int)cur_tx_pwr_qdbm + (delta_db * 2);
    if (target < 40) target = 40; /* min 10 dBm */
    if (target > 78) target = 78; /* max 19.5 dBm */
    return (int8_t)target;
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

/* ============================================================================
 * NAN-STYLE DUAL-END CHANNEL SCAN (scores [Ch1+, Ch6+, Ch6-, Ch11-])
 * ============================================================================ */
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

static void scan_channel_scores(uint16_t out_scores[4]) {
    memset(out_scores, 0, sizeof(uint16_t) * 4);
    wifi_scan_config_t scan_cfg = {
        .scan_type = WIFI_SCAN_TYPE_ACTIVE,
        .scan_time.active = { .min = 10, .max = 25 },
    };
    if (esp_wifi_scan_start(&scan_cfg, true) != ESP_OK) {
        return;
    }

    uint16_t ap_cnt = 0;
    esp_wifi_scan_get_ap_num(&ap_cnt);
    if (ap_cnt > 32) ap_cnt = 32;
    wifi_ap_record_t *aps = calloc(ap_cnt > 0 ? ap_cnt : 1, sizeof(wifi_ap_record_t));
    if (!aps) {
        ESP_LOGW(TAG, "scan_channel_scores: calloc failed, using default scores");
        return;
    }
    if (ap_cnt > 0) {
        esp_wifi_scan_get_ap_records(&ap_cnt, aps);
    }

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
    ESP_LOGI(TAG, "Local scan (APs=%u): Ch1+=%u Ch6+=%u Ch6-=%u Ch11-=%u",
             ap_cnt, out_scores[0], out_scores[1], out_scores[2], out_scores[3]);
}

static size_t pick_joint_best_channel(const uint16_t tx_scores[4], const uint16_t rx_scores[4]) {
    size_t best = 0;
    uint32_t best_sum = (uint32_t)tx_scores[0] + rx_scores[0];
    for (size_t c = 1; c < 4; c++) {
        uint32_t sum = (uint32_t)tx_scores[c] + rx_scores[c];
        if (sum < best_sum) {
            best_sum = sum;
            best = c;
        }
    }
    return best;
}

/* ============================================================================
 * RX NODE (Negotiates on Rendezvous Ch, hops to best channel, streams feedback)
 * ============================================================================ */
typedef struct {
    volatile bool     linked;
    volatile bool     pending_hop;
    uint8_t           peer_mac[6];
    uint8_t           agreed_ch;
    wifi_second_chan_t agreed_sec;
    uint8_t           agreed_bw;
    uint8_t           agreed_rung;
    int8_t            target_tx_pwr;
    volatile int64_t  last_rx_us;
    volatile uint64_t rx_bytes;
    volatile uint32_t rx_pkts;
    volatile uint32_t rx_drops;
    uint32_t          expected_seq;
    volatile int      last_rssi;
    volatile int      last_nf;
    volatile uint32_t last_cwb;
    volatile uint8_t  max_burst_drop;
    uint16_t          local_ch_scores[4];
    fast_espnow_caps_t peer_caps;
    TaskHandle_t      ctrl_task;
    atomic_bool       pending_pong;
    fast_rtt_pkt_t    pong_pkt;
} rx_state_t;

static rx_state_t s_rx = {0};
static portMUX_TYPE s_rx_pong_mux = portMUX_INITIALIZER_UNLOCKED;

static void rx_espnow_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    int64_t now = esp_timer_get_time();
    if (len >= (int)sizeof(fast_data_hdr_t)) {
        const fast_data_hdr_t *dh = (const fast_data_hdr_t *)data;
        if (dh->magic == FAST_ESPNOW_DATA_MAGIC) {
            uint32_t seq = dh->seq;
            if (s_rx.rx_pkts > 0 && seq > s_rx.expected_seq) {
                uint32_t gap = seq - s_rx.expected_seq;
                s_rx.rx_drops += gap;
                uint8_t b = gap > 255 ? 255 : (uint8_t)gap;
                if (b > s_rx.max_burst_drop) {
                    s_rx.max_burst_drop = b;
                }
            }
            s_rx.expected_seq = seq + 1;
            s_rx.rx_bytes += (uint64_t)(len - sizeof(fast_data_hdr_t));
            s_rx.rx_pkts++;
            s_rx.last_rx_us = now;
            if (info && info->rx_ctrl) {
                s_rx.last_rssi = info->rx_ctrl->rssi;
                s_rx.last_nf   = info->rx_ctrl->noise_floor;
#if !SOC_WIFI_HE_SUPPORT
                s_rx.last_cwb  = info->rx_ctrl->cwb;
#endif
            }
            return;
        }
    }

    if (len >= (int)sizeof(fast_rtt_pkt_t)) {
        const fast_rtt_pkt_t *rp = (const fast_rtt_pkt_t *)data;
        if (rp->magic == FAST_ESPNOW_CTRL_MAGIC && rp->msg_type == FAST_MSG_RTT_PING && s_rx.linked) {
            portENTER_CRITICAL(&s_rx_pong_mux);
            s_rx.pong_pkt = *rp;
            s_rx.pong_pkt.msg_type = FAST_MSG_RTT_PONG;
            atomic_store_explicit(&s_rx.pending_pong, true, memory_order_release);
            portEXIT_CRITICAL(&s_rx_pong_mux);
            if (s_rx.ctrl_task) {
                xTaskNotifyGive(s_rx.ctrl_task);
            }
            return;
        }
    }

    if (len >= (int)sizeof(fast_ctrl_pkt_t)) {
        const fast_ctrl_pkt_t *cp = (const fast_ctrl_pkt_t *)data;
        if (cp->magic == FAST_ESPNOW_CTRL_MAGIC && cp->msg_type == FAST_MSG_HELLO) {
            int8_t rssi = info && info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : -50;
            int8_t nf   = info && info->rx_ctrl ? (int8_t)info->rx_ctrl->noise_floor : -95;
            if (nf == 0) nf = -95;
            int snr = (int)rssi - (int)nf;

            fast_espnow_caps_t local = get_local_caps();
            uint32_t common_caps = local.cap_flags & cp->caps.cap_flags;
            bool allow_ht40 = (common_caps & FAST_CAP_HT40) != 0;

            size_t best_idx = pick_joint_best_channel(cp->ch_scores, s_rx.local_ch_scores);
            int init_rung = rate_ctrl_choose_initial_rung(snr, allow_ht40);
            bool use_ht40 = rate_ctrl_rung_is_ht40(init_rung);

            memcpy(s_rx.peer_mac, info->src_addr, 6);
            s_rx.peer_caps     = cp->caps;
            s_rx.agreed_ch     = s_ch_cands[best_idx].ch;
            s_rx.agreed_rung   = (uint8_t)init_rung;
            s_rx.agreed_sec    = use_ht40 ? s_ch_cands[best_idx].sec : WIFI_SECOND_CHAN_NONE;
            s_rx.agreed_bw     = use_ht40 ? WIFI_BW_HT40 : WIFI_BW_HT20;
            s_rx.target_tx_pwr = compute_target_tx_pwr(cp->tx_pwr_qdbm, rssi);
            s_rx.last_rssi     = rssi;
            s_rx.last_nf       = nf;
            s_rx.last_rx_us    = now;
            s_rx.pending_hop   = true;
        }
    }
}

static void rx_ctrl_task(void *arg) {
    (void)arg;
    s_rx.ctrl_task = xTaskGetCurrentTaskHandle();
    fast_espnow_caps_t local = get_local_caps();
    scan_channel_scores(s_rx.local_ch_scores);
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40);
    esp_wifi_set_channel(FAST_ESPNOW_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);
    ESP_LOGI(TAG, "RX started: %s | ESP-NOW v%u (%uB) | caps=0x%lx | Listening on Rendezvous Ch %d",
             chip_model_name(local.chip_model), local.espnow_ver, local.max_mtu,
             (unsigned long)local.cap_flags, FAST_ESPNOW_RENDEZVOUS_CH);

    uint64_t last_bytes = 0;
    uint32_t last_pkts = 0;
    uint32_t last_drops = 0;
    int64_t  last_fb_us = esp_timer_get_time();
    int64_t  last_log_us = last_fb_us;

    while (1) {
        if (s_rx.pending_hop) {
            s_rx.pending_hop = false;
            int snr = s_rx.last_rssi - s_rx.last_nf;

            /* Reply HELLO_ACK on Rendezvous Channel at robust 6 Mbps */
            add_or_update_peer(s_rx.peer_mac, FAST_ESPNOW_RENDEZVOUS_CH, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
            fast_ctrl_pkt_t ack = {
                .magic         = FAST_ESPNOW_CTRL_MAGIC,
                .msg_type      = FAST_MSG_HELLO_ACK,
                .primary_ch    = s_rx.agreed_ch,
                .second_ch     = (uint8_t)s_rx.agreed_sec,
                .agreed_rung   = s_rx.agreed_rung,
                .tx_pwr_qdbm   = s_rx.target_tx_pwr,
                .measured_rssi = (int8_t)s_rx.last_rssi,
                .noise_floor   = (int8_t)s_rx.last_nf,
                .agreed_bw     = s_rx.agreed_bw,
                .caps          = local,
            };
            esp_now_send(s_rx.peer_mac, (const uint8_t *)&ack, sizeof(ack));
            vTaskDelay(pdMS_TO_TICKS(35)); /* let ACK finish transmitting before channel hop */

            /* Synchronized hop to negotiated channel + bandwidth */
            esp_wifi_set_bandwidth(WIFI_IF_STA, (wifi_bandwidth_t)s_rx.agreed_bw);
            esp_wifi_set_channel(s_rx.agreed_ch, s_rx.agreed_sec);
            add_or_update_peer(s_rx.peer_mac, s_rx.agreed_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);

            s_rx.rx_pkts = 0;
            s_rx.rx_bytes = 0;
            s_rx.rx_drops = 0;
            last_bytes = 0;
            last_pkts = 0;
            last_drops = 0;
            s_rx.linked = true;
            s_rx.last_rx_us = esp_timer_get_time();

            ESP_LOGI(TAG, "LINK NEGOTIATED with %s (v%u, %uB): RSSI=%d dBm (SNR=%d dB) -> Ch %u (%s) | Rate=%s | TargetTX=%.2f dBm",
                     chip_model_name(s_rx.peer_caps.chip_model), s_rx.peer_caps.espnow_ver, s_rx.peer_caps.max_mtu,
                     s_rx.last_rssi, snr, s_rx.agreed_ch,
                     s_rx.agreed_bw == WIFI_BW_HT40 ? "HT40" : "HT20",
                     g_rate_ladder_meta[s_rx.agreed_rung].name, s_rx.target_tx_pwr / 4.0f);
        }

        int64_t now = esp_timer_get_time();

        /* 2-second watchdog: if peer disappears, return to Rendezvous Ch 11 */
        if (s_rx.linked && (now - s_rx.last_rx_us > 2000000)) {
            ESP_LOGW(TAG, "RX watchdog timeout (>2s silent) -> returning to Rendezvous Ch %d", FAST_ESPNOW_RENDEZVOUS_CH);
            s_rx.linked = false;
            esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40);
            esp_wifi_set_channel(FAST_ESPNOW_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);
        }

        /* Send 500 ms FEEDBACK packet back to TX */
        if (s_rx.linked && (now - last_fb_us >= 500000)) {
            uint64_t b = s_rx.rx_bytes;
            uint32_t d = s_rx.rx_drops;
            double mbps = ((double)(b - last_bytes) * 8.0) / ((double)(now - last_fb_us));
            int8_t cur_pwr = s_rx.target_tx_pwr;
            s_rx.target_tx_pwr = compute_target_tx_pwr(cur_pwr, (int8_t)s_rx.last_rssi);

            uint8_t mb = s_rx.max_burst_drop;
            s_rx.max_burst_drop = 0;
            uint8_t rec_k = (mb == 0) ? 10 : 8;

            fast_ctrl_pkt_t fb = {
                .magic          = FAST_ESPNOW_CTRL_MAGIC,
                .msg_type       = FAST_MSG_FEEDBACK,
                .tx_pwr_qdbm    = s_rx.target_tx_pwr,
                .measured_rssi  = (int8_t)s_rx.last_rssi,
                .noise_floor    = (int8_t)s_rx.last_nf,
                .rx_mbps_x100   = (uint16_t)(mbps * 100.0),
                .rx_drops       = (uint16_t)(d - last_drops),
                .caps           = local,
                .max_burst_drop = mb,
                .rec_fec_k      = rec_k,
            };
            esp_now_send(s_rx.peer_mac, (const uint8_t *)&fb, sizeof(fb));
            static uint32_t s_rx_hw_cnt = 0;
            if ((++s_rx_hw_cnt & 3U) == 0) hw_debug_stats_dump(TAG, "BENCH_RX");
            last_fb_us = now;
        }

        /* 1-second RX throughput log */
        if (now - last_log_us >= 1000000) {
            uint64_t b = s_rx.rx_bytes;
            uint32_t p = s_rx.rx_pkts;
            uint32_t d = s_rx.rx_drops;
            double mbps = ((double)(b - last_bytes) * 8.0) / 1e6;
            if (s_rx.linked) {
                ESP_LOGI(TAG, "RX [Ch %u %s]: %.2f Mbps | %lu pkt/s | drops=%lu | rssi=%d dBm | cwb=%lu",
                         s_rx.agreed_ch, s_rx.agreed_bw == WIFI_BW_HT40 ? "HT40" : "HT20",
                         mbps, (unsigned long)(p - last_pkts), (unsigned long)(d - last_drops),
                         s_rx.last_rssi, (unsigned long)s_rx.last_cwb);
            } else {
                ESP_LOGI(TAG, "RX [WAIT]: Listening for HELLO on Rendezvous Ch %d...", FAST_ESPNOW_RENDEZVOUS_CH);
            }
            last_bytes = b;
            last_pkts = p;
            last_drops = d;
            last_log_us = now;
        }

        if (atomic_exchange_explicit(&s_rx.pending_pong, false, memory_order_acq_rel)) {
            fast_rtt_pkt_t pong;
            portENTER_CRITICAL(&s_rx_pong_mux);
            pong = s_rx.pong_pkt;
            portEXIT_CRITICAL(&s_rx_pong_mux);
            if (s_rx.linked) {
                esp_now_send(s_rx.peer_mac, (const uint8_t *)&pong, sizeof(pong));
            }
        }

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
    }
}

void fast_espnow_start_rx(void) {
    hw_debug_stats_init();
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40);
    esp_wifi_set_channel(FAST_ESPNOW_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(rx_espnow_cb));
    xTaskCreate(rx_ctrl_task, "fast_rx_ctrl", 4096, NULL, 6, NULL);
}

/* ============================================================================
 * TX NODE (Auto-Scan -> HELLO -> Hop -> Watermark + Adaptive MCS/BW + CSV)
 * ============================================================================ */

typedef struct {
    uint8_t           peer_mac[6];
    volatile bool     got_ack;
    volatile bool     got_fb;
    fast_ctrl_pkt_t   ack_pkt;
    fast_ctrl_pkt_t   fb_pkt;
    volatile int64_t  last_fb_us;
    TaskHandle_t      tx_task;
    atomic_int        inflight;
    atomic_bool       waiting;
    volatile int      low_wm;
    tx_probe_acct_t   acct;
    latency_stats_t   rtt_stats;
    struct {
        uint32_t nonce;
        int64_t  sent_us;
    } rtt_probes[8];
} tx_state_t;

#define RTT_PROBE_SLOTS       8
#define RTT_PROBE_INTERVAL_US 50000
#define CTRL_RTT_WINDOW_US    2000000LL

static tx_state_t s_tx = {0};
static portMUX_TYPE s_rtt_mux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_acct_mux = portMUX_INITIALIZER_UNLOCKED;

static void tx_recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    (void)info;
    if (len >= (int)sizeof(fast_rtt_pkt_t)) {
        const fast_rtt_pkt_t *rp = (const fast_rtt_pkt_t *)data;
        if (rp->magic == FAST_ESPNOW_CTRL_MAGIC && rp->msg_type == FAST_MSG_RTT_PONG && rp->nonce != 0) {
            int64_t now_us = esp_timer_get_time();
            uint32_t slot = rp->nonce & (RTT_PROBE_SLOTS - 1U);
            portENTER_CRITICAL(&s_rtt_mux);
            if (s_tx.rtt_probes[slot].nonce == rp->nonce) {
                int64_t rtt = now_us - s_tx.rtt_probes[slot].sent_us;
                s_tx.rtt_probes[slot].nonce = 0;
                if (rtt > 0 && rtt < 500000) {
                    latency_stats_add_ts(&s_tx.rtt_stats, (uint32_t)rtt, now_us);
                }
            }
            portEXIT_CRITICAL(&s_rtt_mux);
            return;
        }
    }
    if (len < (int)offsetof(fast_ctrl_pkt_t, max_burst_drop)) return;
    const fast_ctrl_pkt_t *cp = (const fast_ctrl_pkt_t *)data;
    if (cp->magic != FAST_ESPNOW_CTRL_MAGIC) return;

    if (cp->msg_type == FAST_MSG_HELLO_ACK) {
        memset(&s_tx.ack_pkt, 0, sizeof(s_tx.ack_pkt));
        memcpy(&s_tx.ack_pkt, cp, len < (int)sizeof(s_tx.ack_pkt) ? len : (int)sizeof(s_tx.ack_pkt));
        s_tx.got_ack = true;
    } else if (cp->msg_type == FAST_MSG_FEEDBACK) {
        memset(&s_tx.fb_pkt, 0, sizeof(s_tx.fb_pkt));
        memcpy(&s_tx.fb_pkt, cp, len < (int)sizeof(s_tx.fb_pkt) ? len : (int)sizeof(s_tx.fb_pkt));
        s_tx.got_fb = true;
        s_tx.last_fb_us = esp_timer_get_time();
    }
}

static void tx_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status) {
    (void)mac_addr;
    bool is_probe;
    portENTER_CRITICAL(&s_acct_mux);
    is_probe = tx_probe_acct_on_cb(&s_tx.acct, status == ESP_NOW_SEND_SUCCESS);
    portEXIT_CRITICAL(&s_acct_mux);

    if (is_probe) {
        if (atomic_exchange_explicit(&s_tx.waiting, false, memory_order_acq_rel)) {
            xTaskNotifyGive(s_tx.tx_task);
        }
        return;
    }

    int cur = atomic_fetch_sub_explicit(&s_tx.inflight, 1, memory_order_acq_rel) - 1;
    if (cur <= s_tx.low_wm && atomic_exchange_explicit(&s_tx.waiting, false, memory_order_acq_rel)) {
        xTaskNotifyGive(s_tx.tx_task);
    }
}

static void tx_main_task(void *arg) {
    (void)arg;
    s_tx.tx_task = xTaskGetCurrentTaskHandle();
    fast_espnow_caps_t local = get_local_caps();

#if CONFIG_IDF_TARGET_ESP32C6 && CONFIG_XIAO_C6_RF_SWITCH
    gpio_set_level(GPIO_NUM_14, 1); /* XIAO ESP32C6 external u.FL antenna */
    vTaskDelay(pdMS_TO_TICKS(10));
#endif

    uint8_t *buf = malloc(ESP_NOW_MAX_DATA_LEN_V2);
    if (!buf) {
        ESP_LOGE(TAG, "Failed to allocate TX payload buffer");
        vTaskDelete(NULL);
        return;
    }
    memset(buf, 0xAA, ESP_NOW_MAX_DATA_LEN_V2);
    uint32_t seq = 0;

    printf("CSV_HEADER,uptime_ms,ch,bw,mcs,goodput_mbps,ok,fail,per_pct,rtt_p50_us,rtt_p95_us,rtt_p99_us,rssi_dbm,snr_db,tx_pwr_dbm,action,probe_ok,probe_fail\n");

    while (1) {
        /* STEP 1: NAN-Style Auto Channel Scan */
        vTaskPrioritySet(NULL, 6);
        uint16_t tx_ch_scores[4] = {0};
        scan_channel_scores(tx_ch_scores);

        /* STEP 2: Rendezvous Handshake (HELLO -> HELLO_ACK) on Ch 11 at 6 Mbps */
        esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40);
        esp_wifi_set_channel(FAST_ESPNOW_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);
        int8_t hello_pwr = 72; /* 18 dBm (within TELEC cap) */
        esp_wifi_set_max_tx_power(hello_pwr);
        add_or_update_peer(s_tx.peer_mac, FAST_ESPNOW_RENDEZVOUS_CH, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);

        fast_ctrl_pkt_t hello = {
            .magic       = FAST_ESPNOW_CTRL_MAGIC,
            .msg_type    = FAST_MSG_HELLO,
            .tx_pwr_qdbm = hello_pwr,
            .caps        = local,
        };
        memcpy(hello.ch_scores, tx_ch_scores, sizeof(tx_ch_scores));

        s_tx.got_ack = false;
        ESP_LOGI(TAG, "TX (%s v%u): Sending HELLO + channel scores on Ch %d...",
                 chip_model_name(local.chip_model), local.espnow_ver, FAST_ESPNOW_RENDEZVOUS_CH);
        while (!s_tx.got_ack) {
            esp_now_send(s_tx.peer_mac, (const uint8_t *)&hello, sizeof(hello));
            vTaskDelay(pdMS_TO_TICKS(150));
        }

        /* STEP 3: Apply Negotiated Config & Synchronized Channel Hop */
        fast_ctrl_pkt_t ack = s_tx.ack_pkt;
        /* Initial HT20 sessions (e.g., SNR < 27 dB) intentionally cap max_rung = 5
         * because RX configures its radio for 20 MHz and cannot decode HT40 frames. */
        bool allow_ht40 = (ack.agreed_bw == WIFI_BW_HT40);
        bool peer_rtt_probe = (ack.caps.cap_flags & FAST_CAP_RTT_PROBE) != 0;
        bool rtt_gating_active = peer_rtt_probe;
        int no_rtt_data_epochs = 0;

        rate_ctrl_state_t rc_state;
        rate_ctrl_init(&rc_state, ack.agreed_rung, allow_ht40);
        size_t mtu = (local.max_mtu < ack.caps.max_mtu) ? local.max_mtu : ack.caps.max_mtu;
        int8_t tx_pwr = ack.tx_pwr_qdbm;
        int8_t last_rssi = ack.measured_rssi;
        int base_snr = (int)ack.measured_rssi - (int)(ack.noise_floor ? ack.noise_floor : -95);

        ESP_LOGI(TAG, "HANDSHAKE OK with %s (v%u, %uB, rtt_probe=%s): RX_RSSI=%d dBm -> Hop Ch %u (%s) | Rate=%s | TX_PWR=%.2f dBm",
                 chip_model_name(ack.caps.chip_model), ack.caps.espnow_ver, ack.caps.max_mtu,
                 peer_rtt_probe ? "yes" : "legacy", ack.measured_rssi, ack.primary_ch,
                 g_rate_ladder_meta[rc_state.rung].is_ht40 ? "HT40" : "HT20",
                 g_rate_ladder_meta[rc_state.rung].name, tx_pwr / 4.0f);
        if (!peer_rtt_probe) {
            ESP_LOGI(TAG, "Legacy RX detected (no FAST_CAP_RTT_PROBE): Control RTT probing/gating disabled, using PER/SNR adaptation");
        }

        vTaskDelay(pdMS_TO_TICKS(45));
        wifi_bandwidth_t cur_bw = g_rate_ladder_meta[rc_state.rung].is_ht40 ? WIFI_BW_HT40 : WIFI_BW_HT20;
        wifi_second_chan_t cur_sec = (cur_bw == WIFI_BW_HT40) ? (wifi_second_chan_t)ack.second_ch : WIFI_SECOND_CHAN_NONE;
        esp_wifi_set_bandwidth(WIFI_IF_STA, cur_bw);
        esp_wifi_set_channel(ack.primary_ch, cur_sec);
        esp_wifi_set_max_tx_power(tx_pwr);
        add_or_update_peer(s_tx.peer_mac, ack.primary_ch,
                           s_phy_ladder[rc_state.rung].mode, s_phy_ladder[rc_state.rung].rate);

        /* STEP 4: Stream with Watermark + Adaptive MCS/BW + Isolated Control RTT */
        vTaskPrioritySet(NULL, 20);
        atomic_store(&s_tx.inflight, 0);
        atomic_store(&s_tx.waiting, false);
        ulTaskNotifyTake(pdTRUE, 0);

        int high_wm = (rc_state.rung >= 5) ? 16 : 10;
        s_tx.low_wm = (rc_state.rung >= 5) ? 6 : 4;

        portENTER_CRITICAL(&s_acct_mux);
        tx_probe_acct_init(&s_tx.acct);
        portEXIT_CRITICAL(&s_acct_mux);

        portENTER_CRITICAL(&s_rtt_mux);
        memset(s_tx.rtt_probes, 0, sizeof(s_tx.rtt_probes));
        latency_stats_reset(&s_tx.rtt_stats);
        portEXIT_CRITICAL(&s_rtt_mux);

        s_tx.got_fb = false;
        int64_t epoch_us = esp_timer_get_time();
        int64_t last_probe_us = epoch_us;
        uint32_t probe_nonce = 0;
        s_tx.last_fb_us = epoch_us;

        while (1) {
            bool can_send_data;
            portENTER_CRITICAL(&s_acct_mux);
            can_send_data = tx_probe_acct_can_send_data(&s_tx.acct);
            portEXIT_CRITICAL(&s_acct_mux);

            if (!can_send_data) {
                /* Hold data TX while an uncollected probe CB is pending (prevents inflight leak / misattribution) */
                atomic_store_explicit(&s_tx.waiting, true, memory_order_release);
                portENTER_CRITICAL(&s_acct_mux);
                can_send_data = tx_probe_acct_can_send_data(&s_tx.acct);
                portEXIT_CRITICAL(&s_acct_mux);
                if (!can_send_data) {
                    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
                }
                atomic_store_explicit(&s_tx.waiting, false, memory_order_release);
            } else {
                int cur = atomic_load_explicit(&s_tx.inflight, memory_order_acquire);
                if (cur < high_wm) {
                    int batch = high_wm - cur;
                    for (int b = 0; b < batch; b++) {
                        int64_t now_us = esp_timer_get_time();
                        fast_data_hdr_t *dh = (fast_data_hdr_t *)buf;
                        dh->magic = FAST_ESPNOW_DATA_MAGIC;
                        dh->seq = seq;
                        dh->tx_ts_us = (uint32_t)now_us;

                        atomic_fetch_add_explicit(&s_tx.inflight, 1, memory_order_acq_rel);

                        esp_err_t err = esp_now_send(s_tx.peer_mac, buf, mtu);
                        if (err != ESP_OK) {
                            atomic_fetch_sub_explicit(&s_tx.inflight, 1, memory_order_acq_rel);
                            taskYIELD();
                            break;
                        }
                        seq++;
                    }
                } else {
                    atomic_store_explicit(&s_tx.waiting, true, memory_order_release);
                    if (atomic_load_explicit(&s_tx.inflight, memory_order_acquire) > s_tx.low_wm) {
                        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
                    }
                    atomic_store_explicit(&s_tx.waiting, false, memory_order_release);
                }
            }

            /* Apply live RX FEEDBACK (damped TPC + SNR context) */
            if (s_tx.got_fb) {
                s_tx.got_fb = false;
                last_rssi = s_tx.fb_pkt.measured_rssi;
                base_snr = (int)last_rssi - (int)(s_tx.fb_pkt.noise_floor ? s_tx.fb_pkt.noise_floor : -95);
                int8_t new_pwr = s_tx.fb_pkt.tx_pwr_qdbm;
                if (abs((int)new_pwr - (int)tx_pwr) >= 4) {
                    tx_pwr = new_pwr;
                    esp_wifi_set_max_tx_power(tx_pwr);
                }
            }

            int64_t now = esp_timer_get_time();
            /* Isolated 16-byte nonce-correlated control RTT PING every 50 ms (20 Hz):
             * Only sent when peer supports FAST_CAP_RTT_PROBE and no prior probe CB is pending. */
            if (peer_rtt_probe && can_send_data && (now - last_probe_us >= RTT_PROBE_INTERVAL_US)) {
                int64_t drain_deadline = now + 25000;
                while (atomic_load_explicit(&s_tx.inflight, memory_order_acquire) > 0 &&
                       esp_timer_get_time() < drain_deadline) {
                    atomic_store_explicit(&s_tx.waiting, true, memory_order_release);
                    if (atomic_load_explicit(&s_tx.inflight, memory_order_acquire) > 0) {
                        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2));
                    }
                    atomic_store_explicit(&s_tx.waiting, false, memory_order_release);
                }

                if (atomic_load_explicit(&s_tx.inflight, memory_order_acquire) == 0) {
                    int64_t probe_now = esp_timer_get_time();
                    last_probe_us = probe_now;
                    probe_nonce++;
                    if (probe_nonce == 0) probe_nonce = 1;
                    uint32_t slot = probe_nonce & (RTT_PROBE_SLOTS - 1U);
                    fast_rtt_pkt_t ping = {
                        .magic    = FAST_ESPNOW_CTRL_MAGIC,
                        .msg_type = FAST_MSG_RTT_PING,
                        .reserved = {0, 0, 0},
                        .nonce    = probe_nonce,
                        .tx_ts_us = (uint32_t)probe_now,
                    };
                    portENTER_CRITICAL(&s_rtt_mux);
                    s_tx.rtt_probes[slot].nonce   = probe_nonce;
                    s_tx.rtt_probes[slot].sent_us = probe_now;
                    portEXIT_CRITICAL(&s_rtt_mux);

                    portENTER_CRITICAL(&s_acct_mux);
                    s_tx.acct.probe_in_flight = true;
                    portEXIT_CRITICAL(&s_acct_mux);

                    if (esp_now_send(s_tx.peer_mac, (const uint8_t *)&ping, sizeof(ping)) != ESP_OK) {
                        portENTER_CRITICAL(&s_acct_mux);
                        s_tx.acct.probe_in_flight = false;
                        portEXIT_CRITICAL(&s_acct_mux);
                        portENTER_CRITICAL(&s_rtt_mux);
                        if (s_tx.rtt_probes[slot].nonce == probe_nonce) {
                            s_tx.rtt_probes[slot].nonce = 0;
                        }
                        portEXIT_CRITICAL(&s_rtt_mux);
                    } else {
                        int64_t cb_deadline = esp_timer_get_time() + 50000;
                        bool still_in_flight = true;
                        while (esp_timer_get_time() < cb_deadline) {
                            portENTER_CRITICAL(&s_acct_mux);
                            still_in_flight = s_tx.acct.probe_in_flight;
                            portEXIT_CRITICAL(&s_acct_mux);
                            if (!still_in_flight) break;
                            atomic_store_explicit(&s_tx.waiting, true, memory_order_release);
                            portENTER_CRITICAL(&s_acct_mux);
                            still_in_flight = s_tx.acct.probe_in_flight;
                            portEXIT_CRITICAL(&s_acct_mux);
                            if (still_in_flight) {
                                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2));
                            }
                            atomic_store_explicit(&s_tx.waiting, false, memory_order_release);
                        }
                        if (still_in_flight) {
                            portENTER_CRITICAL(&s_acct_mux);
                            tx_probe_acct_on_probe_timeout(&s_tx.acct);
                            portEXIT_CRITICAL(&s_acct_mux);
                            ESP_LOGW(TAG, "RTT probe TX callback timeout (>50ms); holding data TX until CB or watchdog re-handshake");
                        }
                    }
                } else {
                    last_probe_us = esp_timer_get_time();
                }
            }

            /* 500 ms epoch: fast-down / slow-up adaptive MCS + HT20/HT40 + CSV telemetry */
            now = esp_timer_get_time();
            if (now - epoch_us >= 500000) {
                double dt = (double)(now - epoch_us) / 1e6;
                portENTER_CRITICAL(&s_acct_mux);
                tx_epoch_summary_t esum = tx_probe_acct_finish_epoch(
                    &s_tx.acct, mtu - sizeof(fast_data_hdr_t), dt, 4);
                int olla_cdb = (int)s_tx.acct.olla_cdb;
                portEXIT_CRITICAL(&s_acct_mux);

                uint32_t rtt_snap[LATENCY_STATS_CAP];
                portENTER_CRITICAL(&s_rtt_mux);
                size_t rtt_n = latency_stats_snapshot_window(
                    &s_tx.rtt_stats, now, CTRL_RTT_WINDOW_US, rtt_snap, LATENCY_STATS_CAP);
                portEXIT_CRITICAL(&s_rtt_mux);
                /* Sort & percentile computation runs completely outside the critical section */
                latency_percentiles_t pct = latency_stats_compute_from_array(rtt_snap, rtt_n);
                static uint32_t s_tx_hw_cnt = 0;
                if ((++s_tx_hw_cnt & 3U) == 0) hw_debug_stats_dump(TAG, "BENCH_TX");

                if (esum.watchdog_triggered) {
                    ESP_LOGW(TAG, "TX watchdog: 2s with 0 data ACKs -> re-scanning & re-negotiating!");
                    break;
                }

                /* Defense-in-depth fallback: if data flows for >=2s with 0 RTT samples, disable RTT gating */
                if (rtt_gating_active) {
                    if (pct.count > 0) {
                        no_rtt_data_epochs = 0;
                    } else if (esum.data_ok > 0) {
                        no_rtt_data_epochs++;
                        if (no_rtt_data_epochs >= 4) {
                            rtt_gating_active = false;
                            ESP_LOGW(TAG, "No Control RTT samples for >=2s while data flowing -> disabling RTT gating (PER/SNR fallback)");
                        }
                    }
                }

                int eff_snr = base_snr + (olla_cdb / 100);
                uint32_t ctrl_rtt_ref = rtt_gating_active ? rate_ctrl_ctrl_rtt_ref_us(rc_state.rung) : 0U;
                rate_ctrl_action_t act = rate_ctrl_step(&rc_state, eff_snr, esum.per_pct,
                                                        pct.p95_us, pct.count, ctrl_rtt_ref);

                if (act != RATE_ACT_HOLD) {
                    if (act == RATE_ACT_FAST_DOWN || act == RATE_ACT_BW_DOWN) {
                        portENTER_CRITICAL(&s_acct_mux);
                        s_tx.acct.olla_cdb -= 200;
                        portEXIT_CRITICAL(&s_acct_mux);
                    }
                    high_wm = (rc_state.rung >= 5) ? 16 : 10;
                    s_tx.low_wm = (rc_state.rung >= 5) ? 6 : 4;
                    if (act == RATE_ACT_BW_DOWN || act == RATE_ACT_BW_UP) {
                        cur_bw = g_rate_ladder_meta[rc_state.rung].is_ht40 ? WIFI_BW_HT40 : WIFI_BW_HT20;
                        cur_sec = (cur_bw == WIFI_BW_HT40) ? (wifi_second_chan_t)ack.second_ch : WIFI_SECOND_CHAN_NONE;
                        esp_wifi_set_bandwidth(WIFI_IF_STA, cur_bw);
                        esp_wifi_set_channel(ack.primary_ch, cur_sec);
                    }
                    add_or_update_peer(s_tx.peer_mac, ack.primary_ch,
                                       s_phy_ladder[rc_state.rung].mode, s_phy_ladder[rc_state.rung].rate);
                }

                const char *bw_str = g_rate_ladder_meta[rc_state.rung].is_ht40 ? "HT40" : "HT20";
                const char *act_str = rate_ctrl_action_name(act);
                ESP_LOGI(TAG, "TX [Ch %u %s] %5.2f Mbps | ok=%4lu fail=%2lu (%.1f%%) | probe=%lu/%lu | ctrl_rtt p50/95/99=%lu/%lu/%luus (n=%lu) | snr=%ddB | pwr=%.1fdBm | %s",
                         ack.primary_ch, g_rate_ladder_meta[rc_state.rung].name, esum.goodput_mbps,
                         (unsigned long)esum.data_ok, (unsigned long)esum.data_fail, esum.per_pct,
                         (unsigned long)esum.probe_ok, (unsigned long)esum.probe_fail,
                         (unsigned long)pct.p50_us, (unsigned long)pct.p95_us, (unsigned long)pct.p99_us,
                         (unsigned long)pct.count, eff_snr, tx_pwr / 4.0f, act_str);

                printf("CSV,%lld,%u,%s,%s,%.3f,%lu,%lu,%.2f,%lu,%lu,%lu,%d,%d,%.2f,%s,%lu,%lu\n",
                       (long long)(now / 1000), ack.primary_ch, bw_str,
                       g_rate_ladder_meta[rc_state.rung].name, esum.goodput_mbps,
                       (unsigned long)esum.data_ok, (unsigned long)esum.data_fail, esum.per_pct,
                       (unsigned long)pct.p50_us, (unsigned long)pct.p95_us, (unsigned long)pct.p99_us,
                       (int)last_rssi, eff_snr, tx_pwr / 4.0f, act_str,
                       (unsigned long)esum.probe_ok, (unsigned long)esum.probe_fail);

                epoch_us = now;
            }
        }
    }
}

void fast_espnow_start_tx(const uint8_t peer_mac[6]) {
    memcpy(s_tx.peer_mac, peer_mac, 6);
    hw_debug_stats_init();
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(tx_recv_cb));
    ESP_ERROR_CHECK(esp_now_register_send_cb(tx_send_cb));
    xTaskCreate(tx_main_task, "fast_tx_main", 6144, NULL, 6, NULL);
}
