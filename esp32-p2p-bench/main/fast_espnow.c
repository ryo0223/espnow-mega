// SPDX-License-Identifier: Apache-2.0
#include "fast_espnow.h"
#include "rate_ctrl.h"
#include "latency_stats.h"
#include "tx_probe_acct.h"
#include "hw_debug_stats.h"
#include "chan_select.h"
#include "bench_fec.h"
#include "vid_pacing.h"
#include "tx_tpc.h"
#include "link_obs.h"
#include "rt_cfg.h"
#include "remote_cfg.h"
#include "idle_sleep.h"
#include "ota_mgr.h"
#include "ota_service.h"
#include "espnow_mega_send.h"
#include "async_log.h"
#include "rx_fb_trig.h"
#include "simd_ab_metrics.h"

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
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "soc/soc_caps.h"
#include "driver/gpio.h"

static const char *TAG = "fast_espnow";
static const uint8_t s_bcast_mac[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

_Static_assert((int)CHAN_SEC_NONE == (int)WIFI_SECOND_CHAN_NONE &&
               (int)CHAN_SEC_ABOVE == (int)WIFI_SECOND_CHAN_ABOVE &&
               (int)CHAN_SEC_BELOW == (int)WIFI_SECOND_CHAN_BELOW,
               "chan_sec_t must match wifi_second_chan_t");

typedef struct {
    wifi_phy_mode_t mode;
    wifi_phy_rate_t rate;
} phy_rung_t;

static const phy_rung_t s_phy_ladder[RATE_CTRL_LADDER_LEN] = {
    { WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS0_LGI }, /*  0: HT20 MCS0L */
    { WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS1_LGI }, /*  1: HT20 MCS1L */
    { WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS2_LGI }, /*  2: HT20 MCS2L */
    { WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS3_LGI }, /*  3: HT20 MCS3L */
    { WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS4_LGI }, /*  4: HT20 MCS4L */
    { WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS5_LGI }, /*  5: HT20 MCS5L */
    { WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS6_LGI }, /*  6: HT20 MCS6L */
    { WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS7_LGI }, /*  7: HT20 MCS7L */
    { WIFI_PHY_MODE_HT40, WIFI_PHY_RATE_MCS4_LGI }, /*  8: HT40 MCS4L */
    { WIFI_PHY_MODE_HT40, WIFI_PHY_RATE_MCS5_LGI }, /*  9: HT40 MCS5L */
    { WIFI_PHY_MODE_HT40, WIFI_PHY_RATE_MCS6_LGI }, /* 10: HT40 MCS6L */
    { WIFI_PHY_MODE_HT40, WIFI_PHY_RATE_MCS7_LGI }, /* 11: HT40 MCS7L */
    { WIFI_PHY_MODE_HT40, WIFI_PHY_RATE_MCS7_SGI }, /* 12: HT40 MCS7S */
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

    c.cap_flags = FAST_CAP_HT40 | FAST_CAP_LR | FAST_CAP_FEC;
#if CONFIG_BENCH_RTT_PROBE
    c.cap_flags |= FAST_CAP_RTT_PROBE;
#endif
#if SOC_WIFI_HE_SUPPORT
    c.cap_flags |= FAST_CAP_11AX_HE;
#endif
#if defined(SOC_WIFI_SUPPORT_5G) && SOC_WIFI_SUPPORT_5G
    c.cap_flags |= FAST_CAP_5GHZ;
#endif
    return c;
}

/* TPC is provided by shared-core tx_tpc.{h,c} (gated by CONFIG_ESPNOW_MEGA_TPC). */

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

/* ============================================================================
 * NAN-STYLE DUAL-END CHANNEL SCAN (JP 6 cands: [Ch1+, Ch6+, Ch6-, Ch11-, Ch12-, Ch13-])
 * Always compiled so runtime NVS 'chan auto' works even on fixed-default builds.
 * ============================================================================ */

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

static void scan_channel_scores(uint16_t out_scores[CHAN_SELECT_NUM_CANDS]) {
    memset(out_scores, 0, sizeof(uint16_t) * CHAN_SELECT_NUM_CANDS);
    chan_airtime_summary_t sums[CHAN_SELECT_NUM_CANDS];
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

    chan_airtime_summary_t pass_sums[CHAN_SELECT_NUM_CANDS][CHAN_AIRTIME_SCAN_PASSES];
    memset(pass_sums, 0, sizeof(pass_sums));
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW40);
    for (size_t pass = 0; pass < CHAN_AIRTIME_SCAN_PASSES; pass++) {
        for (size_t c = 0; c < CHAN_SELECT_NUM_CANDS; c++) {
            esp_wifi_set_channel(g_chan_cands[c].ch, (wifi_second_chan_t)g_chan_cands[c].sec);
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
            pass_sums[c][pass] = chan_airtime_finalize(&snap, dwell_us);
        }
    }
    for (size_t c = 0; c < CHAN_SELECT_NUM_CANDS; c++) {
        sums[c] = chan_airtime_combine_passes(pass_sums[c], CHAN_AIRTIME_SCAN_PASSES);
        out_scores[c] = sums[c].score;
    }

    esp_wifi_set_promiscuous(false);
    esp_wifi_set_promiscuous_rx_cb(NULL);

    ESP_LOGI(TAG, "Airtime scan (%ux%ums/ch): Ch1+=%u(%.1f%%/bss%.1f%%,%luf) Ch6+=%u(%.1f%%/bss%.1f%%,%luf) Ch6-=%u(%.1f%%/bss%.1f%%,%luf) Ch11-=%u(%.1f%%/bss%.1f%%,%luf) Ch12-=%u(%.1f%%/bss%.1f%%,%luf) Ch13-=%u(%.1f%%/bss%.1f%%,%luf)",
             (unsigned)CHAN_AIRTIME_SCAN_PASSES, (unsigned)CHAN_AIRTIME_DWELL_MS,
             sums[0].score, sums[0].promisc_busy_pm / 10.0f, sums[0].bss_load_pm / 10.0f, (unsigned long)sums[0].frame_count,
             sums[1].score, sums[1].promisc_busy_pm / 10.0f, sums[1].bss_load_pm / 10.0f, (unsigned long)sums[1].frame_count,
             sums[2].score, sums[2].promisc_busy_pm / 10.0f, sums[2].bss_load_pm / 10.0f, (unsigned long)sums[2].frame_count,
             sums[3].score, sums[3].promisc_busy_pm / 10.0f, sums[3].bss_load_pm / 10.0f, (unsigned long)sums[3].frame_count,
             sums[4].score, sums[4].promisc_busy_pm / 10.0f, sums[4].bss_load_pm / 10.0f, (unsigned long)sums[4].frame_count,
             sums[5].score, sums[5].promisc_busy_pm / 10.0f, sums[5].bss_load_pm / 10.0f, (unsigned long)sums[5].frame_count);
}

/* ============================================================================
 * RX NODE (Negotiates on Rendezvous Ch, hops to best channel, streams feedback)
 * ============================================================================ */
#if CONFIG_FREERTOS_NUMBER_OF_CORES > 1
#define RX_FEC_DEFER_RING_CAP 32U
#define RX_FEC_WORKER_PRIO    10
#else
#define RX_FEC_DEFER_RING_CAP 16U
#define RX_FEC_WORKER_PRIO    7
#endif

typedef struct {
    int64_t  ts_us;
    int      rssi;
    int      nf;
    uint32_t cwb;
    uint16_t len;
    uint8_t  data[ESP_NOW_MAX_DATA_LEN_V2];
} rx_fec_defer_item_t;

typedef struct {
    volatile bool     linked;
    volatile bool     pending_hop;
    uint8_t           peer_mac[6];
    uint8_t           agreed_ch;
    wifi_second_chan_t agreed_sec;
    uint8_t           agreed_bw;
    uint8_t           agreed_rung;
    chan_select_src_t ch_src;
    bool              ch_mismatch;
    uint8_t           tx_req_ch;
    int8_t            target_tx_pwr;
    tx_tpc_state_t    tpc;
    volatile int64_t  last_rx_us;
    volatile uint64_t rx_bytes;
    volatile uint32_t rx_pkts;
    volatile uint32_t rx_drops;
    volatile uint32_t rx_fec_recov;
    bench_fec_rx_t   *fec_rx;
    rx_fec_defer_item_t *fec_ring;
    uint32_t          fec_ring_cap;
    _Atomic uint32_t  fec_ring_head;
    _Atomic uint32_t  fec_ring_tail;
    _Atomic uint32_t  fec_ring_gen;
    _Atomic uint32_t  fec_defer_drops;
    _Atomic bool      fec_session_open;
    _Atomic bool      fec_flush_fallback;
    _Atomic bool      fec_ota_paused;
    _Atomic uint32_t  fec_worker_paused_gen;
    _Atomic uint32_t  fec_cb_busy;
    TaskHandle_t      fec_task;
    uint32_t          expected_seq;
    volatile int      last_rssi;
    volatile int      last_nf;
    volatile uint32_t last_cwb;
    volatile uint8_t  max_burst_drop;
    uint16_t          local_ch_scores[CHAN_SELECT_NUM_CANDS];
    fast_espnow_caps_t peer_caps;
    TaskHandle_t      ctrl_task;
    atomic_bool       pending_pong;
    fast_rtt_pkt_t    pong_pkt;
    volatile bool     pending_ch_switch;
    uint8_t           switch_ch;
    wifi_second_chan_t switch_sec;
    uint8_t           switch_bw;
    uint8_t           switch_rung;
    uint8_t           fixed_ch;
    rx_fb_trig_t      fb_trig;
} rx_state_t;

static rx_state_t s_rx = {0};
static portMUX_TYPE s_rx_stats_mux = portMUX_INITIALIZER_UNLOCKED;

/* ============================================================================
 * REMOTE CONFIG OVER ESP-NOW ("RCFG" v1, ctrl-rate unicast, TX<->RX symmetric)
 * Security note: unauthenticated, peer-MAC check only (bench LAN trust assumption).
 * ============================================================================ */
static uint8_t      s_rcfg_peer_mac[6]    = {0};
static bool         s_rcfg_has_peer       = false;
static bool         s_rcfg_peer_from_nvs  = false;
static uint8_t      s_rcfg_linked_mac[6]  = {0};
static bool         s_rcfg_has_linked     = false;
static uint8_t      s_rcfg_bonded_mac[6]  = {0};
static bool         s_rcfg_has_bonded     = false;
static bool         s_rcfg_is_tx          = false;
static atomic_bool  s_rcfg_tx_busy     = false;
static uint32_t     s_rcfg_seq         = 1U;
static portMUX_TYPE s_rcfg_mux         = portMUX_INITIALIZER_UNLOCKED;

static bool         s_rcfg_got_ack     = false;
static remote_cfg_ack_t s_rcfg_last_ack;
static mega_auth_state_t s_rcfg_auth;
static uint64_t     s_rcfg_exp_nonce   = 0U;

static bool         s_rcfg_req_pending = false;
static uint8_t      s_rcfg_req_src[6]  = {0};
static uint8_t      s_rcfg_req_buf[sizeof(remote_cfg_auth_req_t)];
static int          s_rcfg_req_len     = 0;
static TaskHandle_t s_rcfg_worker_task = NULL;

/* ============================================================================
 * BENCH IDLE DEEP SLEEP (epoch-level / unlinked-only; ZERO hot-path cost)
 * ============================================================================ */
static idle_sleep_state_t s_idle_sleep;
static portMUX_TYPE       s_idle_sleep_mux = portMUX_INITIALIZER_UNLOCKED;

static void fast_espnow_note_idle_activity(int64_t now_us) {
    portENTER_CRITICAL(&s_idle_sleep_mux);
    idle_sleep_note_activity(&s_idle_sleep, now_us);
    portEXIT_CRITICAL(&s_idle_sleep_mux);
}

static void fast_espnow_reset_idle_window(int64_t now_us) {
    portENTER_CRITICAL(&s_idle_sleep_mux);
    idle_sleep_reset_window(&s_idle_sleep, now_us);
    portEXIT_CRITICAL(&s_idle_sleep_mux);
}

static void fast_espnow_on_sleep_cfg_changed(uint16_t timeout_s) {
    int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL(&s_idle_sleep_mux);
    idle_sleep_set_timeout(&s_idle_sleep, timeout_s, now_us);
    portEXIT_CRITICAL(&s_idle_sleep_mux);
}

static void fast_espnow_on_sleep_usb_changed(bool inhibit) {
    portENTER_CRITICAL(&s_idle_sleep_mux);
    idle_sleep_set_usb_inhibit(&s_idle_sleep, inhibit);
    portEXIT_CRITICAL(&s_idle_sleep_mux);
}

static void fast_espnow_sleep_now_cb(uint32_t sleep_sec) {
    /* Pause active TX loop if running so Wi-Fi/ESP-NOW deinit is clean */
    atomic_store_explicit(&s_rcfg_tx_busy, true, memory_order_release);
    vTaskDelay(pdMS_TO_TICKS(30));
    int wake_gpio = -1;
#ifdef CONFIG_BENCH_SLEEP_WAKE_GPIO
    wake_gpio = CONFIG_BENCH_SLEEP_WAKE_GPIO;
#endif
    idle_sleep_enter_deep_sleep(sleep_sec, wake_gpio);
}

static void fast_espnow_init_idle_sleep(void) {
    bool from_nvs = false;
    uint16_t timeout_s = rt_cfg_load_idle_sleep(IDLE_SLEEP_TIMEOUT_DEFAULT_S, &from_nvs);
    bool usb_inhibit = rt_cfg_load_sleep_usb_inhibit(NULL);
    bool woke_timer = idle_sleep_woke_from_timer();
    idle_sleep_cfg_t cfg = {
        .timeout_s       = timeout_s,
        .listen_s        = IDLE_SLEEP_LISTEN_WINDOW_S,
        .usb_listen_s    = IDLE_SLEEP_USB_LISTEN_WINDOW_S,
        .sleep_s         = IDLE_SLEEP_WAKE_PERIOD_S,
        .console_grace_s = IDLE_SLEEP_CONSOLE_GRACE_S,
        .inhibit_on_usb  = usb_inhibit,
    };
    portENTER_CRITICAL(&s_idle_sleep_mux);
    idle_sleep_init(&s_idle_sleep, &cfg, woke_timer, esp_timer_get_time());
    portEXIT_CRITICAL(&s_idle_sleep_mux);
    rt_cfg_console_set_sleep_hook(fast_espnow_on_sleep_cfg_changed);
    rt_cfg_console_set_sleep_usb_hook(fast_espnow_on_sleep_usb_changed);
    rt_cfg_console_set_sleep_now_hook(fast_espnow_sleep_now_cb);
    if (timeout_s > 0U) {
        ESP_LOGI(TAG, "Idle deep sleep: timeout=%us (src=%s, wake=%s, listen=%us/usb=%us, sleep=%us, usb_inhibit=%s)",
                 (unsigned)timeout_s, from_nvs ? "nvs" : "default",
                 woke_timer ? "timer" : "boot/reset",
                 (unsigned)cfg.listen_s, (unsigned)cfg.usb_listen_s, (unsigned)cfg.sleep_s,
                 usb_inhibit ? "on" : "off");
    }
}

typedef bool (*fast_espnow_link_busy_fn_t)(void);

/* Called ONLY when unlinked (1 Hz in RX wait log or TX HELLO loop). Zero hot-path cost. */
static void fast_espnow_check_idle_sleep(fast_espnow_link_busy_fn_t is_link_busy) {
    int64_t now_us = esp_timer_get_time();
    int64_t last_con_us = rt_cfg_last_activity_us();
    /* Never sleep with unread console bytes sitting in the USB-Serial-JTAG RX FIFO */
    if (rt_cfg_console_has_pending_rx()) {
        last_con_us = now_us;
    }
    idle_sleep_inputs_t in = {
        .now_us          = now_us,
        .link_active     = is_link_busy ? is_link_busy() : false,
        .ota_active      = ota_service_is_busy(),
        .remote_active   = atomic_load_explicit(&s_rcfg_tx_busy, memory_order_acquire),
        .usb_connected   = idle_sleep_is_usb_host_connected(),
        .last_console_us = last_con_us,
    };
    idle_sleep_eval_t ev;
    portENTER_CRITICAL(&s_idle_sleep_mux);
    idle_sleep_step(&s_idle_sleep, &in, &ev);
    portEXIT_CRITICAL(&s_idle_sleep_mux);

    if (ev.decision == IDLE_SLEEP_ENTER_DEEP_SLEEP) {
        /*
         * Final grace flush (100 ms) so rt_cfg_console_task (50 ms poll) can drain
         * any late console input (e.g. 'sleep off') and late HELLO/OTA/RCFG packets
         * can cancel deep sleep before shutting down USB/Wi-Fi.
         */
        fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(100));
        int64_t check_us = esp_timer_get_time();
        int64_t late_con_us = rt_cfg_last_activity_us();
        bool pending_rx = rt_cfg_console_has_pending_rx();
        bool late_link = is_link_busy ? is_link_busy() : false;
        bool late_ota = ota_service_is_busy();
        bool late_rcfg = atomic_load_explicit(&s_rcfg_tx_busy, memory_order_acquire);
        bool disabled_now = false;
        portENTER_CRITICAL(&s_idle_sleep_mux);
        disabled_now = (s_idle_sleep.cfg.timeout_s == 0U);
        portEXIT_CRITICAL(&s_idle_sleep_mux);
        if (disabled_now || pending_rx || late_link || late_ota || late_rcfg ||
            (late_con_us >= 0 && late_con_us >= now_us)) {
            fast_espnow_note_idle_activity(check_us);
            return;
        }
        int wake_gpio = -1;
#ifdef CONFIG_BENCH_SLEEP_WAKE_GPIO
        wake_gpio = CONFIG_BENCH_SLEEP_WAKE_GPIO;
#endif
        idle_sleep_enter_deep_sleep(ev.sleep_s, wake_gpio);
    }
}

void fast_espnow_set_configured_peer_ex(const uint8_t peer_mac[6], bool from_nvs) {
    if (!peer_mac) return;
    portENTER_CRITICAL(&s_rcfg_mux);
    memcpy(s_rcfg_peer_mac, peer_mac, 6);
    s_rcfg_has_peer = true;
    s_rcfg_peer_from_nvs = from_nvs;
    portEXIT_CRITICAL(&s_rcfg_mux);
}

void fast_espnow_set_configured_peer(const uint8_t peer_mac[6]) {
    fast_espnow_set_configured_peer_ex(peer_mac, true);
}

static void fast_espnow_set_linked_peer(const uint8_t peer_mac[6], bool linked) {
    portENTER_CRITICAL(&s_rcfg_mux);
    if (linked && peer_mac) {
        memcpy(s_rcfg_linked_mac, peer_mac, 6);
        s_rcfg_has_linked = true;
        memcpy(s_rcfg_bonded_mac, peer_mac, 6);
        s_rcfg_has_bonded = true;
    } else {
        s_rcfg_has_linked = false;
    }
    portEXIT_CRITICAL(&s_rcfg_mux);
}

static bool fast_espnow_resolve_rcfg_peer(uint8_t out_mac[6]) {
    uint8_t cfg_mac[6];
    uint8_t linked_mac[6];
    uint8_t bonded_mac[6];
    bool has_cfg = false;
    bool from_nvs = false;
    bool is_linked = false;
    bool has_bonded = false;
    bool is_tx = false;

    portENTER_CRITICAL(&s_rcfg_mux);
    memcpy(cfg_mac, s_rcfg_peer_mac, 6);
    has_cfg = s_rcfg_has_peer;
    from_nvs = s_rcfg_peer_from_nvs;
    memcpy(linked_mac, s_rcfg_linked_mac, 6);
    is_linked = s_rcfg_has_linked;
    memcpy(bonded_mac, s_rcfg_bonded_mac, 6);
    has_bonded = s_rcfg_has_bonded;
    is_tx = s_rcfg_is_tx;
    portEXIT_CRITICAL(&s_rcfg_mux);

    if (is_tx) {
        if (!has_cfg) return false;
        if (out_mac) memcpy(out_mac, cfg_mac, 6);
        return true;
    }
    return remote_cfg_resolve_rx_peer_ex(cfg_mac, has_cfg, from_nvs,
                                         linked_mac, is_linked,
                                         bonded_mac, has_bonded, out_mac);
}

static uint8_t rcfg_current_channel(void) {
    uint8_t ch = 0U;
    wifi_second_chan_t sec = WIFI_SECOND_CHAN_NONE;
    if (esp_wifi_get_channel(&ch, &sec) == ESP_OK && ch >= 1U && ch <= 13U) {
        return ch;
    }
    return FAST_ESPNOW_RENDEZVOUS_CH;
}

static void rcfg_on_rx_frame(const uint8_t *src_mac, const uint8_t *data, int len) {
    if (!data || len < 6) return;
    uint8_t msg_type = data[5];
    if (msg_type == (uint8_t)REMOTE_CFG_MSG_ACK) {
        remote_cfg_ack_t ack;
        if (remote_cfg_decode_ack_ex(data, (size_t)len, &s_rcfg_auth, s_rcfg_exp_nonce, &ack)) {
            portENTER_CRITICAL(&s_rcfg_mux);
            s_rcfg_last_ack = ack;
            s_rcfg_got_ack = true;
            portEXIT_CRITICAL(&s_rcfg_mux);
        }
        return;
    }
    if (msg_type == (uint8_t)REMOTE_CFG_MSG_REQ && len >= (int)sizeof(remote_cfg_req_t)) {
        size_t copy_len = ((size_t)len > sizeof(s_rcfg_req_buf)) ? sizeof(s_rcfg_req_buf) : (size_t)len;
        portENTER_CRITICAL(&s_rcfg_mux);
        if (!s_rcfg_req_pending) {
            if (src_mac) {
                memcpy(s_rcfg_req_src, src_mac, 6);
            } else {
                memset(s_rcfg_req_src, 0, 6);
            }
            memcpy(s_rcfg_req_buf, data, copy_len);
            s_rcfg_req_len = (int)copy_len;
            s_rcfg_req_pending = true;
        }
        portEXIT_CRITICAL(&s_rcfg_mux);
        if (s_rcfg_worker_task) {
            xTaskNotifyGive(s_rcfg_worker_task);
        }
    }
}

static void rcfg_worker_task(void *arg) {
    (void)arg;
    while (1) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(200));

        uint8_t src_mac[6];
        uint8_t buf[sizeof(remote_cfg_auth_req_t)];
        int len = 0;
        bool has_req = false;
        uint8_t cfg_peer[6];
        bool has_cfg_peer = false;

        portENTER_CRITICAL(&s_rcfg_mux);
        if (s_rcfg_req_pending) {
            memcpy(src_mac, s_rcfg_req_src, 6);
            memcpy(buf, s_rcfg_req_buf, sizeof(buf));
            len = s_rcfg_req_len;
            s_rcfg_req_pending = false;
            has_req = true;
        }
        portEXIT_CRITICAL(&s_rcfg_mux);

        if (!has_req) continue;
        has_cfg_peer = fast_espnow_resolve_rcfg_peer(cfg_peer);

        remote_cfg_req_t req;
        uint64_t req_nonce = 0U;
        if (!remote_cfg_decode_req_ex(buf, (size_t)len, &s_rcfg_auth, &req, &req_nonce)) {
            ESP_LOGW(TAG, "Remote cfg: invalid/unauth/replayed request dropped");
            continue;
        }

        if (!remote_cfg_peer_mac_allowed(src_mac, cfg_peer, has_cfg_peer)) {
            char src_s[18], exp_s[18];
            rt_cfg_format_mac(src_mac, src_s);
            rt_cfg_format_mac(cfg_peer, exp_s);
            ESP_LOGW(TAG, "Remote cfg REJECTED (untrusted src=%s, configured peer=%s; set with 'peer <MAC>')",
                     src_s, has_cfg_peer ? exp_s : "(none)");
            continue;
        }

        bool kconfig_is_tx = false;
#if !CONFIG_BENCH_ROLE_AP
        kconfig_is_tx = true;
#endif
        remote_cfg_status_t st = REMOTE_CFG_STATUS_OK;
        bool will_reboot = false;
        bool will_sleep_now = false;
        uint16_t sleep_now_arg = 0U;

        fast_espnow_note_idle_activity(esp_timer_get_time());

        if (req.op == (uint8_t)REMOTE_CFG_OP_SET_CHAN) {
            if (rt_cfg_save_fixed_ch((uint8_t)req.arg0) == ESP_OK) {
                will_reboot = true;
                char ch_s[8];
                ESP_LOGI(TAG, "Remote cfg: saved chan=%s to NVS (will reboot after ACK)",
                         rt_cfg_format_ch((uint8_t)req.arg0, ch_s, sizeof(ch_s)));
            } else {
                st = REMOTE_CFG_STATUS_ERR_NVS;
            }
        } else if (req.op == (uint8_t)REMOTE_CFG_OP_SET_ROLE) {
            rt_cfg_role_t new_role = (req.arg0 == 1U) ? RT_CFG_ROLE_TX : RT_CFG_ROLE_RX;
            if (rt_cfg_save_bench_role(new_role) == ESP_OK) {
                will_reboot = true;
                ESP_LOGI(TAG, "Remote cfg: saved role=%s to NVS (will reboot after ACK)",
                         rt_cfg_role_name(new_role));
            } else {
                st = REMOTE_CFG_STATUS_ERR_NVS;
            }
        } else if (req.op == (uint8_t)REMOTE_CFG_OP_SET_SLEEP) {
            if (rt_cfg_save_idle_sleep(req.arg0) == ESP_OK) {
                fast_espnow_on_sleep_cfg_changed(req.arg0);
                if (req.arg0 == 0U) {
                    ESP_LOGI(TAG, "Remote cfg: saved sleep=off to NVS (applied now, no reboot)");
                } else {
                    ESP_LOGI(TAG, "Remote cfg: saved sleep=%us to NVS (applied now, no reboot)",
                             (unsigned)req.arg0);
                }
            } else {
                st = REMOTE_CFG_STATUS_ERR_NVS;
            }
        } else if (req.op == (uint8_t)REMOTE_CFG_OP_SET_APP_MODE) {
#ifdef ESPNOW_UNIFIED_BUILD
            esp_err_t merr = (req.arg0 == REMOTE_CFG_VID_RESET_ARG)
                ? rt_cfg_clear_app_mode()
                : rt_cfg_save_app_mode((uint8_t)req.arg0);
            if (merr == ESP_OK) {
                will_reboot = true;
                ESP_LOGI(TAG, "Remote cfg: saved app_mode=%s to NVS (will reboot after ACK)",
                         (req.arg0 == REMOTE_CFG_VID_RESET_ARG) ? "default" : rt_cfg_app_mode_name((uint8_t)req.arg0));
            } else {
                st = REMOTE_CFG_STATUS_ERR_NVS;
            }
#else
            st = REMOTE_CFG_STATUS_ERR_UNSUP;
#endif
        } else if (req.op == (uint8_t)REMOTE_CFG_OP_REBOOT) {
            will_reboot = true;
            ESP_LOGI(TAG, "Remote cfg: reboot requested (will reboot after ACK)");
        } else if (req.op == (uint8_t)REMOTE_CFG_OP_SLEEP_NOW) {
            will_sleep_now = true;
            sleep_now_arg = req.arg0;
            ESP_LOGI(TAG, "Remote cfg: immediate deep sleep requested (arg=%u, will sleep after ACK)", (unsigned)req.arg0);
        } else if (req.op != (uint8_t)REMOTE_CFG_OP_SHOW) {
            st = REMOTE_CFG_STATUS_ERR_UNSUP;
        }

        bool ch_from_nvs = false;
        bool role_from_nvs = false;
        bool sleep_from_nvs = false;
        uint8_t next_ch = rt_cfg_load_fixed_ch((uint8_t)CONFIG_FIXED_CHANNEL, &ch_from_nvs);
        rt_cfg_role_t next_role = rt_cfg_load_bench_role(kconfig_is_tx, &role_from_nvs);
        uint16_t sleep_timeout_s = rt_cfg_load_idle_sleep(IDLE_SLEEP_TIMEOUT_DEFAULT_S, &sleep_from_nvs);

        remote_cfg_ack_t ack;
        memset(&ack, 0, sizeof(ack));
        ack.op              = req.op;
        ack.status          = (uint8_t)st;
        ack.seq             = req.seq;
        ack.active_ch       = rcfg_current_channel();
        ack.next_fixed_ch   = next_ch;
        ack.active_role     = s_rcfg_is_tx ? (uint8_t)RT_CFG_ROLE_TX : (uint8_t)RT_CFG_ROLE_RX;
        ack.next_role       = (uint8_t)next_role;
        if (has_cfg_peer) {
            memcpy(ack.peer_mac, cfg_peer, 6);
            ack.flags |= REMOTE_CFG_FLAG_PEER_SET;
        }
        if (ch_from_nvs)    ack.flags |= REMOTE_CFG_FLAG_CH_NVS;
        if (role_from_nvs)  ack.flags |= REMOTE_CFG_FLAG_ROLE_NVS;
        if (sleep_from_nvs) ack.flags |= REMOTE_CFG_FLAG_SLEEP_NVS;
        ack.will_reboot     = will_reboot ? 1U : 0U;
        ack.uptime_ms       = (uint32_t)(esp_timer_get_time() / 1000LL);
        ack.sleep_timeout_s = sleep_timeout_s;

        uint8_t ack_wire[sizeof(remote_cfg_auth_ack_t)];
        size_t ack_len = (s_rcfg_auth.enabled && req_nonce != 0U)
            ? remote_cfg_encode_auth_ack(ack_wire, sizeof(ack_wire), &ack, req_nonce, s_rcfg_auth.psk)
            : remote_cfg_encode_ack(ack_wire, sizeof(ack_wire), &ack);
        if (ack_len > 0U) {
            bool paused_tx = false;
            if (s_rcfg_is_tx && !atomic_load_explicit(&s_rcfg_tx_busy, memory_order_acquire)) {
                atomic_store_explicit(&s_rcfg_tx_busy, true, memory_order_release);
                paused_tx = true;
                vTaskDelay(pdMS_TO_TICKS(25));
            }
            uint8_t cur_ch = rcfg_current_channel();
            add_or_update_peer(src_mac, cur_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
            espnow_mega_send(src_mac, ack_wire, ack_len);
            vTaskDelay(pdMS_TO_TICKS(25));
            if (paused_tx && !will_reboot && !will_sleep_now) {
                atomic_store_explicit(&s_rcfg_tx_busy, false, memory_order_release);
            }
        }

        if (will_reboot && st == REMOTE_CFG_STATUS_OK) {
            ESP_LOGI(TAG, "Remote cfg: rebooting now to apply changes...");
            vTaskDelay(pdMS_TO_TICKS(250));
            esp_restart();
        }
        if (will_sleep_now && st == REMOTE_CFG_STATUS_OK) {
            uint32_t sec = idle_sleep_resolve_now_sec(sleep_now_arg, sleep_timeout_s);
            ESP_LOGI(TAG, "Remote cfg: entering immediate deep sleep for %lus after ACK...", (unsigned long)sec);
            vTaskDelay(pdMS_TO_TICKS(150));
            fast_espnow_sleep_now_cb(sec);
        }
    }
}

static void rcfg_ensure_worker_started(bool is_tx) {
    s_rcfg_is_tx = is_tx;
    if (!s_rcfg_worker_task) {
        (void)rt_cfg_init_auth_from_kconfig(&s_rcfg_auth);
        BaseType_t rc_rcfg = xTaskCreate(rcfg_worker_task, "rcfg_rx", 4096, NULL, 4, &s_rcfg_worker_task);
        if (rc_rcfg != pdPASS) {
            s_rcfg_worker_task = NULL;
            ESP_LOGE(TAG, "FATAL: rcfg_rx task create failed (rc=%d, free=%lu B, largest_8bit=%lu B)",
                     (int)rc_rcfg, (unsigned long)esp_get_free_heap_size(),
                     (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        }
    }
}

static esp_err_t fast_espnow_remote_cfg_cmd(uint8_t op, uint16_t arg0) {
    uint8_t dst_mac[6];
    bool has_peer = fast_espnow_resolve_rcfg_peer(dst_mac);

    if (!has_peer) {
        rt_cfg_console_reply_ext('W', "Remote cfg: no configured/linked peer MAC (use 'peer <AA:BB:CC:DD:EE:FF>' + 'reboot')");
        return ESP_ERR_INVALID_STATE;
    }

    uint32_t seq = s_rcfg_seq++;
    if (s_rcfg_seq == 0U) s_rcfg_seq = 1U;
    uint8_t wire[sizeof(remote_cfg_auth_req_t)];
    size_t wire_len;
    if (s_rcfg_auth.enabled) {
        uint64_t nonce = mega_auth_next_nonce(&s_rcfg_auth);
        s_rcfg_exp_nonce = nonce;
        wire_len = remote_cfg_encode_auth_req(wire, sizeof(wire), (remote_cfg_op_t)op, arg0, seq,
                                              nonce, s_rcfg_auth.psk);
    } else {
        s_rcfg_exp_nonce = 0U;
        wire_len = remote_cfg_encode_req(wire, sizeof(wire), (remote_cfg_op_t)op, arg0, seq);
    }
    if (wire_len == 0U) {
        rt_cfg_console_reply_ext('E', "Remote cfg: invalid op=%u arg=%u", (unsigned)op, (unsigned)arg0);
        return ESP_ERR_INVALID_ARG;
    }

    if (s_rcfg_is_tx) {
        atomic_store_explicit(&s_rcfg_tx_busy, true, memory_order_release);
        vTaskDelay(pdMS_TO_TICKS(25));
    }

    uint8_t cur_ch = FAST_ESPNOW_RENDEZVOUS_CH;
    wifi_second_chan_t cur_sec = WIFI_SECOND_CHAN_NONE;
    wifi_bandwidth_t cur_bw = WIFI_BW40;
    if (esp_wifi_get_channel(&cur_ch, &cur_sec) != ESP_OK || cur_ch < 1U || cur_ch > 13U) {
        cur_ch = FAST_ESPNOW_RENDEZVOUS_CH;
        cur_sec = WIFI_SECOND_CHAN_BELOW;
    }
    (void)esp_wifi_get_bandwidth(WIFI_IF_STA, &cur_bw);
    add_or_update_peer(dst_mac, cur_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);

    remote_cfg_ack_t ack;
    memset(&ack, 0, sizeof(ack));
    bool got = false;
    int primary_attempts = (cur_ch != FAST_ESPNOW_RENDEZVOUS_CH) ? 3 : 5;

    for (int attempt = 0; attempt < primary_attempts && !got; attempt++) {
        portENTER_CRITICAL(&s_rcfg_mux);
        s_rcfg_got_ack = false;
        portEXIT_CRITICAL(&s_rcfg_mux);

        esp_err_t serr = espnow_mega_send(dst_mac, wire, wire_len);
        if (serr != ESP_OK) {
            rt_cfg_console_reply_ext('W', "Remote cfg '%s' send err=%s (attempt %d/%d)",
                                     remote_cfg_op_name((remote_cfg_op_t)op), esp_err_to_name(serr),
                                     attempt + 1, primary_attempts);
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        for (int w = 0; w < 25; w++) {
            vTaskDelay(pdMS_TO_TICKS(10));
            portENTER_CRITICAL(&s_rcfg_mux);
            if (s_rcfg_got_ack && s_rcfg_last_ack.seq == seq) {
                ack = s_rcfg_last_ack;
                s_rcfg_got_ack = false;
                got = true;
            }
            portEXIT_CRITICAL(&s_rcfg_mux);
            if (got) break;
        }
    }

    if (remote_cfg_should_try_rendezvous(cur_ch, FAST_ESPNOW_RENDEZVOUS_CH, got)) {
        /* Fallback to Rendezvous Ch 11 in case peer rebooted or is waiting in another unified mode */
        esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW40);
        esp_wifi_set_channel(FAST_ESPNOW_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);
        add_or_update_peer(dst_mac, FAST_ESPNOW_RENDEZVOUS_CH, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
        for (int attempt = 0; attempt < 3 && !got; attempt++) {
            portENTER_CRITICAL(&s_rcfg_mux);
            s_rcfg_got_ack = false;
            portEXIT_CRITICAL(&s_rcfg_mux);
            if (espnow_mega_send(dst_mac, wire, wire_len) != ESP_OK) {
                vTaskDelay(pdMS_TO_TICKS(50));
                continue;
            }
            for (int w = 0; w < 25; w++) {
                vTaskDelay(pdMS_TO_TICKS(10));
                portENTER_CRITICAL(&s_rcfg_mux);
                if (s_rcfg_got_ack && s_rcfg_last_ack.seq == seq) {
                    ack = s_rcfg_last_ack;
                    s_rcfg_got_ack = false;
                    got = true;
                }
                portEXIT_CRITICAL(&s_rcfg_mux);
                if (got) break;
            }
        }
        esp_wifi_set_bandwidth(WIFI_IF_STA, cur_bw);
        esp_wifi_set_channel(cur_ch, cur_sec);
        add_or_update_peer(dst_mac, cur_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
    }

    if (s_rcfg_is_tx) {
        atomic_store_explicit(&s_rcfg_tx_busy, false, memory_order_release);
    }

    if (!got) {
        char dst_s[18];
        rt_cfg_format_mac(dst_mac, dst_s);
        rt_cfg_console_reply_ext('W', "Remote cfg '%s' TIMEOUT (peer=%s ch=%u%s)",
                                 remote_cfg_op_name((remote_cfg_op_t)op), dst_s, (unsigned)cur_ch,
                                 (cur_ch != FAST_ESPNOW_RENDEZVOUS_CH) ? "+ch11" : "");
        return ESP_ERR_TIMEOUT;
    }

    char next_ch_s[8], peer_s[18];
    rt_cfg_format_ch(ack.next_fixed_ch, next_ch_s, sizeof(next_ch_s));
    if (ack.flags & REMOTE_CFG_FLAG_PEER_SET) {
        rt_cfg_format_mac(ack.peer_mac, peer_s);
    } else {
        snprintf(peer_s, sizeof(peer_s), "(none)");
    }
    char sleep_s[16];
    if (ack.sleep_timeout_s == 0U) {
        snprintf(sleep_s, sizeof(sleep_s), "off");
    } else {
        snprintf(sleep_s, sizeof(sleep_s), "%us", (unsigned)ack.sleep_timeout_s);
    }
    rt_cfg_console_reply_ext('I', "Remote ACK [%s]: status=%s | ch: active=%u next=%s(%s) | role: active=%s next=%s(%s) | sleep=%s(%s) | peer=%s | uptime=%lu.%03lus%s",
                             remote_cfg_op_name((remote_cfg_op_t)ack.op),
                             remote_cfg_status_name((remote_cfg_status_t)ack.status),
                             (unsigned)ack.active_ch, next_ch_s, (ack.flags & REMOTE_CFG_FLAG_CH_NVS) ? "nvs" : "kconfig",
                             rt_cfg_role_name((rt_cfg_role_t)ack.active_role),
                             rt_cfg_role_name((rt_cfg_role_t)ack.next_role),
                             (ack.flags & REMOTE_CFG_FLAG_ROLE_NVS) ? "nvs" : "kconfig",
                             sleep_s, (ack.flags & REMOTE_CFG_FLAG_SLEEP_NVS) ? "nvs" : "default",
                             peer_s,
                             (unsigned long)(ack.uptime_ms / 1000U), (unsigned long)(ack.uptime_ms % 1000U),
                             ack.will_reboot ? " | REBOOTING" : "");
    return (ack.status == (uint8_t)REMOTE_CFG_STATUS_OK) ? ESP_OK : ESP_FAIL;
}

static bool bench_ota_get_peer_mac(uint8_t out_mac[6]) {
    return fast_espnow_resolve_rcfg_peer(out_mac);
}

static uint8_t bench_ota_get_channel(void) {
    return rcfg_current_channel();
}

static atomic_int s_bench_tx_rung = -1;

static portMUX_TYPE s_rx_pong_mux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_rx_fb_trig_mux = portMUX_INITIALIZER_UNLOCKED;

static inline void rx_set_last_rx_us(int64_t ts_us) {
    portENTER_CRITICAL(&s_rx_stats_mux);
    if (ts_us > s_rx.last_rx_us) {
        s_rx.last_rx_us = ts_us;
    }
    portEXIT_CRITICAL(&s_rx_stats_mux);
}

static inline int64_t rx_get_last_rx_us(void) {
    portENTER_CRITICAL(&s_rx_stats_mux);
    int64_t ts = s_rx.last_rx_us;
    portEXIT_CRITICAL(&s_rx_stats_mux);
    return ts;
}

static void bench_ota_on_activity(void) {
    int64_t now = esp_timer_get_time();
    rx_set_last_rx_us(now);
    fast_espnow_note_idle_activity(now);
}

static void bench_ota_restore_peer_rate(void) {
    int r = atomic_load_explicit(&s_bench_tx_rung, memory_order_acquire);
    if (r >= 0 && r < RATE_CTRL_LADDER_LEN) {
        uint8_t mac[6];
        if (bench_ota_get_peer_mac(mac)) {
            set_peer_rate_only(mac, s_phy_ladder[r].mode, s_phy_ladder[r].rate);
        }
    }
}

static void rx_request_fec_reset(void) {
    if (s_rx.fec_task != NULL && s_rx.fec_ring != NULL) {
        atomic_fetch_add_explicit(&s_rx.fec_ring_gen, 1U, memory_order_release);
        xTaskNotifyGive(s_rx.fec_task);
    } else {
        atomic_fetch_add_explicit(&s_rx.fec_cb_busy, 1U, memory_order_seq_cst);
        if (!atomic_load_explicit(&s_rx.fec_ota_paused, memory_order_seq_cst) &&
            s_rx.fec_rx != NULL) {
            bench_fec_rx_reset(s_rx.fec_rx);
        }
        atomic_fetch_sub_explicit(&s_rx.fec_cb_busy, 1U, memory_order_release);
    }
}

static void rx_apply_fec_ev(const bench_fec_rx_ev_t *ev, int64_t ts_us, int rssi, int nf, uint32_t cwb) {
    portENTER_CRITICAL(&s_rx_stats_mux);
    s_rx.rx_bytes     += ev->data_bytes_delivered;
    s_rx.rx_pkts      += ev->data_pkts_delivered;
    s_rx.rx_fec_recov += ev->fec_recovered;
    s_rx.rx_drops     += ev->unrecovered_drops;
    if (ev->max_burst_drop > s_rx.max_burst_drop) {
        s_rx.max_burst_drop = ev->max_burst_drop;
    }
    if (ts_us > s_rx.last_rx_us) {
        s_rx.last_rx_us = ts_us;
    }
    portEXIT_CRITICAL(&s_rx_stats_mux);
    if (ev->unrecovered_drops > 0U) {
        portENTER_CRITICAL(&s_rx_fb_trig_mux);
        bool wake_fb = rx_fb_trig_on_loss(&s_rx.fb_trig, ev->unrecovered_drops, ev->max_burst_drop);
        portEXIT_CRITICAL(&s_rx_fb_trig_mux);
        if (wake_fb && s_rx.ctrl_task) {
            xTaskNotifyGive(s_rx.ctrl_task);
        }
    }
    s_rx.last_rssi  = rssi;
    s_rx.last_nf    = nf;
#if !SOC_WIFI_HE_SUPPORT
    s_rx.last_cwb   = cwb;
#else
    (void)cwb;
#endif
}

static void rx_flush_fec_slots_locked(void) {
    if (s_rx.fec_rx != NULL && s_rx.fec_rx->has_started) {
        bench_fec_rx_ev_t fl = {0};
        bench_fec_rx_flush_all(s_rx.fec_rx, &fl);
        portENTER_CRITICAL(&s_rx_stats_mux);
        s_rx.rx_bytes     += fl.data_bytes_delivered;
        s_rx.rx_pkts      += fl.data_pkts_delivered;
        s_rx.rx_fec_recov += fl.fec_recovered;
        s_rx.rx_drops     += fl.unrecovered_drops;
        if (fl.max_burst_drop > s_rx.max_burst_drop) {
            s_rx.max_burst_drop = fl.max_burst_drop;
        }
        portEXIT_CRITICAL(&s_rx_stats_mux);
        s_rx.fec_rx->has_started = false;
    }
}

static uint32_t rx_alloc_fec_ring(size_t *out_bytes) {
    uint32_t alloc_cap = 0U;
    size_t ring_bytes = 0U;
    for (uint32_t cap = RX_FEC_DEFER_RING_CAP; cap >= 8U; cap >>= 1U) {
        s_rx.fec_ring = heap_caps_calloc(cap, sizeof(rx_fec_defer_item_t),
                                         MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (s_rx.fec_ring) {
            alloc_cap = cap;
            ring_bytes = (size_t)cap * sizeof(rx_fec_defer_item_t);
            break;
        }
    }
    if (!s_rx.fec_ring) {
        s_rx.fec_ring = calloc(8U, sizeof(rx_fec_defer_item_t));
        if (s_rx.fec_ring) {
            alloc_cap = 8U;
            ring_bytes = 8U * sizeof(rx_fec_defer_item_t);
        }
    }
    s_rx.fec_ring_cap = alloc_cap;
    if (out_bytes) {
        *out_bytes = ring_bytes;
    }
    return alloc_cap;
}

static void bench_rx_ota_release_buf(void) {
    uint32_t pause_gen = atomic_fetch_add_explicit(&s_rx.fec_ring_gen, 1U, memory_order_seq_cst) + 1U;
    atomic_store_explicit(&s_rx.fec_ota_paused, true, memory_order_seq_cst);
    if (s_rx.fec_task != NULL) {
        xTaskNotifyGive(s_rx.fec_task);
    }
    bool quiesced = false;
    for (int i = 0; i < 50; i++) {
        bool cb_idle = (atomic_load_explicit(&s_rx.fec_cb_busy, memory_order_seq_cst) == 0U);
        bool worker_idle = (s_rx.fec_task == NULL) ||
                           (atomic_load_explicit(&s_rx.fec_worker_paused_gen, memory_order_acquire) == pause_gen);
        if (cb_idle && worker_idle) {
            quiesced = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (!quiesced) {
        ESP_LOGW(TAG, "OTA release: FEC quiesce timeout (cb_busy=%lu, pgen=%lu/%lu); keeping buffers",
                 (unsigned long)atomic_load_explicit(&s_rx.fec_cb_busy, memory_order_relaxed),
                 (unsigned long)atomic_load_explicit(&s_rx.fec_worker_paused_gen, memory_order_relaxed),
                 (unsigned long)pause_gen);
        return;
    }
    free(s_rx.fec_ring);
    s_rx.fec_ring = NULL;
    s_rx.fec_ring_cap = 0U;
    free(s_rx.fec_rx);
    s_rx.fec_rx = NULL;
    ESP_LOGI(TAG, "OTA release: freed RX FEC ring/state (int_largest=%lu B)",
             (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
}

static void bench_rx_ota_restore_buf(void) {
    if (!atomic_load_explicit(&s_rx.fec_ota_paused, memory_order_acquire)) {
        return; /* Guard against stray/duplicate OTA_ABORT when buffers are active */
    }
    if (!s_rx.fec_rx) {
        s_rx.fec_rx = calloc(1, sizeof(bench_fec_rx_t));
        if (!s_rx.fec_rx) {
            ESP_LOGW(TAG, "OTA restore: bench_fec_rx_t alloc failed (free=%lu, int_largest=%lu B); FEC RX disabled",
                     (unsigned long)esp_get_free_heap_size(),
                     (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        }
    }
    if (s_rx.fec_rx != NULL && s_rx.fec_task != NULL && s_rx.fec_ring == NULL) {
        size_t ring_bytes = 0U;
        uint32_t alloc_cap = rx_alloc_fec_ring(&ring_bytes);
        if (alloc_cap > 0U) {
            ESP_LOGI(TAG, "OTA restore: RX defer ring %u slots (%lu B, int_largest=%lu B)",
                     (unsigned)alloc_cap, (unsigned long)ring_bytes,
                     (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        } else {
            ESP_LOGW(TAG, "OTA restore: RX defer ring alloc failed (int_largest=%lu B); falling back to sync FEC RX",
                     (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        }
    }
    atomic_store_explicit(&s_rx.fec_ring_head, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_rx.fec_ring_tail, 0U, memory_order_relaxed);
    atomic_store_explicit(&s_rx.fec_session_open, false, memory_order_relaxed);
    atomic_store_explicit(&s_rx.fec_flush_fallback, false, memory_order_relaxed);
    atomic_fetch_add_explicit(&s_rx.fec_ring_gen, 1U, memory_order_release);
    atomic_store_explicit(&s_rx.fec_ota_paused, false, memory_order_release);
    if (s_rx.fec_task != NULL) {
        xTaskNotifyGive(s_rx.fec_task);
    }
}

static void rx_fec_worker_task(void *arg) {
    (void)arg;
    uint32_t local_gen = atomic_load_explicit(&s_rx.fec_ring_gen, memory_order_acquire);
    while (1) {
        if (atomic_load_explicit(&s_rx.fec_ota_paused, memory_order_acquire)) {
            uint32_t pgen = atomic_load_explicit(&s_rx.fec_ring_gen, memory_order_acquire);
            atomic_store_explicit(&s_rx.fec_worker_paused_gen, pgen, memory_order_release);
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
            continue;
        }
        if (s_rx.fec_ring == NULL) {
            /* Degraded sync-fallback mode after OTA restore ring-alloc failure: do not touch fec_rx */
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
            continue;
        }

        bool did_work = false;
        uint32_t gen = atomic_load_explicit(&s_rx.fec_ring_gen, memory_order_acquire);
        if (gen != local_gen) {
            uint32_t head = atomic_load_explicit(&s_rx.fec_ring_head, memory_order_acquire);
            atomic_store_explicit(&s_rx.fec_ring_tail, head, memory_order_release);
            atomic_store_explicit(&s_rx.fec_session_open, false, memory_order_release);
            atomic_store_explicit(&s_rx.fec_flush_fallback, false, memory_order_release);
            if (s_rx.fec_rx != NULL) {
                bench_fec_rx_reset(s_rx.fec_rx);
            }
            local_gen = gen;
            did_work = true;
        }

        while (1) {
            uint32_t cur_gen = atomic_load_explicit(&s_rx.fec_ring_gen, memory_order_acquire);
            if (cur_gen != local_gen) {
                break;
            }
            uint32_t head = atomic_load_explicit(&s_rx.fec_ring_head, memory_order_acquire);
            uint32_t tail = atomic_load_explicit(&s_rx.fec_ring_tail, memory_order_relaxed);
            if (tail == head) {
                break;
            }
            const rx_fec_defer_item_t *slot = &s_rx.fec_ring[tail & (s_rx.fec_ring_cap - 1U)];
            uint16_t slen = slot->len;
            if (slen == 0U) {
                /* Ordered FIFO flush sentinel emitted on FEC -> raw (M=0) transition */
                atomic_store_explicit(&s_rx.fec_ring_tail, tail + 1U, memory_order_release);
                rx_flush_fec_slots_locked();
                did_work = true;
                continue;
            }
            bench_fec_rx_ev_t ev;
            bool ok = (s_rx.fec_rx != NULL) &&
                      bench_fec_rx_on_pkt(s_rx.fec_rx, slot->data, (size_t)slen, &ev);
            int64_t ts_us = slot->ts_us;
            int rssi = slot->rssi;
            int nf = slot->nf;
            uint32_t cwb = slot->cwb;
            atomic_store_explicit(&s_rx.fec_ring_tail, tail + 1U, memory_order_release);
            if (ok) {
                rx_apply_fec_ev(&ev, ts_us, rssi, nf, cwb);
            }
            did_work = true;
        }

        /* Fallback flush only after draining all queued FEC items if sentinel couldn't fit */
        if (atomic_exchange_explicit(&s_rx.fec_flush_fallback, false, memory_order_acq_rel)) {
            rx_flush_fec_slots_locked();
            did_work = true;
        }

        if (!did_work) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
        }
    }
}

static void rx_espnow_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    int64_t now = esp_timer_get_time();
    if (len > (int)sizeof(bench_fec_hdr_t)) {
        uint32_t magic = 0;
        memcpy(&magic, data, sizeof(magic));
        if (magic == BENCH_FEC_MAGIC) {
            atomic_fetch_add_explicit(&s_rx.fec_cb_busy, 1U, memory_order_seq_cst);
            if (!atomic_load_explicit(&s_rx.fec_ota_paused, memory_order_seq_cst) &&
                s_rx.fec_rx != NULL) {
                int rssi = (info && info->rx_ctrl) ? info->rx_ctrl->rssi : s_rx.last_rssi;
                int nf   = (info && info->rx_ctrl) ? info->rx_ctrl->noise_floor : s_rx.last_nf;
#if !SOC_WIFI_HE_SUPPORT
                uint32_t cwb = (info && info->rx_ctrl) ? (uint32_t)info->rx_ctrl->cwb : s_rx.last_cwb;
#else
                uint32_t cwb = 0U;
#endif
                if (s_rx.fec_task != NULL && s_rx.fec_ring != NULL && len <= (int)ESP_NOW_MAX_DATA_LEN_V2) {
                    uint32_t head = atomic_load_explicit(&s_rx.fec_ring_head, memory_order_relaxed);
                    uint32_t tail = atomic_load_explicit(&s_rx.fec_ring_tail, memory_order_acquire);
                    if ((head - tail) < s_rx.fec_ring_cap) {
                        rx_fec_defer_item_t *slot = &s_rx.fec_ring[head & (s_rx.fec_ring_cap - 1U)];
                        slot->ts_us = now;
                        slot->rssi  = rssi;
                        slot->nf    = nf;
                        slot->cwb   = cwb;
                        slot->len   = (uint16_t)len;
                        memcpy(slot->data, data, (size_t)len);
                        atomic_store_explicit(&s_rx.fec_session_open, true, memory_order_release);
                        atomic_store_explicit(&s_rx.fec_ring_head, head + 1U, memory_order_release);
                        rx_set_last_rx_us(now);
                        xTaskNotifyGive(s_rx.fec_task);
                    } else {
                        atomic_fetch_add_explicit(&s_rx.fec_defer_drops, 1U, memory_order_relaxed);
                        rx_set_last_rx_us(now);
                    }
                    atomic_fetch_sub_explicit(&s_rx.fec_cb_busy, 1U, memory_order_release);
                    return;
                }
                /* Synchronous fallback if deferred ring/task could not be allocated */
                bench_fec_rx_ev_t ev;
                if (bench_fec_rx_on_pkt(s_rx.fec_rx, data, (size_t)len, &ev)) {
                    rx_apply_fec_ev(&ev, now, rssi, nf, cwb);
                }
                atomic_fetch_sub_explicit(&s_rx.fec_cb_busy, 1U, memory_order_release);
                return;
            }
            atomic_fetch_sub_explicit(&s_rx.fec_cb_busy, 1U, memory_order_release);
            return;
        }
    }
    if (len >= (int)sizeof(fast_data_hdr_t)) {
        const fast_data_hdr_t *dh = (const fast_data_hdr_t *)data;
        if (dh->magic == FAST_ESPNOW_DATA_MAGIC) {
            /* If TX just transitioned from FEC -> M=0 bypass, enqueue one ordered flush sentinel */
            atomic_fetch_add_explicit(&s_rx.fec_cb_busy, 1U, memory_order_seq_cst);
            if (!atomic_load_explicit(&s_rx.fec_ota_paused, memory_order_seq_cst)) {
                if (s_rx.fec_task != NULL && s_rx.fec_ring != NULL) {
                    if (atomic_exchange_explicit(&s_rx.fec_session_open, false, memory_order_acq_rel)) {
                        uint32_t head = atomic_load_explicit(&s_rx.fec_ring_head, memory_order_relaxed);
                        uint32_t tail = atomic_load_explicit(&s_rx.fec_ring_tail, memory_order_acquire);
                        if ((head - tail) < s_rx.fec_ring_cap) {
                            rx_fec_defer_item_t *slot = &s_rx.fec_ring[head & (s_rx.fec_ring_cap - 1U)];
                            slot->len = 0U;
                            atomic_store_explicit(&s_rx.fec_ring_head, head + 1U, memory_order_release);
                        } else {
                            atomic_store_explicit(&s_rx.fec_flush_fallback, true, memory_order_release);
                        }
                        xTaskNotifyGive(s_rx.fec_task);
                    }
                } else if (s_rx.fec_rx != NULL) {
                    rx_flush_fec_slots_locked();
                }
            }
            atomic_fetch_sub_explicit(&s_rx.fec_cb_busy, 1U, memory_order_release);
            uint32_t seq = dh->seq;
            uint32_t gap = 0U;
            portENTER_CRITICAL(&s_rx_stats_mux);
            if (s_rx.rx_pkts > 0 && seq > s_rx.expected_seq) {
                gap = seq - s_rx.expected_seq;
                s_rx.rx_drops += gap;
                uint8_t b = gap > 255 ? 255 : (uint8_t)gap;
                if (b > s_rx.max_burst_drop) {
                    s_rx.max_burst_drop = b;
                }
            }
            s_rx.expected_seq = seq + 1;
            s_rx.rx_bytes += (uint64_t)(len - sizeof(fast_data_hdr_t));
            s_rx.rx_pkts++;
            if (now > s_rx.last_rx_us) {
                s_rx.last_rx_us = now;
            }
            portEXIT_CRITICAL(&s_rx_stats_mux);
            if (gap > 0U) {
                portENTER_CRITICAL(&s_rx_fb_trig_mux);
                bool wake_fb = rx_fb_trig_on_loss(&s_rx.fb_trig, gap, gap);
                portEXIT_CRITICAL(&s_rx_fb_trig_mux);
                if (wake_fb && s_rx.ctrl_task) {
                    xTaskNotifyGive(s_rx.ctrl_task);
                }
            }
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
        if (rp->magic == FAST_ESPNOW_CTRL_MAGIC && rp->msg_type == FAST_MSG_RTT_PING &&
            s_rx.linked && info && memcmp(info->src_addr, s_rx.peer_mac, 6) == 0) {
            rx_set_last_rx_us(now);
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

    if (len >= 8) {
        uint32_t m = 0U;
        memcpy(&m, data, sizeof(m));
        if (m == REMOTE_CFG_MAGIC) {
            rx_set_last_rx_us(now);
            const uint8_t *src = (info && info->src_addr) ? info->src_addr : s_rx.peer_mac;
            rcfg_on_rx_frame(src, data, len);
            return;
        }
        if (m == ESPNOW_OTA_MAGIC) {
            /* Keep RX link watchdog alive during OTA (bench data frames are paused during OTA) */
            rx_set_last_rx_us(now);
            const uint8_t *src = (info && info->src_addr) ? info->src_addr : s_rx.peer_mac;
            (void)ota_service_on_rx_frame(src, data, len);
            return;
        }
    }

    if (len >= (int)FAST_CTRL_PKT_MIN_LEN) {
        fast_ctrl_pkt_t ctrl_buf;
        memset(&ctrl_buf, 0, sizeof(ctrl_buf));
        memcpy(&ctrl_buf, data, (len < (int)sizeof(ctrl_buf)) ? (size_t)len : sizeof(ctrl_buf));
        const fast_ctrl_pkt_t *cp = &ctrl_buf;
        if (cp->magic == FAST_ESPNOW_CTRL_MAGIC && cp->msg_type == FAST_MSG_HELLO) {
            int8_t rssi = info && info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : -50;
            int8_t nf   = info && info->rx_ctrl ? (int8_t)info->rx_ctrl->noise_floor : -95;
            if (nf == 0) nf = -95;
            int snr = (int)rssi - (int)nf;

            fast_espnow_caps_t local = get_local_caps();
            uint32_t common_caps = local.cap_flags & cp->caps.cap_flags;
            bool allow_ht40 = (common_caps & FAST_CAP_HT40) != 0;

            uint16_t tx_scores[CHAN_SELECT_NUM_CANDS];
            memcpy(tx_scores, cp->ch_scores, sizeof(tx_scores));
#if defined(CONFIG_BENCH_FIXED_RUNG) && (CONFIG_BENCH_FIXED_RUNG >= 0)
            int init_rung = CONFIG_BENCH_FIXED_RUNG;
            if (!allow_ht40 && init_rung > RATE_CTRL_MAX_HT20_RUNG) {
                init_rung = RATE_CTRL_MAX_HT20_RUNG;
            }
#else
            int init_rung = rate_ctrl_choose_initial_rung(snr, allow_ht40);
#endif
            bool use_ht40 = rate_ctrl_rung_is_ht40(init_rung);
            chan_select_result_t ch_res = chan_select_resolve(
                s_rx.fixed_ch, cp->primary_ch,
                tx_scores, s_rx.local_ch_scores, use_ht40);

            memcpy(s_rx.peer_mac, info->src_addr, 6);
            s_rx.peer_caps     = cp->caps;
            s_rx.agreed_ch     = ch_res.primary_ch;
            s_rx.agreed_rung   = (uint8_t)init_rung;
            s_rx.agreed_sec    = (wifi_second_chan_t)ch_res.second_ch;
            s_rx.agreed_bw     = use_ht40 ? WIFI_BW40 : WIFI_BW20;
            s_rx.ch_src        = ch_res.source;
            s_rx.ch_mismatch   = ch_res.fixed_mismatch;
            s_rx.tx_req_ch     = cp->primary_ch;
            tx_tpc_init(&s_rx.tpc, CONFIG_BENCH_MAX_TX_POWER_QDBM, TX_TPC_DEFAULT_ENABLED);
            s_rx.target_tx_pwr = tx_tpc_seed_from_handshake(
                &s_rx.tpc, rssi, (s_rx.agreed_ch == FAST_ESPNOW_RENDEZVOUS_CH), NULL);
            s_rx.last_rssi     = rssi;
            s_rx.last_nf       = nf;
            rx_set_last_rx_us(now);
            s_rx.pending_hop   = true;
            if (s_rx.ctrl_task) {
                xTaskNotifyGive(s_rx.ctrl_task);
            }
        } else if (cp->magic == FAST_ESPNOW_CTRL_MAGIC && cp->msg_type == FAST_MSG_CH_SWITCH &&
                   s_rx.linked && info && memcmp(info->src_addr, s_rx.peer_mac, 6) == 0 &&
                   chan_select_is_valid_jp(cp->primary_ch)) {
            s_rx.switch_ch         = cp->primary_ch;
            s_rx.switch_sec        = (wifi_second_chan_t)cp->second_ch;
            s_rx.switch_bw         = cp->agreed_bw;
            s_rx.switch_rung       = cp->agreed_rung;
            rx_set_last_rx_us(now);
            s_rx.pending_ch_switch = true;
            if (s_rx.ctrl_task) {
                xTaskNotifyGive(s_rx.ctrl_task);
            }
        }
    }
}

static bool rx_is_link_busy(void) {
    return s_rx.linked || s_rx.pending_hop;
}

static void rx_ctrl_task(void *arg) {
    (void)arg;
    s_rx.ctrl_task = xTaskGetCurrentTaskHandle();
    fast_espnow_caps_t local = get_local_caps();
    if (s_rx.fixed_ch > 0U) {
        memset(s_rx.local_ch_scores, 0, sizeof(s_rx.local_ch_scores));
        ESP_LOGI(TAG, "RX fixed channel mode: Ch %u (skipping active scan)", (unsigned)s_rx.fixed_ch);
    } else {
        scan_channel_scores(s_rx.local_ch_scores);
    }
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW40);
    esp_wifi_set_channel(FAST_ESPNOW_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);
    /* Start listen window AFTER scan completes so full listen_s is spent on Rendezvous Ch */
    fast_espnow_reset_idle_window(esp_timer_get_time());
    ESP_LOGI(TAG, "RX started: %s | ESP-NOW v%u (%uB) | caps=0x%lx | Listening on Rendezvous Ch %d",
             chip_model_name(local.chip_model), local.espnow_ver, local.max_mtu,
             (unsigned long)local.cap_flags, FAST_ESPNOW_RENDEZVOUS_CH);

    uint64_t last_bytes = 0;
    uint32_t last_pkts = 0;
    uint32_t last_drops = 0;
    uint32_t last_recov = 0;
    uint32_t last_def_drops = 0;
    uint64_t last_fb_bytes = 0;
    uint32_t last_fb_pkts = 0;
    uint32_t last_fb_drops = 0;
    uint32_t last_fb_recov = 0;
    int64_t  last_fb_us = esp_timer_get_time();
    portENTER_CRITICAL(&s_rx_fb_trig_mux);
    rx_fb_trig_init(&s_rx.fb_trig, 8U, last_fb_us);
    portEXIT_CRITICAL(&s_rx_fb_trig_mux);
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
            memcpy(ack.ch_scores, s_rx.local_ch_scores, sizeof(ack.ch_scores));
            espnow_mega_send(s_rx.peer_mac, (const uint8_t *)&ack, sizeof(ack));
            vTaskDelay(pdMS_TO_TICKS(35)); /* let ACK finish transmitting before channel hop */

            /* Synchronized hop to negotiated channel + bandwidth */
            esp_wifi_set_bandwidth(WIFI_IF_STA, (wifi_bandwidth_t)s_rx.agreed_bw);
            esp_wifi_set_channel(s_rx.agreed_ch, s_rx.agreed_sec);
            add_or_update_peer(s_rx.peer_mac, s_rx.agreed_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);

            portENTER_CRITICAL(&s_rx_stats_mux);
            s_rx.rx_pkts = 0;
            s_rx.rx_bytes = 0;
            s_rx.rx_drops = 0;
            s_rx.rx_fec_recov = 0;
            s_rx.max_burst_drop = 0;
            portEXIT_CRITICAL(&s_rx_stats_mux);
            atomic_store_explicit(&s_rx.fec_defer_drops, 0U, memory_order_relaxed);
            rx_request_fec_reset();
            last_bytes = 0;
            last_pkts = 0;
            last_drops = 0;
            last_recov = 0;
            last_def_drops = 0;
            last_fb_bytes = 0;
            last_fb_pkts = 0;
            last_fb_drops = 0;
            last_fb_recov = 0;
            last_fb_us = esp_timer_get_time();
            portENTER_CRITICAL(&s_rx_fb_trig_mux);
            rx_fb_trig_init(&s_rx.fb_trig, 8U, last_fb_us);
            portEXIT_CRITICAL(&s_rx_fb_trig_mux);
            tx_tpc_apply_handshake(&s_rx.tpc, (int8_t)s_rx.last_rssi,
                                   (s_rx.agreed_ch == FAST_ESPNOW_RENDEZVOUS_CH), TAG, "RX");
            s_rx.target_tx_pwr = tx_tpc_current(&s_rx.tpc);
            s_rx.linked = true;
            simd_ab_metrics_reset_session();
            fast_espnow_set_linked_peer(s_rx.peer_mac, true);
            (void)rt_cfg_save_last_peer_mac(s_rx.peer_mac);
            rx_set_last_rx_us(esp_timer_get_time());

            if (s_rx.ch_mismatch) {
                ESP_LOGW(TAG, "Fixed channel mismatch: TX requested Ch %u, RX fixed Ch %u -> using RX Ch %u",
                         s_rx.tx_req_ch, s_rx.agreed_ch, s_rx.agreed_ch);
            }
            ESP_LOGI(TAG, "LINK NEGOTIATED with %s (v%u, %uB): RSSI=%d dBm (SNR=%d dB) -> Ch %u (%s, src=%s, sec=%u) | Rate=%s | TargetTX=%.2f dBm",
                     chip_model_name(s_rx.peer_caps.chip_model), s_rx.peer_caps.espnow_ver, s_rx.peer_caps.max_mtu,
                     s_rx.last_rssi, snr, s_rx.agreed_ch,
                     s_rx.agreed_bw == WIFI_BW40 ? "HT40" : "HT20",
                     chan_select_src_name(s_rx.ch_src), (unsigned)s_rx.agreed_sec,
                     g_rate_ladder_meta[s_rx.agreed_rung].name, s_rx.target_tx_pwr / 4.0f);
        }

        if (s_rx.pending_ch_switch) {
            s_rx.pending_ch_switch = false;
            s_rx.agreed_ch   = s_rx.switch_ch;
            s_rx.agreed_sec  = s_rx.switch_sec;
            s_rx.agreed_bw   = s_rx.switch_bw;
            s_rx.agreed_rung = s_rx.switch_rung;
            esp_wifi_set_bandwidth(WIFI_IF_STA, (wifi_bandwidth_t)s_rx.agreed_bw);
            esp_wifi_set_channel(s_rx.agreed_ch, s_rx.agreed_sec);
            add_or_update_peer(s_rx.peer_mac, s_rx.agreed_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
            tx_tpc_apply_reset(&s_rx.tpc, TAG, "RX");
            s_rx.target_tx_pwr = tx_tpc_current(&s_rx.tpc);
            rx_set_last_rx_us(esp_timer_get_time());
            ESP_LOGW(TAG, "RX runtime channel switch -> Ch %u (%s, sec=%u)",
                     s_rx.agreed_ch, s_rx.agreed_bw == WIFI_BW40 ? "HT40" : "HT20",
                     (unsigned)s_rx.agreed_sec);
        }

        int64_t now = esp_timer_get_time();

        /* Link watchdog: 4s during normal bench streaming, 15s while OTA is active */
        bool ota_rx_in_progress = ota_service_is_busy();
        int64_t rx_wd_us = ota_rx_in_progress ? 15000000LL : 4000000LL;
        if (s_rx.linked && (now - rx_get_last_rx_us() > rx_wd_us)) {
            ESP_LOGW(TAG, "RX watchdog timeout (>%llds silent, ota=%d) -> returning to Rendezvous Ch %d",
                     (long long)(rx_wd_us / 1000000LL), (int)ota_service_rx_active(), FAST_ESPNOW_RENDEZVOUS_CH);
            ota_service_rx_abort();
            s_rx.linked = false;
            fast_espnow_set_linked_peer(NULL, false);
            fast_espnow_note_idle_activity(now);
            rx_request_fec_reset();
            esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW40);
            esp_wifi_set_channel(FAST_ESPNOW_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);
            tx_tpc_apply_reset(&s_rx.tpc, TAG, "RX");
        }

        /* Send periodic (500 ms) or burst-triggered immediate (>= 100 ms rate-limited) FEEDBACK */
        bool fb_urgent = false;
        bool fb_due = false;
        if (s_rx.linked) {
            portENTER_CRITICAL(&s_rx_fb_trig_mux);
            fb_due = rx_fb_trig_should_send(&s_rx.fb_trig, now, &fb_urgent);
            if (fb_due) {
                rx_fb_trig_mark_sent(&s_rx.fb_trig, now);
            }
            portEXIT_CRITICAL(&s_rx_fb_trig_mux);
        }
        if (fb_due) {
            portENTER_CRITICAL(&s_rx_stats_mux);
            uint64_t b = s_rx.rx_bytes;
            uint32_t p = s_rx.rx_pkts;
            uint32_t d = s_rx.rx_drops;
            uint32_t rc = s_rx.rx_fec_recov;
            uint8_t mb = s_rx.max_burst_drop;
            s_rx.max_burst_drop = 0;
            portEXIT_CRITICAL(&s_rx_stats_mux);
            uint32_t dp = p - last_fb_pkts;
            uint32_t dd = d - last_fb_drops;
            uint32_t dr = rc - last_fb_recov;
            last_fb_pkts = p;
            last_fb_drops = d;
            last_fb_recov = rc;
            int64_t dt_fb = (now > last_fb_us) ? (now - last_fb_us) : 1LL;
            double mbps = ((double)(b - last_fb_bytes) * 8.0) / (double)dt_fb;
            last_fb_bytes = b;
            if (!fb_urgent) {
                tx_tpc_apply_ex(&s_rx.tpc, (int8_t)s_rx.last_rssi, (float)mbps, TAG, "RX");
                s_rx.target_tx_pwr = tx_tpc_current(&s_rx.tpc);
            }

            uint8_t rec_k = (mb == 0) ? 10 : 8;

            fast_ctrl_pkt_t fb = {
                .magic          = FAST_ESPNOW_CTRL_MAGIC,
                .msg_type       = FAST_MSG_FEEDBACK,
                .tx_pwr_qdbm    = s_rx.target_tx_pwr,
                .measured_rssi  = (int8_t)s_rx.last_rssi,
                .noise_floor    = (int8_t)s_rx.last_nf,
                .rx_mbps_x100   = (uint16_t)(mbps * 100.0),
                .rx_drops       = (dd > 65535U) ? 65535U : (uint16_t)dd,
                .caps           = local,
                .max_burst_drop = mb,
                .rec_fec_k      = rec_k,
                .rx_fec_recov   = (dr > 65535U) ? 65535U : (uint16_t)dr,
                .rx_pkts        = (dp > 65535U) ? 65535U : (uint16_t)dp,
            };
            espnow_mega_send(s_rx.peer_mac, (const uint8_t *)&fb, sizeof(fb));
            static uint32_t s_rx_hw_cnt = 0;
            if ((++s_rx_hw_cnt & 3U) == 0) hw_debug_stats_dump(TAG, "BENCH_RX");
            last_fb_us = now;
        }

        /* 1-second RX throughput log */
        if (now - last_log_us >= 1000000) {
            portENTER_CRITICAL(&s_rx_stats_mux);
            uint64_t b = s_rx.rx_bytes;
            uint32_t p = s_rx.rx_pkts;
            uint32_t d = s_rx.rx_drops;
            uint32_t rc = s_rx.rx_fec_recov;
            portEXIT_CRITICAL(&s_rx_stats_mux);
            uint32_t def_d = atomic_load_explicit(&s_rx.fec_defer_drops, memory_order_relaxed);
            double mbps = ((double)(b - last_bytes) * 8.0) / 1e6;
            if (s_rx.linked) {
                ESP_LOGI(TAG, "RX [Ch %u %s]: %.2f Mbps | %lu pkt/s | drops=%lu | fec_recov=%lu | def_dr=%lu | rssi=%d dBm | nf=%d dBm | cwb=%lu",
                         s_rx.agreed_ch, s_rx.agreed_bw == WIFI_BW40 ? "HT40" : "HT20",
                         mbps, (unsigned long)(p - last_pkts), (unsigned long)(d - last_drops),
                         (unsigned long)(rc - last_recov), (unsigned long)(def_d - last_def_drops),
                         s_rx.last_rssi, s_rx.last_nf, (unsigned long)s_rx.last_cwb);
                static uint32_t s_rx_ab_cnt = 0;
                if ((++s_rx_ab_cnt & 1U) == 0U) {
                    simd_ab_metrics_log_esp(TAG, "BENCH_RX", mbps);
                }
            } else {
                ESP_LOGI(TAG, "RX [WAIT]: Listening for HELLO on Rendezvous Ch %d...", FAST_ESPNOW_RENDEZVOUS_CH);
                fast_espnow_check_idle_sleep(rx_is_link_busy);
            }
            last_bytes = b;
            last_pkts = p;
            last_drops = d;
            last_recov = rc;
            last_def_drops = def_d;
            last_log_us = now;
        }

        if (atomic_exchange_explicit(&s_rx.pending_pong, false, memory_order_acq_rel)) {
            fast_rtt_pkt_t pong;
            portENTER_CRITICAL(&s_rx_pong_mux);
            pong = s_rx.pong_pkt;
            portEXIT_CRITICAL(&s_rx_pong_mux);
            if (s_rx.linked) {
                espnow_mega_send(s_rx.peer_mac, (const uint8_t *)&pong, sizeof(pong));
            }
        }

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
    }
}

void fast_espnow_start_rx(void) {
    uint8_t bonded_mac[6];
    if (rt_cfg_load_last_peer_mac(bonded_mac, NULL)) {
        portENTER_CRITICAL(&s_rcfg_mux);
        memcpy(s_rcfg_bonded_mac, bonded_mac, 6);
        s_rcfg_has_bonded = true;
        portEXIT_CRITICAL(&s_rcfg_mux);
    }
    bool ch_from_nvs = false;
    s_rx.fixed_ch = rt_cfg_load_fixed_ch((uint8_t)CONFIG_FIXED_CHANNEL, &ch_from_nvs);
    char ch_s[8];
    ESP_LOGI(TAG, "RX runtime channel config: %s (src=%s, kconfig=%d; console: 'chan <1..13|auto|reset>', 'reboot')",
             rt_cfg_format_ch(s_rx.fixed_ch, ch_s, sizeof(ch_s)),
             ch_from_nvs ? "nvs" : "kconfig", CONFIG_FIXED_CHANNEL);
    rt_cfg_console_start((uint8_t)CONFIG_FIXED_CHANNEL, s_rx.fixed_ch);
    hw_debug_stats_init();
    if (!s_rx.fec_rx) {
        s_rx.fec_rx = calloc(1, sizeof(bench_fec_rx_t));
        if (!s_rx.fec_rx) {
            ESP_LOGW(TAG, "bench_fec_rx_t alloc failed; FEC RX disabled");
        }
    }
    if (s_rx.fec_rx != NULL && s_rx.fec_ring == NULL) {
        size_t ring_bytes = 0U;
        uint32_t alloc_cap = rx_alloc_fec_ring(&ring_bytes);
        if (alloc_cap > 0U) {
            atomic_store_explicit(&s_rx.fec_ring_head, 0U, memory_order_relaxed);
            atomic_store_explicit(&s_rx.fec_ring_tail, 0U, memory_order_relaxed);
            atomic_store_explicit(&s_rx.fec_ring_gen, 0U, memory_order_relaxed);
            atomic_store_explicit(&s_rx.fec_defer_drops, 0U, memory_order_relaxed);
            atomic_store_explicit(&s_rx.fec_session_open, false, memory_order_relaxed);
            atomic_store_explicit(&s_rx.fec_flush_fallback, false, memory_order_relaxed);
            atomic_store_explicit(&s_rx.fec_ota_paused, false, memory_order_relaxed);
            atomic_store_explicit(&s_rx.fec_worker_paused_gen, 0U, memory_order_relaxed);
            atomic_store_explicit(&s_rx.fec_cb_busy, 0U, memory_order_relaxed);
#if CONFIG_FREERTOS_NUMBER_OF_CORES > 1
            BaseType_t rc_fec = xTaskCreatePinnedToCore(
                rx_fec_worker_task, "fast_rx_fec", 4096, NULL, RX_FEC_WORKER_PRIO, &s_rx.fec_task, 1);
#else
            BaseType_t rc_fec = xTaskCreate(
                rx_fec_worker_task, "fast_rx_fec", 4096, NULL, RX_FEC_WORKER_PRIO, &s_rx.fec_task);
#endif
            if (rc_fec != pdPASS) {
                ESP_LOGW(TAG, "fast_rx_fec task create failed (rc=%d); falling back to sync FEC RX", (int)rc_fec);
                free(s_rx.fec_ring);
                s_rx.fec_ring = NULL;
                s_rx.fec_ring_cap = 0U;
                s_rx.fec_task = NULL;
            } else {
                ESP_LOGI(TAG, "RX deferred FEC worker started: %u slots (%lu B, int_largest=%lu B), prio=%d%s",
                         (unsigned)s_rx.fec_ring_cap, (unsigned long)ring_bytes,
                         (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                         RX_FEC_WORKER_PRIO,
#if CONFIG_FREERTOS_NUMBER_OF_CORES > 1
                         ", core=1"
#else
                         ", single-core"
#endif
                );
            }
        } else {
            ESP_LOGW(TAG, "RX defer ring alloc failed (min %lu B, int_largest=%lu B); falling back to sync FEC RX",
                     (unsigned long)(8U * sizeof(rx_fec_defer_item_t)),
                     (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        }
    }
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW40);
    esp_wifi_set_channel(FAST_ESPNOW_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);
    ESP_ERROR_CHECK(esp_now_init());
#ifdef CONFIG_BENCH_RETRY_COUNTER_ZERO
    {
        extern int esp_wifi_internal_set_retry_counter(unsigned char, unsigned char);
        int rc = esp_wifi_internal_set_retry_counter(0, 0);
        ESP_LOGW(TAG, "retry_counter(0,0) applied rc=%d (undocumented API)", rc);
    }
#endif
    ota_service_cfg_t ota_cfg = {
        .get_peer_mac    = bench_ota_get_peer_mac,
        .get_channel     = bench_ota_get_channel,
        .on_activity     = bench_ota_on_activity,
        .before_tx_alloc = bench_rx_ota_release_buf,
        .after_tx_done   = bench_rx_ota_restore_buf,
        .enable_rx       = true,
        .enable_tx       = true,
    };
    ota_service_start(&ota_cfg);
    rcfg_ensure_worker_started(false);
    rt_cfg_console_set_remote_hook(fast_espnow_remote_cfg_cmd);
    fast_espnow_init_idle_sleep();
    simd_ab_metrics_init();
    ESP_ERROR_CHECK(esp_now_register_recv_cb(rx_espnow_cb));
    BaseType_t rc_rx = xTaskCreate(rx_ctrl_task, "fast_rx_ctrl", 4096, NULL, 6, NULL);
    if (rc_rx != pdPASS) {
        ESP_LOGE(TAG, "FATAL: fast_rx_ctrl task create failed (rc=%d, free=%lu B, largest_8bit=%lu B)",
                 (int)rc_rx, (unsigned long)esp_get_free_heap_size(),
                 (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    }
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
    uint8_t           fixed_ch;
} tx_state_t;

#define RTT_PROBE_SLOTS       8
#define RTT_PROBE_INTERVAL_US 100000
#define CTRL_RTT_WINDOW_US       3000000LL
#define CTRL_RTT_EPOCH_WINDOW_US  750000LL

static tx_state_t s_tx = {0};

static bool tx_is_link_busy(void) {
    return s_tx.got_ack;
}
static portMUX_TYPE s_rtt_mux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_acct_mux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_fb_mux = portMUX_INITIALIZER_UNLOCKED;

static void tx_recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    if (len >= 8) {
        uint32_t m = 0U;
        memcpy(&m, data, sizeof(m));
        if (m == REMOTE_CFG_MAGIC) {
            const uint8_t *src = (info && info->src_addr) ? info->src_addr : s_tx.peer_mac;
            rcfg_on_rx_frame(src, data, len);
            return;
        }
    }
    if (ota_service_on_rx_frame((info && info->src_addr) ? info->src_addr : s_tx.peer_mac, data, len)) {
        return;
    }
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
    if (len < (int)FAST_CTRL_PKT_MIN_LEN) return;
    const fast_ctrl_pkt_t *cp = (const fast_ctrl_pkt_t *)data;
    if (cp->magic != FAST_ESPNOW_CTRL_MAGIC) return;

    if (cp->msg_type == FAST_MSG_HELLO_ACK) {
        memset(&s_tx.ack_pkt, 0, sizeof(s_tx.ack_pkt));
        memcpy(&s_tx.ack_pkt, cp, len < (int)sizeof(s_tx.ack_pkt) ? len : (int)sizeof(s_tx.ack_pkt));
        s_tx.got_ack = true;
    } else if (cp->msg_type == FAST_MSG_FEEDBACK) {
        int64_t now_fb = esp_timer_get_time();
        portENTER_CRITICAL(&s_fb_mux);
        memset(&s_tx.fb_pkt, 0, sizeof(s_tx.fb_pkt));
        memcpy(&s_tx.fb_pkt, cp, len < (int)sizeof(s_tx.fb_pkt) ? len : (int)sizeof(s_tx.fb_pkt));
        s_tx.got_fb = true;
        s_tx.last_fb_us = now_fb;
        portEXIT_CRITICAL(&s_fb_mux);
    }
}

static void tx_send_cb(const esp_now_send_info_t *tx_info, esp_now_send_status_t status) {
    if (ota_service_is_busy() || atomic_load_explicit(&s_rcfg_tx_busy, memory_order_acquire)) {
        return; /* Do not decrement bench s_tx.inflight or pollute s_tx.acct during OTA/rcfg */
    }
    /*
     * Probe packets use the broadcast peer (FF:FF:FF:FF:FF:FF) while data uses
     * unicast `s_tx.peer_mac`, giving deterministic 1:1 callback separation
     * without draining the data pipeline.
     */
#if CONFIG_BENCH_TX_BROADCAST
    (void)tx_info;
    bool is_probe = false;
#else
    const uint8_t *mac_addr = tx_info ? tx_info->des_addr : NULL;
    bool is_probe = (mac_addr != NULL) &&
                    (memcmp(mac_addr, s_bcast_mac, 6) == 0) &&
                    (memcmp(s_tx.peer_mac, s_bcast_mac, 6) != 0);
#endif
    portENTER_CRITICAL(&s_acct_mux);
    tx_probe_acct_on_cb(&s_tx.acct, is_probe, status == ESP_NOW_SEND_SUCCESS);
    portEXIT_CRITICAL(&s_acct_mux);

    if (is_probe) {
        return;
    }

    int cur = atomic_fetch_sub_explicit(&s_tx.inflight, 1, memory_order_acq_rel) - 1;
    if (cur <= s_tx.low_wm && atomic_exchange_explicit(&s_tx.waiting, false, memory_order_acq_rel)) {
        xTaskNotifyGive(s_tx.tx_task);
    }
}

#if CONFIG_BENCH_TX_BROADCAST
static void bcast_pace_timer_cb(void *arg) {
    TaskHandle_t task = (TaskHandle_t)arg;
    if (task) {
        xTaskNotifyGive(task);
    }
}
#endif

static void tx_main_task(void *arg) {
    (void)arg;
    s_tx.tx_task = xTaskGetCurrentTaskHandle();
    fast_espnow_caps_t local = get_local_caps();
#if CONFIG_BENCH_TX_BROADCAST
    esp_timer_handle_t bcast_pace_timer = NULL;
    {
        const esp_timer_create_args_t targs = {
            .callback = bcast_pace_timer_cb,
            .arg      = s_tx.tx_task,
            .name     = "bcast_pace",
        };
        esp_err_t terr = esp_timer_create(&targs, &bcast_pace_timer);
        if (terr != ESP_OK) {
            ESP_LOGW(TAG, "bcast_pace timer create failed (%s); falling back to busy-wait pacing",
                     esp_err_to_name(terr));
            bcast_pace_timer = NULL;
        }
    }
#endif

#if CONFIG_IDF_TARGET_ESP32C6 && CONFIG_XIAO_C6_RF_SWITCH
    gpio_set_level(GPIO_NUM_14, 1); /* XIAO ESP32C6 external u.FL antenna */
    vTaskDelay(pdMS_TO_TICKS(10));
#endif

    uint8_t *buf = malloc(ESP_NOW_MAX_DATA_LEN_V2);
    if (!buf) {
        ESP_LOGE(TAG, "Failed to allocate TX payload buffer");
#if CONFIG_BENCH_TX_BROADCAST
        if (bcast_pace_timer != NULL) {
            (void)esp_timer_delete(bcast_pace_timer);
            bcast_pace_timer = NULL;
        }
#endif
        vTaskDelete(NULL);
        return;
    }
    memset(buf, 0xAA, ESP_NOW_MAX_DATA_LEN_V2);
    bench_fec_tx_t *fec_tx = NULL;
#if CONFIG_BENCH_FEC_M > 0
    fec_tx = calloc(1, sizeof(bench_fec_tx_t));
    if (!fec_tx) {
        ESP_LOGW(TAG, "bench_fec_tx_t alloc failed; falling back to raw no-FEC");
    }
#endif
    uint32_t seq = 0;

    printf("CSV_HEADER,uptime_ms,ch,bw,mcs,goodput_mbps,ok,fail,per_pct,rtt_p50_us,rtt_p95_us,rtt_p99_us,rssi_dbm,snr_db,tx_pwr_dbm,action,probe_ok,probe_fail,air_infl,regime\n");

    while (1) {
        /* STEP 1: NAN-Style Auto Channel Scan (skipped when runtime fixed_ch > 0) */
        vTaskPrioritySet(NULL, 6);
        uint16_t tx_ch_scores[CHAN_SELECT_NUM_CANDS] = {0};
        if (s_tx.fixed_ch > 0U) {
            ESP_LOGI(TAG, "TX fixed channel mode: requesting Ch %u (skipping active scan)", (unsigned)s_tx.fixed_ch);
        } else {
            scan_channel_scores(tx_ch_scores);
        }

        /* STEP 2: Rendezvous Handshake (HELLO -> HELLO_ACK) on Ch 11 at 6 Mbps */
        esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW40);
        esp_wifi_set_channel(FAST_ESPNOW_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);
        /* Start listen window AFTER scan completes so full listen_s is spent sending HELLO */
        fast_espnow_reset_idle_window(esp_timer_get_time());
        int8_t hello_pwr = 72; /* 18 dBm (within TELEC cap) */
        esp_wifi_set_max_tx_power(hello_pwr);
        add_or_update_peer(s_tx.peer_mac, FAST_ESPNOW_RENDEZVOUS_CH, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);

        fast_ctrl_pkt_t hello = {
            .magic       = FAST_ESPNOW_CTRL_MAGIC,
            .msg_type    = FAST_MSG_HELLO,
            .primary_ch  = s_tx.fixed_ch,
            .tx_pwr_qdbm = hello_pwr,
            .caps        = local,
        };
        memcpy(hello.ch_scores, tx_ch_scores, sizeof(tx_ch_scores));

        s_tx.got_ack = false;
        ESP_LOGI(TAG, "TX (%s v%u): Sending HELLO + channel scores on Ch %d...",
                 chip_model_name(local.chip_model), local.espnow_ver, FAST_ESPNOW_RENDEZVOUS_CH);
        unsigned hello_ticks = 0U;
        while (!s_tx.got_ack || ota_service_is_busy() ||
               atomic_load_explicit(&s_rcfg_tx_busy, memory_order_acquire)) {
            if (!s_tx.got_ack && !ota_service_is_busy() &&
                !atomic_load_explicit(&s_rcfg_tx_busy, memory_order_acquire)) {
                espnow_mega_send(s_tx.peer_mac, (const uint8_t *)&hello, sizeof(hello));
            }
            vTaskDelay(pdMS_TO_TICKS(ota_service_is_busy() ? 50 : 150));
            if ((++hello_ticks % 7U) == 0U) {
                if (!ota_service_is_busy()) {
                    ESP_LOGI(TAG, "TX [WAIT]: Sending HELLO on Ch %d (waiting for peer)...", FAST_ESPNOW_RENDEZVOUS_CH);
                    fflush(stdout);
                }
                fast_espnow_check_idle_sleep(tx_is_link_busy);
            }
        }
        fast_espnow_note_idle_activity(esp_timer_get_time());

        /* STEP 3: Apply Negotiated Config & Synchronized Channel Hop */
        fast_ctrl_pkt_t ack = s_tx.ack_pkt;
        /* Initial HT20 sessions (e.g., SNR < 35 dB) intentionally cap max_rung = 6
         * because RX configures its radio for 20 MHz and cannot decode HT40 frames. */
        bool allow_ht40 = (ack.agreed_bw == WIFI_BW40);
#if CONFIG_BENCH_RTT_PROBE && !CONFIG_BENCH_TX_BROADCAST
        bool peer_rtt_probe = (ack.caps.cap_flags & FAST_CAP_RTT_PROBE) != 0;
#else
        bool peer_rtt_probe = false;
#endif
#if CONFIG_BENCH_TX_BROADCAST
        const uint8_t *data_dst_mac = s_bcast_mac;
#else
        const uint8_t *data_dst_mac = s_tx.peer_mac;
#endif
        bool rtt_gating_active = peer_rtt_probe;
        int no_rtt_data_epochs = 0;

        rate_ctrl_state_t rc_state;
#if defined(CONFIG_BENCH_FIXED_RUNG) && (CONFIG_BENCH_FIXED_RUNG >= 0)
        int tx_init_rung = CONFIG_BENCH_FIXED_RUNG;
        if (!allow_ht40 && tx_init_rung > RATE_CTRL_MAX_HT20_RUNG) {
            tx_init_rung = RATE_CTRL_MAX_HT20_RUNG;
        }
        rate_ctrl_init(&rc_state, tx_init_rung, allow_ht40);
#else
        rate_ctrl_init(&rc_state, ack.agreed_rung, allow_ht40);
#endif
#ifdef CONFIG_BENCH_MAX_RUNG
        rate_ctrl_set_max_rung(&rc_state, CONFIG_BENCH_MAX_RUNG);
#endif
        size_t mtu = (local.max_mtu < ack.caps.max_mtu) ? local.max_mtu : ack.caps.max_mtu;
#if defined(CONFIG_BENCH_TX_MTU) && (CONFIG_BENCH_TX_MTU > 0)
        if (mtu > (size_t)CONFIG_BENCH_TX_MTU) {
            mtu = (size_t)CONFIG_BENCH_TX_MTU;
        }
        if (mtu < sizeof(bench_fec_hdr_t) + 16U) {
            mtu = sizeof(bench_fec_hdr_t) + 16U;
        }
#endif
        tx_tpc_state_t tx_tpc;
        tx_tpc_init(&tx_tpc, CONFIG_BENCH_MAX_TX_POWER_QDBM, TX_TPC_DEFAULT_ENABLED);
        int8_t tx_pwr = (ack.primary_ch == FAST_ESPNOW_RENDEZVOUS_CH)
            ? tx_tpc_sync_target(&tx_tpc, ack.tx_pwr_qdbm, ack.measured_rssi, NULL)
            : tx_tpc_current(&tx_tpc);
        int8_t last_rssi = ack.measured_rssi;
        int8_t last_nf = ack.noise_floor ? ack.noise_floor : -95;
        int base_snr = (int)last_rssi - (int)last_nf;

        ESP_LOGI(TAG, "HANDSHAKE OK with %s (v%u, %uB, rtt_probe=%s): RX_RSSI=%d dBm -> Hop Ch %u (%s) | Rate=%s | TX_PWR=%.2f dBm",
                 chip_model_name(ack.caps.chip_model), ack.caps.espnow_ver, ack.caps.max_mtu,
                 peer_rtt_probe ? "yes" : "legacy", ack.measured_rssi, ack.primary_ch,
                 g_rate_ladder_meta[rc_state.rung].is_ht40 ? "HT40" : "HT20",
                 g_rate_ladder_meta[rc_state.rung].name, tx_pwr / 4.0f);
        if (s_tx.fixed_ch > 0U && ack.primary_ch != s_tx.fixed_ch) {
            ESP_LOGW(TAG, "TX requested fixed Ch %u, RX selected Ch %u -> following RX Ch %u",
                     (unsigned)s_tx.fixed_ch, ack.primary_ch, ack.primary_ch);
        }
        if (!peer_rtt_probe) {
            ESP_LOGI(TAG, "Legacy RX detected (no FAST_CAP_RTT_PROBE): Control RTT probing/gating disabled, using PER/SNR adaptation");
        }

        vTaskDelay(pdMS_TO_TICKS(45));
        uint8_t cur_ch = ack.primary_ch;
        wifi_bandwidth_t cur_bw = g_rate_ladder_meta[rc_state.rung].is_ht40 ? WIFI_BW40 : WIFI_BW20;
        wifi_second_chan_t cur_sec = (cur_bw == WIFI_BW40) ? (wifi_second_chan_t)ack.second_ch : WIFI_SECOND_CHAN_NONE;
        esp_wifi_set_bandwidth(WIFI_IF_STA, cur_bw);
        esp_wifi_set_channel(cur_ch, cur_sec);
        if (cur_ch == FAST_ESPNOW_RENDEZVOUS_CH) {
            tx_tpc_apply_target(&tx_tpc, ack.tx_pwr_qdbm, last_rssi, TAG, "TX");
        } else {
            tx_tpc_apply_reset(&tx_tpc, TAG, "TX");
        }
        tx_pwr = tx_tpc_current(&tx_tpc);
#if CONFIG_BENCH_TX_BROADCAST
        add_or_update_peer(s_tx.peer_mac, cur_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
        add_or_update_peer(s_bcast_mac, cur_ch,
                           s_phy_ladder[rc_state.rung].mode, s_phy_ladder[rc_state.rung].rate);
        ESP_LOGI(TAG, "TX data mode: BROADCAST (no-ACK, RX-drop PER feedback)");
#else
        atomic_store_explicit(&s_bench_tx_rung, rc_state.rung, memory_order_release);
        add_or_update_peer(s_tx.peer_mac, cur_ch,
                           s_phy_ladder[rc_state.rung].mode, s_phy_ladder[rc_state.rung].rate);
        if (peer_rtt_probe) {
            /* Dedicated broadcast peer at 6 Mbps (~56 us/frame) for zero-drain RTT probes */
            add_or_update_peer(s_bcast_mac, cur_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
        }
#endif
        chan_retreat_state_t retreat;
        bool retreat_en = false;
#if CONFIG_BENCH_CHAN_RETREAT
        retreat_en = (s_tx.fixed_ch == 0U);
#endif
        uint16_t ack_scores[CHAN_SELECT_NUM_CANDS];
        memcpy(ack_scores, ack.ch_scores, sizeof(ack_scores));
        chan_retreat_init(&retreat, tx_ch_scores, ack_scores,
                          cur_ch, (chan_sec_t)cur_sec, allow_ht40, retreat_en,
                          CHAN_RETREAT_DEFAULT_TRIGGER_EPOCHS,
                          CHAN_RETREAT_DEFAULT_COOLDOWN_EPOCHS);

        bool use_fec = false;
        fec_adapt_state_t fec_adapt;
        fec_adapt_init(&fec_adapt, CONFIG_BENCH_FEC_K, CONFIG_BENCH_FEC_M,
                       CONFIG_BENCH_FEC_INTERLEAVE,
#if CONFIG_BENCH_FEC_ADAPTIVE
                       true
#else
                       false
#endif
        );
#if CONFIG_BENCH_FEC_M > 0
        if (fec_tx && (ack.caps.cap_flags & FAST_CAP_FEC) != 0 && mtu > sizeof(bench_fec_hdr_t)) {
            use_fec = true;
#if CONFIG_BENCH_TX_BROADCAST
            /* Broadcast packet streaming: keep RS(12,1) floor (no M=0), use packet-granular drop thresholds */
            fec_adapt_set_packet_stream(&fec_adapt, true);
#elif CONFIG_BENCH_FEC_ADAPTIVE
            /* Unicast streaming: allow M=0 zero-overhead bypass on clean links; engage RS on drops */
            fec_adapt_set_allow_zero_m(&fec_adapt, true);
#endif
            bench_fec_tx_init(fec_tx, mtu - sizeof(bench_fec_hdr_t));
            ESP_LOGI(TAG, "TX FEC enabled: RS(%u,%u) D=%u (adaptive=%s, allow_zero_m=%s, pkt_stream=%s)",
                     fec_adapt.fec_k, fec_adapt.fec_m, fec_adapt.interleave,
#if CONFIG_BENCH_FEC_ADAPTIVE
                     "on",
#else
                     "off",
#endif
                     fec_adapt.allow_zero_m ? "on" : "off",
                     fec_adapt.packet_stream ? "on" : "off");
        }
#endif

        simd_ab_metrics_reset_session();

        /* STEP 4: Stream with Watermark + Adaptive MCS/BW + Zero-Drain Control RTT */
        vTaskPrioritySet(NULL, 20);
        atomic_store(&s_tx.inflight, 0);
        atomic_store(&s_tx.waiting, false);
        ulTaskNotifyTake(pdTRUE, 0);

        int high_wm = 16, low_wm = 6;
#if CONFIG_BENCH_TX_BROADCAST
#ifdef CONFIG_BENCH_BCAST_HIGH_WM
        const int bcast_hi_cap = CONFIG_BENCH_BCAST_HIGH_WM;
#else
        const int bcast_hi_cap = VID_PACING_BCAST_DEFAULT_HIGH_WM;
#endif
#ifdef CONFIG_BENCH_BCAST_PACE_US
        const uint32_t bcast_base_pace_us = (uint32_t)CONFIG_BENCH_BCAST_PACE_US;
#else
        const uint32_t bcast_base_pace_us = VID_PACING_BCAST_DEFAULT_US;
#endif
        vid_pacing_bcast_watermarks(rc_state.rung, bcast_hi_cap, &high_wm, &low_wm);
        vid_bcast_pace_ctrl_t bcast_pace_ctrl;
        uint32_t bcast_max_pace_us = 0U;
        if (bcast_base_pace_us > 0U) {
            bcast_max_pace_us = bcast_base_pace_us + 160U;
            if (bcast_max_pace_us > 360U) {
                bcast_max_pace_us = 360U;
            }
        }
        vid_bcast_pace_init(&bcast_pace_ctrl, bcast_base_pace_us, bcast_max_pace_us);
        uint32_t bcast_pace_us = vid_bcast_pace_update(
            &bcast_pace_ctrl, rc_state.rung, 0.0f, 0U, g_rate_ladder_meta[rc_state.rung].pkt_us);
        uint8_t bcast_fb_settle_epochs = 0U;
        ESP_LOGI(TAG, "Broadcast pacing enabled: high_wm=%d low_wm=%d base_pace=%luus (timer=%s)",
                 high_wm, low_wm, (unsigned long)bcast_pace_us,
                 bcast_pace_timer ? "oneshot" : "busy");
#else
        rate_ctrl_watermarks(rc_state.rung, &high_wm, &low_wm);
#endif
        s_tx.low_wm = low_wm;

        portENTER_CRITICAL(&s_acct_mux);
        tx_probe_acct_init(&s_tx.acct);
        portEXIT_CRITICAL(&s_acct_mux);

        portENTER_CRITICAL(&s_rtt_mux);
        memset(s_tx.rtt_probes, 0, sizeof(s_tx.rtt_probes));
        latency_stats_reset(&s_tx.rtt_stats);
        portEXIT_CRITICAL(&s_rtt_mux);

        portENTER_CRITICAL(&s_fb_mux);
        s_tx.got_fb = false;
        portEXIT_CRITICAL(&s_fb_mux);
        uint32_t epoch_rx_drops = 0;
#if CONFIG_BENCH_TX_BROADCAST
        uint32_t epoch_rx_pkts = 0;
        uint32_t epoch_rx_fb_cnt = 0;
        uint8_t  epoch_max_burst_drop = 0;
        double   epoch_rx_mbps_wsum = 0.0;
        double   last_rx_goodput_mbps = 0.0;
        float    last_rx_per_pct = 0.0f;
        float    last_raw_drop_pct = 0.0f;
        bool     epoch_got_fb = false;
#endif
        uint32_t epoch_early_fec_drops = 0;
        uint32_t epoch_fec_recov = 0;
        uint32_t epoch_send_err = 0;
        uint32_t epoch_send_nomem = 0;
        uint32_t epoch_send_other = 0;
        esp_err_t epoch_last_err = ESP_OK;
        int pre_probe_olla_cdb = 0;
        int64_t epoch_us = esp_timer_get_time();
#if CONFIG_BENCH_TX_BROADCAST
        int64_t next_pace_us = epoch_us;
#endif
        int64_t last_probe_us = epoch_us;
        uint32_t probe_nonce = 0;
        rtt_probe_ctrl_t rtt_probe_ctrl;
        rtt_probe_ctrl_init(&rtt_probe_ctrl);
        int64_t cur_probe_interval_us = (int64_t)rtt_probe_ctrl_interval_us(&rtt_probe_ctrl);
        s_tx.last_fb_us = epoch_us;
        bool rcfg_was_paused = false;

        while (1) {
            bool ota_busy = ota_service_is_busy();
            bool rcfg_busy = atomic_load_explicit(&s_rcfg_tx_busy, memory_order_acquire);
            if (ota_busy || rcfg_busy) {
                rcfg_was_paused = true;
                atomic_store_explicit(&s_tx.inflight, 0, memory_order_release);
                vTaskDelay(pdMS_TO_TICKS(rcfg_busy ? 20 : 50));
                epoch_us = esp_timer_get_time();
                continue;
            }
            if (rcfg_was_paused) {
                rcfg_was_paused = false;
#if !CONFIG_BENCH_TX_BROADCAST
                add_or_update_peer(s_tx.peer_mac, cur_ch,
                                   s_phy_ladder[rc_state.rung].mode, s_phy_ladder[rc_state.rung].rate);
#endif
            }
            int cur = atomic_load_explicit(&s_tx.inflight, memory_order_acquire);
            if (cur < high_wm) {
#if CONFIG_BENCH_TX_BROADCAST
                int batch = (bcast_pace_us > 0U) ? 1 : (high_wm - cur);
#else
                int batch = high_wm - cur;
#endif
                for (int b = 0; b < batch; b++) {
#if CONFIG_BENCH_TX_BROADCAST
                    if (bcast_pace_us > 0U) {
                        int64_t now_p = esp_timer_get_time();
                        while (now_p < next_pace_us) {
                            int64_t wait_us = next_pace_us - now_p;
                            if (bcast_pace_timer != NULL && wait_us > 50) {
                                esp_err_t serr = esp_timer_start_once(bcast_pace_timer, (uint64_t)(wait_us - 20));
                                if (serr == ESP_OK) {
                                    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));
                                    (void)esp_timer_stop(bcast_pace_timer);
                                } else {
                                    esp_rom_delay_us((uint32_t)((wait_us > 1500) ? 1500 : wait_us));
                                    break;
                                }
                            } else if (wait_us > 1500) {
                                vTaskDelay(pdMS_TO_TICKS((uint32_t)(wait_us / 1000)));
                            } else if (wait_us > 15) {
                                esp_rom_delay_us((uint32_t)wait_us);
                                break;
                            } else {
                                break;
                            }
                            now_p = esp_timer_get_time();
                        }
                    }
#endif
                    size_t send_len = mtu;
                    /* Drain any in-progress FEC group cleanly before switching to M=0 raw bypass */
                    bool fec_sending = use_fec && (fec_adapt.fec_m > 0U ||
                                                   (fec_tx && fec_tx->emit_idx < fec_tx->emit_total));
                    if (fec_sending) {
                        bool is_par = false;
                        if (!bench_fec_tx_next_pkt(fec_tx, buf, mtu, &send_len, &is_par)) {
                            bench_fec_tx_prepare_group(fec_tx, fec_adapt.fec_k, fec_adapt.fec_m, fec_adapt.interleave);
                            if (!bench_fec_tx_next_pkt(fec_tx, buf, mtu, &send_len, &is_par)) {
                                break;
                            }
                        }
                    } else {
                        int64_t now_us = esp_timer_get_time();
                        fast_data_hdr_t *dh = (fast_data_hdr_t *)buf;
                        dh->magic = FAST_ESPNOW_DATA_MAGIC;
                        dh->seq = seq;
                        dh->tx_ts_us = (uint32_t)now_us;
                    }

                    atomic_fetch_add_explicit(&s_tx.inflight, 1, memory_order_acq_rel);

                    esp_err_t err = espnow_mega_send(data_dst_mac, buf, send_len);
                    if (err != ESP_OK) {
                        atomic_fetch_sub_explicit(&s_tx.inflight, 1, memory_order_acq_rel);
                        if (fec_sending) {
                            bench_fec_tx_rewind_pkt(fec_tx);
                        }
                        epoch_send_err++;
                        epoch_last_err = err;
                        if (err == ESP_ERR_ESPNOW_NO_MEM) {
                            epoch_send_nomem++;
                            /* Wi-Fi TX queue full: wait briefly for tx_send_cb instead of busy-spinning */
                            atomic_store_explicit(&s_tx.waiting, true, memory_order_release);
                            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1));
                            atomic_store_explicit(&s_tx.waiting, false, memory_order_release);
                        } else {
                            epoch_send_other++;
                            taskYIELD();
                        }
                        break;
                    }
#if CONFIG_BENCH_TX_BROADCAST
                    if (bcast_pace_us > 0U) {
                        int64_t sent_at = esp_timer_get_time();
                        next_pace_us += (int64_t)bcast_pace_us;
                        if (next_pace_us < sent_at - (int64_t)(bcast_pace_us * 2U)) {
                            next_pace_us = sent_at;
                        }
                    }
#endif
                    if (!fec_sending) {
                        seq++; /* Keep raw seq contiguous across M=0 <-> M>0 transitions */
                    }
                }
            } else {
                atomic_store_explicit(&s_tx.waiting, true, memory_order_release);
                if (atomic_load_explicit(&s_tx.inflight, memory_order_acquire) > s_tx.low_wm) {
                    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
                }
                atomic_store_explicit(&s_tx.waiting, false, memory_order_release);
            }

            /* Apply live RX FEEDBACK (damped TPC + SNR context + RX drop telemetry) */
            bool have_fb = false;
            fast_ctrl_pkt_t fb_copy;
            portENTER_CRITICAL(&s_fb_mux);
            if (s_tx.got_fb) {
                s_tx.got_fb = false;
                fb_copy = s_tx.fb_pkt;
                have_fb = true;
            }
            portEXIT_CRITICAL(&s_fb_mux);
            if (have_fb) {
                epoch_rx_drops += fb_copy.rx_drops;
                epoch_fec_recov += fb_copy.rx_fec_recov;
#if CONFIG_BENCH_TX_BROADCAST
                epoch_rx_pkts += fb_copy.rx_pkts;
                epoch_rx_fb_cnt++;
                if (fb_copy.max_burst_drop > epoch_max_burst_drop) {
                    epoch_max_burst_drop = fb_copy.max_burst_drop;
                }
                double fb_mbps = (double)fb_copy.rx_mbps_x100 / 100.0;
                if (fb_copy.rx_pkts > 0U) {
                    epoch_rx_mbps_wsum += fb_mbps * (double)fb_copy.rx_pkts;
                }
                epoch_got_fb = true;
#endif
#if CONFIG_BENCH_FEC_ADAPTIVE && !CONFIG_BENCH_TX_BROADCAST
                /* Immediate mid-epoch FEC step-up when RX sends urgent burst-loss feedback (unicast) */
                if (use_fec && fb_copy.rx_drops >= 8U) {
                    fec_adapt_update_ex(&fec_adapt, 0.0f, fb_copy.rx_drops, fb_copy.rx_fec_recov, 0U, true);
                    epoch_early_fec_drops += fb_copy.rx_drops;
                }
#endif
                tx_tpc_apply_target(&tx_tpc, fb_copy.tx_pwr_qdbm, fb_copy.measured_rssi, TAG, "TX");
                tx_pwr = tx_tpc_current(&tx_tpc);
                /* Use EWMA-smoothed RSSI so a single-packet outlier cannot trigger false BW_HT20_DOWN */
                last_rssi = tx_tpc.rssi_valid ? tx_tpc_smoothed_rssi(&tx_tpc) : fb_copy.measured_rssi;
                last_nf = fb_copy.noise_floor ? fb_copy.noise_floor : -95;
                base_snr = (int)last_rssi - (int)last_nf;
            }

            int64_t now = esp_timer_get_time();
            /* Non-draining 16-byte nonce-correlated control RTT PING (adaptive 2/4/10 Hz, gated on inflight < high_wm):
             * Sent to broadcast peer (FF:FF:FF:FF:FF:FF) so tx_send_cb separates it 1:1
             * by destination MAC without stopping or draining the unicast data pipeline. */
            if (peer_rtt_probe && (now - last_probe_us >= cur_probe_interval_us) &&
                atomic_load_explicit(&s_tx.inflight, memory_order_acquire) < high_wm) {
                last_probe_us = now;
                probe_nonce++;
                if (probe_nonce == 0) probe_nonce = 1;
                uint32_t slot = probe_nonce & (RTT_PROBE_SLOTS - 1U);
                fast_rtt_pkt_t ping = {
                    .magic    = FAST_ESPNOW_CTRL_MAGIC,
                    .msg_type = FAST_MSG_RTT_PING,
                    .reserved = {0, 0, 0},
                    .nonce    = probe_nonce,
                    .tx_ts_us = (uint32_t)now,
                };
                portENTER_CRITICAL(&s_rtt_mux);
                s_tx.rtt_probes[slot].nonce   = probe_nonce;
                s_tx.rtt_probes[slot].sent_us = now;
                portEXIT_CRITICAL(&s_rtt_mux);

                if (espnow_mega_send(s_bcast_mac, (const uint8_t *)&ping, sizeof(ping)) != ESP_OK) {
                    portENTER_CRITICAL(&s_rtt_mux);
                    if (s_tx.rtt_probes[slot].nonce == probe_nonce) {
                        s_tx.rtt_probes[slot].nonce = 0;
                    }
                    portEXIT_CRITICAL(&s_rtt_mux);
                }
            }

            /* 500 ms epoch: fast-down / slow-up adaptive MCS + HT20/HT40 + CSV telemetry */
            now = esp_timer_get_time();
            if (now - epoch_us >= 500000) {
                double dt = (double)(now - epoch_us) / 1e6;
                size_t raw_payload_b = mtu - sizeof(fast_data_hdr_t);
                size_t net_payload_b = raw_payload_b;
                if (use_fec && fec_adapt.fec_m > 0U && (fec_adapt.fec_k + fec_adapt.fec_m) > 0U) {
                    net_payload_b = ((mtu - sizeof(bench_fec_hdr_t)) * fec_adapt.fec_k) /
                                    (size_t)(fec_adapt.fec_k + fec_adapt.fec_m);
                }
                portENTER_CRITICAL(&s_acct_mux);
                tx_epoch_summary_t esum = tx_probe_acct_finish_epoch(
                    &s_tx.acct, net_payload_b, dt, 8);
                int olla_cdb = (int)s_tx.acct.olla_cdb;
                portEXIT_CRITICAL(&s_acct_mux);

                uint32_t rtt_snap[LATENCY_STATS_CAP];
                uint32_t epoch_rtt_snap[LATENCY_STATS_CAP];
                portENTER_CRITICAL(&s_rtt_mux);
                size_t rtt_n = latency_stats_snapshot_window(
                    &s_tx.rtt_stats, now, CTRL_RTT_WINDOW_US, rtt_snap, LATENCY_STATS_CAP);
                size_t epoch_rtt_n = latency_stats_snapshot_window(
                    &s_tx.rtt_stats, now, CTRL_RTT_EPOCH_WINDOW_US, epoch_rtt_snap, LATENCY_STATS_CAP);
                portEXIT_CRITICAL(&s_rtt_mux);
                /* Sort & percentile computation runs completely outside the critical section */
                latency_percentiles_t pct = latency_stats_compute_from_array(rtt_snap, rtt_n);
                latency_percentiles_t obs_pct = (epoch_rtt_n >= LINK_OBS_MIN_RTT_SAMPLES)
                    ? latency_stats_compute_from_array(epoch_rtt_snap, epoch_rtt_n)
                    : pct;
                static uint32_t s_tx_hw_cnt = 0;
                if ((++s_tx_hw_cnt & 3U) == 0) hw_debug_stats_dump(TAG, "BENCH_TX");

                if (esum.watchdog_triggered) {
                    ESP_LOGW(TAG, "TX watchdog: 4s with 0 data ACKs -> re-scanning & re-negotiating!");
                    fast_espnow_note_idle_activity(now);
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

                int prev_rung = rc_state.rung;
#if CONFIG_BENCH_TX_BROADCAST
                /* No-ACK broadcast TX callbacks always succeed; do not let OLLA drift inflate eff_snr */
                (void)olla_cdb;
                int eff_snr = base_snr;
#else
                int eff_snr = base_snr + (olla_cdb / 100);
#endif
                float eff_per = esum.per_pct;
                double disp_mbps = esum.goodput_mbps;
#if CONFIG_BENCH_TX_BROADCAST
                float raw_drop_pct = last_raw_drop_pct;
                if (epoch_got_fb) {
                    if (epoch_rx_pkts > 0U) {
                        double rx_mbps = epoch_rx_mbps_wsum / (double)epoch_rx_pkts;
                        vid_bcast_metrics_t bm = vid_bcast_compute_rx_metrics(
                            epoch_rx_pkts, epoch_rx_drops, epoch_fec_recov, rx_mbps);
                        eff_per = bm.unrecov_drop_pct;
                        raw_drop_pct = bm.raw_drop_pct;
                        disp_mbps = bm.rx_goodput_mbps;
                    } else if (esum.data_ok > 0U) {
                        /* Legacy peer fallback (no trailing rx_pkts field in FEEDBACK): pass TX net Mbps */
                        vid_bcast_metrics_t bm = vid_bcast_compute_metrics(
                            esum.data_ok, epoch_rx_drops, epoch_fec_recov,
                            use_fec ? fec_adapt.fec_k : 0U, use_fec ? fec_adapt.fec_m : 0U,
                            esum.goodput_mbps);
                        eff_per = bm.unrecov_drop_pct;
                        raw_drop_pct = bm.raw_drop_pct;
                        disp_mbps = bm.rx_goodput_mbps;
                    }
                    if (bcast_fb_settle_epochs == 0U) {
                        last_rx_goodput_mbps = disp_mbps;
                        last_rx_per_pct = eff_per;
                        last_raw_drop_pct = raw_drop_pct;
                    }
                } else if (esum.data_ok > 0U && last_rx_goodput_mbps > 0.0) {
                    /* 0-feedback epoch: hold last valid RX goodput/PER instead of fabricating 0% PER */
                    disp_mbps = (last_rx_goodput_mbps < esum.goodput_mbps)
                                    ? last_rx_goodput_mbps : esum.goodput_mbps;
                    eff_per = last_rx_per_pct;
                    raw_drop_pct = last_raw_drop_pct;
                }
                uint8_t burst_epoch = epoch_max_burst_drop;
                (void)epoch_rx_fb_cnt;
#endif
                uint16_t drops_u16 = (epoch_rx_drops > 65535U) ? 65535U : (uint16_t)epoch_rx_drops;
                uint32_t rem_fec_drops = (epoch_rx_drops > epoch_early_fec_drops)
                    ? (epoch_rx_drops - epoch_early_fec_drops) : 0U;
                uint16_t fec_drops_u16 = (rem_fec_drops > 65535U) ? 65535U : (uint16_t)rem_fec_drops;
                uint32_t recov_epoch = epoch_fec_recov;
                epoch_rx_drops = 0;
#if CONFIG_BENCH_TX_BROADCAST
                epoch_rx_pkts = 0;
                epoch_rx_fb_cnt = 0;
                epoch_max_burst_drop = 0;
                epoch_rx_mbps_wsum = 0.0;
                epoch_got_fb = false;
#endif
                epoch_early_fec_drops = 0;
                epoch_fec_recov = 0;
#if CONFIG_BENCH_TX_BROADCAST
                bool bcast_settling = false;
                if (bcast_fb_settle_epochs > 0U) {
                    bcast_fb_settle_epochs--;
                    bcast_settling = true;
                }
#endif
                if (use_fec
#if CONFIG_BENCH_TX_BROADCAST
                    && !bcast_settling
#endif
                ) {
                    fec_adapt_update_ex(&fec_adapt, eff_per, fec_drops_u16, recov_epoch, esum.data_ok,
#if CONFIG_BENCH_FEC_ADAPTIVE
                                        true
#else
                                        false
#endif
                    );
                }
                uint32_t hw_rty = 0U, hw_cnt = 0U;
                hw_debug_stats_peek_tx_retry(&hw_rty, &hw_cnt);
                uint32_t obs_rtt_ref = rtt_gating_active ? rate_ctrl_ctrl_rtt_ref_us(prev_rung) : 0U;
                link_obs_t obs = link_obs_compute(
                    prev_rung, esum.data_ok, esum.data_fail,
                    (now > epoch_us) ? (uint64_t)(now - epoch_us) : 0ULL,
                    eff_per,
                    rtt_gating_active ? obs_pct.p50_us : 0U,
                    rtt_gating_active ? obs_pct.count : 0U,
                    obs_rtt_ref,
                    hw_rty, hw_cnt);
#if defined(CONFIG_BENCH_FIXED_RUNG) && (CONFIG_BENCH_FIXED_RUNG >= 0)
                (void)rtt_gating_active;
#if CONFIG_BENCH_TX_BROADCAST
                (void)bcast_settling;
#endif
                rate_ctrl_action_t act = RATE_ACT_HOLD;
#else
                rate_ctrl_action_t act = RATE_ACT_HOLD;
#if CONFIG_BENCH_TX_BROADCAST
                if (!bcast_settling)
#endif
                {
                    /* Feed pre-FEC air-layer goodput to rate_ctrl so FEC parity does not trigger false MCS down-probes */
                    double air_mbps = (dt > 0.0 && esum.data_ok > 0U)
                        ? (((double)esum.data_ok * (double)raw_payload_b * 8.0) / (dt * 1e6))
                        : 0.0;
#if CONFIG_BENCH_TX_BROADCAST
                    if (esum.goodput_mbps > 0.0) {
                        air_mbps *= (disp_mbps / esum.goodput_mbps);
                    }
#endif
                    uint32_t ctrl_rtt_ref = rtt_gating_active ? rate_ctrl_ctrl_rtt_ref_us(prev_rung) : 0U;
                    float rc_gp_mbps = (esum.data_ok > 0U) ? (float)air_mbps : 0.0f;
                    int cap_snr_equiv = rate_ctrl_equiv_max_pwr_snr(eff_snr, tx_pwr, tx_tpc.max_pwr_qdbm);
                    rate_ctrl_note_retry_regime(&rc_state, obs.regime == LINK_OBS_RETRY);
                    rate_ctrl_note_cca_regime(&rc_state, obs.regime == LINK_OBS_CCA);
                    rate_ctrl_note_tpc_probing(&rc_state, tx_tpc_is_probing(&tx_tpc));
                    act = rate_ctrl_step_ex(&rc_state, eff_snr, eff_per,
                                            rc_gp_mbps,
                                            pct.p95_us, pct.count, ctrl_rtt_ref,
                                            cap_snr_equiv);
                }
#endif

                if (act != RATE_ACT_HOLD) {
#if CONFIG_BENCH_FEC_ADAPTIVE
                    const bool fec_is_adaptive = true;
#else
                    const bool fec_is_adaptive = false;
#endif
                    if (act == RATE_ACT_SLOW_UP || act == RATE_ACT_BW_UP) {
                        pre_probe_olla_cdb = olla_cdb;
                        if (use_fec) {
                            fec_adapt_save_pre_probe(&fec_adapt);
                        }
                    } else if (rc_state.last_was_probe_revert) {
                        /* Failed probe belongs to the higher rung; restore pre-probe OLLA & unicast FEC */
                        portENTER_CRITICAL(&s_acct_mux);
                        s_tx.acct.olla_cdb = pre_probe_olla_cdb;
                        portEXIT_CRITICAL(&s_acct_mux);
                        if (use_fec) {
                            fec_adapt_on_rate_down(&fec_adapt, true, fec_is_adaptive);
                        }
                    } else if (act == RATE_ACT_FAST_DOWN || act == RATE_ACT_BW_DOWN) {
                        /* Release OLLA debt & higher-rung FEC holdoff so clean lower rung sheds parity tax quickly */
                        portENTER_CRITICAL(&s_acct_mux);
                        if (s_tx.acct.olla_cdb < -200) {
                            s_tx.acct.olla_cdb = -200;
                        }
                        portEXIT_CRITICAL(&s_acct_mux);
                        if (use_fec) {
                            fec_adapt_on_rate_down(&fec_adapt, false, fec_is_adaptive);
                        }
                    }
                    int low_wm = 6;
#if CONFIG_BENCH_TX_BROADCAST
                    vid_pacing_bcast_watermarks(rc_state.rung, bcast_hi_cap, &high_wm, &low_wm);
                    vid_bcast_pace_reset(&bcast_pace_ctrl);
                    bcast_fb_settle_epochs = 1U;
#else
                    rate_ctrl_watermarks(rc_state.rung, &high_wm, &low_wm);
#endif
                    s_tx.low_wm = low_wm;
                    /* Update only TX rate config (avoid esp_now_mod_peer while frames are in-flight) */
                    atomic_store_explicit(&s_bench_tx_rung, rc_state.rung, memory_order_release);
                    set_peer_rate_only(data_dst_mac,
                                       s_phy_ladder[rc_state.rung].mode, s_phy_ladder[rc_state.rung].rate);
                }
                tx_tpc_note_cca_regime(&tx_tpc, obs.regime == LINK_OBS_CCA);
                tx_tpc_apply_rate_step(&tx_tpc, prev_rung, rc_state.rung, eff_snr, eff_per, TAG, "TX");
                tx_pwr = tx_tpc_current(&tx_tpc);

                /* Runtime channel retreat under sustained interference or CCA starvation */
                uint8_t next_ch = 0;
                chan_sec_t next_sec = CHAN_SEC_NONE;
                chan_retreat_metrics_t rm = {
                    .per_pct           = eff_per,
                    .unrecovered_drops = drops_u16,
                    .goodput_mbps      = (float)disp_mbps,
                    .tx_ok_pkts        = esum.data_ok,
                    .ctrl_rtt_p50_us   = rtt_gating_active ? pct.p50_us : 0U,
                    .ctrl_rtt_ref_us   = rtt_gating_active ? rate_ctrl_ctrl_rtt_ref_us(rc_state.rung) : 0U,
                    .ctrl_rtt_samples  = rtt_gating_active ? pct.count : 0U,
                    .saturated         = true,
                };
                if (chan_retreat_update_metrics(&retreat, &rm, &next_ch, &next_sec)) {
                    uint8_t old_ch = cur_ch;
                    fast_ctrl_pkt_t sw = {
                        .magic       = FAST_ESPNOW_CTRL_MAGIC,
                        .msg_type    = FAST_MSG_CH_SWITCH,
                        .primary_ch  = next_ch,
                        .second_ch   = (uint8_t)next_sec,
                        .agreed_rung = (uint8_t)rc_state.rung,
                        .agreed_bw   = (uint8_t)cur_bw,
                        .caps        = local,
                    };
                    for (int r = 0; r < 3; r++) {
                        espnow_mega_send(s_tx.peer_mac, (const uint8_t *)&sw, sizeof(sw));
                        vTaskDelay(pdMS_TO_TICKS(8));
                    }
                    cur_ch = next_ch;
                    cur_sec = (wifi_second_chan_t)next_sec;
                    esp_wifi_set_bandwidth(WIFI_IF_STA, cur_bw);
                    esp_wifi_set_channel(cur_ch, cur_sec);
#if CONFIG_BENCH_TX_BROADCAST
                    add_or_update_peer(s_tx.peer_mac, cur_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
                    add_or_update_peer(s_bcast_mac, cur_ch,
                                       s_phy_ladder[rc_state.rung].mode, s_phy_ladder[rc_state.rung].rate);
#else
                    atomic_store_explicit(&s_bench_tx_rung, rc_state.rung, memory_order_release);
                    add_or_update_peer(s_tx.peer_mac, cur_ch,
                                       s_phy_ladder[rc_state.rung].mode, s_phy_ladder[rc_state.rung].rate);
                    if (peer_rtt_probe) {
                        add_or_update_peer(s_bcast_mac, cur_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
                    }
#endif
                    tx_tpc_apply_reset(&tx_tpc, TAG, "TX");
                    tx_pwr = tx_tpc_current(&tx_tpc);
                    rate_ctrl_trigger_fast_ramp(&rc_state);
                    rtt_probe_ctrl_reset(&rtt_probe_ctrl);
                    cur_probe_interval_us = (int64_t)rtt_probe_ctrl_interval_us(&rtt_probe_ctrl);
                    ESP_LOGW(TAG, "TX runtime channel retreat (%s): Ch %u -> Ch %u (sec=%u, switch#%lu)",
                             chan_retreat_reason_name(retreat.last_reason),
                             old_ch, cur_ch, (unsigned)cur_sec, (unsigned long)retreat.switch_count);
                }

#if CONFIG_BENCH_TX_BROADCAST
                if (act != RATE_ACT_HOLD) {
                    bcast_pace_us = vid_bcast_pace_update(
                        &bcast_pace_ctrl, rc_state.rung, 0.0f, 0U,
                        g_rate_ladder_meta[rc_state.rung].pkt_us);
                } else if (!bcast_settling) {
                    bcast_pace_us = vid_bcast_pace_update(
                        &bcast_pace_ctrl, rc_state.rung, eff_per, burst_epoch,
                        g_rate_ladder_meta[rc_state.rung].pkt_us);
                }
#endif
                char send_err_str[64];
                if (epoch_send_err == 0U) {
                    snprintf(send_err_str, sizeof(send_err_str), "send_err=0");
                } else {
                    snprintf(send_err_str, sizeof(send_err_str), "send_err=%lu(nm=%lu,oth=%lu,0x%x)",
                             (unsigned long)epoch_send_err, (unsigned long)epoch_send_nomem,
                             (unsigned long)epoch_send_other, (unsigned int)epoch_last_err);
                }
                epoch_send_err = 0;
                epoch_send_nomem = 0;
                epoch_send_other = 0;
                epoch_last_err = ESP_OK;

                /* Adapt RTT probe cadence (10 Hz anomaly/warmup -> 4 Hz -> 2 Hz clean steady state) */
                cur_probe_interval_us = (int64_t)rtt_probe_ctrl_update(
                    &rtt_probe_ctrl, obs.regime, eff_per, (rc_state.rung != prev_rung),
                    rtt_gating_active ? pct.p95_us : 0U, obs_rtt_ref);

                char obs_str[40];
                if (obs.has_hw_retry) {
                    snprintf(obs_str, sizeof(obs_str), "air=%.2fx(%s,rty=%.0f%%)",
                             obs.air_infl, link_obs_regime_name(obs.regime), obs.hw_retry_pct);
                } else {
                    snprintf(obs_str, sizeof(obs_str), "air=%.2fx(%s)",
                             obs.air_infl, link_obs_regime_name(obs.regime));
                }

                const char *bw_str = g_rate_ladder_meta[prev_rung].is_ht40 ? "HT40" : "HT20";
                const char *act_str = rate_ctrl_action_name(act);
                /* Non-blocking async telemetry so USB-Serial-JTAG TX FIFO never stalls the TX refill loop */
#if CONFIG_BENCH_TX_BROADCAST
                if (rc_state.rung != prev_rung) {
                    async_log_info(TAG, "TX [Ch %u %s] %5.2f Mbps | ok=%4lu fail=%2lu (%.1f%%) | fec=%u/%uD%u(rec=%lu) | raw=%.1f%% pace=%luus %s | snr=%ddB(r=%d,nf=%d) | pwr=%.1fdBm | %s->%s | %s",
                                   cur_ch, g_rate_ladder_meta[prev_rung].name, disp_mbps,
                                   (unsigned long)esum.data_ok, (unsigned long)esum.data_fail, eff_per,
                                   use_fec ? fec_adapt.fec_k : 0U, use_fec ? fec_adapt.fec_m : 0U, use_fec ? fec_adapt.interleave : 0U,
                                   (unsigned long)recov_epoch, raw_drop_pct, (unsigned long)bcast_pace_us,
                                   send_err_str, eff_snr, (int)last_rssi, (int)last_nf, tx_pwr / 4.0f, act_str,
                                   g_rate_ladder_meta[rc_state.rung].name, obs_str);
                } else {
                    async_log_info(TAG, "TX [Ch %u %s] %5.2f Mbps | ok=%4lu fail=%2lu (%.1f%%) | fec=%u/%uD%u(rec=%lu) | raw=%.1f%% pace=%luus %s | snr=%ddB(r=%d,nf=%d) | pwr=%.1fdBm | %s | %s",
                                   cur_ch, g_rate_ladder_meta[prev_rung].name, disp_mbps,
                                   (unsigned long)esum.data_ok, (unsigned long)esum.data_fail, eff_per,
                                   use_fec ? fec_adapt.fec_k : 0U, use_fec ? fec_adapt.fec_m : 0U, use_fec ? fec_adapt.interleave : 0U,
                                   (unsigned long)recov_epoch, raw_drop_pct, (unsigned long)bcast_pace_us,
                                   send_err_str, eff_snr, (int)last_rssi, (int)last_nf, tx_pwr / 4.0f, act_str, obs_str);
                }
#else
                if (rc_state.rung != prev_rung) {
                    async_log_info(TAG, "TX [Ch %u %s] %5.2f Mbps | ok=%4lu fail=%2lu (%.1f%%) | fec=%u/%uD%u(rec=%lu) | probe=%lu/%lu | ctrl_rtt p50/95/99=%lu/%lu/%luus (n=%lu) | %s | snr=%ddB(r=%d,nf=%d) | pwr=%.1fdBm | %s->%s | %s",
                                   cur_ch, g_rate_ladder_meta[prev_rung].name, disp_mbps,
                                   (unsigned long)esum.data_ok, (unsigned long)esum.data_fail, eff_per,
                                   use_fec ? fec_adapt.fec_k : 0U, use_fec ? fec_adapt.fec_m : 0U, use_fec ? fec_adapt.interleave : 0U,
                                   (unsigned long)recov_epoch,
                                   (unsigned long)esum.probe_ok, (unsigned long)esum.probe_fail,
                                   (unsigned long)pct.p50_us, (unsigned long)pct.p95_us, (unsigned long)pct.p99_us,
                                   (unsigned long)pct.count, send_err_str, eff_snr, (int)last_rssi, (int)last_nf, tx_pwr / 4.0f, act_str,
                                   g_rate_ladder_meta[rc_state.rung].name, obs_str);
                } else {
                    async_log_info(TAG, "TX [Ch %u %s] %5.2f Mbps | ok=%4lu fail=%2lu (%.1f%%) | fec=%u/%uD%u(rec=%lu) | probe=%lu/%lu | ctrl_rtt p50/95/99=%lu/%lu/%luus (n=%lu) | %s | snr=%ddB(r=%d,nf=%d) | pwr=%.1fdBm | %s | %s",
                                   cur_ch, g_rate_ladder_meta[prev_rung].name, disp_mbps,
                                   (unsigned long)esum.data_ok, (unsigned long)esum.data_fail, eff_per,
                                   use_fec ? fec_adapt.fec_k : 0U, use_fec ? fec_adapt.fec_m : 0U, use_fec ? fec_adapt.interleave : 0U,
                                   (unsigned long)recov_epoch,
                                   (unsigned long)esum.probe_ok, (unsigned long)esum.probe_fail,
                                   (unsigned long)pct.p50_us, (unsigned long)pct.p95_us, (unsigned long)pct.p99_us,
                                   (unsigned long)pct.count, send_err_str, eff_snr, (int)last_rssi, (int)last_nf, tx_pwr / 4.0f, act_str, obs_str);
                }
#endif

                async_log_printf("CSV,%lld,%u,%s,%s,%.3f,%lu,%lu,%.2f,%lu,%lu,%lu,%d,%d,%.2f,%s,%lu,%lu,%.2f,%s\n",
                                 (long long)(now / 1000), cur_ch, bw_str,
                                 g_rate_ladder_meta[prev_rung].name, disp_mbps,
                                 (unsigned long)esum.data_ok, (unsigned long)esum.data_fail, eff_per,
                                 (unsigned long)pct.p50_us, (unsigned long)pct.p95_us, (unsigned long)pct.p99_us,
                                 (int)last_rssi, eff_snr, tx_pwr / 4.0f, act_str,
                                 (unsigned long)esum.probe_ok, (unsigned long)esum.probe_fail,
                                 obs.air_infl, link_obs_regime_name(obs.regime));

                static uint32_t s_tx_ab_cnt = 0;
                if ((++s_tx_ab_cnt & 3U) == 0U) {
                    simd_ab_metrics_log_async(TAG, "BENCH_TX", disp_mbps);
                }

                epoch_us = now;
            }
        }
    }
}



void fast_espnow_start_tx(const uint8_t peer_mac[6]) {
    memcpy(s_tx.peer_mac, peer_mac, 6);
    fast_espnow_set_configured_peer(peer_mac);
    bool ch_from_nvs = false;
    s_tx.fixed_ch = rt_cfg_load_fixed_ch((uint8_t)CONFIG_FIXED_CHANNEL, &ch_from_nvs);
    char ch_s[8];
    ESP_LOGI(TAG, "TX runtime channel config: %s (src=%s, kconfig=%d; console: 'chan <1..13|auto|reset>', 'reboot')",
             rt_cfg_format_ch(s_tx.fixed_ch, ch_s, sizeof(ch_s)),
             ch_from_nvs ? "nvs" : "kconfig", CONFIG_FIXED_CHANNEL);
    rt_cfg_console_start((uint8_t)CONFIG_FIXED_CHANNEL, s_tx.fixed_ch);
    async_log_start();
    hw_debug_stats_init();
    ESP_ERROR_CHECK(esp_now_init());
#ifdef CONFIG_BENCH_RETRY_COUNTER_ZERO
    {
        extern int esp_wifi_internal_set_retry_counter(unsigned char, unsigned char);
        int rc = esp_wifi_internal_set_retry_counter(0, 0);
        ESP_LOGW(TAG, "retry_counter(0,0) applied rc=%d (undocumented API)", rc);
    }
#endif
    ESP_ERROR_CHECK(esp_now_register_recv_cb(tx_recv_cb));
    ota_service_cfg_t ota_cfg = {
        .get_peer_mac      = bench_ota_get_peer_mac,
        .get_channel       = bench_ota_get_channel,
        .on_activity       = bench_ota_on_activity,
        .restore_peer_rate = bench_ota_restore_peer_rate,
        .enable_rx         = true,
        .enable_tx         = true,
    };
    ota_service_start(&ota_cfg);
    rcfg_ensure_worker_started(true);
    rt_cfg_console_set_remote_hook(fast_espnow_remote_cfg_cmd);
    fast_espnow_init_idle_sleep();
    simd_ab_metrics_init();
    ESP_ERROR_CHECK(esp_now_register_send_cb(tx_send_cb));
    BaseType_t rc_tx = xTaskCreate(tx_main_task, "fast_tx_main", 6144, NULL, 6, NULL);
    if (rc_tx != pdPASS) {
        ESP_LOGE(TAG, "FATAL: fast_tx_main task create failed (rc=%d, free=%lu B, largest_8bit=%lu B)",
                 (int)rc_tx, (unsigned long)esp_get_free_heap_size(),
                 (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    }
}
