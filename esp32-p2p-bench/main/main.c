// SPDX-License-Identifier: Apache-2.0
#include <stdio.h>
#include <string.h>
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "esp_wifi.h"
#include "esp_private/wifi.h"
#include "esp_now.h"
#include "fast_espnow.h"
#include "soc/soc_caps.h"
#if SOC_USB_SERIAL_JTAG_SUPPORTED
#include "soc/usb_serial_jtag_struct.h"
#endif
#include "esp_event.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "nvs_flash.h"
#include "rt_cfg.h"
#include "ota_mgr.h"
#include "hw_debug_stats.h"
#include "driver/gpio.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"

static const char *TAG = "p2p_bench";

#define BENCH_SSID      "P2P_BENCH"
#define BENCH_PASS      "12345678"
#if CONFIG_FIXED_CHANNEL > 0
#define BENCH_CHANNEL   CONFIG_FIXED_CHANNEL
#else
#define BENCH_CHANNEL   13
#endif
#define BENCH_PORT      5001
#define PAYLOAD_SIZE        1440
#define RAW_L2_PAYLOAD_SIZE 1472
#define AP_IP_ADDR      "192.168.4.1"

#if CONFIG_BENCH_MODE_RAW_L2
#if CONFIG_BENCH_ROLE_AP
#define RAW_L2_ROLE_STR "SoftAP"
#define RAW_L2_IFX      WIFI_IF_AP
#if CONFIG_BENCH_RAW_L2_AP_TX
#define RAW_L2_IS_TX    1
#else
#define RAW_L2_IS_TX    0
#endif
#else
#define RAW_L2_ROLE_STR "STA"
#define RAW_L2_IFX      WIFI_IF_STA
#if CONFIG_BENCH_RAW_L2_AP_TX
#define RAW_L2_IS_TX    0
#else
#define RAW_L2_IS_TX    1
#endif
#endif
#endif

#if (CONFIG_BENCH_MODE_UDP && CONFIG_BENCH_ROLE_AP) || (CONFIG_BENCH_MODE_RAW_L2 && !RAW_L2_IS_TX)
#define BENCH_HAS_RX_STATS 1
#else
#define BENCH_HAS_RX_STATS 0
#endif

#if !CONFIG_BENCH_MODE_ESPNOW
static EventGroupHandle_t s_wifi_events;
#define CONNECTED_BIT BIT0
static volatile bool s_peer_connected = false;

static const char *sec_chan_str(wifi_second_chan_t sec) {
    switch (sec) {
    case WIFI_SECOND_CHAN_ABOVE: return "ABOVE";
    case WIFI_SECOND_CHAN_BELOW: return "BELOW";
    default:                     return "NONE";
    }
}

static const char *bw_str(wifi_bandwidth_t bw) {
    return (bw == WIFI_BW_HT40) ? "HT40" : "HT20";
}
#endif

#if BENCH_HAS_RX_STATS
static portMUX_TYPE s_rx_stat_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint64_t s_rx_bytes = 0;
static volatile uint32_t s_rx_pkts = 0;
static volatile uint32_t s_rx_drops = 0;
static uint32_t s_expected_seq = 0;
#if CONFIG_BENCH_MODE_RAW_L2 && !CONFIG_BENCH_ROLE_AP
static const char *phymode_str(wifi_phy_mode_t pm) {
    switch (pm) {
    case WIFI_PHY_MODE_HT40:  return "HT40";
    case WIFI_PHY_MODE_HT20:  return "HT20";
    case WIFI_PHY_MODE_HE20:  return "HE20";
    case WIFI_PHY_MODE_11G:   return "11G";
    case WIFI_PHY_MODE_11B:   return "11B";
    case WIFI_PHY_MODE_LR:    return "LR";
    default:                  return "OTHER";
    }
}
#endif
#endif

#if CONFIG_BENCH_MODE_RAW_L2
static const uint8_t RAW_MAGIC[4] = { 0xDE, 0xAD, 0xBE, 0xEF };
#define RAW_ETH_TYPE_HI 0x88
#define RAW_ETH_TYPE_LO 0xB5

#if RAW_L2_IS_TX && CONFIG_BENCH_ROLE_AP
static uint8_t s_peer_sta_mac[6] = {0};
#endif

#if RAW_L2_IS_TX && CONFIG_BENCH_RAW_L2_FIX_MCS7
static void raw_l2_apply_fix_rate(const char *when) {
#if CONFIG_BENCH_RAW_L2_FIX_MCS7_LGI
    const wifi_phy_rate_t rate = WIFI_PHY_RATE_MCS7_LGI;
    const char *rate_name = "WIFI_PHY_RATE_MCS7_LGI";
#else
    const wifi_phy_rate_t rate = WIFI_PHY_RATE_MCS7_SGI;
    const char *rate_name = "WIFI_PHY_RATE_MCS7_SGI";
#endif
    esp_err_t fr_err = esp_wifi_internal_set_fix_rate(RAW_L2_IFX, true, rate);
    ESP_LOGI(TAG, "Raw L2 fixed TX rate %s (%s) -> %s",
             rate_name, when, esp_err_to_name(fr_err));
}
#endif

#if !RAW_L2_IS_TX
static esp_err_t raw_l2_rx_cb(void *buffer, uint16_t len, void *eb) {
    if (buffer && len >= 14 + 8) {
        const uint8_t *eth = (const uint8_t *)buffer;
        size_t hdr_off = 0;
        if (eth[12] == RAW_ETH_TYPE_HI && eth[13] == RAW_ETH_TYPE_LO &&
            memcmp(eth + 14, RAW_MAGIC, 4) == 0) {
            hdr_off = 14;
        } else if (len >= 34 + 8 && eth[12] == 0x08 && eth[13] == 0x00 &&
                   eth[14] == 0x45 && eth[23] == 253 &&
                   memcmp(eth + 34, RAW_MAGIC, 4) == 0) {
            hdr_off = 34;
        }
        if (hdr_off != 0) {
            uint32_t seq;
            memcpy(&seq, eth + hdr_off + 4, 4);
            uint32_t add_drops = 0;
            if (s_rx_pkts > 0) {
                if (seq > s_expected_seq) {
                    add_drops = (seq - s_expected_seq);
                } else if (s_expected_seq > seq && (s_expected_seq - seq) > 10000U) {
                    /* Peer restarted sequence counter */
                    s_expected_seq = seq;
                }
            }
            s_expected_seq = seq + 1;
            portENTER_CRITICAL(&s_rx_stat_mux);
            s_rx_drops += add_drops;
            s_rx_bytes += (uint64_t)(len - 14);
            s_rx_pkts++;
            portEXIT_CRITICAL(&s_rx_stat_mux);
        }
    }
    if (eb) {
        esp_wifi_internal_free_rx_buffer(eb);
    }
    return ESP_OK;
}

#if CONFIG_BENCH_RAW_L2_PHY_PROBE
#define RAW_L2_PHY_PROBE_TARGET_PKTS 16U

typedef struct {
    uint32_t data_pkts;
    uint32_t ppdu_cnt;
    uint32_t last_ts;
    uint32_t ht_pkts;
    uint32_t ampdu_pkts;
    uint32_t single_pkts;
    uint32_t bw40_pkts;
    uint32_t sgi_pkts;
    uint32_t mcs_sum;
    uint32_t ht_len_sum;
    uint16_t ht_len_max;
    uint8_t  mcs_min;
    uint8_t  mcs_max;
    int32_t  rssi_sum;
    int32_t  nf_sum;
    uint32_t last_siga1;
    uint32_t last_siga2;
} raw_l2_phy_probe_t;

static volatile bool s_phy_probe_active = false;
static raw_l2_phy_probe_t s_phy_probe;

/* Lock-free single-writer callback (runs in Wi-Fi task); auto-stops after 16 frames (~4ms) */
static void raw_l2_phy_probe_cb(void *buf, wifi_promiscuous_pkt_type_t type) {
    if (!s_phy_probe_active || !buf || type != WIFI_PKT_DATA) {
        return;
    }
    const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
    if (pkt->rx_ctrl.sig_len < 1000) {
        return;
    }
    bool is_ht = false;
    bool is_ampdu = false;
    bool is_bw40 = false;
    bool is_sgi = false;
    uint8_t mcs = 0;
    uint32_t siga1 = 0;
    uint32_t siga2 = 0;
    uint16_t ht_len = 0;
#if SOC_WIFI_HE_SUPPORT
    /* ESP32-C6/C5 Wi-Fi 6 rx_ctrl: cur_bb_format==2 is HT, cur_single_mpdu==0 is A-MPDU.
       48-bit HT-SIG is packed as he_siga1[31:0] (HT-SIG1[23:0] + HT-SIG2[7:0]) and
       he_siga2[15:0] (HT-SIG2[23:8]). Therefore HT-SIG2 bit 7 (Short GI) is bit 31 of he_siga1! */
    is_ht = (pkt->rx_ctrl.cur_bb_format == 2);
    is_ampdu = (pkt->rx_ctrl.cur_single_mpdu == 0);
    siga1 = (uint32_t)pkt->rx_ctrl.he_siga1;
    siga2 = (uint32_t)pkt->rx_ctrl.he_siga2;
    if (is_ht) {
        mcs = (uint8_t)(siga1 & 0x7FU);
        is_bw40 = ((siga1 >> 7) & 1U) != 0;
        ht_len = (uint16_t)((siga1 >> 8) & 0xFFFFU);
        is_sgi = ((siga1 >> 31) & 1U) != 0;
    }
#else
    /* ESP32-S3 legacy rx_ctrl */
    is_ht = (pkt->rx_ctrl.sig_mode == 1);
    is_ampdu = (pkt->rx_ctrl.aggregation != 0);
    if (is_ht) {
        mcs = (uint8_t)pkt->rx_ctrl.mcs;
        is_bw40 = (pkt->rx_ctrl.cwb != 0);
        is_sgi = (pkt->rx_ctrl.sgi != 0);
    }
#endif
    uint32_t ts = (uint32_t)pkt->rx_ctrl.timestamp;
    if (s_phy_probe.data_pkts == 0 || (uint32_t)(ts - s_phy_probe.last_ts) > 50U) {
        s_phy_probe.ppdu_cnt++;
    }
    s_phy_probe.last_ts = ts;
    s_phy_probe.data_pkts++;
    s_phy_probe.rssi_sum += (int32_t)(int8_t)pkt->rx_ctrl.rssi;
    s_phy_probe.nf_sum += (int32_t)(int8_t)pkt->rx_ctrl.noise_floor;
    if (is_ampdu) {
        s_phy_probe.ampdu_pkts++;
    } else {
        s_phy_probe.single_pkts++;
    }
    if (is_ht) {
        s_phy_probe.ht_pkts++;
        s_phy_probe.mcs_sum += mcs;
        s_phy_probe.ht_len_sum += ht_len;
        if (ht_len > s_phy_probe.ht_len_max) s_phy_probe.ht_len_max = ht_len;
        if (mcs < s_phy_probe.mcs_min) s_phy_probe.mcs_min = mcs;
        if (mcs > s_phy_probe.mcs_max) s_phy_probe.mcs_max = mcs;
        if (is_bw40) s_phy_probe.bw40_pkts++;
        if (is_sgi) s_phy_probe.sgi_pkts++;
        s_phy_probe.last_siga1 = siga1;
        s_phy_probe.last_siga2 = siga2;
    }
    if (s_phy_probe.data_pkts >= RAW_L2_PHY_PROBE_TARGET_PKTS) {
        s_phy_probe_active = false;
    }
}

static void raw_l2_run_phy_probe_quick(void) {
    ESP_LOGI(TAG, "PHY_PROBE: starting (heap=%lu min_heap=%lu stack_hwm=%lu)",
             (unsigned long)esp_get_free_heap_size(),
             (unsigned long)esp_get_minimum_free_heap_size(),
             (unsigned long)uxTaskGetStackHighWaterMark(NULL));
    vTaskDelay(pdMS_TO_TICKS(20));

    s_phy_probe_active = false;
    memset(&s_phy_probe, 0, sizeof(s_phy_probe));
    s_phy_probe.mcs_min = 0xFF;

    wifi_promiscuous_filter_t flt = { .filter_mask = WIFI_PROMIS_FILTER_MASK_DATA };
    esp_wifi_set_promiscuous_filter(&flt);
    esp_wifi_set_promiscuous_rx_cb(raw_l2_phy_probe_cb);
    s_phy_probe_active = true;
    esp_wifi_set_promiscuous(true);
    for (int i = 0; i < 5 && s_phy_probe_active; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    s_phy_probe_active = false;
    esp_wifi_set_promiscuous(false);
    esp_wifi_set_promiscuous_rx_cb(NULL);

    raw_l2_phy_probe_t snap = s_phy_probe;
    if (snap.data_pkts == 0) {
        ESP_LOGW(TAG, "PHY_PROBE: 0 large data frames captured");
        return;
    }
    unsigned ampdu_pct = (unsigned)((snap.ampdu_pkts * 100U) / snap.data_pkts);
    int rssi_avg = (int)(snap.rssi_sum / (int32_t)snap.data_pkts);
    int nf_avg = (int)(snap.nf_sum / (int32_t)snap.data_pkts);
    double agg_avg = (snap.ppdu_cnt > 0) ? ((double)snap.data_pkts / (double)snap.ppdu_cnt) : 0.0;
    if (snap.ht_pkts > 0) {
        double mcs_avg = (double)snap.mcs_sum / (double)snap.ht_pkts;
        unsigned bw40_pct = (unsigned)((snap.bw40_pkts * 100U) / snap.ht_pkts);
        unsigned sgi_pct = (unsigned)((snap.sgi_pkts * 100U) / snap.ht_pkts);
        unsigned ht_len_avg = (unsigned)(snap.ht_len_sum / snap.ht_pkts);
        ESP_LOGI(TAG,
                 "PHY_PROBE: data=%lu ht=%lu ampdu=%lu(%u%%) agg=%.1f ht_len=%u/%uB single=%lu | "
                 "mcs=%.1f(%u..%u) bw40=%u%% sgi=%u%% | rssi=%d nf=%d snr=%d | siga=0x%08lx/0x%04lx",
                 (unsigned long)snap.data_pkts, (unsigned long)snap.ht_pkts,
                 (unsigned long)snap.ampdu_pkts, ampdu_pct, agg_avg,
                 ht_len_avg, (unsigned)snap.ht_len_max, (unsigned long)snap.single_pkts,
                 mcs_avg, (unsigned)snap.mcs_min, (unsigned)snap.mcs_max,
                 bw40_pct, sgi_pct, rssi_avg, nf_avg, rssi_avg - nf_avg,
                 (unsigned long)snap.last_siga1, (unsigned long)(snap.last_siga2 & 0xFFFFU));
    } else {
        ESP_LOGI(TAG,
                 "PHY_PROBE: data=%lu ht=0 ampdu=%lu(%u%%) single=%lu | rssi=%d nf=%d snr=%d",
                 (unsigned long)snap.data_pkts, (unsigned long)snap.ampdu_pkts,
                 ampdu_pct, (unsigned long)snap.single_pkts,
                 rssi_avg, nf_avg, rssi_avg - nf_avg);
    }
}
#endif
#endif
#endif

#if !CONFIG_BENCH_MODE_ESPNOW
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        s_peer_connected = false;
        xEventGroupClearBits(s_wifi_events, CONNECTED_BIT);
#if CONFIG_BENCH_MODE_RAW_L2 && !RAW_L2_IS_TX && !CONFIG_BENCH_ROLE_AP
        esp_wifi_internal_reg_rxcb(WIFI_IF_STA, NULL);
#endif
        ESP_LOGW(TAG, "STA disconnected, reconnecting...");
        esp_wifi_connect();
#if !CONFIG_BENCH_MODE_UDP
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_CONNECTED) {
        wifi_event_sta_connected_t *ev = (wifi_event_sta_connected_t *)event_data;
        ESP_LOGI(TAG, "STA connected to AP %02x:%02x:%02x:%02x:%02x:%02x (ch=%u)",
                 ev->bssid[0], ev->bssid[1], ev->bssid[2],
                 ev->bssid[3], ev->bssid[4], ev->bssid[5], (unsigned)ev->channel);
#if CONFIG_BENCH_MODE_RAW_L2 && !RAW_L2_IS_TX && !CONFIG_BENCH_ROLE_AP
        /* Register Raw L2 RX callback after 4-way handshake completes */
        ESP_ERROR_CHECK(esp_wifi_internal_reg_rxcb(WIFI_IF_STA, raw_l2_rx_cb));
#elif CONFIG_BENCH_MODE_RAW_L2 && RAW_L2_IS_TX && !CONFIG_BENCH_ROLE_AP && CONFIG_BENCH_RAW_L2_FIX_MCS7
        raw_l2_apply_fix_rate("STA_CONNECTED");
#endif
        s_peer_connected = true;
        xEventGroupSetBits(s_wifi_events, CONNECTED_BIT);
#endif
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(s_wifi_events, CONNECTED_BIT);
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t *ev = (wifi_event_ap_staconnected_t *)event_data;
        ESP_LOGI(TAG, "STA connected to SoftAP: %02x:%02x:%02x:%02x:%02x:%02x (aid=%d)",
                 ev->mac[0], ev->mac[1], ev->mac[2],
                 ev->mac[3], ev->mac[4], ev->mac[5], (int)ev->aid);
#if CONFIG_BENCH_MODE_RAW_L2 && RAW_L2_IS_TX && CONFIG_BENCH_ROLE_AP
        memcpy(s_peer_sta_mac, ev->mac, 6);
#if CONFIG_BENCH_RAW_L2_FIX_MCS7
        raw_l2_apply_fix_rate("AP_STACONNECTED");
#endif
        s_peer_connected = true;
        xEventGroupSetBits(s_wifi_events, CONNECTED_BIT);
#endif
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *ev = (wifi_event_ap_stadisconnected_t *)event_data;
        ESP_LOGW(TAG, "STA disconnected from SoftAP: %02x:%02x:%02x:%02x:%02x:%02x",
                 ev->mac[0], ev->mac[1], ev->mac[2],
                 ev->mac[3], ev->mac[4], ev->mac[5]);
#if CONFIG_BENCH_MODE_RAW_L2 && RAW_L2_IS_TX && CONFIG_BENCH_ROLE_AP
        s_peer_connected = false;
        xEventGroupClearBits(s_wifi_events, CONNECTED_BIT);
#endif
    }
}
#endif

static void wifi_init_common(void) {
#if CONFIG_IDF_TARGET_ESP32C6 && CONFIG_XIAO_C6_RF_SWITCH
    /* Seeed XIAO ESP32C6 RF switch: GPIO3=LOW enables switch, GPIO14=HIGH selects u.FL external antenna */
    gpio_config_t rf_io = {
        .pin_bit_mask = (1ULL << GPIO_NUM_3) | (1ULL << GPIO_NUM_14),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&rf_io);
    gpio_set_level(GPIO_NUM_3, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(GPIO_NUM_14, 1);
    ESP_LOGI(TAG, "XIAO ESP32C6 RF switch enabled (GPIO3=0, GPIO14=1 u.FL)");
#endif
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "nvs_flash_init returned %s -> erasing NVS", esp_err_to_name(nvs_err));
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t winit_err = esp_wifi_init(&cfg);
    if (winit_err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_init failed: %s (0x%x) | free_heap=%lu dram_free=%lu",
                 esp_err_to_name(winit_err), (unsigned)winit_err,
                 (unsigned long)esp_get_free_heap_size(),
                 (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        ESP_ERROR_CHECK(winit_err);
    }

    wifi_country_t jp_country = {
        .cc = "JP",
        .schan = 1,
        .nchan = 13,
        .max_tx_power = 20, /* dBm (omitting leaves 0 -> clamps PHY TX/ACK power to 2 dBm!) */
        .policy = WIFI_COUNTRY_POLICY_MANUAL,
    };
    ESP_ERROR_CHECK(esp_wifi_set_country(&jp_country));

#if CONFIG_BENCH_MODE_ESPNOW
    esp_netif_create_default_wifi_sta();
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
#if SOC_WIFI_HE_SUPPORT
    ESP_LOGI(TAG, "Hardware: Wi-Fi 6 (11ax) -> selecting 11b/g/n for S3/C6 ESP-NOW v2.0");
#else
    ESP_LOGI(TAG, "Hardware: Wi-Fi 4 (11b/g/n)");
#endif
    ESP_ERROR_CHECK(esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N));
#else
    s_wifi_events = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

#if CONFIG_BENCH_ROLE_AP
#if !CONFIG_BENCH_MODE_RAW_L2
    esp_netif_create_default_wifi_ap();
#endif
    wifi_config_t wifi_cfg = {
        .ap = {
            .ssid = BENCH_SSID,
            .ssid_len = strlen(BENCH_SSID),
            .channel = BENCH_CHANNEL,
#if CONFIG_BENCH_MODE_RAW_L2 && CONFIG_BENCH_RAW_L2_OPEN
            .password = "",
            .max_connection = 2,
            .authmode = WIFI_AUTH_OPEN,
#else
            .password = BENCH_PASS,
            .max_connection = 2,
            .authmode = WIFI_AUTH_WPA2_PSK,
#endif
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    /* Exclude 11AX on C6/C5 so 2.4GHz HT40 (150 Mbps) is permitted */
    ESP_ERROR_CHECK(esp_wifi_set_protocol(WIFI_IF_AP, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT40));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_cfg));
#else
#if !CONFIG_BENCH_MODE_RAW_L2
    esp_netif_create_default_wifi_sta();
#endif
    wifi_config_t wifi_cfg = {
        .sta = {
            .ssid = BENCH_SSID,
#if CONFIG_BENCH_MODE_RAW_L2 && CONFIG_BENCH_RAW_L2_OPEN
            .password = "",
#else
            .password = BENCH_PASS,
#endif
            .channel = BENCH_CHANNEL,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    /* Exclude 11AX on C6/C5 so 2.4GHz HT40 (150 Mbps) is permitted */
    ESP_ERROR_CHECK(esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));
#endif
#endif

    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(CONFIG_BENCH_MAX_TX_POWER_QDBM)); /* TELEC-compliant TX/ACK ceiling (default 78 = 19.5 dBm) */
    int8_t actual_pwr = 0;
    if (esp_wifi_get_max_tx_power(&actual_pwr) == ESP_OK) {
        int pwr_int = actual_pwr / 4;
        int pwr_frac = ((actual_pwr >= 0 ? actual_pwr : -actual_pwr) % 4) * 25;
        ESP_LOGI(TAG, "Country JP (ch 1..13, max=%d dBm) | Wi-Fi TX power=%d.%02d dBm (raw=%d)",
                 (int)jp_country.max_tx_power, pwr_int, pwr_frac, (int)actual_pwr);
    }
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
#if CONFIG_BENCH_MODE_RAW_L2 && RAW_L2_IS_TX && CONFIG_BENCH_RAW_L2_FIX_MCS7
    raw_l2_apply_fix_rate("wifi_start");
#endif
#if CONFIG_BENCH_MODE_ESPNOW
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40));
    ESP_ERROR_CHECK(esp_wifi_set_channel(FAST_ESPNOW_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW));
#elif CONFIG_BENCH_ROLE_AP
    wifi_second_chan_t sec = (BENCH_CHANNEL >= 8) ? WIFI_SECOND_CHAN_BELOW : WIFI_SECOND_CHAN_ABOVE;
    esp_err_t ch_err = esp_wifi_set_channel(BENCH_CHANNEL, sec);
    if (ch_err != ESP_OK) {
        ESP_LOGW(TAG, "esp_wifi_set_channel(%d, %s) returned %s (keeping AP config channel)",
                 BENCH_CHANNEL, sec_chan_str(sec), esp_err_to_name(ch_err));
    }
    uint8_t proto = 0, pri = 0;
    wifi_bandwidth_t bw = WIFI_BW_HT20;
    wifi_second_chan_t cur_sec = WIFI_SECOND_CHAN_NONE;
    esp_wifi_get_protocol(WIFI_IF_AP, &proto);
    esp_wifi_get_bandwidth(WIFI_IF_AP, &bw);
    esp_wifi_get_channel(&pri, &cur_sec);
    ESP_LOGI(TAG, "SoftAP ready: ssid=%s ch=%u(%s) bw=%s proto=0x%02x (11b/g/n)",
             BENCH_SSID, (unsigned)pri, sec_chan_str(cur_sec), bw_str(bw), (unsigned)proto);
#else
    uint8_t proto = 0;
    wifi_bandwidth_t bw = WIFI_BW_HT20;
    esp_wifi_get_protocol(WIFI_IF_STA, &proto);
    esp_wifi_get_bandwidth(WIFI_IF_STA, &bw);
    ESP_LOGI(TAG, "STA ready: target_ssid=%s ch=%d bw=%s proto=0x%02x (11b/g/n, 11ax disabled)",
             BENCH_SSID, BENCH_CHANNEL, bw_str(bw), (unsigned)proto);
#endif
}

#if CONFIG_BENCH_MODE_UDP

#if CONFIG_BENCH_ROLE_AP
static void udp_rx_task(void *arg) {
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(BENCH_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    bind(sock, (struct sockaddr *)&addr, sizeof(addr));

    uint8_t *buf = malloc(PAYLOAD_SIZE);
    while (1) {
        int len = recvfrom(sock, buf, PAYLOAD_SIZE, 0, NULL, NULL);
        if (len >= 4) {
            uint32_t seq;
            memcpy(&seq, buf, 4);
            if (s_rx_pkts > 0 && seq > s_expected_seq) {
                s_rx_drops += (seq - s_expected_seq);
            }
            s_expected_seq = seq + 1;
            s_rx_bytes += len;
            s_rx_pkts++;
        }
    }
}
#else
static void udp_tx_task(void *arg) {
    xEventGroupWaitBits(s_wifi_events, CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
    ESP_LOGI(TAG, "Starting UDP TX burst...");

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    struct sockaddr_in dest = {
        .sin_family = AF_INET,
        .sin_port = htons(BENCH_PORT),
    };
    inet_pton(AF_INET, AP_IP_ADDR, &dest.sin_addr);

    uint8_t *buf = malloc(PAYLOAD_SIZE);
    memset(buf, 0xAA, PAYLOAD_SIZE);
    uint32_t seq = 0;

    while (1) {
        memcpy(buf, &seq, 4);
        int err = sendto(sock, buf, PAYLOAD_SIZE, 0, (struct sockaddr *)&dest, sizeof(dest));
        if (err < 0) {
            vTaskDelay(1);
            continue;
        }
        seq++;
        taskYIELD();
    }
}
#endif

#elif CONFIG_BENCH_MODE_RAW_L2

#if RAW_L2_IS_TX
static void raw_tx_task(void *arg) {
    uint8_t src_mac[6] = {0};
    esp_wifi_get_mac(RAW_L2_IFX, src_mac);

    uint8_t *frame = malloc(14 + RAW_L2_PAYLOAD_SIZE);
    if (!frame) {
        ESP_LOGE(TAG, "raw_tx_task: malloc(%d) failed", 14 + RAW_L2_PAYLOAD_SIZE);
        vTaskDelete(NULL);
        return;
    }
    memset(frame, 0xAA, 14 + RAW_L2_PAYLOAD_SIZE);
    memcpy(frame + 6, src_mac, 6);
#if CONFIG_BENCH_RAW_L2_WMM_VI
    /* Minimal 20B IPv4 header with TOS=0xA0 (DSCP 40 / UP 5 -> WMM AC_VI, TXOP 3.008ms) */
    frame[12] = 0x08;
    frame[13] = 0x00;
    uint8_t *ip = frame + 14;
    ip[0] = 0x45; /* IPv4, IHL=5 */
    ip[1] = 0xA0; /* TOS=0xA0 -> UP 5 -> WMM AC_VI */
    ip[2] = (uint8_t)(RAW_L2_PAYLOAD_SIZE >> 8);
    ip[3] = (uint8_t)(RAW_L2_PAYLOAD_SIZE & 0xFF);
    ip[4] = 0; ip[5] = 0; /* ID */
    ip[6] = 0; ip[7] = 0; /* Flags/Frag */
    ip[8] = 64;           /* TTL */
    ip[9] = 253;          /* Experimental protocol */
    ip[10] = 0; ip[11] = 0;
    ip[12] = 192; ip[13] = 168; ip[14] = 4; ip[15] = 1;
    ip[16] = 192; ip[17] = 168; ip[18] = 4; ip[19] = 2;
    uint32_t csum = 0;
    for (int i = 0; i < 20; i += 2) {
        csum += ((uint32_t)ip[i] << 8) | ip[i + 1];
    }
    while (csum >> 16) csum = (csum & 0xFFFFU) + (csum >> 16);
    uint16_t inv = (uint16_t)(~csum);
    ip[10] = (uint8_t)(inv >> 8);
    ip[11] = (uint8_t)(inv & 0xFF);
    memcpy(frame + 34, RAW_MAGIC, 4);
    const size_t seq_off = 38;
#else
    frame[12] = RAW_ETH_TYPE_HI;
    frame[13] = RAW_ETH_TYPE_LO;
    memcpy(frame + 14, RAW_MAGIC, 4);
    const size_t seq_off = 18;
#endif

    uint32_t seq = 0;
    uint64_t tx_bytes = 0, last_bytes = 0;
    uint32_t tx_pkts = 0, last_pkts = 0;
    uint32_t tx_nomem = 0, last_nomem = 0;
    uint32_t tx_sleeps = 0, last_sleeps = 0;
    uint32_t tx_errs = 0, last_errs = 0;
    uint32_t tx_log_secs = 0;
    int64_t last_log_us = esp_timer_get_time();

    while (1) {
        xEventGroupWaitBits(s_wifi_events, CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
        uint8_t dst_mac[6] = {0};
#if CONFIG_BENCH_ROLE_AP
        memcpy(dst_mac, s_peer_sta_mac, 6);
#else
        wifi_ap_record_t ap_info;
        if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
            memcpy(dst_mac, ap_info.bssid, 6);
        }
#endif
        memcpy(frame, dst_mac, 6);
        ESP_LOGI(TAG, "Starting Raw L2 (esp_wifi_internal_tx, A-MPDU) -> %02x:%02x:%02x:%02x:%02x:%02x (payload=%dB, core=%d)",
                 dst_mac[0], dst_mac[1], dst_mac[2], dst_mac[3], dst_mac[4], dst_mac[5],
                 RAW_L2_PAYLOAD_SIZE, (int)xPortGetCoreID());
        last_log_us = esp_timer_get_time();
        uint32_t nomem_streak = 0;

        while (s_peer_connected) {
            memcpy(frame + seq_off, &seq, 4);
            esp_err_t err = esp_wifi_internal_tx(RAW_L2_IFX, frame, 14 + RAW_L2_PAYLOAD_SIZE);
            if (err == ESP_OK) {
                seq++;
                tx_pkts++;
                tx_bytes += RAW_L2_PAYLOAD_SIZE;
                nomem_streak = 0;
#if portNUM_PROCESSORS == 1
                if ((seq & 63) == 0) {
                    taskYIELD();
                }
#endif
            } else if (err == ESP_ERR_NO_MEM) {
                tx_nomem++;
                nomem_streak++;
#if portNUM_PROCESSORS > 1
                /* Adaptive us backoff: reduces Core 1 spinlock contention on esf_buf while
                   covering a full A-MPDU burst + BA (~6.8ms) before falling back to vTaskDelay(1) */
                if (nomem_streak <= 4) {
                    esp_rom_delay_us(100);
                } else if (nomem_streak <= 12) {
                    esp_rom_delay_us(200);
                } else if (nomem_streak <= 24) {
                    esp_rom_delay_us(400);
                } else {
                    nomem_streak = 0;
                    tx_sleeps++;
                    vTaskDelay(1);
                }
#else
                if (nomem_streak < 10) {
                    taskYIELD();
                } else {
                    nomem_streak = 0;
                    tx_sleeps++;
                    vTaskDelay(1);
                }
#endif
            } else {
                tx_errs++;
                nomem_streak = 0;
                vTaskDelay(1);
            }

            if ((seq & 63) == 0 || err != ESP_OK) {
                int64_t now_us = esp_timer_get_time();
                if (now_us - last_log_us >= 1000000) {
                    double dt = (double)(now_us - last_log_us) / 1e6;
                    double mbps = ((double)(tx_bytes - last_bytes) * 8.0) / (dt * 1e6);
                    uint32_t pps = (uint32_t)((double)(tx_pkts - last_pkts) / dt);
                    uint32_t nomem = tx_nomem - last_nomem;
                    uint32_t sleeps = tx_sleeps - last_sleeps;
                    uint32_t errs = tx_errs - last_errs;
                    tx_log_secs++;
                    uint8_t ch = 0;
                    wifi_second_chan_t sec = WIFI_SECOND_CHAN_NONE;
                    wifi_bandwidth_t bw = WIFI_BW_HT20;
                    esp_wifi_get_channel(&ch, &sec);
                    esp_wifi_get_bandwidth(RAW_L2_IFX, &bw);
                    ESP_LOGI(TAG, "TX: %.2f Mbps | %lu pkt/s | nomem: %lu sleep: %lu err: %lu | ch: %u(%s) bw: %s",
                             mbps, (unsigned long)pps, (unsigned long)nomem,
                             (unsigned long)sleeps, (unsigned long)errs,
                             (unsigned)ch, sec_chan_str(sec), bw_str(bw));
#if CONFIG_BENCH_RAW_L2_STATIS_DUMP
                    if (tx_log_secs == 5 || (tx_log_secs > 5 && ((tx_log_secs - 5) % 15) == 0)) {
                        ESP_LOGI(TAG, "TX_DIAG: heap=%lu min_heap=%lu stack_hwm=%lu",
                                 (unsigned long)esp_get_free_heap_size(),
                                 (unsigned long)esp_get_minimum_free_heap_size(),
                                 (unsigned long)uxTaskGetStackHighWaterMark(NULL));
                        vTaskDelay(pdMS_TO_TICKS(10));
                        esp_wifi_statis_dump(WIFI_STATIS_BUFFER | WIFI_STATIS_RXTX);
                    }
#endif
                    last_bytes = tx_bytes;
                    last_pkts = tx_pkts;
                    last_nomem = tx_nomem;
                    last_sleeps = tx_sleeps;
                    last_errs = tx_errs;
                    last_log_us = now_us;
                }
            }
        }
    }
}
#endif

#else /* Self-Negotiating ESP-NOW v2.0 (fast_espnow.c) */
#if !CONFIG_BENCH_ROLE_AP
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
#endif

#if BENCH_HAS_RX_STATS
static void stats_task(void *arg) {
    uint64_t last_bytes = 0;
    uint32_t last_pkts = 0;
    uint32_t last_drops = 0;
    uint64_t first_bytes = 0;
    int64_t first_rx_us = 0;
    uint32_t rx_active_secs = 0;
    int64_t last_tick_us = esp_timer_get_time();

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        int64_t now_us = esp_timer_get_time();
        double dt = (double)(now_us - last_tick_us) / 1e6;
        if (dt < 0.1) dt = 1.0;
        last_tick_us = now_us;

        portENTER_CRITICAL(&s_rx_stat_mux);
        uint64_t b = s_rx_bytes;
        uint32_t p = s_rx_pkts;
        uint32_t d = s_rx_drops;
        portEXIT_CRITICAL(&s_rx_stat_mux);

        double mbps = ((double)(b - last_bytes) * 8.0) / (dt * 1e6);
        uint32_t pps = (uint32_t)((double)(p - last_pkts) / dt);
        uint32_t drops = d - last_drops;

        double avg_mbps = 0.0;
        bool active_now = (b > last_bytes);
        if (active_now) {
            rx_active_secs++;
            /* Skip first 2s warmup (ADDBA + TRC ramp-up) before anchoring steady-state average */
            if (rx_active_secs == 3) {
                first_rx_us = esp_timer_get_time() - 1000000;
                first_bytes = last_bytes;
            }
            if (first_rx_us != 0) {
                double total_dt = (double)(esp_timer_get_time() - first_rx_us) / 1e6;
                if (total_dt > 0.1) {
                    avg_mbps = ((double)(b - first_bytes) * 8.0) / (total_dt * 1e6);
                }
            } else {
                avg_mbps = mbps;
            }
        }

        uint8_t ch = 0;
        wifi_second_chan_t sec = WIFI_SECOND_CHAN_NONE;
        esp_wifi_get_channel(&ch, &sec);

#if CONFIG_BENCH_MODE_RAW_L2 && !CONFIG_BENCH_ROLE_AP
        int rssi = -127;
        bool has_rssi = (esp_wifi_sta_get_rssi(&rssi) == ESP_OK);
        wifi_phy_mode_t pm = WIFI_PHY_MODE_HT20;
        const char *pm_s = (esp_wifi_sta_get_negotiated_phymode(&pm) == ESP_OK) ? phymode_str(pm) : "NONE";
        wifi_bandwidth_t bw = WIFI_BW_HT20;
        esp_wifi_get_bandwidth(WIFI_IF_STA, &bw);
        ESP_LOGI(TAG, "RX: %.2f Mbps (avg %.2f) | %lu pkt/s | drops: %lu | rssi: %d dBm | ch: %u(%s) bw: %s phy: %s",
                 mbps, avg_mbps, (unsigned long)pps, (unsigned long)drops,
                 has_rssi ? rssi : 0, (unsigned)ch, sec_chan_str(sec), bw_str(bw), pm_s);
        if (active_now && rx_active_secs >= 5 && ((rx_active_secs - 5) % 10) == 0) {
            ESP_LOGI(TAG, "RX_HEALTH: active_s=%lu heap=%lu min_heap=%lu stack_hwm=%lu",
                     (unsigned long)rx_active_secs,
                     (unsigned long)esp_get_free_heap_size(),
                     (unsigned long)esp_get_minimum_free_heap_size(),
                     (unsigned long)uxTaskGetStackHighWaterMark(NULL));
        }
#if defined(CONFIG_SOC_WIFI_HE_SUPPORT) && defined(CONFIG_ESPNOW_MEGA_HW_STATS_DEBUG)
        if (active_now && rx_active_secs >= 3 && ((rx_active_secs - 3) % 5) == 0) {
            ESP_LOGI(TAG, "RX_DIAG: calling hw_debug_stats_dump (heap=%lu stack_hwm=%lu)",
                     (unsigned long)esp_get_free_heap_size(),
                     (unsigned long)uxTaskGetStackHighWaterMark(NULL));
            vTaskDelay(pdMS_TO_TICKS(20));
            hw_debug_stats_dump(TAG, "RAW_L2_RX");
        }
#endif
#else
        ESP_LOGI(TAG, "RX: %.2f Mbps (avg %.2f) | %lu pkt/s | drops: %lu | ch: %u(%s)",
                 mbps, avg_mbps, (unsigned long)pps, (unsigned long)drops,
                 (unsigned)ch, sec_chan_str(sec));
#endif
#if CONFIG_BENCH_MODE_RAW_L2 && !RAW_L2_IS_TX && CONFIG_BENCH_RAW_L2_PHY_PROBE
        if (active_now && rx_active_secs >= 8 && ((rx_active_secs - 8) % 10) == 0) {
            raw_l2_run_phy_probe_quick();
        }
#endif

        last_bytes = b;
        last_pkts = p;
        last_drops = d;
    }
}
#endif

static const char *reset_reason_str(esp_reset_reason_t r) {
    switch (r) {
    case ESP_RST_POWERON:  return "POWERON";
    case ESP_RST_SW:       return "SW";
    case ESP_RST_PANIC:    return "PANIC";
    case ESP_RST_INT_WDT:  return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT:      return "WDT";
    case ESP_RST_DEEPSLEEP:return "DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_USB:      return "USB";
    default:               return "OTHER";
    }
}

void bench_app_main(void) {
    esp_reset_reason_t rst = esp_reset_reason();
    esp_rom_printf("[p2p_bench] early boot (rst=%d)\r\n", (int)rst);
    vTaskDelay(pdMS_TO_TICKS(50));
    ESP_LOGI(TAG, "Boot: reset_reason=%s(%d) | free_heap=%lu dram_free=%lu min_heap=%lu main_stk_hwm=%lu",
             reset_reason_str(rst), (int)rst,
             (unsigned long)esp_get_free_heap_size(),
             (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned long)esp_get_minimum_free_heap_size(),
             (unsigned long)uxTaskGetStackHighWaterMark(NULL));
#if SOC_USB_SERIAL_JTAG_SUPPORTED && CONFIG_BENCH_USB_IGNORE_DTR_RTS_RESET
    /* Volatile register (not eFuse): block host USB DTR/RTS reset/download glitches */
    USB_SERIAL_JTAG.chip_rst.usb_uart_chip_rst_dis = 1;
    USB_SERIAL_JTAG.config_update.config_update = 1;
    ESP_LOGW(TAG, "USB-Serial-JTAG DTR/RTS auto-reset DISABLED (volatile; hold BOOT+RST to flash over USB)");
#endif
    ota_mgr_init_boot_health();
    wifi_init_common();

#if CONFIG_BENCH_MODE_UDP
#if CONFIG_BENCH_ROLE_AP
    xTaskCreate(stats_task, "stats", 4096, NULL, 5, NULL);
    ESP_LOGI(TAG, "Role: SoftAP RX | Mode: UDP");
    xTaskCreate(udp_rx_task, "udp_rx", 4096, NULL, 6, NULL);
#else
    ESP_LOGI(TAG, "Role: STA TX | Mode: UDP");
    xTaskCreate(udp_tx_task, "udp_tx", 4096, NULL, 6, NULL);
#endif
#elif CONFIG_BENCH_MODE_RAW_L2
    ota_mgr_confirm_boot_health();
#if RAW_L2_IS_TX
    ESP_LOGI(TAG, "Role: %s TX | Mode: Raw L2 (esp_wifi_internal_tx, A-MPDU) | statis=%d fix_mcs7=%s open=%d wmm_vi=%d txpwr=%d | heap=%lu",
             RAW_L2_ROLE_STR,
#ifdef CONFIG_BENCH_RAW_L2_STATIS_DUMP
             1,
#else
             0,
#endif
#if defined(CONFIG_BENCH_RAW_L2_FIX_MCS7) && defined(CONFIG_BENCH_RAW_L2_FIX_MCS7_LGI)
             "LGI",
#elif defined(CONFIG_BENCH_RAW_L2_FIX_MCS7)
             "SGI",
#else
             "AUTO",
#endif
#ifdef CONFIG_BENCH_RAW_L2_OPEN
             1,
#else
             0,
#endif
#ifdef CONFIG_BENCH_RAW_L2_WMM_VI
             1,
#else
             0,
#endif
             (int)CONFIG_BENCH_MAX_TX_POWER_QDBM,
             (unsigned long)esp_get_free_heap_size());
#if portNUM_PROCESSORS > 1
    xTaskCreatePinnedToCore(raw_tx_task, "raw_tx", 6144, NULL, 6, NULL, 1);
#else
    xTaskCreate(raw_tx_task, "raw_tx", 6144, NULL, 6, NULL);
#endif
#else
    ESP_LOGI(TAG, "Role: %s RX | Mode: Raw L2 (esp_wifi_internal_reg_rxcb, A-MPDU) | hw_stats=%d phy_probe=%d open=%d | heap=%lu",
             RAW_L2_ROLE_STR,
#if defined(CONFIG_SOC_WIFI_HE_SUPPORT) && defined(CONFIG_ESPNOW_MEGA_HW_STATS_DEBUG)
             1,
#else
             0,
#endif
#ifdef CONFIG_BENCH_RAW_L2_PHY_PROBE
             1,
#else
             0,
#endif
#ifdef CONFIG_BENCH_RAW_L2_OPEN
             1,
#else
             0,
#endif
             (unsigned long)esp_get_free_heap_size());
#if defined(CONFIG_SOC_WIFI_HE_SUPPORT) && defined(CONFIG_ESPNOW_MEGA_HW_STATS_DEBUG)
    hw_debug_stats_init();
#endif
#if CONFIG_BENCH_ROLE_AP
    ESP_ERROR_CHECK(esp_wifi_internal_reg_rxcb(WIFI_IF_AP, raw_l2_rx_cb));
#endif
    xTaskCreate(stats_task, "stats", 6144, NULL, 5, NULL);
#endif
#else
    bool kconfig_is_tx = false;
#if !CONFIG_BENCH_ROLE_AP
    kconfig_is_tx = true;
#endif
    bool role_from_nvs = false;
    rt_cfg_role_t role = rt_cfg_load_bench_role(kconfig_is_tx, &role_from_nvs);
    if (role == RT_CFG_ROLE_TX) {
        uint8_t peer_mac[6];
        char peer_str[18] = "";
        bool peer_from_nvs = false;
        if (!rt_cfg_load_peer_mac(CONFIG_PEER_MAC, peer_mac, peer_str, &peer_from_nvs)) {
            ESP_LOGE(TAG, "Invalid peer MAC (nvs/kconfig '%s', expected AA:BB:CC:DD:EE:FF)", CONFIG_PEER_MAC);
            return;
        }
        ESP_LOGI(TAG, "Role: Self-Negotiating ESP-NOW v2.0 TX (peer=%s, src=%s; role_src=%s)",
                 peer_str, peer_from_nvs ? "nvs" : "kconfig", role_from_nvs ? "nvs" : "kconfig");
        rt_cfg_console_configure_bench(true, kconfig_is_tx, CONFIG_PEER_MAC, peer_str);
        ota_mgr_confirm_boot_health();
        fast_espnow_start_tx(peer_mac);
    } else {
        uint8_t rx_peer_mac[6];
        char rx_peer_str[18] = "";
        bool peer_from_nvs = false;
        bool has_peer = rt_cfg_load_peer_mac(CONFIG_PEER_MAC, rx_peer_mac, rx_peer_str, &peer_from_nvs);
        if (has_peer) {
            fast_espnow_set_configured_peer_ex(rx_peer_mac, peer_from_nvs);
        }
        ESP_LOGI(TAG, "Role: Self-Negotiating ESP-NOW v2.0 RX (peer=%s, src=%s; role_src=%s)",
                 has_peer ? rx_peer_str : "(none)",
                 has_peer ? (peer_from_nvs ? "nvs" : "kconfig") : "none",
                 role_from_nvs ? "nvs" : "kconfig");
        rt_cfg_console_configure_bench(false, kconfig_is_tx, CONFIG_PEER_MAC, has_peer ? rx_peer_str : NULL);
        ota_mgr_confirm_boot_health();
        fast_espnow_start_rx();
    }
#endif
}

#ifndef ESPNOW_UNIFIED_BUILD
void app_main(void) {
    bench_app_main();
}
#endif
