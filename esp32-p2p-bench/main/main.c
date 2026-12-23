// SPDX-License-Identifier: Apache-2.0
#include <stdio.h>
#include <string.h>
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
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
#include "nvs_flash.h"
#include "rt_cfg.h"
#include "ota_mgr.h"
#include "driver/gpio.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"

static const char *TAG = "p2p_bench";

#define BENCH_SSID      "P2P_BENCH"
#define BENCH_PASS      "12345678"
#if CONFIG_FIXED_CHANNEL > 0
#define BENCH_CHANNEL   CONFIG_FIXED_CHANNEL
#else
#define BENCH_CHANNEL   11
#endif
#define BENCH_PORT      5001
#define PAYLOAD_SIZE    1440
#define AP_IP_ADDR      "192.168.4.1"

#if !CONFIG_BENCH_MODE_ESPNOW
static EventGroupHandle_t s_wifi_events;
#define CONNECTED_BIT BIT0
#endif

#if CONFIG_BENCH_ROLE_AP && !CONFIG_BENCH_MODE_ESPNOW
static volatile uint64_t s_rx_bytes = 0;
static volatile uint32_t s_rx_pkts = 0;
static volatile uint32_t s_rx_drops = 0;
static volatile int s_last_rssi = 0;
static volatile uint32_t s_last_rate = 0;
static volatile uint32_t s_last_cwb = 0;
static uint32_t s_expected_seq = 0;
#endif

#if CONFIG_BENCH_MODE_RAW_L2
static const uint8_t RAW_MAGIC[4] = { 0xDE, 0xAD, 0xBE, 0xEF };
#endif

#if !CONFIG_BENCH_MODE_ESPNOW
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(s_wifi_events, CONNECTED_BIT);
        esp_wifi_connect();
#if !CONFIG_BENCH_MODE_UDP
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_CONNECTED) {
        xEventGroupSetBits(s_wifi_events, CONNECTED_BIT);
#endif
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(s_wifi_events, CONNECTED_BIT);
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STACONNECTED) {
        ESP_LOGI(TAG, "STA connected to SoftAP");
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
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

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
    esp_netif_create_default_wifi_ap();
    wifi_config_t wifi_cfg = {
        .ap = {
            .ssid = BENCH_SSID,
            .ssid_len = strlen(BENCH_SSID),
            .channel = BENCH_CHANNEL,
            .password = BENCH_PASS,
            .max_connection = 2,
            .authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_cfg));
#else
    esp_netif_create_default_wifi_sta();
    wifi_config_t wifi_cfg = {
        .sta = {
            .ssid = BENCH_SSID,
            .password = BENCH_PASS,
            .channel = BENCH_CHANNEL,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));
#endif
#endif

    ESP_ERROR_CHECK(esp_wifi_start());
    wifi_country_t jp_country = {
        .cc = "JP",
        .schan = 1,
        .nchan = 13,
        .max_tx_power = 20, /* dBm (omitting leaves 0 -> clamps PHY TX/ACK power to 2 dBm!) */
        .policy = WIFI_COUNTRY_POLICY_MANUAL,
    };
    ESP_ERROR_CHECK(esp_wifi_set_country(&jp_country));
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(CONFIG_BENCH_MAX_TX_POWER_QDBM)); /* TELEC-compliant TX/ACK ceiling (default 78 = 19.5 dBm) */
    int8_t actual_pwr = 0;
    if (esp_wifi_get_max_tx_power(&actual_pwr) == ESP_OK) {
        ESP_LOGI(TAG, "Country JP (ch 1..13, max=%d dBm) | Wi-Fi TX power=%.2f dBm (raw=%d)",
                 (int)jp_country.max_tx_power, actual_pwr / 4.0f, (int)actual_pwr);
    }
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
#if CONFIG_BENCH_MODE_ESPNOW
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40));
    ESP_ERROR_CHECK(esp_wifi_set_channel(FAST_ESPNOW_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW));
#elif CONFIG_BENCH_ROLE_AP
    esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT40);
#else
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40);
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

#define RAW_ETH_TYPE_HI 0x88
#define RAW_ETH_TYPE_LO 0xB5

#if CONFIG_BENCH_ROLE_AP
static esp_err_t raw_l2_rx_cb(void *buffer, uint16_t len, void *eb) {
    if (len >= 14 + 8) {
        const uint8_t *eth = (const uint8_t *)buffer;
        if (eth[12] == RAW_ETH_TYPE_HI && eth[13] == RAW_ETH_TYPE_LO &&
            memcmp(eth + 14, RAW_MAGIC, 4) == 0) {
            uint32_t seq;
            memcpy(&seq, eth + 18, 4);
            if (s_rx_pkts > 0 && seq > s_expected_seq) {
                s_rx_drops += (seq - s_expected_seq);
            }
            s_expected_seq = seq + 1;
            s_rx_bytes += (len - 14);
            s_rx_pkts++;
        }
    }
    if (eb) {
        esp_wifi_internal_free_rx_buffer(eb);
    }
    return ESP_OK;
}
#else
static void raw_tx_task(void *arg) {
    xEventGroupWaitBits(s_wifi_events, CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
    ESP_LOGI(TAG, "Starting Raw L2 (esp_wifi_internal_tx) burst...");

    uint8_t ap_mac[6] = {0};
    wifi_ap_record_t ap_info;
    if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
        memcpy(ap_mac, ap_info.bssid, 6);
    }
    uint8_t sta_mac[6] = {0};
    esp_wifi_get_mac(WIFI_IF_STA, sta_mac);

    uint8_t *frame = malloc(14 + PAYLOAD_SIZE);
    memset(frame, 0xAA, 14 + PAYLOAD_SIZE);

    memcpy(frame, ap_mac, 6);
    memcpy(frame + 6, sta_mac, 6);
    frame[12] = RAW_ETH_TYPE_HI;
    frame[13] = RAW_ETH_TYPE_LO;
    memcpy(frame + 14, RAW_MAGIC, 4);

    uint32_t seq = 0;
    while (1) {
        memcpy(frame + 18, &seq, 4);
        esp_err_t err = esp_wifi_internal_tx(WIFI_IF_STA, frame, 14 + PAYLOAD_SIZE);
        if (err != ESP_OK) {
            vTaskDelay(1);
            continue;
        }
        seq++;
        if ((seq & 7) == 0) {
            taskYIELD();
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

#if CONFIG_BENCH_ROLE_AP && !CONFIG_BENCH_MODE_ESPNOW
static void stats_task(void *arg) {
    uint64_t last_bytes = 0;
    uint32_t last_pkts = 0;
    uint32_t last_drops = 0;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        uint64_t b = s_rx_bytes;
        uint32_t p = s_rx_pkts;
        uint32_t d = s_rx_drops;

        double mbps = ((double)(b - last_bytes) * 8.0) / 1e6;
        uint32_t pps = p - last_pkts;
        uint32_t drops = d - last_drops;

        ESP_LOGI(TAG, "RX: %.2f Mbps | %lu pkt/s | drops: %lu | rssi: %d dBm | rate: %lu cwb: %lu",
                 mbps, (unsigned long)pps, (unsigned long)drops,
                 (int)s_last_rssi, (unsigned long)s_last_rate, (unsigned long)s_last_cwb);

        last_bytes = b;
        last_pkts = p;
        last_drops = d;
    }
}
#endif

void bench_app_main(void) {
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
#if CONFIG_BENCH_ROLE_AP
    xTaskCreate(stats_task, "stats", 4096, NULL, 5, NULL);
    ESP_LOGI(TAG, "Role: SoftAP RX | Mode: Raw L2");
    ESP_ERROR_CHECK(esp_wifi_internal_reg_rxcb(WIFI_IF_AP, raw_l2_rx_cb));
#else
    ESP_LOGI(TAG, "Role: STA TX | Mode: Raw L2");
    xTaskCreate(raw_tx_task, "raw_tx", 4096, NULL, 6, NULL);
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
