// SPDX-License-Identifier: Apache-2.0
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_idf_version.h"
#include "esp_heap_caps.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "soc/soc_caps.h"
#include "driver/gpio.h"

#include "video_proto.h"
#include "fec_rs2.h"
#include "vid_adapt.h"
#include "vid_pacing.h"
#include "moq_now.h"
#include "hw_debug_stats.h"
#include "chan_select.h"
#include "rate_ctrl.h"
#include "link_obs.h"
#include "tx_tpc.h"
#include "rt_cfg.h"
#include "remote_cfg.h"
#include "bcast_beacon.h"
#include "bcast_adapt.h"
#include "idle_sleep.h"
#include "async_log.h"
#include "ota_mgr.h"
#include "ota_service.h"
#include "espnow_mega_send.h"
#include "rx_fb_trig.h"
#include "simd_ab_metrics.h"
#include "vid_flash_rec.h" /* Optional (CONFIG_VIDEO_FLASH_REC=n by default); removal guide in vid_flash_rec.h */

/* 16-byte-aligned internal stride for FEC parity scratch (payload size stays 1446 on air). */
#define VID_CHUNK_PARITY_STRIDE ((VID_CHUNK_PAYLOAD_MAX + 15U) & ~15U)

#if CONFIG_VIDEO_ROLE_TX
#include "esp_camera.h"
#else
#include "driver/usb_serial_jtag.h"
#endif

static const char *TAG = "espnow_vid";

#if CONFIG_VIDEO_ROLE_TX
typedef struct {
    wifi_phy_mode_t  mode;
    wifi_phy_rate_t  rate;
} vid_phy_rung_t;

static const vid_phy_rung_t s_phy_ladder[RATE_CTRL_LADDER_LEN] = {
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
/* Target RX MAC parsed from CONFIG_PEER_MAC (menuconfig) */
static uint8_t C6_RX_MAC[6] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x01 };
#if CONFIG_VIDEO_TX_BROADCAST || CONFIG_VIDEO_BCAST_MULTI_RX
static const uint8_t VID_BCAST_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
#ifdef CONFIG_VIDEO_BCAST_PACE_US
#define VID_TX_BCAST_PACE_US ((uint32_t)CONFIG_VIDEO_BCAST_PACE_US)
#else
#define VID_TX_BCAST_PACE_US VID_PACING_BCAST_DEFAULT_US
#endif
#ifdef CONFIG_VIDEO_BCAST_HIGH_WM
#define VID_TX_BCAST_HIGH_WM CONFIG_VIDEO_BCAST_HIGH_WM
#else
#define VID_TX_BCAST_HIGH_WM VID_PACING_BCAST_DEFAULT_HIGH_WM
#endif
#endif

#endif

#if CONFIG_IDF_TARGET_ESP32C3
#define VID_TARGET_HT40_SUPPORTED 0
#else
#define VID_TARGET_HT40_SUPPORTED 1
#endif

static wifi_bandwidth_t vid_clamp_bw(wifi_bandwidth_t bw) {
#if !VID_TARGET_HT40_SUPPORTED
    (void)bw;
    return WIFI_BW20;
#else
    return bw;
#endif
}

static wifi_second_chan_t vid_clamp_sec(wifi_bandwidth_t bw, wifi_second_chan_t sec) {
    return (vid_clamp_bw(bw) == WIFI_BW40) ? sec : WIFI_SECOND_CHAN_NONE;
}

static void vid_set_wifi_bw_ch(uint8_t ch, wifi_bandwidth_t bw, wifi_second_chan_t sec) {
    wifi_bandwidth_t eff_bw = vid_clamp_bw(bw);
    wifi_second_chan_t eff_sec = vid_clamp_sec(eff_bw, sec);
    (void)esp_wifi_set_bandwidth(WIFI_IF_STA, eff_bw);
    (void)esp_wifi_set_channel(ch, eff_sec);
}


_Static_assert((int)CHAN_SEC_NONE == (int)WIFI_SECOND_CHAN_NONE &&
               (int)CHAN_SEC_ABOVE == (int)WIFI_SECOND_CHAN_ABOVE &&
               (int)CHAN_SEC_BELOW == (int)WIFI_SECOND_CHAN_BELOW,
               "chan_sec_t must match wifi_second_chan_t");

/* Runtime video data mode: unicast 1:1 handshake vs open-loop multi-RX broadcast.
 * Broadcast capability is compiled with CONFIG_VIDEO_BCAST_MULTI_RX; the active mode is
 * persisted in NVS (`mega_cfg/vid_bcast`) and switched with the `bcast` console command. */
#define VID_CFG_NVS_KEY_BCAST "vid_bcast"

static bool s_vid_bcast_mode = false;

static inline bool vid_bcast_default_on(void) {
#if CONFIG_VIDEO_BCAST_MULTI_RX
    return true;
#else
    return false;
#endif
}

static inline bool vid_bcast_multi_active(void) {
#if CONFIG_VIDEO_BCAST_MULTI_RX
    return s_vid_bcast_mode;
#else
    return false;
#endif
}

static inline bool vid_bcast_tx_path(void) {
#if CONFIG_VIDEO_TX_BROADCAST
    return true;
#else
    return vid_bcast_multi_active();
#endif
}

static bool vid_bcast_load_cfg(bool *from_nvs_out) {
    bool found = false;
    uint8_t val = 0U;
    nvs_handle_t h;
    if (nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        uint8_t v = 0U;
        if (nvs_get_u8(h, VID_CFG_NVS_KEY_BCAST, &v) == ESP_OK && v <= 1U) {
            val = v;
            found = true;
        }
        nvs_close(h);
    }
    if (from_nvs_out) *from_nvs_out = found;
#if CONFIG_VIDEO_BCAST_MULTI_RX
    if (!found) val = 1U;
#else
    (void)found;
    val = 0U;
#endif
    return val != 0U;
}

static esp_err_t vid_bcast_save_cfg(bool on) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_u8(h, VID_CFG_NVS_KEY_BCAST, on ? 1U : 0U);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

static esp_err_t vid_bcast_clear_cfg(void) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_erase_key(h, VID_CFG_NVS_KEY_BCAST);
    if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

static const char *vid_bcast_mode_name(bool on) {
    return on ? "broadcast" : "unicast";
}

static bool vid_bcast_handle_cmd(const char *line) {
    if (!line) return false;
    while (*line == ' ' || *line == '\t') line++;
    if (strncmp(line, "bcast", 5) != 0) return false;
    const char *arg = line + 5;
    if (*arg != '\0' && *arg != ' ' && *arg != '\t') return false;
    while (*arg == ' ' || *arg == '\t') arg++;

    char cmd[16] = { 0 };
    size_t ci = 0U;
    while (*arg != '\0' && *arg != ' ' && *arg != '\t' && ci < (sizeof(cmd) - 1U)) {
        cmd[ci++] = *arg++;
    }
    while (*arg == ' ' || *arg == '\t') arg++;

    bool show = (cmd[0] == '\0' || strcmp(cmd, "show") == 0);
    bool on = (strcmp(cmd, "on") == 0);
    bool off = (strcmp(cmd, "off") == 0);
    bool reset = (strcmp(cmd, "reset") == 0 || strcmp(cmd, "default") == 0);
    if (!show && !on && !off && !reset) {
        rt_cfg_console_reply_ext('W', "Usage: bcast [show|on|off|reset]");
        return true;
    }
    if (*arg != '\0') {
        rt_cfg_console_reply_ext('W', "Usage: bcast [show|on|off|reset]");
        return true;
    }

    if (show) {
        bool from_nvs = false;
        bool next = vid_bcast_load_cfg(&from_nvs);
        rt_cfg_console_reply_ext('I', "Video data mode: active=%s | next_boot=%s (src=%s, default=%s)%s",
                             vid_bcast_mode_name(vid_bcast_multi_active()),
                             vid_bcast_mode_name(next),
                             from_nvs ? "nvs" : "kconfig",
                             vid_bcast_mode_name(vid_bcast_default_on()),
                             vid_bcast_default_on() ? "" : " | broadcast not compiled (CONFIG_VIDEO_BCAST_MULTI_RX=n)");
        return true;
    }

#if CONFIG_VIDEO_BCAST_MULTI_RX
    if (on || off) {
        bool target = on;
        esp_err_t err = vid_bcast_save_cfg(target);
        if (err == ESP_OK) {
            if (target == vid_bcast_multi_active()) {
                rt_cfg_console_reply_ext('I', "Saved data mode=%s to NVS (already active; no reboot needed)",
                                     vid_bcast_mode_name(target));
            } else {
                rt_cfg_console_reply_ext('I', "Saved data mode=%s to NVS -> rebooting to switch (was %s)...",
                                     vid_bcast_mode_name(target),
                                     vid_bcast_mode_name(vid_bcast_multi_active()));
                vTaskDelay(pdMS_TO_TICKS(150));
                esp_restart();
            }
        } else {
            rt_cfg_console_reply_ext('E', "Failed to save data mode to NVS: 0x%x", (unsigned)err);
        }
        return true;
    }
    if (reset) {
        esp_err_t err = vid_bcast_clear_cfg();
        if (err == ESP_OK) {
            bool def = vid_bcast_default_on();
            if (def != vid_bcast_multi_active()) {
                rt_cfg_console_reply_ext('I', "Cleared NVS data mode -> rebooting to default=%s (was %s)...",
                                     vid_bcast_mode_name(def),
                                     vid_bcast_mode_name(vid_bcast_multi_active()));
                vTaskDelay(pdMS_TO_TICKS(150));
                esp_restart();
            } else {
                rt_cfg_console_reply_ext('I', "Cleared NVS data mode -> default=%s (already active)",
                                     vid_bcast_mode_name(def));
            }
        } else {
            rt_cfg_console_reply_ext('E', "Failed to clear data mode in NVS: 0x%x", (unsigned)err);
        }
        return true;
    }
#else
    rt_cfg_console_reply_ext('W', "Video broadcast mode is not compiled (build with CONFIG_VIDEO_BCAST_MULTI_RX=y)");
    return true;
#endif
    return true;
}

/* Runtime video data plane: legacy FVI2 chunks vs MoQ-Now Lite (MQ/MCAT).
 * Orthogonal to `bcast`; persisted in NVS (`mega_cfg/vid_moq`) and switched with
 * `moq <on|off|show|reset>`. Both ends must select the same data plane. */
#define VID_CFG_NVS_KEY_MOQ "vid_moq"

static bool s_vid_moq_mode = false;
static bool s_moq_alloc_failed = false;
#if CONFIG_VIDEO_ROLE_TX
static moq_now_tx_t *s_moq_tx = NULL;
#else
static moq_now_rx_t *s_moq_rx = NULL;
static uint8_t      *s_moq_rx_parity = NULL;
static size_t        s_moq_rx_parity_cap = 0U;
#endif

static inline bool vid_moq_compiled(void) {
#if CONFIG_VIDEO_MOQ_ENABLE
    return true;
#else
    return false;
#endif
}

static inline bool vid_moq_default_on(void) {
#if CONFIG_VIDEO_MOQ_ENABLE && CONFIG_VIDEO_MOQ_DEFAULT
    return true;
#else
    return false;
#endif
}

static inline bool vid_moq_active(void) {
#if CONFIG_VIDEO_MOQ_ENABLE
    return s_vid_moq_mode && !s_moq_alloc_failed;
#else
    return false;
#endif
}

static bool vid_moq_load_cfg(bool *from_nvs_out) {
    bool found = false;
    uint8_t val = 0U;
    nvs_handle_t h;
    if (nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        uint8_t v = 0U;
        if (nvs_get_u8(h, VID_CFG_NVS_KEY_MOQ, &v) == ESP_OK && v <= 1U) {
            val = v;
            found = true;
        }
        nvs_close(h);
    }
    if (from_nvs_out) *from_nvs_out = found;
#if CONFIG_VIDEO_MOQ_ENABLE
    if (!found) val = vid_moq_default_on() ? 1U : 0U;
#else
    (void)found;
    val = 0U;
#endif
    return val != 0U;
}

static esp_err_t vid_moq_save_cfg(bool on) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_u8(h, VID_CFG_NVS_KEY_MOQ, on ? 1U : 0U);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

static esp_err_t vid_moq_clear_cfg(void) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_erase_key(h, VID_CFG_NVS_KEY_MOQ);
    if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

static const char *vid_moq_mode_name(bool on) {
    return on ? "MoQ-Now Lite (MQ/MCAT)" : "FVI2 chunks";
}

static bool vid_moq_handle_cmd(const char *line) {
    if (!line) return false;
    while (*line == ' ' || *line == '\t') line++;
    if (strncmp(line, "moq", 3) != 0) return false;
    const char *arg = line + 3;
    if (*arg != '\0' && *arg != ' ' && *arg != '\t') return false;
    while (*arg == ' ' || *arg == '\t') arg++;

    char cmd[16] = { 0 };
    size_t ci = 0U;
    while (*arg != '\0' && *arg != ' ' && *arg != '\t' && ci < (sizeof(cmd) - 1U)) {
        cmd[ci++] = *arg++;
    }
    while (*arg == ' ' || *arg == '\t') arg++;

    bool show = (cmd[0] == '\0' || strcmp(cmd, "show") == 0);
    bool on = (strcmp(cmd, "on") == 0);
    bool off = (strcmp(cmd, "off") == 0);
    bool reset = (strcmp(cmd, "reset") == 0 || strcmp(cmd, "default") == 0);
    if (!show && !on && !off && !reset) {
        rt_cfg_console_reply_ext('W', "Usage: moq [show|on|off|reset]");
        return true;
    }
    if (*arg != '\0') {
        rt_cfg_console_reply_ext('W', "Usage: moq [show|on|off|reset]");
        return true;
    }

    if (show) {
        bool from_nvs = false;
        bool next = vid_moq_load_cfg(&from_nvs);
        rt_cfg_console_reply_ext('I', "Video data plane: active=%s | next_boot=%s (src=%s, default=%s)%s%s",
                             vid_moq_mode_name(vid_moq_active()),
                             vid_moq_mode_name(next),
                             from_nvs ? "nvs" : "kconfig",
                             vid_moq_mode_name(vid_moq_default_on()),
                             s_moq_alloc_failed ? " | MoQ alloc FAILED -> FVI2 fallback" : "",
                             vid_moq_compiled() ? "" : " | MoQ not compiled (CONFIG_VIDEO_MOQ_ENABLE=n)");
        return true;
    }

#if CONFIG_VIDEO_MOQ_ENABLE
    if (on || off) {
        bool target = on;
        esp_err_t err = vid_moq_save_cfg(target);
        if (err == ESP_OK) {
            if (target == s_vid_moq_mode) {
                rt_cfg_console_reply_ext('I', "Saved data plane=%s to NVS (already active; no reboot needed)",
                                     vid_moq_mode_name(target));
            } else {
                rt_cfg_console_reply_ext('I', "Saved data plane=%s to NVS -> rebooting to switch (was %s)...",
                                     vid_moq_mode_name(target),
                                     vid_moq_mode_name(s_vid_moq_mode));
                vTaskDelay(pdMS_TO_TICKS(150));
                esp_restart();
            }
        } else {
            rt_cfg_console_reply_ext('E', "Failed to save data plane to NVS: 0x%x", (unsigned)err);
        }
        return true;
    }
    if (reset) {
        esp_err_t err = vid_moq_clear_cfg();
        if (err == ESP_OK) {
            bool def = vid_moq_default_on();
            if (def != s_vid_moq_mode) {
                rt_cfg_console_reply_ext('I', "Cleared NVS data plane -> rebooting to default=%s (was %s)...",
                                     vid_moq_mode_name(def),
                                     vid_moq_mode_name(s_vid_moq_mode));
                vTaskDelay(pdMS_TO_TICKS(150));
                esp_restart();
            } else {
                rt_cfg_console_reply_ext('I', "Cleared NVS data plane -> default=%s (already active)",
                                     vid_moq_mode_name(def));
            }
        } else {
            rt_cfg_console_reply_ext('E', "Failed to clear data plane in NVS: 0x%x", (unsigned)err);
        }
        return true;
    }
#else
    rt_cfg_console_reply_ext('W', "MoQ data plane is not compiled (build with CONFIG_VIDEO_MOQ_ENABLE=y)");
    return true;
#endif
    return true;
}

static bool vid_bcast_moq_cmd(const char *line) {
    return vid_bcast_handle_cmd(line) || vid_moq_handle_cmd(line);
}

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
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, vid_clamp_bw(WIFI_BW40)));
    ESP_ERROR_CHECK(esp_wifi_set_channel(VID_RENDEZVOUS_CH, vid_clamp_sec(WIFI_BW40, WIFI_SECOND_CHAN_BELOW)));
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
    wifi_bandwidth_t scan_bw = vid_clamp_bw(WIFI_BW40);
    esp_wifi_set_bandwidth(WIFI_IF_STA, scan_bw);
    for (size_t pass = 0; pass < CHAN_AIRTIME_SCAN_PASSES; pass++) {
        for (size_t c = 0; c < CHAN_SELECT_NUM_CANDS; c++) {
            esp_wifi_set_channel(g_chan_cands[c].ch, vid_clamp_sec(scan_bw, (wifi_second_chan_t)g_chan_cands[c].sec));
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

    ESP_LOGI(TAG, "Airtime scan (%ux%ums/ch): Ch1+=%u(%.1f%%) Ch6+=%u(%.1f%%) Ch6-=%u(%.1f%%) Ch11-=%u(%.1f%%) Ch12-=%u(%.1f%%) Ch13-=%u(%.1f%%)",
             (unsigned)CHAN_AIRTIME_SCAN_PASSES, (unsigned)CHAN_AIRTIME_DWELL_MS,
             sums[0].score, sums[0].combined_load_pm / 10.0f,
             sums[1].score, sums[1].combined_load_pm / 10.0f,
             sums[2].score, sums[2].combined_load_pm / 10.0f,
             sums[3].score, sums[3].combined_load_pm / 10.0f,
             sums[4].score, sums[4].combined_load_pm / 10.0f,
             sums[5].score, sums[5].combined_load_pm / 10.0f);
}

#if !CONFIG_VIDEO_ROLE_TX
static tx_tpc_state_t s_rx_tpc;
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
static atomic_int        s_low_wm     = 6;
static atomic_int        s_olla_cdb   = 0;
static volatile uint32_t s_cb_ok      = 0;
static volatile uint32_t s_cb_fail    = 0;

#define VID_TX_DEFAULT_RES ((uint8_t)RT_CFG_VID_RES_720P)
#define VID_TX_DEFAULT_Q   63U
#define VID_TX_DEFAULT_FB  6U
#define VID_TX_DEFAULT_FPS 0U /* 0 = auto per tier (720p 20fps for USB budget) */

static framesize_t tier_to_framesize(vid_res_tier_t tier) {
    switch (tier) {
        case VID_TIER_FHD: return FRAMESIZE_FHD;
        case VID_TIER_HD:  return FRAMESIZE_HD;
        case VID_TIER_VGA:
        default:           return FRAMESIZE_VGA;
    }
}

static vid_res_tier_t vid_res_to_tier(uint8_t res) {
    switch (res) {
        case RT_CFG_VID_RES_1080P: return VID_TIER_FHD;
        case RT_CFG_VID_RES_720P:  return VID_TIER_HD;
        case RT_CFG_VID_RES_VGA:
        default:                   return VID_TIER_VGA;
    }
}

static uint8_t tier_to_vid_res(vid_res_tier_t tier) {
    switch (tier) {
        case VID_TIER_FHD: return (uint8_t)RT_CFG_VID_RES_1080P;
        case VID_TIER_HD:  return (uint8_t)RT_CFG_VID_RES_720P;
        case VID_TIER_VGA:
        default:           return (uint8_t)RT_CFG_VID_RES_VGA;
    }
}

static atomic_int   s_vid_pending_q      = -1;
static atomic_int   s_vid_pending_fps    = -1;
static atomic_bool  s_vid_rcfg_tx_pause  = false;
static atomic_bool  s_vid_tx_stopped     = false;
static uint8_t      s_vid_active_res     = VID_TX_DEFAULT_RES;
static uint8_t      s_vid_active_q       = VID_TX_DEFAULT_Q;
static uint8_t      s_vid_active_fb      = VID_TX_DEFAULT_FB;
static uint8_t      s_vid_active_fps     = VID_TX_DEFAULT_FPS;
static portMUX_TYPE s_vid_rcfg_mux       = portMUX_INITIALIZER_UNLOCKED;
static bool         s_vid_rcfg_pending   = false;
static uint8_t      s_vid_rcfg_src[6];
static uint8_t      s_vid_rcfg_buf[sizeof(remote_cfg_auth_req_t)];
static int          s_vid_rcfg_len       = 0;
static TaskHandle_t s_vid_rcfg_task      = NULL;
static mega_auth_state_t s_vid_rcfg_auth;
static volatile bool     s_vid_tx_rcfg_got_ack = false;
static remote_cfg_ack_t  s_vid_tx_rcfg_last_ack = {0};
static uint32_t          s_vid_tx_rcfg_seq = 1U;
static uint64_t          s_vid_tx_rcfg_exp_nonce = 0U;
static atomic_int        s_vid_tx_rung = -1;
#if CONFIG_VIDEO_BCAST_MULTI_RX
static mega_auth_state_t s_tx_bstats_auth;
static portMUX_TYPE      s_tx_bstats_mux = portMUX_INITIALIZER_UNLOCKED;
static bool              s_tx_got_bstats = false;
static uint8_t           s_tx_bstats_mac[6];
static bcast_rx_stats_t  s_tx_peer_bstats;
#endif

static void vid_tx_on_q_changed(uint8_t new_q) {
    if (!rt_cfg_vid_q_valid(new_q)) return;
    s_vid_active_q = new_q;
    atomic_store_explicit(&s_vid_pending_q, (int)new_q, memory_order_release);
}

static void vid_tx_on_fps_changed(uint8_t new_fps) {
    if (!rt_cfg_vid_fps_valid(new_fps)) return;
    s_vid_active_fps = new_fps;
    atomic_store_explicit(&s_vid_pending_fps, (int)new_fps, memory_order_release);
}

/* Video TX idle sleep (unlinked-only; zero streaming hot-path cost) */
static idle_sleep_state_t s_vid_idle_sleep;
static portMUX_TYPE       s_vid_idle_sleep_mux = portMUX_INITIALIZER_UNLOCKED;
static atomic_uint        s_tx_idle_timeout_s = 0U;
static uint32_t           s_tx_deep_sleep_s = IDLE_SLEEP_WAKE_PERIOD_S;
static atomic_bool        s_tx_idle_usb_inhibit = true;
static bool               s_tx_idle_woke_timer = false;

static void vid_tx_camera_park(void);

static void vid_tx_wait_inflight_idle(uint32_t timeout_ms) {
    int64_t deadline_us = esp_timer_get_time() + (int64_t)timeout_ms * 1000LL;
    while (atomic_load_explicit(&s_inflight, memory_order_acquire) > 0 &&
           esp_timer_get_time() < deadline_us) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

static atomic_bool s_tx_sleep_now_request = false;
static atomic_uint s_tx_sleep_now_sec = IDLE_SLEEP_WAKE_PERIOD_S;

static void vid_tx_sleep_now_handle(void) {
    if (!atomic_exchange_explicit(&s_tx_sleep_now_request, false, memory_order_acq_rel)) {
        return;
    }
    uint32_t sec = (uint32_t)atomic_load_explicit(&s_tx_sleep_now_sec, memory_order_acquire);
    if (sec == 0U) sec = IDLE_SLEEP_WAKE_PERIOD_S;
    ESP_LOGI(TAG, "sleep now: parking camera and entering deep sleep %us", (unsigned)sec);
    vid_tx_wait_inflight_idle(100U);
    vid_tx_camera_park();
    idle_sleep_enter_deep_sleep(sec, -1);
}

static void vid_tx_note_idle_activity(int64_t now_us) {
    portENTER_CRITICAL(&s_vid_idle_sleep_mux);
    idle_sleep_note_activity(&s_vid_idle_sleep, now_us);
    portEXIT_CRITICAL(&s_vid_idle_sleep_mux);
}

static void vid_tx_reset_idle_window(int64_t now_us) {
    portENTER_CRITICAL(&s_vid_idle_sleep_mux);
    idle_sleep_reset_window(&s_vid_idle_sleep, now_us);
    portEXIT_CRITICAL(&s_vid_idle_sleep_mux);
}

static void vid_tx_on_sleep_cfg_changed(uint16_t timeout_s) {
    int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL(&s_vid_idle_sleep_mux);
    idle_sleep_set_timeout(&s_vid_idle_sleep, timeout_s, now_us);
    portEXIT_CRITICAL(&s_vid_idle_sleep_mux);
    atomic_store_explicit(&s_tx_idle_timeout_s, (unsigned)timeout_s, memory_order_release);
}

static void vid_tx_on_sleep_usb_changed(bool inhibit) {
    portENTER_CRITICAL(&s_vid_idle_sleep_mux);
    idle_sleep_set_usb_inhibit(&s_vid_idle_sleep, inhibit);
    portEXIT_CRITICAL(&s_vid_idle_sleep_mux);
    atomic_store_explicit(&s_tx_idle_usb_inhibit, inhibit, memory_order_release);
}

static void vid_tx_sleep_now_cb(uint32_t sleep_sec) {
    atomic_store_explicit(&s_tx_sleep_now_sec,
                          sleep_sec ? sleep_sec : IDLE_SLEEP_WAKE_PERIOD_S,
                          memory_order_release);
    atomic_store_explicit(&s_vid_rcfg_tx_pause, true, memory_order_release);
    atomic_store_explicit(&s_tx_sleep_now_request, true, memory_order_release);
    if (s_tx_task) {
        xTaskNotifyGive(s_tx_task);
    }
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static void vid_tx_init_idle_sleep(void) {
#ifdef CONFIG_VIDEO_IDLE_SLEEP_TIMEOUT_S
    const uint16_t default_timeout_s = (uint16_t)CONFIG_VIDEO_IDLE_SLEEP_TIMEOUT_S;
#else
    const uint16_t default_timeout_s = IDLE_SLEEP_TIMEOUT_DEFAULT_S;
#endif
    bool from_nvs = false;
    uint16_t timeout_s = rt_cfg_load_idle_sleep(default_timeout_s, &from_nvs);
    bool usb_inhibit_from_nvs = false;
    bool usb_inhibit = rt_cfg_load_sleep_usb_inhibit(&usb_inhibit_from_nvs);
    if (!usb_inhibit_from_nvs) {
        /* Camera TX default: stay awake while USB host (console/flashing) is attached. */
        usb_inhibit = true;
    }
    bool woke_timer = idle_sleep_woke_from_timer();
    idle_sleep_cfg_t cfg = {
        .timeout_s       = timeout_s,
        .listen_s        = IDLE_SLEEP_LISTEN_WINDOW_S,
        .usb_listen_s    = IDLE_SLEEP_USB_LISTEN_WINDOW_S,
        .sleep_s         = IDLE_SLEEP_WAKE_PERIOD_S,
        .console_grace_s = IDLE_SLEEP_CONSOLE_GRACE_S,
        .inhibit_on_usb  = usb_inhibit,
    };
    portENTER_CRITICAL(&s_vid_idle_sleep_mux);
    idle_sleep_init(&s_vid_idle_sleep, &cfg, woke_timer, esp_timer_get_time());
    portEXIT_CRITICAL(&s_vid_idle_sleep_mux);
    atomic_store_explicit(&s_tx_idle_timeout_s, (unsigned)timeout_s, memory_order_release);
    s_tx_deep_sleep_s = cfg.sleep_s;
    atomic_store_explicit(&s_tx_idle_usb_inhibit, usb_inhibit, memory_order_release);
    s_tx_idle_woke_timer = woke_timer;
    rt_cfg_console_set_sleep_hook(vid_tx_on_sleep_cfg_changed);
    rt_cfg_console_set_sleep_usb_hook(vid_tx_on_sleep_usb_changed);
    rt_cfg_console_set_sleep_now_hook(vid_tx_sleep_now_cb);
    if (timeout_s > 0U) {
        ESP_LOGI(TAG, "Video TX idle sleep: RF idle %ums/%ums, deep after %us, deep sleep=%us (src=%s, wake=%s, usb_inhibit=%s)",
                 (unsigned)IDLE_RF_WAKE_WINDOW_MS, (unsigned)IDLE_RF_WAKE_INTERVAL_MS,
                 (unsigned)timeout_s, (unsigned)cfg.sleep_s,
                 from_nvs ? "nvs" : "default",
                 woke_timer ? "timer" : "boot/reset",
                 usb_inhibit ? "on" : "off");
    }
}

static void vid_tx_check_idle_sleep(bool deinit_camera) {
    int64_t now_us = esp_timer_get_time();
    int64_t last_con_us = rt_cfg_last_activity_us();
    if (rt_cfg_console_has_pending_rx()) {
        last_con_us = now_us;
    }
    idle_sleep_inputs_t in = {
        .now_us          = now_us,
        .link_active     = s_tx_got_ack && !atomic_load_explicit(&s_vid_tx_stopped, memory_order_acquire),
        .ota_active      = ota_service_is_busy(),
        .remote_active   = atomic_load_explicit(&s_vid_rcfg_tx_pause, memory_order_acquire),
        .usb_connected   = idle_sleep_is_usb_host_connected(),
        .last_console_us = last_con_us,
    };
    idle_sleep_eval_t ev;
    portENTER_CRITICAL(&s_vid_idle_sleep_mux);
    idle_sleep_step(&s_vid_idle_sleep, &in, &ev);
    portEXIT_CRITICAL(&s_vid_idle_sleep_mux);
    if (ev.decision == IDLE_SLEEP_ENTER_DEEP_SLEEP) {
        fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(100));
        int64_t check_us = esp_timer_get_time();
        int64_t late_con_us = rt_cfg_last_activity_us();
        bool pending_rx = rt_cfg_console_has_pending_rx();
        bool late_link = s_tx_got_ack && !atomic_load_explicit(&s_vid_tx_stopped, memory_order_acquire);
        bool late_ota = ota_service_is_busy();
        bool late_rcfg = atomic_load_explicit(&s_vid_rcfg_tx_pause, memory_order_acquire);
        bool late_usb_inhibit = atomic_load_explicit(&s_tx_idle_usb_inhibit, memory_order_acquire) &&
                                idle_sleep_is_usb_host_connected();
        bool disabled_now = false;
        portENTER_CRITICAL(&s_vid_idle_sleep_mux);
        disabled_now = (s_vid_idle_sleep.cfg.timeout_s == 0U);
        portEXIT_CRITICAL(&s_vid_idle_sleep_mux);
        if (disabled_now || pending_rx || late_link || late_ota || late_rcfg || late_usb_inhibit ||
            (late_con_us >= 0 && late_con_us >= now_us)) {
            vid_tx_note_idle_activity(check_us);
            return;
        }
        if (deinit_camera) {
            vid_tx_camera_park();
        }
        vid_tx_wait_inflight_idle(100U);
        idle_sleep_enter_deep_sleep(ev.sleep_s, -1);
    }
}

static bool vid_tx_unlinked_sleep_inhibited(void) {
    if (s_tx_got_ack || ota_service_is_busy() ||
        atomic_load_explicit(&s_vid_rcfg_tx_pause, memory_order_acquire)) {
        return true;
    }
    if (rt_cfg_console_has_pending_rx()) {
        return true;
    }
    if (atomic_load_explicit(&s_tx_idle_usb_inhibit, memory_order_acquire) &&
        idle_sleep_is_usb_host_connected()) {
        return true;
    }
    int64_t now_us = esp_timer_get_time();
    int64_t last_con_us = rt_cfg_last_activity_us();
    if (last_con_us >= 0 && (now_us - last_con_us) <
        (int64_t)IDLE_SLEEP_CONSOLE_GRACE_S * 1000000LL) {
        return true;
    }
    return false;
}

typedef struct {
    const char    *label;
    int            xclk_hz;
    framesize_t    frame_size;
    vid_res_tier_t tier;
    int            jpeg_quality;
    size_t         fb_count;
    int            attempts;
} cam_init_profile_t;

static esp_err_t init_xiao_s3_camera_once(const cam_init_profile_t *prof) {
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
        .xclk_freq_hz = prof->xclk_hz,
        .ledc_timer   = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size   = prof->frame_size,
        .jpeg_quality = prof->jpeg_quality,
        .fb_count     = prof->fb_count,
        .fb_location  = CAMERA_FB_IN_PSRAM,
        .grab_mode    = CAMERA_GRAB_LATEST,
    };
    return esp_camera_init(&config);
}

/*
 * OV3660 framerate & AE tuning (XCLK = 20 MHz high-resolution profiles, 10 MHz VGA fallback):
 * - Stock ov3660.c set_framesize() runs 50-55 MHz SYSCLK with the 16:9 full window
 *   (HTS=2172, VTS=1322) for 1080p and 720p -> ~18-21 fps.
 * - High-rate PLL (ov3660_pll_sysclk): VCO 300 MHz, SYSCLK 75 MHz, PCLK 12.5 MHz.
 *   (VCO 400 MHz / SYSCLK 100 MHz was tested on hardware: OV3660 emits corrupted
 *   JPEG frames with cam_hal NO-SOI, so 75 MHz is the safe ceiling.)
 *   * 1080p (VID_TIER_FHD): full 1920x1080 window (HTS=2172, min VTS=1151) ->
 *     75M / (2172*1151) = 30.0 fps.
 *   * 720p (VID_TIER_HD): native 1:1 centered 1280x720 crop (no scaler) with
 *     HTS=1480, min VTS=845 -> 60.0 fps.
 *   * VGA (VID_TIER_VGA): stock binned window (HTS=2300, VTS=783) with
 *     60 MHz SYSCLK / 12 MHz PCLK (VCO=240 MHz) -> 33.3 fps.
 * - AE guard: explicitly keep night-mode OFF (set_aec2(0)), AEC/AGC ON (leaving
 *   ov3660_settings.h gain ceiling 0x3A18/0x3A19=0x00F8 ~15.5x untouched), and
 *   clamp 50/60Hz max exposure (0x3A02/0x3A14) to VTS-4 so low light never drops FPS.
 */
static uint16_t ov3660_vts_for_fps(uint32_t sysclk_hz, uint16_t hts, uint16_t min_vts, uint8_t target_fps) {
    if (target_fps == 0U) {
        return min_vts;
    }
    uint32_t denom = (uint32_t)hts * (uint32_t)target_fps;
    if (denom == 0U) return min_vts;
    uint32_t vts = (sysclk_hz + (denom / 2U)) / denom;
    if (vts < min_vts) vts = min_vts;
    if (vts > 16380U)  vts = 16380U;
    return (uint16_t)vts;
}

static bool ov3660_pll_sysclk(sensor_t *s, uint32_t sysclk_hz) {
    if (!s || !s->set_pll) {
        return false;
    }
    uint32_t vco_mhz = sysclk_hz / 250000U; /* SYSCLK = VCO / 4 */
    if (vco_mhz * 250000U != sysclk_hz) {
        return false;
    }
    if (vco_mhz < 150U || vco_mhz > 500U) {
        return false;
    }
    uint32_t xclk_mhz = s->xclk_freq_hz / 1000000U;
    if (xclk_mhz == 0U || (vco_mhz % xclk_mhz) != 0U) {
        return false;
    }
    uint32_t mult = vco_mhz / xclk_mhz;
    if (mult < 1U || mult > 31U) {
        return false;
    }
    uint32_t pclk_div = (vco_mhz + 12U) / 25U; /* ~12.5 MHz PCLK */
    if (pclk_div < 1U || pclk_div > 31U) {
        return false;
    }
    return s->set_pll(s, 0, (uint8_t)mult, 1, 0, 0, 0, 1, (uint8_t)pclk_div) == 0;
}

static bool ov3660_pll_60m(sensor_t *s) {
    return ov3660_pll_sysclk(s, 60000000U);
}

static void tune_ov3660_framerate(sensor_t *s, vid_res_tier_t tier, uint8_t target_fps) {
    if (!s || s->id.PID != OV3660_PID) {
        return;
    }

    uint32_t sysclk_hz = 50000000U;
    uint16_t hts = 2172U;
    uint16_t target_vts = 1322U;
    const char *mode_desc = "default";

    if (tier == VID_TIER_HD) {
        bool high_rate_ok = false;
        if (ov3660_pll_sysclk(s, 75000000U)) {
            sysclk_hz = 75000000U;
            hts = 1480U;
            uint16_t vts = ov3660_vts_for_fps(sysclk_hz, hts, 845U, target_fps);
            if (s->set_res_raw &&
                s->set_res_raw(s, 368, 402, 1679, 1133, 16, 6, hts, vts, 1280, 720, false, false) == 0) {
                target_vts = vts;
                mode_desc = "720p 1280x720 1:1 crop @75MHz (VCO=300M, PCLK=12.5M)";
                high_rate_ok = true;
            }
        }
        if (!high_rate_ok) {
            /* Fallback: centered 1600x900 crop + ISP 1.25x downscale to 1280x720. */
            hts = 1880U;
            sysclk_hz = ov3660_pll_60m(s) ? 60000000U : 50000000U;
            target_vts = ov3660_vts_for_fps(sysclk_hz, hts, 960U, target_fps);
            if (s->set_res_raw &&
                s->set_res_raw(s, 224, 318, 1855, 1229, 16, 6, hts, target_vts, 1280, 720, true, false) == 0) {
                mode_desc = (sysclk_hz == 60000000U)
                    ? "720p crop1600x900+scale @60MHz"
                    : "720p crop1600x900+scale @50MHz";
            }
        }
    } else if (tier == VID_TIER_FHD) {
        bool high_rate_ok = false;
        if (ov3660_pll_sysclk(s, 75000000U)) {
            sysclk_hz = 75000000U;
            hts = 2172U;
            uint16_t vts = ov3660_vts_for_fps(sysclk_hz, hts, 1151U, target_fps);
            if (s->set_res_raw &&
                s->set_res_raw(s, 64, 242, 2015, 1333, 16, 6, hts, vts, 1920, 1080, false, false) == 0) {
                target_vts = vts;
                mode_desc = "1080p 1920x1080 @75MHz (VCO=300MHz, PCLK=12.5M)";
                high_rate_ok = true;
            } else if (s->set_reg) {
                target_vts = vts;
                s->set_reg(s, 0x380e, 0xFFFF, target_vts);
                mode_desc = "1080p @75MHz (VCO=300MHz, PCLK=12.5M)";
                high_rate_ok = true;
            }
        }
        if (!high_rate_ok) {
            hts = 2172U;
            sysclk_hz = ov3660_pll_60m(s) ? 60000000U : 50000000U;
            target_vts = ov3660_vts_for_fps(sysclk_hz, hts, 1322U, target_fps);
            mode_desc = (sysclk_hz == 60000000U) ? "1080p @60MHz" : "1080p @50MHz";
            if (s->set_reg) {
                s->set_reg(s, 0x380e, 0xFFFF, target_vts);
            }
        }
    } else {
        hts = 2300U;
        sysclk_hz = ov3660_pll_60m(s) ? 60000000U : 50000000U;
        target_vts = ov3660_vts_for_fps(sysclk_hz, hts, 783U, target_fps);
        mode_desc = (sysclk_hz == 60000000U) ? "VGA binned @60MHz" : "VGA binned @50MHz";
        if (s->set_reg) {
            s->set_reg(s, 0x380e, 0xFFFF, target_vts);
        }
    }

    /* Keep Auto Exposure & Auto Gain enabled, disable night-mode frame-rate drop */
    if (s->set_aec2)          s->set_aec2(s, 0);
    if (s->set_exposure_ctrl) s->set_exposure_ctrl(s, 1);
    if (s->set_gain_ctrl)     s->set_gain_ctrl(s, 1);

    /* Clamp AEC 60Hz (0x3A02) and 50Hz (0x3A14) max exposure lines to VTS - 4 */
    uint16_t max_exp = (target_vts > 4U) ? (uint16_t)(target_vts - 4U) : target_vts;
    if (s->set_reg) {
        s->set_reg(s, 0x3a02, 0xFFFF, max_exp);
        s->set_reg(s, 0x3a14, 0xFFFF, max_exp);
    }

    float est_fps = (float)sysclk_hz / ((float)hts * (float)target_vts);
    char req_s[8];
    ESP_LOGI(TAG, "OV3660 tuned: %s (req_fps=%s -> %.1ffps, HTS=%u VTS=%u) | AE=on, AGC=on, night_mode=off, max_exp=%u",
             mode_desc, rt_cfg_format_vid_fps(target_fps, req_s, sizeof(req_s)),
             est_fps, (unsigned)hts, (unsigned)target_vts, (unsigned)max_exp);
}

/*
 * OV3660 ISP colour tuning (matches still-photo-test commit 92580e26, keeping
 * set_aec2(0) and stock gain ceiling untouched so low-light 30 FPS stays stable):
 * - Driver supports saturation -4..4 (CMX), contrast -3..3, ae_level -5..5.
 * - Direct SDE saturation boost MUST run AFTER set_contrast/set_saturation:
 *   esp32-camera initializes SATU=0x40 (1.0x) and SATV=0x2c (0.69x), leaving
 *   V-channel (red/green) chroma attenuated by 31% even at max CMX saturation.
 */
static void tune_ov3660_color(sensor_t *s) {
    if (!s) {
        return;
    }
    if (s->set_special_effect) s->set_special_effect(s, 0);
    if (s->set_whitebal)       s->set_whitebal(s, 1);
    if (s->set_awb_gain)       s->set_awb_gain(s, 1);
    if (s->set_wb_mode)        s->set_wb_mode(s, 3); /* Office WB to reduce warm yellow indoor cast */
    if (s->set_ae_level)       s->set_ae_level(s, 0);
    if (s->set_brightness)     s->set_brightness(s, 0);
    if (s->set_contrast)       s->set_contrast(s, 1);
    if (s->set_saturation)     s->set_saturation(s, 4);
    if (s->set_sharpness)      s->set_sharpness(s, 0); /* Avoid sharpening sensor grain */
    if (s->set_denoise)        s->set_denoise(s, 5);
    if (s->set_bpc)            s->set_bpc(s, 1);
    if (s->set_wpc)            s->set_wpc(s, 1);
    if (s->set_raw_gma)        s->set_raw_gma(s, 1);
    if (s->set_lenc)           s->set_lenc(s, 1);

    if (s->id.PID == OV3660_PID && s->get_reg && s->set_reg) {
        /* Work around esp32-camera ov3660.c set_gainceiling() bug: it writes the enum value
         * (GAINCEILING_8X=2) directly into 0x3A18/0x3A19 instead of fixed-point 4.4 gain.
         * Stock ov3660_settings.h uses 0x00F8 (~15.5x); 0x0080 = 8.0x caps indoor noise. */
        s->set_reg(s, 0x3a18, 0xFF, 0x00);
        s->set_reg(s, 0x3a19, 0xFF, 0x80);
        int r5001 = s->get_reg(s, 0x5001, 0xFF);
        int r5580 = s->get_reg(s, 0x5580, 0xFF);
        int r5588 = s->get_reg(s, 0x5588, 0xFF);
        if (r5001 >= 0) s->set_reg(s, 0x5001, 0xFF, r5001 | 0x80);   /* Enable SDE */
        if (r5580 >= 0) s->set_reg(s, 0x5580, 0xFF, r5580 | 0x06);   /* Enable SDE sat + contrast */
        if (r5588 >= 0) s->set_reg(s, 0x5588, 0xFF, r5588 & ~0x40);  /* Manual UV saturation */
        s->set_reg(s, 0x5583, 0xFF, 0x58);                           /* SATU: 0x40 (1.0x) -> 0x58 (1.38x) */
        s->set_reg(s, 0x5584, 0xFF, 0x48);                           /* SATV: 0x2c (0.69x) -> 0x48 (1.13x) */
        ESP_LOGI(TAG, "OV3660 color tuned: WB=office(3) sat=4 con=1 ae=0 gc=0x0080(8x) sharp=0 denoise=5 | SDE 0x5001=0x%02x 0x5580=0x%02x 0x5588=0x%02x SATU=0x%02x SATV=0x%02x",
                 s->get_reg(s, 0x5001, 0xFF), s->get_reg(s, 0x5580, 0xFF),
                 s->get_reg(s, 0x5588, 0xFF), s->get_reg(s, 0x5583, 0xFF),
                 s->get_reg(s, 0x5584, 0xFF));
    }
}

static uint8_t vid_tx_auto_fps_for_tier(vid_res_tier_t tier) {
    /* 720p at 20 fps keeps 25-36 KB JPEG frames inside the Full-Speed USB display budget. */
    return (tier == VID_TIER_HD) ? 20U : 0U;
}

static esp_err_t init_xiao_s3_camera(uint8_t req_res, uint8_t req_q, uint8_t req_fb, uint8_t req_fps,
                                     vid_res_tier_t *init_tier_out, int *init_q_out, uint8_t *init_fb_out) {
    vid_res_tier_t pri_tier = vid_res_to_tier(req_res);
    char pri_label[48];
    snprintf(pri_label, sizeof(pri_label), "primary %s@20MHz fb=%u q%u",
             rt_cfg_vid_res_name(req_res), (unsigned)req_fb, (unsigned)req_q);

    const cam_init_profile_t profiles[] = {
        { pri_label,                  20000000, tier_to_framesize(pri_tier), pri_tier, (int)req_q, (size_t)req_fb, 3 },
        { "fallback 720p@20MHz fb=2", 20000000, FRAMESIZE_HD,  VID_TIER_HD,  20, 2, 2 },
        { "fallback VGA@10MHz fb=1",  10000000, FRAMESIZE_VGA, VID_TIER_VGA, 24, 1, 2 },
    };

    esp_err_t last_err = ESP_FAIL;
    for (size_t pi = 0; pi < (sizeof(profiles) / sizeof(profiles[0])); pi++) {
        const cam_init_profile_t *prof = &profiles[pi];
        for (int attempt = 1; attempt <= prof->attempts; attempt++) {
            esp_err_t err = init_xiao_s3_camera_once(prof);
            if (err == ESP_OK) {
                sensor_t *s = esp_camera_sensor_get();
                if (s) {
                    s->set_vflip(s, 0);
                    s->set_hmirror(s, 0);
                    tune_ov3660_framerate(s, prof->tier,
                                          req_fps ? req_fps : vid_tx_auto_fps_for_tier(prof->tier));
                    tune_ov3660_color(s);
                }
                if (init_tier_out) *init_tier_out = prof->tier;
                if (init_q_out)    *init_q_out    = prof->jpeg_quality;
                if (init_fb_out)   *init_fb_out   = (uint8_t)prof->fb_count;
                ESP_LOGI(TAG, "Camera initialized (%s, attempt=%d/%d, dynamic_q=%d, FEC=%d+%d)",
                         prof->label, attempt, prof->attempts,
#ifdef CONFIG_VIDEO_DYNAMIC_QUALITY
                         1,
#else
                         0,
#endif
                         CONFIG_VIDEO_FEC_K, CONFIG_VIDEO_FEC_M);
                return ESP_OK;
            }
            last_err = err;
            ESP_LOGW(TAG, "Camera init failed (%s, attempt %d/%d): %s (0x%x)",
                     prof->label, attempt, prof->attempts, esp_err_to_name(err), (unsigned)err);
            (void)esp_camera_deinit();
            vTaskDelay(pdMS_TO_TICKS(300));
        }
    }
    ESP_LOGE(TAG, "Camera init exhausted all retries and fallbacks (last_err=0x%x)", (unsigned)last_err);
    return last_err;
}

static bool s_tx_peer_learned = false;
static uint8_t s_tx_bonded_peer[6] = {0};
static bool s_tx_peer_pinned  = false;

static bool is_placeholder_peer_mac(const uint8_t mac[6]) {
    static const uint8_t ph[6] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x01 };
    return memcmp(mac, ph, 6) == 0;
}

static bool is_valid_unicast_mac(const uint8_t mac[6]) {
    if (!mac) return false;
    bool all_zero = true;
    for (int i = 0; i < 6; i++) {
        if (mac[i] != 0) { all_zero = false; break; }
    }
    if (all_zero) return false;
    return (mac[0] & 0x01U) == 0U; /* reject multicast/broadcast */
}

static void format_masked_mac(const uint8_t mac[6], char out[18]) {
    snprintf(out, 18, "%02X:%02X:**:**:%02X:%02X", mac[0], mac[1], mac[4], mac[5]);
}

static bool vid_tx_ota_get_peer(uint8_t out_mac[6]) {
    if (!is_valid_unicast_mac(C6_RX_MAC) || is_placeholder_peer_mac(C6_RX_MAC)) return false;
    memcpy(out_mac, C6_RX_MAC, 6);
    return true;
}

static void vid_tx_ota_restore_peer_rate(void) {
    if (!is_valid_unicast_mac(C6_RX_MAC) || is_placeholder_peer_mac(C6_RX_MAC)) return;
    int r = atomic_load_explicit(&s_vid_tx_rung, memory_order_acquire);
    if (r >= 0 && r < RATE_CTRL_LADDER_LEN) {
        set_peer_rate_only(C6_RX_MAC, s_phy_ladder[r].mode, s_phy_ladder[r].rate);
    }
}

static uint8_t vid_tx_current_channel(void) {
    uint8_t ch = 0U;
    wifi_second_chan_t sec = WIFI_SECOND_CHAN_NONE;
    if (esp_wifi_get_channel(&ch, &sec) == ESP_OK && ch >= 1U && ch <= 13U) {
        return ch;
    }
    return VID_RENDEZVOUS_CH;
}

#if CONFIG_VIDEO_BCAST_MULTI_RX
static void bcast_tx_learn_peer(const uint8_t src_mac[6], const char *src_tag) {
    if (!vid_bcast_multi_active() || !is_valid_unicast_mac(src_mac) || s_tx_peer_pinned) return;
    bool changed = !s_tx_peer_learned || (memcmp(C6_RX_MAC, src_mac, 6) != 0);
    if (changed) {
        memcpy(C6_RX_MAC, src_mac, 6);
        s_tx_peer_learned = true;
        add_or_update_peer(C6_RX_MAC, vid_tx_current_channel(), WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
        char ms[18];
        format_masked_mac(C6_RX_MAC, ms);
        ESP_LOGI(TAG, "BCAST TX learned peer MAC %s (from %s, ch=%u; bonding last_peer to NVS)",
                 ms, src_tag ? src_tag : "rx", (unsigned)vid_tx_current_channel());
    }
}
#endif

static void vid_tx_rcfg_worker_task(void *arg) {
    (void)arg;
    while (1) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(200));

        uint8_t src_mac[6];
        uint8_t buf[sizeof(remote_cfg_auth_req_t)];
        int len = 0;
        bool has_req = false;

        portENTER_CRITICAL(&s_vid_rcfg_mux);
        if (s_vid_rcfg_pending) {
            memcpy(src_mac, s_vid_rcfg_src, 6);
            memcpy(buf, s_vid_rcfg_buf, sizeof(buf));
            len = s_vid_rcfg_len;
            s_vid_rcfg_pending = false;
            has_req = true;
        }
        portEXIT_CRITICAL(&s_vid_rcfg_mux);

        if (!has_req) continue;

        remote_cfg_req_t req;
        uint64_t req_nonce = 0U;
        if (!remote_cfg_decode_req_ex(buf, (size_t)len, &s_vid_rcfg_auth, &req, &req_nonce)) {
            ESP_LOGW(TAG, "Video TX remote cfg: invalid/unauth/replayed request dropped");
            continue;
        }
#if CONFIG_VIDEO_BCAST_MULTI_RX
        if (vid_bcast_multi_active()) {
            if (s_tx_peer_pinned && !remote_cfg_peer_mac_allowed(src_mac, C6_RX_MAC, true)) {
                char src_s[18], exp_s[18];
                rt_cfg_format_mac(src_mac, src_s);
                rt_cfg_format_mac(C6_RX_MAC, exp_s);
                ESP_LOGW(TAG, "Video TX remote cfg REJECTED (untrusted src=%s, pinned peer=%s)", src_s, exp_s);
                continue;
            }
            bcast_tx_learn_peer(src_mac, "rcfg");
        } else
#endif
        {
            if (!remote_cfg_peer_mac_allowed(src_mac, C6_RX_MAC, true)) {
                char src_s[18], exp_s[18];
                rt_cfg_format_mac(src_mac, src_s);
                rt_cfg_format_mac(C6_RX_MAC, exp_s);
                ESP_LOGW(TAG, "Video TX remote cfg REJECTED (untrusted src=%s, peer=%s)", src_s, exp_s);
                continue;
            }
        }

        remote_cfg_status_t st = REMOTE_CFG_STATUS_OK;
        bool will_reboot = false;
        bool will_sleep_now = false;
        uint16_t sleep_now_arg = 0U;

        vid_tx_note_idle_activity(esp_timer_get_time());

        if (req.op == (uint8_t)REMOTE_CFG_OP_SET_CHAN) {
            if (rt_cfg_save_fixed_ch((uint8_t)req.arg0) == ESP_OK) {
                will_reboot = true;
            } else {
                st = REMOTE_CFG_STATUS_ERR_NVS;
            }
        } else if (req.op == (uint8_t)REMOTE_CFG_OP_REBOOT) {
            will_reboot = true;
        } else if (req.op == (uint8_t)REMOTE_CFG_OP_SLEEP_NOW) {
            will_sleep_now = true;
            sleep_now_arg = req.arg0;
        } else if (req.op == (uint8_t)REMOTE_CFG_OP_SET_VID_RES) {
            esp_err_t err = (req.arg0 == REMOTE_CFG_VID_RESET_ARG)
                ? rt_cfg_clear_vid_res()
                : rt_cfg_save_vid_res((uint8_t)req.arg0);
            if (err == ESP_OK) {
                will_reboot = true;
            } else {
                st = REMOTE_CFG_STATUS_ERR_NVS;
            }
        } else if (req.op == (uint8_t)REMOTE_CFG_OP_SET_VID_Q) {
            bool is_reset = (req.arg0 == 0U || req.arg0 == REMOTE_CFG_VID_RESET_ARG);
            esp_err_t err = is_reset ? rt_cfg_clear_vid_q() : rt_cfg_save_vid_q((uint8_t)req.arg0);
            if (err == ESP_OK) {
                vid_tx_on_q_changed(is_reset ? VID_TX_DEFAULT_Q : (uint8_t)req.arg0);
            } else {
                st = REMOTE_CFG_STATUS_ERR_NVS;
            }
        } else if (req.op == (uint8_t)REMOTE_CFG_OP_SET_VID_FB) {
            bool is_reset = (req.arg0 == 0U || req.arg0 == REMOTE_CFG_VID_RESET_ARG);
            esp_err_t err = is_reset ? rt_cfg_clear_vid_fb() : rt_cfg_save_vid_fb((uint8_t)req.arg0);
            if (err == ESP_OK) {
                will_reboot = true;
            } else {
                st = REMOTE_CFG_STATUS_ERR_NVS;
            }
        } else if (req.op == (uint8_t)REMOTE_CFG_OP_SET_VID_FPS) {
            bool is_reset = (req.arg0 == REMOTE_CFG_VID_RESET_ARG);
            uint8_t new_fps = is_reset ? VID_TX_DEFAULT_FPS : (uint8_t)req.arg0;
            esp_err_t err = is_reset ? rt_cfg_clear_vid_fps() : rt_cfg_save_vid_fps(new_fps);
            if (err == ESP_OK) {
                vid_tx_on_fps_changed(new_fps);
            } else {
                st = REMOTE_CFG_STATUS_ERR_NVS;
            }
        } else if (req.op == (uint8_t)REMOTE_CFG_OP_SET_SLEEP) {
            if (rt_cfg_save_idle_sleep(req.arg0) == ESP_OK) {
                vid_tx_on_sleep_cfg_changed(req.arg0);
            } else {
                st = REMOTE_CFG_STATUS_ERR_NVS;
            }
        } else if (req.op == (uint8_t)REMOTE_CFG_OP_SET_TX_RUN) {
            bool stop_now = (req.arg0 == 0U);
            atomic_store_explicit(&s_vid_tx_stopped, stop_now, memory_order_release);
            if (!stop_now) {
                vid_tx_note_idle_activity(esp_timer_get_time());
            }
        } else if (req.op == (uint8_t)REMOTE_CFG_OP_SET_APP_MODE) {
#ifdef ESPNOW_UNIFIED_BUILD
            esp_err_t merr = (req.arg0 == REMOTE_CFG_VID_RESET_ARG)
                ? rt_cfg_clear_app_mode()
                : rt_cfg_save_app_mode((uint8_t)req.arg0);
            if (merr == ESP_OK) {
                will_reboot = true;
            } else {
                st = REMOTE_CFG_STATUS_ERR_NVS;
            }
#else
            st = REMOTE_CFG_STATUS_ERR_UNSUP;
#endif
        } else if (req.op == (uint8_t)REMOTE_CFG_OP_SET_VID_MOQ) {
#if CONFIG_VIDEO_MOQ_ENABLE
            esp_err_t merr = (req.arg0 == REMOTE_CFG_VID_RESET_ARG)
                ? vid_moq_clear_cfg()
                : vid_moq_save_cfg(req.arg0 != 0U);
            if (merr == ESP_OK) {
                will_reboot = true;
            } else {
                st = REMOTE_CFG_STATUS_ERR_NVS;
            }
#else
            st = REMOTE_CFG_STATUS_ERR_UNSUP;
#endif
        } else if (req.op != (uint8_t)REMOTE_CFG_OP_SHOW) {
            st = REMOTE_CFG_STATUS_ERR_UNSUP;
        }

        bool ch_nvs = false, slp_nvs = false;
        uint8_t next_ch      = rt_cfg_load_fixed_ch((uint8_t)CONFIG_FIXED_CHANNEL, &ch_nvs);
        uint8_t next_res     = rt_cfg_load_vid_res(VID_TX_DEFAULT_RES, NULL);
        uint8_t next_q       = rt_cfg_load_vid_q(VID_TX_DEFAULT_Q, NULL);
        uint8_t next_fb      = rt_cfg_load_vid_fb(VID_TX_DEFAULT_FB, NULL);
        uint8_t next_fps     = rt_cfg_load_vid_fps(VID_TX_DEFAULT_FPS, NULL);
        uint16_t sleep_sec   = rt_cfg_load_idle_sleep(IDLE_SLEEP_TIMEOUT_DEFAULT_S, &slp_nvs);

        remote_cfg_ack_t ack;
        memset(&ack, 0, sizeof(ack));
        ack.op             = req.op;
        ack.status         = (uint8_t)st;
        ack.seq            = req.seq;
        ack.active_ch      = vid_tx_current_channel();
        ack.next_fixed_ch  = next_ch;
        ack.active_role    = (uint8_t)RT_CFG_ROLE_TX;
        ack.next_role      = (uint8_t)RT_CFG_ROLE_TX;
        memcpy(ack.peer_mac, C6_RX_MAC, 6);
        ack.flags          = REMOTE_CFG_FLAG_PEER_SET |
                             (ch_nvs ? REMOTE_CFG_FLAG_CH_NVS : 0U) |
                             (slp_nvs ? REMOTE_CFG_FLAG_SLEEP_NVS : 0U);
        ack.will_reboot    = will_reboot ? 1U : 0U;
        ack.uptime_ms      = (uint32_t)(esp_timer_get_time() / 1000LL);
        ack.vid_cfg_packed = remote_cfg_pack_vid(next_res, next_q, next_fb);
        if (sleep_sec > 0U) {
            ack.vid_cfg_packed |= 0x2000U; /* bit13: video TX idle sleep enabled */
        }
        if (atomic_load_explicit(&s_vid_tx_stopped, memory_order_acquire)) {
            ack.vid_cfg_packed |= 0x1000U; /* bit12: video TX stopped/paused */
        }
        if (req.op == (uint8_t)REMOTE_CFG_OP_SET_SLEEP) {
            /* Carry exact sleep_timeout_s in SET_SLEEP ACK (bit14 stays 0) */
            ack.sleep_timeout_s = sleep_sec;
        } else {
            remote_cfg_ack_set_vid_fps(&ack, next_fps);
        }

        char nfps_s[8];
        ESP_LOGI(TAG, "Video TX remote cfg op=%s arg=%u -> %s (res=%s q=%u fb=%u fps=%s sleep=%us reboot=%u)",
                 remote_cfg_op_name((remote_cfg_op_t)req.op), (unsigned)req.arg0,
                 remote_cfg_status_name(st), rt_cfg_vid_res_name(next_res),
                 (unsigned)next_q, (unsigned)next_fb,
                 rt_cfg_format_vid_fps(next_fps, nfps_s, sizeof(nfps_s)),
                 (unsigned)sleep_sec, (unsigned)ack.will_reboot);

        uint8_t ack_wire[sizeof(remote_cfg_auth_ack_t)];
        size_t ack_len = (s_vid_rcfg_auth.enabled && req_nonce != 0U)
            ? remote_cfg_encode_auth_ack(ack_wire, sizeof(ack_wire), &ack, req_nonce, s_vid_rcfg_auth.psk)
            : remote_cfg_encode_ack(ack_wire, sizeof(ack_wire), &ack);
        if (ack_len > 0U) {
            atomic_store_explicit(&s_vid_rcfg_tx_pause, true, memory_order_release);
            vTaskDelay(pdMS_TO_TICKS(25));
            add_or_update_peer(src_mac, vid_tx_current_channel(), WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
            espnow_mega_send(src_mac, ack_wire, ack_len);
            vTaskDelay(pdMS_TO_TICKS(25));
            if (!will_reboot && !will_sleep_now) {
                atomic_store_explicit(&s_vid_rcfg_tx_pause, false, memory_order_release);
            }
        }

        if (will_reboot && st == REMOTE_CFG_STATUS_OK) {
            ESP_LOGI(TAG, "Video TX remote cfg: rebooting now to apply changes...");
            vTaskDelay(pdMS_TO_TICKS(250));
            esp_restart();
        }
        if (will_sleep_now && st == REMOTE_CFG_STATUS_OK) {
            uint32_t sec = idle_sleep_resolve_now_sec(sleep_now_arg, sleep_sec);
            ESP_LOGI(TAG, "Video TX remote cfg: entering immediate deep sleep for %lus after ACK...", (unsigned long)sec);
            vTaskDelay(pdMS_TO_TICKS(150));
            vid_tx_sleep_now_cb(sec);
        }
    }
}

static esp_err_t vid_tx_remote_cfg_cmd(uint8_t op, uint16_t arg0) {
    if (!is_valid_unicast_mac(C6_RX_MAC) || is_placeholder_peer_mac(C6_RX_MAC)) {
        rt_cfg_console_reply_ext('W', "Remote cfg: TX has no learned/configured peer MAC yet");
        return ESP_ERR_INVALID_STATE;
    }
    uint32_t seq = s_vid_tx_rcfg_seq++;
    if (s_vid_tx_rcfg_seq == 0U) s_vid_tx_rcfg_seq = 1U;
    uint8_t wire[sizeof(remote_cfg_auth_req_t)];
    size_t wire_len;
    if (s_vid_rcfg_auth.enabled) {
        uint64_t nonce = mega_auth_next_nonce(&s_vid_rcfg_auth);
        s_vid_tx_rcfg_exp_nonce = nonce;
        wire_len = remote_cfg_encode_auth_req(wire, sizeof(wire), (remote_cfg_op_t)op, arg0, seq,
                                              nonce, s_vid_rcfg_auth.psk);
    } else {
        s_vid_tx_rcfg_exp_nonce = 0U;
        wire_len = remote_cfg_encode_req(wire, sizeof(wire), (remote_cfg_op_t)op, arg0, seq);
    }
    if (wire_len == 0U) {
        rt_cfg_console_reply_ext('E', "Remote cfg: invalid op=%u arg=%u", (unsigned)op, (unsigned)arg0);
        return ESP_ERR_INVALID_ARG;
    }

    atomic_store_explicit(&s_vid_rcfg_tx_pause, true, memory_order_release);
    vTaskDelay(pdMS_TO_TICKS(30));

    uint8_t cur_ch = VID_RENDEZVOUS_CH;
    wifi_second_chan_t cur_sec = WIFI_SECOND_CHAN_NONE;
    wifi_bandwidth_t cur_bw = WIFI_BW40;
    if (esp_wifi_get_channel(&cur_ch, &cur_sec) != ESP_OK || cur_ch < 1U || cur_ch > 13U) {
        cur_ch = VID_RENDEZVOUS_CH;
        cur_sec = WIFI_SECOND_CHAN_BELOW;
    }
    (void)esp_wifi_get_bandwidth(WIFI_IF_STA, &cur_bw);
    add_or_update_peer(C6_RX_MAC, cur_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);

    remote_cfg_ack_t ack;
    memset(&ack, 0, sizeof(ack));
    bool got = false;
    int primary_attempts = (cur_ch != VID_RENDEZVOUS_CH) ? 3 : 5;
    for (int attempt = 0; attempt < primary_attempts && !got; attempt++) {
        portENTER_CRITICAL(&s_vid_rcfg_mux);
        s_vid_tx_rcfg_got_ack = false;
        portEXIT_CRITICAL(&s_vid_rcfg_mux);
        (void)espnow_mega_send(C6_RX_MAC, wire, wire_len);
        for (int w = 0; w < 25; w++) {
            vTaskDelay(pdMS_TO_TICKS(10));
            portENTER_CRITICAL(&s_vid_rcfg_mux);
            if (s_vid_tx_rcfg_got_ack && s_vid_tx_rcfg_last_ack.seq == seq) {
                ack = s_vid_tx_rcfg_last_ack;
                s_vid_tx_rcfg_got_ack = false;
                got = true;
            }
            portEXIT_CRITICAL(&s_vid_rcfg_mux);
            if (got) break;
        }
    }

    if (remote_cfg_should_try_rendezvous(cur_ch, VID_RENDEZVOUS_CH, got)) {
        esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW40);
        esp_wifi_set_channel(VID_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);
        add_or_update_peer(C6_RX_MAC, VID_RENDEZVOUS_CH, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
        for (int attempt = 0; attempt < 3 && !got; attempt++) {
            portENTER_CRITICAL(&s_vid_rcfg_mux);
            s_vid_tx_rcfg_got_ack = false;
            portEXIT_CRITICAL(&s_vid_rcfg_mux);
            (void)espnow_mega_send(C6_RX_MAC, wire, wire_len);
            for (int w = 0; w < 25; w++) {
                vTaskDelay(pdMS_TO_TICKS(10));
                portENTER_CRITICAL(&s_vid_rcfg_mux);
                if (s_vid_tx_rcfg_got_ack && s_vid_tx_rcfg_last_ack.seq == seq) {
                    ack = s_vid_tx_rcfg_last_ack;
                    s_vid_tx_rcfg_got_ack = false;
                    got = true;
                }
                portEXIT_CRITICAL(&s_vid_rcfg_mux);
                if (got) break;
            }
        }
        esp_wifi_set_bandwidth(WIFI_IF_STA, cur_bw);
        esp_wifi_set_channel(cur_ch, cur_sec);
        add_or_update_peer(C6_RX_MAC, cur_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
    }

    vTaskDelay(pdMS_TO_TICKS(25));
    atomic_store_explicit(&s_vid_rcfg_tx_pause, false, memory_order_release);
    if (!got) {
        rt_cfg_console_reply_ext('W', "Remote cfg '%s' TIMEOUT (no ACK on Ch %u%s)",
                                 remote_cfg_op_name((remote_cfg_op_t)op), (unsigned)cur_ch,
                                 (cur_ch != VID_RENDEZVOUS_CH) ? "+ch11" : "");
        return ESP_ERR_TIMEOUT;
    }
    char next_ch_s[8];
    rt_cfg_console_reply_ext('I', "Remote RX ACK [%s]: status=%s | ch=%u next_ch=%s | reboot=%s | up=%lums",
                             remote_cfg_op_name((remote_cfg_op_t)ack.op),
                             remote_cfg_status_name((remote_cfg_status_t)ack.status),
                             (unsigned)ack.active_ch,
                             rt_cfg_format_ch(ack.next_fixed_ch, next_ch_s, sizeof(next_ch_s)),
                             ack.will_reboot ? "yes" : "no",
                             (unsigned long)ack.uptime_ms);
    return (ack.status == REMOTE_CFG_STATUS_OK) ? ESP_OK : ESP_FAIL;
}

static void tx_recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    if (ota_service_on_rx_frame((info && info->src_addr) ? info->src_addr : C6_RX_MAC, data, len)) {
#if CONFIG_VIDEO_BCAST_MULTI_RX
        if (vid_bcast_multi_active() && info && info->src_addr) bcast_tx_learn_peer(info->src_addr, "ota");
#endif
        return;
    }
    if (len >= (int)sizeof(remote_cfg_req_t)) {
        uint32_t rmagic = 0U;
        memcpy(&rmagic, data, sizeof(rmagic));
        if (rmagic == REMOTE_CFG_MAGIC && data[5] == (uint8_t)REMOTE_CFG_MSG_ACK &&
            len >= (int)sizeof(remote_cfg_ack_t)) {
            remote_cfg_ack_t ack;
            if (remote_cfg_decode_ack_ex(data, (size_t)len, &s_vid_rcfg_auth, s_vid_tx_rcfg_exp_nonce, &ack)) {
                portENTER_CRITICAL(&s_vid_rcfg_mux);
                s_vid_tx_rcfg_last_ack = ack;
                s_vid_tx_rcfg_got_ack = true;
                portEXIT_CRITICAL(&s_vid_rcfg_mux);
            }
            return;
        }
        if (rmagic == REMOTE_CFG_MAGIC && data[5] == (uint8_t)REMOTE_CFG_MSG_REQ) {
            portENTER_CRITICAL(&s_vid_rcfg_mux);
            if (!s_vid_rcfg_pending) {
                if (info && info->src_addr) {
                    memcpy(s_vid_rcfg_src, info->src_addr, 6);
                } else {
                    memset(s_vid_rcfg_src, 0, 6);
                }
                size_t copy_len = ((size_t)len > sizeof(s_vid_rcfg_buf)) ? sizeof(s_vid_rcfg_buf) : (size_t)len;
                memcpy(s_vid_rcfg_buf, data, copy_len);
                s_vid_rcfg_len = (int)copy_len;
                s_vid_rcfg_pending = true;
            }
            portEXIT_CRITICAL(&s_vid_rcfg_mux);
            if (s_vid_rcfg_task) {
                xTaskNotifyGive(s_vid_rcfg_task);
            }
            return;
        }
    }
#if CONFIG_VIDEO_BCAST_MULTI_RX
    if (vid_bcast_multi_active() && len >= (int)sizeof(bcast_rx_stats_t)) {
        uint32_t smagic = 0U;
        memcpy(&smagic, data, sizeof(smagic));
        if (smagic == BCAST_STATS_MAGIC) {
            bcast_rx_stats_t st;
            if (bcast_rx_stats_decode_ex(data, (size_t)len, &s_tx_bstats_auth, &st, NULL)) {
                portENTER_CRITICAL(&s_tx_bstats_mux);
                s_tx_peer_bstats = st;
                if (info && info->src_addr) {
                    memcpy(s_tx_bstats_mac, info->src_addr, 6);
                } else {
                    memset(s_tx_bstats_mac, 0, 6);
                }
                s_tx_got_bstats = true;
                portEXIT_CRITICAL(&s_tx_bstats_mux);
            }
            return;
        }
    }
#endif
    if (len < (int)offsetof(vid_ctrl_pkt_t, rx_fec_recovered)) return;
    const vid_ctrl_pkt_t *cp = (const vid_ctrl_pkt_t *)data;
    if (cp->magic != VID_CTRL_MAGIC) return;
    if (cp->msg_type == VID_MSG_HELLO_ACK) {
        memset(&s_tx_ack, 0, sizeof(s_tx_ack));
        memcpy(&s_tx_ack, cp, len < (int)sizeof(s_tx_ack) ? len : (int)sizeof(s_tx_ack));
        s_tx_got_ack = true;
    } else if (cp->msg_type == VID_MSG_FEEDBACK) {
#if CONFIG_VIDEO_BCAST_MULTI_RX
        if (vid_bcast_multi_active() && info && info->src_addr) bcast_tx_learn_peer(info->src_addr, "fb");
#endif
        memset(&s_tx_fb, 0, sizeof(s_tx_fb));
        memcpy(&s_tx_fb, cp, len < (int)sizeof(s_tx_fb) ? len : (int)sizeof(s_tx_fb));
        s_tx_got_fb = true;
    }
}

static bool vid_tx_preempted(void) {
    return ota_service_is_busy() ||
           atomic_load_explicit(&s_vid_rcfg_tx_pause, memory_order_acquire) ||
           atomic_load_explicit(&s_vid_tx_stopped, memory_order_acquire);
}

#if ESP_IDF_VERSION_MAJOR >= 6
static void tx_send_cb(const esp_now_send_info_t *tx_info, esp_now_send_status_t status) {
    (void)tx_info;
#else
static void tx_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status) {
    (void)mac_addr;
#endif
    if (ota_service_is_busy() || atomic_load_explicit(&s_vid_rcfg_tx_pause, memory_order_acquire)) {
        return;
    }
    if (status == ESP_NOW_SEND_SUCCESS) {
        s_cb_ok++;
        int off = atomic_load_explicit(&s_olla_cdb, memory_order_relaxed);
        if (off < 400) atomic_fetch_add_explicit(&s_olla_cdb, 1, memory_order_relaxed);
    } else {
        s_cb_fail++;
        int off = atomic_load_explicit(&s_olla_cdb, memory_order_relaxed);
        int next_off = off - 19; if (next_off < -600) next_off = -600; atomic_store_explicit(&s_olla_cdb, next_off, memory_order_relaxed);
    }
    int prev = atomic_load_explicit(&s_inflight, memory_order_relaxed);
    bool dec_ok = false;
    while (prev > 0) {
        if (atomic_compare_exchange_weak_explicit(&s_inflight, &prev, prev - 1,
                                                  memory_order_seq_cst, memory_order_relaxed)) {
            dec_ok = true;
            break;
        }
    }
    if (dec_ok && (prev - 1) <= atomic_load_explicit(&s_low_wm, memory_order_relaxed) &&
        atomic_exchange_explicit(&s_waiting, false, memory_order_seq_cst) &&
        s_tx_task != NULL) {
        xTaskNotifyGive(s_tx_task);
    }
}

static esp_err_t vid_tx_connectionless_idle_set(bool enable) {
    esp_err_t err = ESP_OK;
    if (enable) {
        err = esp_now_set_wake_window(IDLE_RF_WAKE_WINDOW_MS);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "esp_now_set_wake_window(%u) failed: %s",
                     (unsigned)IDLE_RF_WAKE_WINDOW_MS, esp_err_to_name(err));
            return err;
        }
        err = esp_wifi_connectionless_module_set_wake_interval(IDLE_RF_WAKE_INTERVAL_MS);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "connectionless wake interval(%u) failed: %s",
                     (unsigned)IDLE_RF_WAKE_INTERVAL_MS, esp_err_to_name(err));
        }
    } else {
        err = esp_wifi_connectionless_module_set_wake_interval(ESP_WIFI_CONNECTIONLESS_INTERVAL_DEFAULT_MODE);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "connectionless wake interval(default) failed: %s", esp_err_to_name(err));
        }
        esp_err_t werr = esp_now_set_wake_window(65535U);
        if (werr != ESP_OK) {
            ESP_LOGW(TAG, "esp_now_set_wake_window(max) failed: %s", esp_err_to_name(werr));
        }
        if (err == ESP_OK) err = werr;
    }
    return err;
}

static void tx_wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data) {
    (void)arg;
    (void)base;
    (void)data;
    if (id == WIFI_EVENT_CONNECTIONLESS_MODULE_WAKE_INTERVAL_START) {
        TaskHandle_t task = s_tx_task;
        if (task) {
            xTaskNotifyGive(task);
        }
    }
}

static uint32_t compute_adaptive_pace_us(int rung, float per_pct) {
#if CONFIG_VIDEO_TX_BROADCAST || CONFIG_VIDEO_BCAST_MULTI_RX
    if (vid_bcast_tx_path()) {
        return vid_pacing_compute_bcast_us(rung, per_pct, VID_TX_BCAST_PACE_US, g_rate_ladder_meta[rung].pkt_us);
    }
#endif
#if CONFIG_VIDEO_TX_PACING_ADAPTIVE
    const bool adaptive = true;
#else
    const bool adaptive = false;
#endif
    return vid_pacing_compute_us(rung, per_pct, adaptive, g_rate_ladder_meta[rung].pkt_us);
}

static void vid_clamp_tx_watermarks(int *high_wm, int *low_wm) {
#if ESP_IDF_VERSION_MAJOR >= 6 && CONFIG_IDF_TARGET_ESP32S3 && (!defined(CONFIG_ESPNOW_MEGA_WIFI_GLOBAL_LOCK_WA) || !CONFIG_ESPNOW_MEGA_WIFI_GLOBAL_LOCK_WA)
    /* ESP-IDF 6.1.1 Wi-Fi FW (5bb751d) on ESP32-S3 with Octal PSRAM deadlocks
     * TX completion callbacks when >=~18-20 ESP-NOW frames are simultaneously
     * in flight. Clamping high_wm <= 6 eliminated the freeze over 60s soak. */
    if (high_wm && *high_wm > 6) {
        *high_wm = 6;
    }
    if (low_wm && high_wm && *low_wm >= *high_wm) {
        *low_wm = (*high_wm > 1) ? (*high_wm / 2) : 1;
    }
#else
    (void)high_wm;
    (void)low_wm;
#endif
}

static bool send_paced_packet(const uint8_t *pkt, size_t pkt_len, int high_wm,
                              int64_t *next_pace_us, uint32_t pace_us, int64_t deadline_us) {
    int64_t now = esp_timer_get_time();
    if (now > deadline_us || vid_tx_preempted()) {
        return false; /* Stale frame or OTA/rcfg preemption: abort immediately */
    }
    if (pace_us > 0 && now < *next_pace_us) {
        int64_t wait_us = *next_pace_us - now;
        if (wait_us > 1500) {
            vTaskDelay(pdMS_TO_TICKS((uint32_t)(wait_us / 1000)));
        } else if (wait_us > 20) {
            esp_rom_delay_us((uint32_t)wait_us);
        }
        if (esp_timer_get_time() > deadline_us || vid_tx_preempted()) {
            return false; /* Re-check deadline/OTA immediately after pacing wait */
        }
    }

    while (atomic_load_explicit(&s_inflight, memory_order_seq_cst) >= high_wm) {
        if (esp_timer_get_time() > deadline_us || vid_tx_preempted()) {
            return false;
        }
        atomic_store_explicit(&s_waiting, true, memory_order_seq_cst);
        if (atomic_load_explicit(&s_inflight, memory_order_seq_cst) > atomic_load_explicit(&s_low_wm, memory_order_relaxed)) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
        }
        atomic_store_explicit(&s_waiting, false, memory_order_seq_cst);
    }

    while (1) {
        if (esp_timer_get_time() > deadline_us || vid_tx_preempted()) {
            return false; /* Final deadline/OTA check right before air enqueue */
        }

        atomic_fetch_add_explicit(&s_inflight, 1, memory_order_acq_rel);
#if CONFIG_VIDEO_TX_BROADCAST || CONFIG_VIDEO_BCAST_MULTI_RX
        const uint8_t *dst_mac = vid_bcast_tx_path() ? VID_BCAST_MAC : C6_RX_MAC;
        esp_err_t err = espnow_mega_send(dst_mac, pkt, pkt_len);
#else
        esp_err_t err = espnow_mega_send(C6_RX_MAC, pkt, pkt_len);
#endif
        if (err == ESP_OK) {
            break;
        }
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

#if CONFIG_VIDEO_BCAST_MULTI_RX
static void vid_tx_send_bcast_beacon(uint8_t cur_ch, wifi_bandwidth_t cur_bw, wifi_second_chan_t cur_sec,
                                     int rung, const fec_adapt_state_t *fec_st, uint32_t pace_us,
                                     bool leader_active, uint32_t *seq_io) {
    bcast_beacon_t bcn;
    memset(&bcn, 0, sizeof(bcn));
    bcn.group_id  = (uint16_t)CONFIG_VIDEO_BCAST_GROUP_ID;
    bcn.stream_id = (uint16_t)CONFIG_VIDEO_BCAST_STREAM_ID;
    bcn.channel   = cur_ch;
    bcn.bw        = (cur_bw == WIFI_BW40) ? BCAST_BW_HT40 : BCAST_BW_HT20;
    bcn.second_ch = (cur_bw == WIFI_BW40) ? (uint8_t)cur_sec : (uint8_t)CHAN_SEC_NONE;
    bcn.rung      = (uint8_t)rung;
    bcn.fec_k     = (fec_st && fec_st->fec_m > 0U) ? fec_st->fec_k : 0U;
    bcn.fec_m     = fec_st ? fec_st->fec_m : 0U;
    bcn.fec_d     = fec_st ? fec_st->interleave : 1U;
    bcn.pace_us   = (pace_us > 65535U) ? 65535U : (uint16_t)pace_us;
    bcn.seq       = seq_io ? (++(*seq_io)) : 1U;
    bcn.flags     = leader_active ? BCAST_BEACON_FLAG_LEADER_FB : 0U;

    uint8_t wire[sizeof(bcast_beacon_auth_t)];
    size_t wlen = 0U;
    if (s_vid_rcfg_auth.enabled) {
        uint64_t nonce = mega_auth_next_nonce(&s_vid_rcfg_auth);
        wlen = bcast_beacon_encode_auth(wire, sizeof(wire), &bcn, nonce, s_vid_rcfg_auth.psk);
    } else {
        wlen = bcast_beacon_encode(wire, sizeof(wire), &bcn);
    }
    if (wlen == 0U) return;
    /* Keep s_inflight balanced with tx_send_cb() */
    atomic_fetch_add_explicit(&s_inflight, 1, memory_order_acq_rel);
    if (espnow_mega_send(VID_BCAST_MAC, wire, wlen) != ESP_OK) {
        atomic_fetch_sub_explicit(&s_inflight, 1, memory_order_acq_rel);
    }
}
#endif

#if CONFIG_VIDEO_TX_PIPELINE && CONFIG_IDF_TARGET_ESP32S3
static QueueHandle_t s_cam_cap_q       = NULL;
static TaskHandle_t  s_cam_cap_task    = NULL;
static atomic_bool   s_cam_cap_paused  = false;
static atomic_bool   s_cam_cap_exit    = false;
static atomic_bool   s_cam_cap_running = false;
static portMUX_TYPE  s_cam_cap_sync_mux = portMUX_INITIALIZER_UNLOCKED;
static bool          s_cam_cap_stop_claimed = false;
static volatile bool s_cam_pipe_active = false;

static void cam_cap_producer_task(void *arg) {
    (void)arg;
    atomic_store_explicit(&s_cam_cap_running, true, memory_order_release);
    while (!atomic_load_explicit(&s_cam_cap_exit, memory_order_acquire)) {
        if (atomic_load_explicit(&s_cam_cap_paused, memory_order_acquire)) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        if (atomic_load_explicit(&s_cam_cap_paused, memory_order_acquire) ||
            atomic_load_explicit(&s_cam_cap_exit, memory_order_acquire)) {
            esp_camera_fb_return(fb);
            continue;
        }
        if (xQueueSend(s_cam_cap_q, &fb, pdMS_TO_TICKS(5)) != pdPASS) {
            esp_camera_fb_return(fb);
        }
    }
    bool self_delete = false;
    portENTER_CRITICAL(&s_cam_cap_sync_mux);
    s_cam_cap_task = NULL;
    atomic_store_explicit(&s_cam_cap_running, false, memory_order_release);
    self_delete = !s_cam_cap_stop_claimed;
    portEXIT_CRITICAL(&s_cam_cap_sync_mux);
    if (self_delete) {
        vTaskDelete(NULL);
    }
    while (1) {
        vTaskDelay(portMAX_DELAY);
    }
}

static void cam_pipe_start(void) {
    if (s_cam_pipe_active) return;
    atomic_store_explicit(&s_cam_cap_paused, false, memory_order_release);
    atomic_store_explicit(&s_cam_cap_exit, false, memory_order_release);
    portENTER_CRITICAL(&s_cam_cap_sync_mux);
    s_cam_cap_stop_claimed = false;
    portEXIT_CRITICAL(&s_cam_cap_sync_mux);
    s_cam_cap_q = xQueueCreate(1, sizeof(camera_fb_t *));
    if (!s_cam_cap_q) {
        ESP_LOGE(TAG, "FATAL: cam_cap queue create failed (free=%lu B); falling back to serial TX",
                 (unsigned long)esp_get_free_heap_size());
        return;
    }
    BaseType_t rc = xTaskCreatePinnedToCore(cam_cap_producer_task, "cam_cap", 4096, NULL, 18, &s_cam_cap_task, 0);
    if (rc != pdPASS) {
        s_cam_cap_task = NULL;
        vQueueDelete(s_cam_cap_q);
        s_cam_cap_q = NULL;
        ESP_LOGE(TAG, "FATAL: cam_cap task create failed (rc=%d, free=%lu B, largest_8bit=%lu B); falling back to serial TX",
                 (int)rc, (unsigned long)esp_get_free_heap_size(),
                 (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        return;
    }
    s_cam_pipe_active = true;
    ESP_LOGI(TAG, "TX dual-core capture pipeline ENABLED (cam_cap on Core 0, q_depth=1)");
}

static void cam_pipe_stop(void) {
    if (!s_cam_pipe_active) return;
    atomic_store_explicit(&s_cam_cap_exit, true, memory_order_release);
    atomic_store_explicit(&s_cam_cap_paused, true, memory_order_release);
    for (int i = 0; i < 30 && atomic_load_explicit(&s_cam_cap_running, memory_order_acquire); i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    TaskHandle_t kill_handle = NULL;
    portENTER_CRITICAL(&s_cam_cap_sync_mux);
    if (s_cam_cap_task != NULL) {
        kill_handle = s_cam_cap_task;
        s_cam_cap_stop_claimed = true;
        s_cam_cap_task = NULL;
        atomic_store_explicit(&s_cam_cap_running, false, memory_order_release);
    }
    portEXIT_CRITICAL(&s_cam_cap_sync_mux);
    if (kill_handle) {
        vTaskDelete(kill_handle);
    }
    if (s_cam_cap_q) {
        camera_fb_t *fb = NULL;
        while (xQueueReceive(s_cam_cap_q, &fb, 0) == pdPASS && fb) {
            esp_camera_fb_return(fb);
        }
        vQueueDelete(s_cam_cap_q);
        s_cam_cap_q = NULL;
    }
    s_cam_pipe_active = false;
    ESP_LOGI(TAG, "TX dual-core capture pipeline stopped");
}
#endif

static bool s_tx_cam_parked = false;

static void vid_tx_camera_park(void) {
    if (s_tx_cam_parked) return;
#if CONFIG_VIDEO_TX_PIPELINE && CONFIG_IDF_TARGET_ESP32S3
    cam_pipe_stop();
#endif
    sensor_t *s = esp_camera_sensor_get();
    if (s && s->id.PID == OV3660_PID && s->set_reg) {
        /* OV3660 standby: 0x3008 bit6=1 software power-down before deinit */
        s->set_reg(s, 0x3008, 0xFF, 0x42);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    (void)esp_camera_deinit();
    s_tx_cam_parked = true;
    ESP_LOGI(TAG, "Camera parked: OV3660 standby + esp_camera_deinit (idle sleep)");
}

static void camera_tx_task(void *arg) {
    (void)arg;
    s_tx_task = xTaskGetCurrentTaskHandle();
    (void)esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_CONNECTIONLESS_MODULE_WAKE_INTERVAL_START,
                                     tx_wifi_event_handler, NULL);

    bool ch_from_nvs = false;
    uint8_t fixed_ch = rt_cfg_load_fixed_ch((uint8_t)CONFIG_FIXED_CHANNEL, &ch_from_nvs);
    char ch_s[8];
    ESP_LOGI(TAG, "Camera TX runtime channel config: %s (src=%s, kconfig=%d; console: 'chan <1..13|auto|reset>', 'reboot')",
             rt_cfg_format_ch(fixed_ch, ch_s, sizeof(ch_s)),
             ch_from_nvs ? "nvs" : "kconfig", CONFIG_FIXED_CHANNEL);

    char peer_mac_s[18] = "";
    bool peer_from_nvs = false;
    bool peer_ok = rt_cfg_load_peer_mac(CONFIG_PEER_MAC, C6_RX_MAC, peer_mac_s, &peer_from_nvs);
#if CONFIG_VIDEO_BCAST_MULTI_RX
    if (!vid_bcast_multi_active())
#endif
    {
        if (!peer_ok) {
            uint8_t bonded_mac[6] = {0};
            if (rt_cfg_load_last_peer_mac(bonded_mac, NULL) && is_valid_unicast_mac(bonded_mac)) {
                memcpy(C6_RX_MAC, bonded_mac, 6);
                rt_cfg_format_mac(C6_RX_MAC, peer_mac_s);
                peer_from_nvs = true;
                peer_ok = true;
            }
        }
    }
#if CONFIG_VIDEO_BCAST_MULTI_RX
    s_tx_peer_pinned = peer_ok && !is_placeholder_peer_mac(C6_RX_MAC);
    if (vid_bcast_multi_active() && !s_tx_peer_pinned) {
        ESP_LOGI(TAG, "BCAST TX peer MAC: auto-learn enabled (CONFIG_PEER_MAC is placeholder/unset)");
    }
#endif
    if (!peer_ok) {
        ESP_LOGE(TAG, "Invalid peer MAC (nvs/kconfig '%s', expected AA:BB:CC:DD:EE:FF)", CONFIG_PEER_MAC);
    } else if (peer_from_nvs) {
        ESP_LOGI(TAG, "Video TX peer MAC loaded from NVS: %s", peer_mac_s);
    }

    /* Start console and OTA service BEFORE camera init so serial/RF recovery stays reachable */
    vid_set_wifi_bw_ch(VID_RENDEZVOUS_CH, WIFI_BW40, WIFI_SECOND_CHAN_BELOW);
    if (peer_ok) {
        add_or_update_peer(C6_RX_MAC, VID_RENDEZVOUS_CH, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
    }
    bool res_nvs = false, q_nvs = false, fb_nvs = false, fps_nvs = false;
    uint8_t req_res = rt_cfg_load_vid_res(VID_TX_DEFAULT_RES, &res_nvs);
    uint8_t req_q   = rt_cfg_load_vid_q(VID_TX_DEFAULT_Q, &q_nvs);
    uint8_t req_fb  = rt_cfg_load_vid_fb(VID_TX_DEFAULT_FB, &fb_nvs);
    uint8_t req_fps = rt_cfg_load_vid_fps(VID_TX_DEFAULT_FPS, &fps_nvs);
    s_vid_active_res = req_res;
    s_vid_active_q   = req_q;
    s_vid_active_fb  = req_fb;
    s_vid_active_fps = req_fps;
    char rfps_s[8];
    ESP_LOGI(TAG, "Video TX runtime cfg: res=%s(%s) q=%u(%s) fb=%u(%s) fps=%s(%s)",
             rt_cfg_vid_res_name(req_res), res_nvs ? "nvs" : "default",
             (unsigned)req_q, q_nvs ? "nvs" : "default",
             (unsigned)req_fb, fb_nvs ? "nvs" : "default",
             rt_cfg_format_vid_fps(req_fps, rfps_s, sizeof(rfps_s)), fps_nvs ? "nvs" : "default");

    rt_cfg_console_configure_video(true, VID_TX_DEFAULT_RES, VID_TX_DEFAULT_Q, VID_TX_DEFAULT_FB,
                                   req_res, req_q, req_fb);
    rt_cfg_console_set_vid_fps_state(VID_TX_DEFAULT_FPS, req_fps);
    rt_cfg_console_set_vid_q_hook(vid_tx_on_q_changed);
    rt_cfg_console_set_vid_fps_hook(vid_tx_on_fps_changed);
    rt_cfg_console_start((uint8_t)CONFIG_FIXED_CHANNEL, fixed_ch);
    rt_cfg_console_set_custom_cmd_hook(vid_bcast_moq_cmd);
    vid_tx_init_idle_sleep();
    async_log_start();
    simd_ab_metrics_init();
    ota_service_cfg_t ota_cfg = {
        .get_peer_mac      = vid_tx_ota_get_peer,
        .get_channel       = NULL,
        .on_activity       = NULL,
        .restore_peer_rate = vid_tx_ota_restore_peer_rate,
        .enable_rx         = true,
        .enable_tx         = true,
    };
    ota_service_start(&ota_cfg);
    (void)rt_cfg_init_auth_from_kconfig(&s_vid_rcfg_auth);
#if CONFIG_VIDEO_BCAST_MULTI_RX
    mega_auth_init(&s_tx_bstats_auth);
    if (s_vid_rcfg_auth.enabled) {
        (void)mega_auth_set_psk(&s_tx_bstats_auth, s_vid_rcfg_auth.psk, s_vid_rcfg_auth.required);
    }
#endif
    if (!s_vid_rcfg_task) {
        rt_cfg_console_set_remote_hook(vid_tx_remote_cfg_cmd);
        BaseType_t rc_rcfg = xTaskCreate(vid_tx_rcfg_worker_task, "vid_rcfg", 4096, NULL, 4, &s_vid_rcfg_task);
        if (rc_rcfg != pdPASS) {
            s_vid_rcfg_task = NULL;
            ESP_LOGE(TAG, "FATAL: vid_rcfg task create failed (rc=%d, free=%lu B, largest_8bit=%lu B)",
                     (int)rc_rcfg, (unsigned long)esp_get_free_heap_size(),
                     (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        }
    }

#if CONFIG_VIDEO_BCAST_MULTI_RX
    if (!vid_bcast_multi_active() && !peer_ok) {
        while (1) {
            vid_tx_sleep_now_handle();
            vTaskDelay(pdMS_TO_TICKS(5000));
        }
    }
#else
    if (!peer_ok) {
        while (1) {
            vid_tx_sleep_now_handle();
            vTaskDelay(pdMS_TO_TICKS(5000));
        }
    }
#endif

    vid_res_tier_t init_tier = vid_res_to_tier(req_res);
    int init_q = (int)req_q;
    uint8_t init_fb = req_fb;
    const bool deep_wake_defer_camera =
        s_tx_idle_woke_timer &&
        !vid_bcast_multi_active() &&
        (atomic_load_explicit(&s_tx_idle_timeout_s, memory_order_acquire) > 0U);
    if (deep_wake_defer_camera) {
        /* Timer-wake listen is 2 s; defer camera init until an ACK actually arrives. */
        s_tx_cam_parked = true;
        ESP_LOGI(TAG, "Deep-wake boot: deferring camera init until link acquisition");
    } else {
        esp_err_t cam_err = init_xiao_s3_camera(req_res, req_q, req_fb, req_fps,
                                                &init_tier, &init_q, &init_fb);
        if (cam_err != ESP_OK) {
            ESP_LOGE(TAG, "Camera init unrecoverable (0x%x): attempting OTA rollback if pending verify",
                     (unsigned)cam_err);
            vTaskDelay(pdMS_TO_TICKS(200));
            if (!ota_service_is_busy()) {
                (void)ota_mgr_rollback_now();
            }
            /* Rollback unavailable (already valid / no fallback slot) or OTA busy -> stay in safe recovery mode */
            ESP_LOGW(TAG, "Staying in safe recovery mode (console + OTA active on Ch %d; type 'ota status' or 'reboot')",
                     VID_RENDEZVOUS_CH);
            while (1) {
                vid_tx_sleep_now_handle();
                vTaskDelay(pdMS_TO_TICKS(5000));
            }
        }
        s_tx_cam_parked = false;
        s_vid_active_res = tier_to_vid_res(init_tier);
        s_vid_active_q   = (uint8_t)init_q;
        s_vid_active_fb  = init_fb;
        rt_cfg_console_configure_video(true, VID_TX_DEFAULT_RES, VID_TX_DEFAULT_Q, VID_TX_DEFAULT_FB,
                                       s_vid_active_res, s_vid_active_q, s_vid_active_fb);

        /* Confirm OTA boot health ONLY after camera hardware initialization succeeds */
        ota_mgr_confirm_boot_health();
#if CONFIG_VIDEO_TX_PIPELINE && CONFIG_IDF_TARGET_ESP32S3
        cam_pipe_start();
#endif
    }

    uint8_t max_fec_m = (uint8_t)CONFIG_VIDEO_FEC_M;
#if CONFIG_VIDEO_BCAST_MULTI_RX && CONFIG_VIDEO_BCAST_ADAPT_LEADER
    if (vid_bcast_multi_active() && max_fec_m < BCAST_ADAPT_FEC_M_MAX) {
        max_fec_m = BCAST_ADAPT_FEC_M_MAX;
    }
#endif
    uint8_t max_fec_d = (uint8_t)CONFIG_VIDEO_FEC_INTERLEAVE;
#ifdef CONFIG_VIDEO_FEC_ADAPTIVE
    const bool adaptive_fec = true;
#else
    const bool adaptive_fec = false;
#endif
    if (max_fec_m > FEC_RS_MAX_M) max_fec_m = FEC_RS_MAX_M;
    if (max_fec_d < 1) max_fec_d = 1;
    if (max_fec_d > 2) max_fec_d = 2;

    uint8_t *pkt = malloc(ESP_NOW_MAX_DATA_LEN_V2);
    uint8_t *pad_tail = malloc(VID_CHUNK_PAYLOAD_MAX);
    uint8_t *fec_p_pool = NULL;
    if (!pkt || !pad_tail) {
        ESP_LOGE(TAG, "TX buffer OOM (free=%lu largest=%lu)",
                 (unsigned long)esp_get_free_heap_size(),
                 (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        free(pkt);
        free(pad_tail);
        vTaskDelete(NULL);
        return;
    }
    if (max_fec_m > 0) {
        fec_p_pool = malloc((size_t)max_fec_d * max_fec_m * VID_CHUNK_PARITY_STRIDE);
        if (!fec_p_pool && max_fec_d > 1) {
            ESP_LOGW(TAG, "TX FEC interleave D=%u OOM -> degrading to D=1", (unsigned)max_fec_d);
            max_fec_d = 1U;
            fec_p_pool = malloc((size_t)max_fec_m * VID_CHUNK_PARITY_STRIDE);
        }
        if (!fec_p_pool) {
            ESP_LOGW(TAG, "TX FEC pool OOM -> degrading to FEC-off (M=0)");
            max_fec_m = 0;
            max_fec_d = 1;
        }
    }
    fec_adapt_state_t fec_st;
    fec_adapt_init(&fec_st, (uint8_t)CONFIG_VIDEO_FEC_K, max_fec_m, max_fec_d, adaptive_fec);
    ESP_LOGI(TAG, "TX heap ready: free=%lu B, largest_8bit=%lu B (FEC=RS(%u,%u) D=%u maxM=%u adapt=%d)",
             (unsigned long)esp_get_free_heap_size(),
             (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
             (unsigned)fec_st.fec_k, (unsigned)fec_st.fec_m, (unsigned)fec_st.interleave,
             (unsigned)max_fec_m, adaptive_fec ? 1 : 0);

    uint32_t frame_id = 0;
#if CONFIG_VIDEO_MOQ_ENABLE
    static uint8_t s_moq_catalog_ver = 1U;
    if (vid_moq_active()) {
        s_moq_tx = calloc(1, sizeof(*s_moq_tx));
        if (!s_moq_tx) {
            s_moq_alloc_failed = true;
            ESP_LOGE(TAG, "MoQ TX state alloc failed (free=%lu B, largest_8bit=%lu B) -> FVI2 fallback",
                     (unsigned long)esp_get_free_heap_size(),
                     (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        } else {
            moq_now_tx_init(s_moq_tx, NULL, NULL);
        }
    }
#endif

    vid_adapt_state_t vid_st;
    vid_adapt_init(&vid_st, init_tier, init_q);

    while (1) {
        /* 1. NAN-style channel scan (skipped when runtime fixed_ch > 0) */
        uint16_t tx_scores[CHAN_SELECT_NUM_CANDS] = {0};
        if (fixed_ch > 0U) {
            ESP_LOGI(TAG, "Camera TX fixed channel mode: requesting Ch %u (skipping active scan)", (unsigned)fixed_ch);
        } else {
            scan_channel_scores(tx_scores);
        }

        bool allow_ht40 = false;
        rate_ctrl_state_t rc;
        tx_tpc_state_t tx_tpc;
        int8_t tx_pwr = 0;
        int base_snr = 0;
        wifi_bandwidth_t cur_bw = WIFI_BW20;
        uint8_t cur_ch = VID_RENDEZVOUS_CH;
        wifi_second_chan_t cur_sec = WIFI_SECOND_CHAN_NONE;
        vid_ctrl_pkt_t ack;

#if CONFIG_VIDEO_BCAST_MULTI_RX
        if (vid_bcast_multi_active()) {
            /* 2-3. Open-loop multi-receiver broadcast startup (no HELLO_ACK required) */
#if CONFIG_VIDEO_BCAST_FORCE_HT20 || !VID_TARGET_HT40_SUPPORTED
            allow_ht40 = false;
#else
            allow_ht40 = true;
#endif
            int init_rung = CONFIG_VIDEO_BCAST_INIT_RUNG;
            if (!allow_ht40 && init_rung > RATE_CTRL_MAX_HT20_RUNG) {
                init_rung = RATE_CTRL_MAX_HT20_RUNG;
            }
            rate_ctrl_init(&rc, init_rung, allow_ht40);
            tx_tpc_init(&tx_tpc, TX_TPC_DEFAULT_MAX_QDBM, TX_TPC_DEFAULT_ENABLED);
            tx_tpc_apply_reset(&tx_tpc, TAG, "TX");
            tx_pwr = tx_tpc_current(&tx_tpc);
            base_snr = 40;
            atomic_store(&s_olla_cdb, 0);

            cur_bw = g_rate_ladder_meta[rc.rung].is_ht40 ? WIFI_BW40 : WIFI_BW20;
            chan_select_result_t ch_res = chan_select_resolve(
                0U, fixed_ch, tx_scores, tx_scores, (cur_bw == WIFI_BW40));
            cur_ch = ch_res.primary_ch;
            cur_sec = (cur_bw == WIFI_BW40)
                ? (wifi_second_chan_t)ch_res.second_ch : WIFI_SECOND_CHAN_NONE;
            vid_set_wifi_bw_ch(cur_ch, cur_bw, cur_sec);
            if (peer_ok) {
                add_or_update_peer(C6_RX_MAC, cur_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
            }
            add_or_update_peer(VID_BCAST_MAC, cur_ch, s_phy_ladder[rc.rung].mode, s_phy_ladder[rc.rung].rate);
            memset(&ack, 0, sizeof(ack));
            memcpy(ack.ch_scores, tx_scores, sizeof(tx_scores));
            ESP_LOGI(TAG, "MULTI-RX BROADCAST UP! group=%u stream=%u Ch %u (%s, sec=%u, force_ht20=%d) | Rate=%s | pace=%luus wm=%d | auth=%s",
                     (unsigned)CONFIG_VIDEO_BCAST_GROUP_ID, (unsigned)CONFIG_VIDEO_BCAST_STREAM_ID,
                     (unsigned)cur_ch, cur_bw == WIFI_BW40 ? "HT40" : "HT20", (unsigned)cur_sec,
                     allow_ht40 ? 0 : 1, g_rate_ladder_meta[rc.rung].name,
                     (unsigned long)VID_TX_BCAST_PACE_US, (int)VID_TX_BCAST_HIGH_WM,
                     s_vid_rcfg_auth.enabled ? "HMAC-SHA256" : "off");
        } else
#endif
        {
            /* 2. Rendezvous handshake on Ch 11 (optionally retrying on a configured fixed channel) */
            uint8_t hello_ch = VID_RENDEZVOUS_CH;
            uint8_t alt_hello_ch = (fixed_ch >= 1U && fixed_ch <= 13U && fixed_ch != VID_RENDEZVOUS_CH)
                ? fixed_ch : 0U;
            vid_set_wifi_bw_ch(hello_ch, WIFI_BW40, WIFI_SECOND_CHAN_BELOW);
            int8_t hello_pwr = 64; /* 16 dBm */
            esp_wifi_set_max_tx_power(hello_pwr);
            add_or_update_peer(C6_RX_MAC, hello_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);

            vid_ctrl_pkt_t hello = {
                .magic       = VID_CTRL_MAGIC,
                .msg_type    = VID_MSG_HELLO,
                .primary_ch  = fixed_ch,
                .tx_pwr_qdbm = hello_pwr,
            };
            memcpy(hello.ch_scores, tx_scores, sizeof(tx_scores));

            /* Start listen window AFTER channel scan so full listen_s is spent sending HELLO */
            vid_tx_reset_idle_window(esp_timer_get_time());
            s_tx_got_ack = false;
            const uint16_t hello_initial_timeout_s =
                (uint16_t)atomic_load_explicit(&s_tx_idle_timeout_s, memory_order_acquire);
            const bool hello_deep_wake = s_tx_idle_woke_timer && (hello_initial_timeout_s > 0U);
            int64_t hello_start_us = esp_timer_get_time();
            int64_t hello_last_alt_us = hello_start_us;
            bool hello_rf_idle_phase = false;
            bool hello_first_probe_done = false;
            int64_t hello_idle_start_us = 0;
            ESP_LOGI(TAG, "Camera TX: Sending HELLO to C6 RX on Ch %d%s...",
                     VID_RENDEZVOUS_CH,
                     hello_deep_wake ? " (deep-wake listen)" : "");
            while (!s_tx_got_ack || ota_service_is_busy() ||
                   atomic_load_explicit(&s_vid_rcfg_tx_pause, memory_order_acquire)) {
                vid_tx_sleep_now_handle();
                uint16_t timeout_s =
                    (uint16_t)atomic_load_explicit(&s_tx_idle_timeout_s, memory_order_acquire);
                if (s_tx_got_ack || ota_service_is_busy() ||
                    atomic_load_explicit(&s_vid_rcfg_tx_pause, memory_order_acquire)) {
                    vTaskDelay(pdMS_TO_TICKS(50));
                    continue;
                }
                if (hello_rf_idle_phase) {
                    if (timeout_s == 0U || vid_tx_unlinked_sleep_inhibited()) {
                        (void)vid_tx_connectionless_idle_set(false);
                        hello_rf_idle_phase = false;
                        hello_first_probe_done = false;
                        hello_start_us = esp_timer_get_time();
                        hello_idle_start_us = 0;
                    } else {
                        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(IDLE_RF_WAKE_INTERVAL_MS + 200U));
                        if (s_tx_got_ack || ota_service_is_busy() ||
                            atomic_load_explicit(&s_vid_rcfg_tx_pause, memory_order_acquire)) {
                            continue;
                        }
                    }
                }
                atomic_fetch_add_explicit(&s_inflight, 1, memory_order_acq_rel);
                if (espnow_mega_send(C6_RX_MAC, (const uint8_t *)&hello, sizeof(hello)) != ESP_OK) {
                    atomic_fetch_sub_explicit(&s_inflight, 1, memory_order_acq_rel);
                }
                /* HELLO/listen window: poll for ACK for ~80 ms (margin inside 100 ms RF window). */
                for (unsigned w = 0U; w < 8U; w++) {
                    vTaskDelay(pdMS_TO_TICKS(10));
                    if (s_tx_got_ack || ota_service_is_busy() ||
                        atomic_load_explicit(&s_vid_rcfg_tx_pause, memory_order_acquire)) {
                        break;
                    }
                }
                int64_t alt_now_us = esp_timer_get_time();
                if (alt_hello_ch != 0U && !s_tx_got_ack &&
                    alt_now_us - hello_last_alt_us >= 800000LL &&
                    !atomic_load_explicit(&s_vid_rcfg_tx_pause, memory_order_acquire)) {
                    hello_last_alt_us = alt_now_us;
                    hello_ch = (hello_ch == VID_RENDEZVOUS_CH) ? alt_hello_ch : VID_RENDEZVOUS_CH;
                    vid_set_wifi_bw_ch(hello_ch, WIFI_BW40,
                                       (wifi_second_chan_t)chan_select_ht40_secondary(hello_ch, true));
                    add_or_update_peer(C6_RX_MAC, hello_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
                    ESP_LOGI(TAG, "HELLO retry on Ch %u (fixed_ch fallback)...", (unsigned)hello_ch);
                }
                if (s_tx_got_ack || ota_service_is_busy() ||
                    atomic_load_explicit(&s_vid_rcfg_tx_pause, memory_order_acquire)) {
                    vTaskDelay(pdMS_TO_TICKS(50));
                    continue;
                }
                if (timeout_s == 0U) {
                    vTaskDelay(pdMS_TO_TICKS(50));
                    continue;
                }
                int64_t now_us = esp_timer_get_time();
                if (hello_deep_wake) {
                    if (vid_tx_unlinked_sleep_inhibited()) {
                        hello_start_us = now_us;
                        continue;
                    }
                    if (now_us - hello_start_us >=
                        (int64_t)IDLE_DEEP_WAKE_WINDOW_MS * 1000LL) {
                        ESP_LOGI(TAG, "Deep-wake listen window %ums expired without ACK -> deep sleep %us",
                                 (unsigned)IDLE_DEEP_WAKE_WINDOW_MS,
                                 (unsigned)s_tx_deep_sleep_s);
                        fflush(stdout);
                        vid_tx_wait_inflight_idle(100U);
                        vTaskDelay(pdMS_TO_TICKS(50));
                        vid_tx_camera_park();
                        idle_sleep_enter_deep_sleep(s_tx_deep_sleep_s, -1);
                    }
                    continue;
                }
                if (vid_tx_unlinked_sleep_inhibited()) {
                    hello_start_us = now_us;
                    continue;
                }
                if (hello_rf_idle_phase) {
                    if (now_us - hello_idle_start_us >= (int64_t)timeout_s * 1000000LL) {
                        ESP_LOGI(TAG, "RF idle %us without ACK -> deep sleep %us",
                                 (unsigned)timeout_s, (unsigned)s_tx_deep_sleep_s);
                        fflush(stdout);
                        (void)vid_tx_connectionless_idle_set(false);
                        hello_rf_idle_phase = false;
                        vid_tx_wait_inflight_idle(100U);
                        vTaskDelay(pdMS_TO_TICKS(50));
                        vid_tx_camera_park();
                        idle_sleep_enter_deep_sleep(s_tx_deep_sleep_s, -1);
                    }
                    continue;
                }
                if (!hello_first_probe_done) {
                    hello_first_probe_done = true;
                    vid_tx_wait_inflight_idle(100U);
                    vTaskDelay(pdMS_TO_TICKS(20));
                    vid_tx_camera_park();
                    if (vid_tx_connectionless_idle_set(true) != ESP_OK) {
                        ESP_LOGW(TAG, "Connectionless RF idle setup failed; keeping RF awake until deep-sleep fallback");
                    }
                    hello_rf_idle_phase = true;
                    hello_idle_start_us = now_us;
                    (void)ulTaskNotifyTake(pdTRUE, 0);
                    ESP_LOGI(TAG, "Unlinked -> connectionless RF idle (%ums/%ums, deep after %us)",
                             (unsigned)IDLE_RF_WAKE_WINDOW_MS, (unsigned)IDLE_RF_WAKE_INTERVAL_MS,
                             (unsigned)timeout_s);
                    continue;
                }
            }
            if (hello_rf_idle_phase) {
                (void)vid_tx_connectionless_idle_set(false);
            }
            vid_tx_note_idle_activity(esp_timer_get_time());
            s_tx_idle_woke_timer = false;
            vid_tx_sleep_now_handle();
            if (s_tx_cam_parked) {
                const uint8_t re_res = s_vid_active_res;
                const uint8_t re_q = s_vid_active_q;
                const uint8_t re_fb = s_vid_active_fb;
                const uint8_t re_fps = s_vid_active_fps;
                ESP_LOGI(TAG, "Camera TX linked: re-initializing camera after idle sleep (res=%s q=%u fb=%u fps=%s)...",
                         rt_cfg_vid_res_name(re_res), (unsigned)re_q, (unsigned)re_fb,
                         rt_cfg_format_vid_fps(re_fps, rfps_s, sizeof(rfps_s)));
                esp_err_t reinit_err = ESP_FAIL;
                for (unsigned retry = 1U;; retry++) {
                    vid_tx_sleep_now_handle();
                    reinit_err = init_xiao_s3_camera(re_res, re_q, re_fb, re_fps,
                                                     &init_tier, &init_q, &init_fb);
                    if (reinit_err == ESP_OK) {
                        break;
                    }
                    ESP_LOGE(TAG, "Camera re-init failed (attempt %u, 0x%x); retrying in 1s...",
                             retry, (unsigned)reinit_err);
                    vTaskDelay(pdMS_TO_TICKS(1000));
                }
                vid_tx_sleep_now_handle();
                ota_mgr_confirm_boot_health();
                s_tx_cam_parked = false;
                s_vid_active_res = tier_to_vid_res(init_tier);
                s_vid_active_q   = (uint8_t)init_q;
                s_vid_active_fb  = init_fb;
                rt_cfg_console_configure_video(true, VID_TX_DEFAULT_RES, VID_TX_DEFAULT_Q,
                                               VID_TX_DEFAULT_FB,
                                               s_vid_active_res, s_vid_active_q, s_vid_active_fb);
#if CONFIG_VIDEO_TX_PIPELINE && CONFIG_IDF_TARGET_ESP32S3
                cam_pipe_start();
#endif
                vid_adapt_init(&vid_st, init_tier, init_q);
                ESP_LOGI(TAG, "Camera re-initialized: res=%s q=%u fb=%u fps=%s",
                         rt_cfg_vid_res_name(s_vid_active_res),
                         (unsigned)s_vid_active_q, (unsigned)s_vid_active_fb,
                         rt_cfg_format_vid_fps(re_fps, rfps_s, sizeof(rfps_s)));
            }

            /* 3. Apply negotiated link config */
            ack = s_tx_ack;
            /* Allow runtime HT20->HT40 upgrade on HT40-capable targets even if initial SNR < 32 dB */
            allow_ht40 = (VID_TARGET_HT40_SUPPORTED != 0);
            rate_ctrl_init(&rc, ack.agreed_rung, allow_ht40);
            tx_tpc_init(&tx_tpc, TX_TPC_DEFAULT_MAX_QDBM, TX_TPC_DEFAULT_ENABLED);
            tx_pwr = (ack.primary_ch == VID_RENDEZVOUS_CH)
                ? tx_tpc_sync_target(&tx_tpc, ack.tx_pwr_qdbm, ack.measured_rssi, NULL)
                : tx_tpc_current(&tx_tpc);
            base_snr = (int)ack.measured_rssi - (int)(ack.noise_floor ? ack.noise_floor : -95);
            atomic_store(&s_olla_cdb, 0);

            if (fixed_ch > 0U && ack.primary_ch != fixed_ch) {
                ESP_LOGW(TAG, "Camera TX requested fixed Ch %u, RX selected Ch %u -> following RX Ch %u",
                         (unsigned)fixed_ch, ack.primary_ch, ack.primary_ch);
            }
            simd_ab_metrics_reset_session();
            ESP_LOGI(TAG, "LINK UP! Ch %u (%s, sec=%u) | Rate=%s | TX=%.1fdBm | RX_RSSI=%ddBm",
                     ack.primary_ch, g_rate_ladder_meta[rc.rung].is_ht40 ? "HT40" : "HT20",
                     (unsigned)ack.second_ch, g_rate_ladder_meta[rc.rung].name, tx_pwr / 4.0f, ack.measured_rssi);

            vTaskDelay(pdMS_TO_TICKS(45));
            cur_ch = ack.primary_ch;
            cur_bw = g_rate_ladder_meta[rc.rung].is_ht40 ? WIFI_BW40 : WIFI_BW20;
            cur_sec = (cur_bw == WIFI_BW40) ? (wifi_second_chan_t)ack.second_ch : WIFI_SECOND_CHAN_NONE;
            vid_set_wifi_bw_ch(cur_ch, cur_bw, cur_sec);
            if (cur_ch == VID_RENDEZVOUS_CH) {
                tx_tpc_apply_target(&tx_tpc, ack.tx_pwr_qdbm, ack.measured_rssi, TAG, "TX");
            } else {
                tx_tpc_apply_reset(&tx_tpc, TAG, "TX");
            }
            tx_pwr = tx_tpc_current(&tx_tpc);
            atomic_store_explicit(&s_vid_tx_rung, rc.rung, memory_order_release);
            add_or_update_peer(C6_RX_MAC, cur_ch, s_phy_ladder[rc.rung].mode, s_phy_ladder[rc.rung].rate);
#if CONFIG_VIDEO_TX_BROADCAST
            add_or_update_peer(VID_BCAST_MAC, cur_ch, s_phy_ladder[rc.rung].mode, s_phy_ladder[rc.rung].rate);
            ESP_LOGI(TAG, "TX data mode: BROADCAST + FEC (no 802.11 ACK/retry overhead)");
#endif
        }

        chan_retreat_state_t ch_retreat;
#if CONFIG_VIDEO_CHAN_RETREAT
        const bool retreat_en = (fixed_ch == 0U);
#else
        const bool retreat_en = false;
#endif
        uint16_t ack_scores_flat[CHAN_SELECT_NUM_CANDS];
        memcpy(ack_scores_flat, ack.ch_scores, sizeof(ack_scores_flat));
        chan_retreat_init(&ch_retreat, tx_scores, ack_scores_flat, cur_ch, (chan_sec_t)cur_sec,
                          allow_ht40, retreat_en,
                          CHAN_RETREAT_DEFAULT_TRIGGER_EPOCHS, CHAN_RETREAT_DEFAULT_COOLDOWN_EPOCHS);

        /* 4. Live Video Streaming Loop with Intra-Frame RS(K,M) FEC + Pacing + Stale Drop */
        atomic_store(&s_inflight, 0);
        atomic_store(&s_waiting, false);
        ulTaskNotifyTake(pdTRUE, 0);
        int high_wm = 16, low_wm = 6;
#if CONFIG_VIDEO_TX_BROADCAST || CONFIG_VIDEO_BCAST_MULTI_RX
        if (vid_bcast_tx_path()) {
            vid_pacing_bcast_watermarks(rc.rung, VID_TX_BCAST_HIGH_WM, &high_wm, &low_wm);
        } else
#endif
        {
            rate_ctrl_watermarks(rc.rung, &high_wm, &low_wm);
        }
        vid_clamp_tx_watermarks(&high_wm, &low_wm);
        atomic_store_explicit(&s_low_wm, low_wm, memory_order_relaxed);
        ESP_LOGI(TAG, "TX watermarks: high_wm=%d low_wm=%d", high_wm, low_wm);
        int consec_fail_sec = 0;
        int consec_tx_stall_sec = 0;
        int pre_probe_olla_cdb = 0;
#if CONFIG_VIDEO_BCAST_MULTI_RX
        int64_t last_fb_rx_us = vid_bcast_multi_active() ? 0 : esp_timer_get_time();
        uint32_t bcn_seq = 0U;
#else
        int64_t last_fb_rx_us = esp_timer_get_time();
#endif
        uint32_t cur_pace_us = compute_adaptive_pace_us(rc.rung, 0.0f);
        uint32_t epoch_cnt = 0;
        uint8_t epoch_rx_max_run = 0U;
#if CONFIG_VIDEO_BCAST_MULTI_RX
        bool prev_leader_active = false;
#if CONFIG_VIDEO_BCAST_ADAPT_LEADER
        bcast_adapt_state_t ba_st;
        uint32_t ba_c_ok_1s = 0U, ba_c_lost_1s = 0U, ba_fec_1s = 0U, ba_drops_1s = 0U;
        uint8_t  ba_max_run_1s = 0U;
#endif
        if (vid_bcast_multi_active()) {
            /* Open-loop broadcast holds configured RS(K,M) D=interleave when no leader feedback is active */
            fec_adapt_init(&fec_st, (uint8_t)CONFIG_VIDEO_FEC_K, max_fec_m, max_fec_d, false);
#if CONFIG_VIDEO_BCAST_ADAPT_LEADER
            bcast_adapt_init(&ba_st, (uint8_t)CONFIG_VIDEO_FEC_K);
            fec_st.fec_k = ba_st.fec_k;
            fec_st.fec_m = (ba_st.fec_m <= max_fec_m) ? ba_st.fec_m : max_fec_m;
            fec_st.interleave = (max_fec_d >= 2U) ? 2U : 1U;
            cur_pace_us = ba_st.pace_us;
#endif
            for (int bi = 0; bi < 3; bi++) {
                vid_tx_send_bcast_beacon(cur_ch, cur_bw, cur_sec, rc.rung, &fec_st, cur_pace_us, false, &bcn_seq);
                vTaskDelay(pdMS_TO_TICKS(10));
            }
        } else
#endif
        {
            fec_adapt_init(&fec_st, (uint8_t)CONFIG_VIDEO_FEC_K, max_fec_m, max_fec_d, adaptive_fec);
        }
        uint32_t frames_sent = 0;
        uint32_t stale_drops = 0;
        uint64_t bytes_sent = 0;
        uint32_t max_frame_bytes = 0;
        uint32_t epoch_rx_drops = 0;
        uint32_t epoch_early_fec_drops = 0;
        uint32_t epoch_rx_fec_rec = 0;
        uint32_t epoch_rx_c_ok = 0;
        uint32_t epoch_rx_c_lost = 0;
        uint64_t epoch_tx_air_us = 0ULL;
#if CONFIG_VIDEO_TX_TIMING_DIAG
        /* Test-only cap/tx bottleneck diagnostics (removal: grep VIDEO_TX_TIMING_DIAG) */
        int64_t cap_us_sum = 0, cap_us_max = 0, tx_us_sum = 0, tx_us_max = 0;
        uint32_t cap_cnt = 0, tx_cnt = 0;
#endif
        int64_t last_log = esp_timer_get_time();
        int64_t next_pace_us = last_log;
        bool ota_or_rcfg_paused = false;

        while (1) {
#if CONFIG_VIDEO_BCAST_MULTI_RX
            if (s_tx_peer_learned && memcmp(s_tx_bonded_peer, C6_RX_MAC, 6) != 0) {
                if (rt_cfg_save_last_peer_mac(C6_RX_MAC) == ESP_OK) {
                    memcpy(s_tx_bonded_peer, C6_RX_MAC, 6);
                }
            }
#endif
            if (ota_service_is_busy() ||
                atomic_load_explicit(&s_vid_rcfg_tx_pause, memory_order_acquire) ||
                atomic_load_explicit(&s_vid_tx_stopped, memory_order_acquire)) {
                vid_tx_sleep_now_handle();
                ota_or_rcfg_paused = true;
#if CONFIG_VIDEO_TX_PIPELINE && CONFIG_IDF_TARGET_ESP32S3
                if (s_cam_pipe_active) {
                    atomic_store_explicit(&s_cam_cap_paused, true, memory_order_release);
                    camera_fb_t *stale_fb = NULL;
                    if (xQueueReceive(s_cam_cap_q, &stale_fb, 0) == pdPASS && stale_fb) {
                        esp_camera_fb_return(stale_fb);
                    }
                }
#endif
                atomic_store_explicit(&s_inflight, 0, memory_order_release);
                vTaskDelay(pdMS_TO_TICKS(50));
                int64_t ota_now = esp_timer_get_time();
                last_fb_rx_us = ota_now;
                last_log = ota_now;
                if (atomic_load_explicit(&s_vid_tx_stopped, memory_order_acquire)) {
                    vid_tx_check_idle_sleep(true);
                }
                continue;
            }
            if (ota_or_rcfg_paused) {
                ota_or_rcfg_paused = false;
                set_peer_rate_only(C6_RX_MAC, s_phy_ladder[rc.rung].mode, s_phy_ladder[rc.rung].rate);
            }
            int pending_q = atomic_exchange_explicit(&s_vid_pending_q, -1, memory_order_acq_rel);
            if (pending_q >= (int)RT_CFG_VID_Q_MIN && pending_q <= (int)RT_CFG_VID_Q_MAX) {
                sensor_t *s = esp_camera_sensor_get();
                if (s) {
                    s->set_quality(s, pending_q);
                }
                vid_st.jpeg_quality = pending_q;
                s_vid_active_q = (uint8_t)pending_q;
            }
            int pending_fps = atomic_exchange_explicit(&s_vid_pending_fps, -1, memory_order_acq_rel);
            if (pending_fps >= 0 && rt_cfg_vid_fps_valid((uint32_t)pending_fps)) {
                sensor_t *s = esp_camera_sensor_get();
                if (s) {
                    tune_ov3660_framerate(s, vid_st.tier,
                                          pending_fps ? pending_fps
                                                      : vid_tx_auto_fps_for_tier(vid_st.tier));
                }
                s_vid_active_fps = (uint8_t)pending_fps;
                rt_cfg_console_set_vid_fps_state(VID_TX_DEFAULT_FPS, s_vid_active_fps);
            }
#if CONFIG_VIDEO_TX_TIMING_DIAG
            int64_t t_cap_start_us = esp_timer_get_time();
#endif
#if CONFIG_VIDEO_TX_PIPELINE && CONFIG_IDF_TARGET_ESP32S3
            camera_fb_t *fb = NULL;
            if (s_cam_pipe_active) {
                atomic_store_explicit(&s_cam_cap_paused, false, memory_order_release);
                if (xQueueReceive(s_cam_cap_q, &fb, pdMS_TO_TICKS(100)) != pdPASS) {
                    fb = NULL;
                }
            } else {
                fb = esp_camera_fb_get();
            }
#else
            camera_fb_t *fb = esp_camera_fb_get();
#endif
            if (!fb) {
                vTaskDelay(pdMS_TO_TICKS(5));
                continue;
            }
#if CONFIG_VIDEO_TX_TIMING_DIAG
            int64_t t_cap_us = esp_timer_get_time() - t_cap_start_us;
            cap_us_sum += t_cap_us;
            if (t_cap_us > cap_us_max) cap_us_max = t_cap_us;
            cap_cnt++;
#endif
            if (fb->len > max_frame_bytes) {
                max_frame_bytes = (uint32_t)fb->len;
            }
            if (fb->len > VID_MAX_FRAME_BYTES) {
                /* Oversized JPEG exceeds buffer ceiling: count as stale drop so vid_adapt raises Q */
                stale_drops++;
            } else if (fb->len > 0) {
                int64_t frame_start_us = esp_timer_get_time();
                int64_t deadline_us = frame_start_us + ((int64_t)CONFIG_VIDEO_FRAME_DEADLINE_MS * 1000LL);
                uint32_t tx_ts_ms = (uint32_t)(frame_start_us / 1000LL);
                uint16_t total_chunks = (uint16_t)((fb->len + VID_CHUNK_PAYLOAD_MAX - 1) / VID_CHUNK_PAYLOAD_MAX);
                uint32_t pace_us = cur_pace_us;
                bool aborted = false;

                uint8_t fec_k = fec_st.fec_k;
                uint8_t fec_m = (fec_st.fec_m <= max_fec_m) ? fec_st.fec_m : max_fec_m;
                uint8_t grp_d = (fec_m > 0 && fec_st.interleave >= 2 && max_fec_d >= 2) ? 2 : 1;

#if CONFIG_VIDEO_MOQ_ENABLE
                if (vid_moq_active()) {
                    uint32_t now_ms = (uint32_t)(frame_start_us / 1000LL);
                    uint8_t ttl_10ms = (uint8_t)((CONFIG_VIDEO_FRAME_DEADLINE_MS + 9) / 10);
                    if (ttl_10ms == 0U) ttl_10ms = 1U;
                    if (s_moq_tx && moq_now_tx_pending_count(s_moq_tx) == 0U) {
                        moq_now_catalog_t cat;
                        memset(&cat, 0, sizeof(cat));
                        cat.catalog_ver = s_moq_catalog_ver;
                        cat.primary_ch  = cur_ch;
                        cat.second_ch   = (cur_bw == WIFI_BW40) ? (uint8_t)cur_sec : (uint8_t)CHAN_SEC_NONE;
                        cat.bw_ht40     = (cur_bw == WIFI_BW40) ? 1U : 0U;
                        cat.rung        = (uint8_t)rc.rung;
                        cat.num_tracks  = 1U;
                        moq_now_track_desc_t *td = &cat.tracks[0];
                        td->track_id         = MOQ_TRACK_VIDEO;
                        td->codec_type       = MOQ_CODEC_MJPEG;
                        td->default_priority = MOQ_PRIO_VIDEO_KEY;
                        td->default_fec_k    = (fec_m > 0U) ? fec_k : 0U;
                        td->default_fec_m    = (fec_m > 0U) ? fec_m : 0U;
                        td->default_fec_d    = grp_d;
                        td->default_ttl_10ms = ttl_10ms;
                        td->flags            = 0U;
                        if (vid_st.tier == VID_TIER_FHD) {
                            td->width = 1920U; td->height = 1080U;
                        } else if (vid_st.tier == VID_TIER_HD) {
                            td->width = 1280U; td->height = 720U;
                        } else {
                            td->width = 640U; td->height = 480U;
                        }
                        td->fps_x10         = (uint16_t)s_vid_active_fps * 10U;
                        td->latest_group_id = frame_id;
                        if (moq_now_tx_maybe_enqueue_catalog(s_moq_tx, &cat, now_ms, 250U,
                                                             (fec_m > 0U) ? 1U : 0U)) {
                            s_moq_catalog_ver++;
                        }
                    }
                    moq_now_obj_desc_t md;
                    memset(&md, 0, sizeof(md));
                    md.track_id    = MOQ_TRACK_VIDEO;
                    md.group_id    = frame_id;
                    md.object_id   = 0U;
                    md.priority    = MOQ_PRIO_VIDEO_KEY;
                    md.ttl_10ms    = ttl_10ms;
                    md.flags       = MOQ_FLAG_KEY_OBJ | MOQ_FLAG_END_OF_GROUP;
                    md.fec_k       = (fec_m > 0U) ? fec_k : 0U;
                    md.fec_m       = (fec_m > 0U) ? fec_m : 0U;
                    md.fec_d       = grp_d;
                    md.data        = fb->buf;
                    md.len         = fb->len;
                    md.replace_older_on_track = false;
                    if (!s_moq_tx || !moq_now_tx_enqueue(s_moq_tx, &md, now_ms)) {
                        aborted = true;
                    } else {
                        while (!aborted && moq_now_tx_pending_count(s_moq_tx) > 0U) {
                            uint8_t prio = 0U;
                            uint32_t tx_now_ms = (uint32_t)(esp_timer_get_time() / 1000LL);
                            size_t plen = moq_now_tx_next_pkt(s_moq_tx, tx_now_ms, pkt,
                                                              ESP_NOW_MAX_DATA_LEN_V2, &prio);
                            if (plen == 0U) {
                                if (moq_now_tx_pending_count(s_moq_tx) > 0U) {
                                    moq_now_tx_cancel(s_moq_tx);
                                    aborted = true;
                                }
                                break;
                            }
                            uint32_t pkt_pace_us = pace_us;
#if CONFIG_VIDEO_TX_BROADCAST || CONFIG_VIDEO_BCAST_MULTI_RX
                            if (vid_bcast_tx_path()) {
                                pkt_pace_us = moq_now_tx_pacing_us(prio, rc.rung, 0.0f,
                                                                   pace_us, g_rate_ladder_meta[rc.rung].pkt_us);
                            }
#endif
                            if (!send_paced_packet(pkt, plen, high_wm, &next_pace_us,
                                                   pkt_pace_us, deadline_us)) {
                                moq_now_tx_cancel(s_moq_tx);
                                aborted = true;
                                break;
                            }
                        }
                    }
                } else
#endif
                {
                uint16_t block_id = 0;
                uint16_t blk_cursor = 0;
                while (blk_cursor < total_chunks && !aborted) {
                    uint8_t n_blks = 0;
                    uint16_t blk_start[2] = { 0, 0 };
                    uint16_t blk_len[2] = { 0, 0 };
                    const uint8_t *blk_ptrs[2][FEC_RS_MAX_K];
                    uint16_t max_bi = 0;

                    for (uint8_t g = 0; g < grp_d && blk_cursor < total_chunks; g++) {
                        uint16_t len_g = total_chunks - blk_cursor;
                        if (len_g > fec_k) len_g = fec_k;
                        blk_start[g] = blk_cursor;
                        blk_len[g] = len_g;
                        if (len_g > max_bi) max_bi = len_g;
                        for (uint16_t bi = 0; bi < len_g; bi++) {
                            uint16_t ci = (uint16_t)(blk_start[g] + bi);
                            size_t off = (size_t)ci * VID_CHUNK_PAYLOAD_MAX;
                            size_t clen = fb->len - off;
                            if (clen > VID_CHUNK_PAYLOAD_MAX) clen = VID_CHUNK_PAYLOAD_MAX;
                            if (clen < VID_CHUNK_PAYLOAD_MAX) {
                                memcpy(pad_tail, fb->buf + off, clen);
                                memset(pad_tail + clen, 0, VID_CHUNK_PAYLOAD_MAX - clen);
                                blk_ptrs[g][bi] = pad_tail;
                            } else {
                                blk_ptrs[g][bi] = fb->buf + off;
                            }
                        }
                        blk_cursor = (uint16_t)(blk_cursor + len_g);
                        n_blks++;
                    }

                    /* Data pass (round-robin interleaved across n_blks) */
                    for (uint16_t bi = 0; bi < max_bi && !aborted; bi++) {
                        for (uint8_t g = 0; g < n_blks && !aborted; g++) {
                            if (bi >= blk_len[g]) continue;
                            uint16_t ci = (uint16_t)(blk_start[g] + bi);
                            size_t off = (size_t)ci * VID_CHUNK_PAYLOAD_MAX;
                            size_t clen = fb->len - off;
                            if (clen > VID_CHUNK_PAYLOAD_MAX) clen = VID_CHUNK_PAYLOAD_MAX;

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
#if CONFIG_VIDEO_BCAST_MULTI_RX
                            h->reserved     = vid_bcast_multi_active()
                                ? bcast_group_chunk_tag((uint16_t)CONFIG_VIDEO_BCAST_GROUP_ID) : 0U;
#else
                            h->reserved     = 0;
#endif
                            memcpy(pkt + sizeof(vid_chunk_hdr_t), fb->buf + off, clen);

                            if (!send_paced_packet(pkt, sizeof(vid_chunk_hdr_t) + clen,
                                                   high_wm, &next_pace_us, pace_us, deadline_us)) {
                                aborted = true;
                                break;
                            }
                        }
                    }

                    /* Parity pass (Cauchy RS(K,M), round-robin interleaved across n_blks) */
                    if (!aborted && fec_m > 0 && fec_p_pool) {
                        for (uint8_t g = 0; g < n_blks; g++) {
                            uint8_t *p_out[FEC_RS_MAX_M] = { NULL, NULL, NULL, NULL };
                            for (uint8_t pi = 0; pi < fec_m; pi++) {
                                p_out[pi] = fec_p_pool + (((size_t)g * max_fec_m + pi) * VID_CHUNK_PARITY_STRIDE);
                            }
                            fec_rs_encode(blk_ptrs[g], blk_len[g], fec_m, VID_CHUNK_PAYLOAD_MAX, p_out);
                        }
                        for (uint8_t pi = 0; pi < fec_m && !aborted; pi++) {
                            for (uint8_t g = 0; g < n_blks && !aborted; g++) {
                                uint16_t bid = (uint16_t)(block_id + g);
                                const uint8_t *p_src = fec_p_pool + (((size_t)g * max_fec_m + pi) * VID_CHUNK_PARITY_STRIDE);
                                vid_chunk_hdr_t *h = (vid_chunk_hdr_t *)pkt;
                                h->magic        = VID_CHUNK_MAGIC;
                                h->frame_id     = frame_id;
                                h->frame_len    = fb->len;
                                h->tx_ts_ms     = tx_ts_ms;
                                h->chunk_idx    = (uint16_t)((bid << 2) | (pi & 0x3U));
                                h->total_chunks = total_chunks;
                                h->fec_k        = fec_k;
                                h->fec_m        = fec_m;
                                h->flags        = (uint8_t)(VID_FLAG_PARITY | VID_FLAG_RS4 | (pi == 1 ? VID_FLAG_PARITY_P1 : 0));
#if CONFIG_VIDEO_BCAST_MULTI_RX
                                h->reserved     = vid_bcast_multi_active()
                                    ? bcast_group_chunk_tag((uint16_t)CONFIG_VIDEO_BCAST_GROUP_ID) : 0U;
#else
                                h->reserved     = 0;
#endif
                                memcpy(pkt + sizeof(vid_chunk_hdr_t), p_src, VID_CHUNK_PAYLOAD_MAX);

                                if (!send_paced_packet(pkt, sizeof(vid_chunk_hdr_t) + VID_CHUNK_PAYLOAD_MAX,
                                                       high_wm, &next_pace_us, pace_us, deadline_us)) {
                                    aborted = true;
                                    break;
                                }
                            }
                        }
                    }

                    block_id = (uint16_t)(block_id + n_blks);
                }
                }

                frame_id++;
                if (aborted) {
                    if (!vid_tx_preempted()) {
                        stale_drops++;
                    }
                } else {
                    frames_sent++;
                    bytes_sent += fb->len;
                }
                int64_t t_tx_us = esp_timer_get_time() - frame_start_us;
                if (t_tx_us > 0LL) {
                    epoch_tx_air_us += (uint64_t)t_tx_us;
                }
#if CONFIG_VIDEO_TX_TIMING_DIAG
                tx_us_sum += t_tx_us;
                if (t_tx_us > tx_us_max) tx_us_max = t_tx_us;
                tx_cnt++;
#endif
            }
            esp_camera_fb_return(fb);

            /* Apply RX feedback (damped TPC + SNR + mid-epoch urgent FEC escalation) */
            if (s_tx_got_fb) {
                s_tx_got_fb = false;
                last_fb_rx_us = esp_timer_get_time();
                epoch_rx_drops   += s_tx_fb.rx_frames_dropped;
                epoch_rx_fec_rec += s_tx_fb.rx_fec_recovered;
                epoch_rx_c_ok    += s_tx_fb.rx_chunks_ok;
                epoch_rx_c_lost  += s_tx_fb.rx_chunks_lost;
                if (vid_bcast_multi_active() && s_tx_fb.rx_max_loss_run > epoch_rx_max_run) {
                    epoch_rx_max_run = s_tx_fb.rx_max_loss_run;
                }
#if !CONFIG_VIDEO_BCAST_ADAPT_LEADER
                if (s_tx_fb.rx_frames_dropped > 0U) {
                    fec_adapt_update(&fec_st, 0.0f, s_tx_fb.rx_frames_dropped,
                                     s_tx_fb.rx_fec_recovered, adaptive_fec);
                    epoch_early_fec_drops += s_tx_fb.rx_frames_dropped;
                }
#endif
#if CONFIG_VIDEO_BCAST_MULTI_RX
                if (vid_bcast_multi_active()) {
                    /* Broadcast TPC must NOT follow a strong near leader (protects weak passive RX) */
                    (void)tx_pwr;
                } else {
                    tx_tpc_apply_target(&tx_tpc, s_tx_fb.tx_pwr_qdbm, s_tx_fb.measured_rssi, TAG, "TX");
                }
#else
                tx_tpc_apply_target(&tx_tpc, s_tx_fb.tx_pwr_qdbm, s_tx_fb.measured_rssi, TAG, "TX");
#endif
                tx_pwr = tx_tpc_current(&tx_tpc);
                int8_t sm_rssi = tx_tpc.rssi_valid ? tx_tpc_smoothed_rssi(&tx_tpc) : s_tx_fb.measured_rssi;
                base_snr = (int)sm_rssi - (int)(s_tx_fb.noise_floor ? s_tx_fb.noise_floor : -95);
            }

            /* 500 ms Adaptive MCS/HT20-HT40 + Adaptive Pacing + Dynamic Video Quality + Watchdog */
            int64_t now = esp_timer_get_time();
            if (now - last_log >= 500000) {
                epoch_cnt++;
                uint32_t ok = s_cb_ok;
                uint32_t fail = s_cb_fail;
                s_cb_ok = 0;
                s_cb_fail = 0;

#if CONFIG_VIDEO_BCAST_MULTI_RX
                float per_pct = 0.0f;
                bool leader_active = false;
                if (vid_bcast_multi_active()) {
                    (void)consec_fail_sec;
                    leader_active = (last_fb_rx_us > 0LL && (now - last_fb_rx_us) <= 4000000LL);
                    uint32_t rx_c_tot = epoch_rx_c_ok + epoch_rx_c_lost;
                    per_pct = (leader_active && rx_c_tot > 0)
                        ? (100.0f * (float)epoch_rx_c_lost / (float)rx_c_tot) : 0.0f;
                } else
#else
                float per_pct = 0.0f;
#endif
#if CONFIG_VIDEO_TX_BROADCAST
                {
                    (void)consec_fail_sec;
                    if (now - last_fb_rx_us > 4000000LL) {
                        ESP_LOGW(TAG, "Lost C6 RX feedback (>4s in bcast mode) -> re-negotiating on Ch %d", VID_RENDEZVOUS_CH);
                        vid_tx_note_idle_activity(now);
                        break;
                    }
                    uint32_t rx_c_tot = epoch_rx_c_ok + epoch_rx_c_lost;
                    per_pct = rx_c_tot > 0 ? (100.0f * (float)epoch_rx_c_lost / (float)rx_c_tot) : 0.0f;
                }
#else
                {
                    if (last_fb_rx_us > 0LL && (now - last_fb_rx_us) > 1500000LL) {
                        ESP_LOGW(TAG, "Lost RX feedback (>1.5s) -> stop TX / re-negotiating on Ch %d",
                                 VID_RENDEZVOUS_CH);
                        vid_tx_note_idle_activity(now);
                        break;
                    }
                    if (ok == 0 && fail > 0) {
                        consec_fail_sec++;
                        if (consec_fail_sec >= 8) { /* 8 * 500ms = 4.0s */
                            ESP_LOGW(TAG, "Lost C6 RX (>4s) -> re-negotiating on Ch %d", VID_RENDEZVOUS_CH);
                            vid_tx_note_idle_activity(now);
                            break;
                        }
                    } else {
                        consec_fail_sec = 0;
                    }
                    if (frames_sent == 0 && stale_drops > 0) {
                        consec_tx_stall_sec++;
                        if (consec_tx_stall_sec >= 8) { /* 8 * 500ms = 4.0s */
                            int inflight = atomic_load_explicit(&s_inflight, memory_order_acquire);
                            ESP_LOGW(TAG, "TX stalled (>4s, stale=%lu, ok=%lu, fail=%lu, inflight=%d) -> re-negotiating on Ch %d",
                                     (unsigned long)stale_drops, (unsigned long)ok, (unsigned long)fail,
                                     inflight, VID_RENDEZVOUS_CH);
                            atomic_store_explicit(&s_inflight, 0, memory_order_release);
                            vid_tx_note_idle_activity(now);
                            break;
                        }
                    } else {
                        consec_tx_stall_sec = 0;
                    }

                    uint32_t total = ok + fail;
                    per_pct = total > 0 ? (100.0f * (float)fail / (float)total) : 0.0f;
                }
#endif
                int olla_cdb = atomic_load_explicit(&s_olla_cdb, memory_order_relaxed);
                int eff_snr = base_snr + (olla_cdb / 100);
                uint16_t rx_p95_ms = s_tx_fb.rx_reasm_p95_ms;
                double dt_sec = (double)(now - last_log) / 1e6;
                double mbps = dt_sec > 0.0 ? ((double)bytes_sent * 8.0) / (dt_sec * 1e6) : 0.0;
                double tx_fps = vid_adapt_compute_tx_fps(frames_sent, dt_sec);
                if (vid_bcast_tx_path() && per_pct > 0.0f) {
                    double keep = 1.0 - ((double)per_pct / 100.0);
                    mbps *= (keep > 0.0) ? keep : 0.0;
                }

                /* Unified shared rate_ctrl_step_ex + link_obs CCA/RETRY hints (500ms epoch);
                 * skip in broadcast open-loop when no leader feedback. */
                int prev_rung = rc.rung;
#if CONFIG_VIDEO_BCAST_MULTI_RX && CONFIG_VIDEO_BCAST_ADAPT_LEADER
                /* Post-FEC effective PER: 0% when FEC recovered all missing chunks (zero drops) */
                float eff_per_pct = (vid_bcast_multi_active() && epoch_rx_drops == 0U) ? 0.0f : per_pct;
#else
                float eff_per_pct = per_pct;
#endif
                float rc_gp_mbps = vid_adapt_rate_ctrl_goodput_mbps(mbps, eff_per_pct, stale_drops);
                uint32_t hw_rty = 0U, hw_cnt = 0U;
                hw_debug_stats_peek_tx_retry(&hw_rty, &hw_cnt);
                /* Pass active frame-TX airtime unconditionally so link_obs retains CLEAN/RETRY/CCA telemetry
                 * even when app-limited video suppresses rate_ctrl goodput down-probes (rc_gp_mbps == 0). */
                uint64_t air_dt_us = epoch_tx_air_us;
                epoch_tx_air_us = 0ULL;
                link_obs_t obs = link_obs_compute(prev_rung, ok, fail, air_dt_us, eff_per_pct,
                                                  0U, 0U, 0U, hw_rty, hw_cnt);
                int cap_snr_equiv = rate_ctrl_equiv_max_pwr_snr(eff_snr, tx_pwr, tx_tpc.max_pwr_qdbm);
                rate_ctrl_note_retry_regime(&rc, obs.regime == LINK_OBS_RETRY);
                rate_ctrl_note_cca_regime(&rc, obs.regime == LINK_OBS_CCA);
                rate_ctrl_note_tpc_probing(&rc, tx_tpc_is_probing(&tx_tpc));
                rate_ctrl_action_t act = RATE_ACT_HOLD;
#if CONFIG_VIDEO_BCAST_MULTI_RX
                if (vid_bcast_multi_active()) {
#if CONFIG_VIDEO_BCAST_ADAPT_LEADER
                    rate_ctrl_state_t rc_snap = rc;
#endif
                    act = leader_active
                        ? rate_ctrl_step_ex(&rc, eff_snr, eff_per_pct, rc_gp_mbps,
                                            0, 0, 0, cap_snr_equiv)
                        : RATE_ACT_HOLD;
#if CONFIG_VIDEO_BCAST_ADAPT_LEADER
                    /* Broadcast-adapt owns MCS downshifts: ONLY want_mcs_down steps rung down;
                     * restore rc_snap on any rejected rate_ctrl_step_ex downshift so soft_cap_rung is not poisoned. */
                    if (leader_active) {
                        if (ba_st.want_mcs_down) {
                            ba_st.want_mcs_down = false;
                            rc = rc_snap;
                            if (prev_rung > 0) {
                                rc.rung = prev_rung - 1;
                                rc.clean_epochs = 0;
                                rc.holdoff_epochs = 4;
                                act = RATE_ACT_FAST_DOWN;
                            } else {
                                act = RATE_ACT_HOLD;
                            }
                            ba_st.dwell_win = 0U;
                            async_log_info(TAG, "BCAST_ADAPT: MCS downshift rung %d -> %d (M=%u pace=%luus saturated)",
                                           prev_rung, rc.rung, (unsigned)ba_st.fec_m, (unsigned long)ba_st.pace_us);
                        } else if (act == RATE_ACT_FAST_DOWN || act == RATE_ACT_BW_DOWN) {
                            rc = rc_snap;
                            act = RATE_ACT_HOLD;
                        }
                    }
#endif
                } else
#endif
                {
                    act = rate_ctrl_step_ex(&rc, eff_snr, per_pct, rc_gp_mbps,
                                            0, 0, 0, cap_snr_equiv);
                }
                if (act != RATE_ACT_HOLD) {
                    if (act == RATE_ACT_SLOW_UP || act == RATE_ACT_BW_UP) {
                        pre_probe_olla_cdb = olla_cdb;
                    } else if (rc.last_was_probe_revert) {
                        atomic_store_explicit(&s_olla_cdb, pre_probe_olla_cdb, memory_order_relaxed);
                    } else if ((act == RATE_ACT_FAST_DOWN || act == RATE_ACT_BW_DOWN) &&
                               atomic_load_explicit(&s_olla_cdb, memory_order_relaxed) < -200) {
                        atomic_store_explicit(&s_olla_cdb, -200, memory_order_relaxed);
                    }
                }
#if CONFIG_VIDEO_BCAST_MULTI_RX && CONFIG_VIDEO_BCAST_ADAPT_LEADER
                if (vid_bcast_multi_active()) {
                    cur_pace_us = ba_st.pace_us;
                } else
#endif
                {
                    cur_pace_us = compute_adaptive_pace_us(rc.rung, per_pct);
                }
                if ((epoch_cnt & 3U) == 0) {
                    hw_debug_stats_dump(TAG, "VID_TX");
                }

                if (rc.rung != prev_rung) {
                    int new_low_wm = 6;
#if CONFIG_VIDEO_TX_BROADCAST || CONFIG_VIDEO_BCAST_MULTI_RX
                    if (vid_bcast_tx_path()) {
                        vid_pacing_bcast_watermarks(rc.rung, VID_TX_BCAST_HIGH_WM, &high_wm, &new_low_wm);
                    } else
#endif
                    {
                        rate_ctrl_watermarks(rc.rung, &high_wm, &new_low_wm);
                    }
                    vid_clamp_tx_watermarks(&high_wm, &new_low_wm);
                    atomic_store_explicit(&s_low_wm, new_low_wm, memory_order_relaxed);
                    if (g_rate_ladder_meta[rc.rung].is_ht40 != g_rate_ladder_meta[prev_rung].is_ht40) {
                        cur_bw = g_rate_ladder_meta[rc.rung].is_ht40 ? WIFI_BW40 : WIFI_BW20;
                        cur_sec = (cur_bw == WIFI_BW40)
                            ? (wifi_second_chan_t)chan_select_ht40_secondary(cur_ch, true)
                            : WIFI_SECOND_CHAN_NONE;
                        vid_set_wifi_bw_ch(cur_ch, cur_bw, cur_sec);
                    }
                    atomic_store_explicit(&s_vid_tx_rung, rc.rung, memory_order_release);
                    if (peer_ok) {
                        set_peer_rate_only(C6_RX_MAC, s_phy_ladder[rc.rung].mode, s_phy_ladder[rc.rung].rate);
                    }
#if CONFIG_VIDEO_TX_BROADCAST || CONFIG_VIDEO_BCAST_MULTI_RX
                    if (vid_bcast_tx_path()) {
                        set_peer_rate_only(VID_BCAST_MAC, s_phy_ladder[rc.rung].mode, s_phy_ladder[rc.rung].rate);
                    }
#endif
                }
                tx_tpc_note_cca_regime(&tx_tpc, obs.regime == LINK_OBS_CCA);
                tx_tpc_apply_rate_step(&tx_tpc, prev_rung, rc.rung, eff_snr, per_pct, TAG, "TX");
                tx_pwr = tx_tpc_current(&tx_tpc);

                /* Runtime channel retreat under sustained severe interference */
                uint8_t next_ch = 0;
                chan_sec_t next_sec = CHAN_SEC_NONE;
                chan_retreat_metrics_t vrm = {
                    .per_pct           = per_pct,
                    .unrecovered_drops = (uint16_t)(s_tx_fb.rx_frames_dropped + stale_drops),
                    .goodput_mbps      = (float)mbps,
                    .tx_ok_pkts        = ok,
                    .ctrl_rtt_p50_us   = 0U,
                    .ctrl_rtt_ref_us   = 0U,
                    .ctrl_rtt_samples  = 0U,
                    .saturated         = vid_adapt_is_link_saturated(per_pct, stale_drops),
                };
#if CONFIG_VIDEO_BCAST_MULTI_RX
                if ((!vid_bcast_multi_active() || leader_active) &&
                    chan_retreat_update_metrics(&ch_retreat, &vrm, &next_ch, &next_sec)) {
#else
                if (chan_retreat_update_metrics(&ch_retreat, &vrm, &next_ch, &next_sec)) {
#endif
                    wifi_second_chan_t next_wsec = (cur_bw == WIFI_BW40)
                        ? (wifi_second_chan_t)next_sec : WIFI_SECOND_CHAN_NONE;
                    vid_ctrl_pkt_t sw = {
                        .magic      = VID_CTRL_MAGIC,
                        .msg_type   = VID_MSG_CH_SWITCH,
                        .primary_ch = next_ch,
                        .second_ch  = (uint8_t)next_wsec,
                        .agreed_bw  = (uint8_t)cur_bw,
                    };
                    if (peer_ok) {
                        for (int rep = 0; rep < 3; rep++) {
                            atomic_fetch_add_explicit(&s_inflight, 1, memory_order_acq_rel);
                            if (espnow_mega_send(C6_RX_MAC, (const uint8_t *)&sw, sizeof(sw)) != ESP_OK) {
                                atomic_fetch_sub_explicit(&s_inflight, 1, memory_order_acq_rel);
                            }
                            vTaskDelay(pdMS_TO_TICKS(10));
                        }
                    }
                    vTaskDelay(pdMS_TO_TICKS(35));
                    cur_ch = next_ch;
                    cur_sec = next_wsec;
                    vid_set_wifi_bw_ch(cur_ch, cur_bw, cur_sec);
                    atomic_store_explicit(&s_vid_tx_rung, rc.rung, memory_order_release);
                    if (peer_ok) {
                        add_or_update_peer(C6_RX_MAC, cur_ch, s_phy_ladder[rc.rung].mode, s_phy_ladder[rc.rung].rate);
                    }
#if CONFIG_VIDEO_TX_BROADCAST || CONFIG_VIDEO_BCAST_MULTI_RX
                    if (vid_bcast_tx_path()) {
                        add_or_update_peer(VID_BCAST_MAC, cur_ch, s_phy_ladder[rc.rung].mode, s_phy_ladder[rc.rung].rate);
                    }
#endif
                    tx_tpc_apply_reset(&tx_tpc, TAG, "TX");
                    tx_pwr = tx_tpc_current(&tx_tpc);
                    rate_ctrl_trigger_fast_ramp(&rc);
                    ESP_LOGW(TAG, "CHANNEL RETREAT #%lu (%s) -> Ch %u (%s, sec=%u) (PER=%.1f%%, %.2f Mbps)",
                             (unsigned long)ch_retreat.switch_count,
                             chan_retreat_reason_name(ch_retreat.last_reason),
                             cur_ch, cur_bw == WIFI_BW40 ? "HT40" : "HT20",
                             (unsigned)cur_sec, per_pct, mbps);
                }

                uint32_t avg_frame_bytes = (frames_sent > 0U)
                    ? (uint32_t)(bytes_sent / (uint64_t)frames_sent) : 0U;
#if CONFIG_VIDEO_DYNAMIC_QUALITY
#if CONFIG_VIDEO_BCAST_MULTI_RX
                if (!vid_bcast_multi_active() || leader_active) {
#endif
                vid_adapt_budget_t rx_budget = VID_ADAPT_BUDGET_USB;
                if ((s_tx_fb.fb_flags & VID_FB_FLAG_RECORDING) != 0U) {
                    rx_budget = VID_ADAPT_BUDGET_RECORDING;
                } else if ((s_tx_fb.fb_flags & VID_FB_FLAG_HIGH_RATE) != 0U) {
                    rx_budget = VID_ADAPT_BUDGET_HIGH_RATE;
                }
                vid_adapt_action_t vact = vid_adapt_update_budget(
                    &vid_st, eff_per_pct, s_tx_fb.rx_fps_x10, stale_drops, rc.rung,
                    avg_frame_bytes, max_frame_bytes, rx_budget);
                if (vact.changed_tier || vact.changed_quality) {
                    sensor_t *s = esp_camera_sensor_get();
                    if (s) {
                        if (vact.changed_tier) {
                            s->set_framesize(s, tier_to_framesize(vact.new_tier));
                            tune_ov3660_framerate(s, vact.new_tier,
                                                  s_vid_active_fps ? s_vid_active_fps
                                                                   : vid_tx_auto_fps_for_tier(vact.new_tier));
                            tune_ov3660_color(s);
                        }
                        if (vact.changed_quality) {
                            s->set_quality(s, vact.new_quality);
                            s_vid_active_q = (uint8_t)vact.new_quality;
                        }
                    }
                }
#if CONFIG_VIDEO_BCAST_MULTI_RX
                }
#endif
#endif

                uint32_t rem_rx_drops = (epoch_rx_drops > epoch_early_fec_drops)
                    ? (epoch_rx_drops - epoch_early_fec_drops) : 0U;
#if CONFIG_VIDEO_BCAST_MULTI_RX
                if (vid_bcast_multi_active()) {
#if CONFIG_VIDEO_BCAST_ADAPT_LEADER
                    ba_c_ok_1s   += epoch_rx_c_ok;
                    ba_c_lost_1s += epoch_rx_c_lost;
                    ba_fec_1s    += epoch_rx_fec_rec;
                    ba_drops_1s  += epoch_rx_drops;
                    if (epoch_rx_max_run > ba_max_run_1s) ba_max_run_1s = epoch_rx_max_run;
                    if ((epoch_cnt & 1U) == 0U) {
                        uint32_t tot_1s = ba_c_ok_1s + ba_c_lost_1s;
                        float loss_1s = (leader_active && tot_1s > 0U)
                            ? (100.0f * (float)ba_c_lost_1s / (float)tot_1s) : 0.0f;
                        uint16_t est_pkts = avg_frame_bytes
                            ? (uint16_t)((avg_frame_bytes + VID_CHUNK_PAYLOAD_MAX - 1U) / VID_CHUNK_PAYLOAD_MAX + fec_st.fec_m * 2U)
                            : 20U;
                        bcast_adapt_input_t bin = {
                            .pre_fec_loss_pct = loss_1s,
                            .fec_recovered    = ba_fec_1s,
                            .residual_drops   = ba_drops_1s,
                            .rssi_dbm         = s_tx_fb.measured_rssi,
                            .max_loss_run     = ba_max_run_1s,
                            .est_chunks       = est_pkts,
                            .has_feedback     = leader_active,
                        };
                        bool ba_changed = bcast_adapt_update(&ba_st, &bin);
                        fec_st.fec_k = ba_st.fec_k;
                        fec_st.fec_m = (ba_st.fec_m <= max_fec_m) ? ba_st.fec_m : max_fec_m;
                        fec_st.interleave = (max_fec_d >= 2U) ? 2U : 1U;
                        cur_pace_us = ba_st.pace_us;
                        if (ba_changed) {
                            async_log_info(TAG, "BCAST_ADAPT: RS(%u,%u)D2 pace=%luus (lvl=%u) mcs_dn=%d leader=%d loss=%.1f%% run=%u drops=%lu up=%lu dn=%lu",
                                           (unsigned)ba_st.fec_k, (unsigned)ba_st.fec_m,
                                           (unsigned long)ba_st.pace_us, (unsigned)ba_st.pace_level,
                                           ba_st.want_mcs_down ? 1 : 0,
                                           leader_active ? 1 : 0, loss_1s, (unsigned)ba_max_run_1s,
                                           (unsigned long)ba_drops_1s,
                                           (unsigned long)ba_st.steps_up, (unsigned long)ba_st.steps_down);
                        }
                        ba_c_ok_1s = ba_c_lost_1s = ba_fec_1s = ba_drops_1s = 0U;
                        ba_max_run_1s = 0U;
                    }
                    epoch_rx_max_run = 0U;
#else
                    if (leader_active) {
                        fec_adapt_update(&fec_st, per_pct, rem_rx_drops,
                                         epoch_rx_fec_rec, adaptive_fec);
                    } else if (prev_leader_active) {
                        fec_adapt_init(&fec_st, (uint8_t)CONFIG_VIDEO_FEC_K, max_fec_m, max_fec_d, false);
                    }
#endif
                    prev_leader_active = leader_active;
                    /* Periodic 1 Hz BCAST_BEACON (every 2x 500 ms epochs) */
                    if ((epoch_cnt & 1U) == 0U) {
                        vid_tx_send_bcast_beacon(cur_ch, cur_bw, cur_sec, rc.rung, &fec_st, cur_pace_us, leader_active, &bcn_seq);
                    }
                    bool have_peer_st = false;
                    bcast_rx_stats_t pst;
                    uint8_t pmac[6];
                    portENTER_CRITICAL(&s_tx_bstats_mux);
                    if (s_tx_got_bstats) {
                        pst = s_tx_peer_bstats;
                        memcpy(pmac, s_tx_bstats_mac, 6);
                        s_tx_got_bstats = false;
                        have_peer_st = true;
                    }
                    portEXIT_CRITICAL(&s_tx_bstats_mux);
                    if (have_peer_st) {
                        char pmac_s[18];
                        rt_cfg_format_mac(pmac, pmac_s);
                        async_log_info(TAG, "BCAST_PEER_STATS [%s grp=%u ch=%u rssi=%ddBm]: fps=%.1f ok=%lu drop=%lu c_ok=%lu c_lost=%lu fec=%lu join=%lums reasm=%u/%u/%ums up=%lus",
                                       pmac_s, (unsigned)pst.group_id, (unsigned)pst.channel, (int)pst.rssi_dbm,
                                       pst.fps_x10 / 10.0f, (unsigned long)pst.frames_ok, (unsigned long)pst.frames_drop,
                                       (unsigned long)pst.chunks_ok, (unsigned long)pst.chunks_lost,
                                       (unsigned long)pst.fec_recovered,
                                       (unsigned long)((pst.join_ms == BCAST_STATS_JOIN_NONE) ? 0U : pst.join_ms),
                                       (unsigned)pst.reasm_avg_ms, (unsigned)pst.reasm_p95_ms, (unsigned)pst.reasm_max_ms,
                                       (unsigned long)pst.uptime_s);
                    }
                } else {
                    fec_adapt_update(&fec_st, per_pct, rem_rx_drops,
                                     epoch_rx_fec_rec, adaptive_fec);
                }
#else
                fec_adapt_update(&fec_st, per_pct, rem_rx_drops,
                                 epoch_rx_fec_rec, adaptive_fec);
#endif

                int log_q = vid_st.jpeg_quality;
#if CONFIG_VIDEO_BCAST_MULTI_RX
                if (vid_bcast_multi_active()) {
                    log_q = leader_active ? vid_st.jpeg_quality : (int)s_vid_active_q;
                }
#endif
#if CONFIG_VIDEO_TX_TIMING_DIAG
                float cap_avg_ms = cap_cnt ? ((float)cap_us_sum / ((float)cap_cnt * 1000.0f)) : 0.0f;
                float tx_avg_ms  = tx_cnt  ? ((float)tx_us_sum  / ((float)tx_cnt  * 1000.0f)) : 0.0f;
                async_log_info(TAG, "CAM TX [%s Ch%u %s Q%d RS(%u,%u)D%u]: %.1f FPS (stale=%lu, f=%.1f/%.1fKB) | %.2f Mbps | PER=%.1f%% | pwr=%.1fdBm | rx_fps=%.1f fec=%lu reasm_p95=%ums | cap=%.1f/%.1fms tx=%.1f/%.1fms | moq=%d",
                               g_rate_ladder_meta[prev_rung].name, cur_ch,
                         vid_adapt_tier_name(vid_st.tier), log_q,
                         (unsigned)fec_st.fec_k, (unsigned)fec_st.fec_m, (unsigned)fec_st.interleave,
                         tx_fps, (unsigned long)stale_drops,
                         avg_frame_bytes / 1024.0f, max_frame_bytes / 1024.0f,
                         mbps, per_pct, tx_pwr / 4.0f,
                         s_tx_fb.rx_fps_x10 / 10.0f, (unsigned long)epoch_rx_fec_rec,
                         (unsigned)rx_p95_ms,
                         cap_avg_ms, (float)cap_us_max / 1000.0f,
                         tx_avg_ms, (float)tx_us_max / 1000.0f,
                         vid_moq_active() ? 1 : 0);
                {
                    vid_diag_pkt_t diag = {
                        .magic = VID_CTRL_MAGIC, .msg_type = VID_MSG_DIAG,
                        .cap_avg_x10 = (uint16_t)(cap_avg_ms * 10.0f),
                        .cap_max_x10 = (uint16_t)((float)cap_us_max / 100.0f),
                        .tx_avg_x10  = (uint16_t)(tx_avg_ms * 10.0f),
                        .tx_max_x10  = (uint16_t)((float)tx_us_max / 100.0f),
                        .frames_epoch = (uint16_t)frames_sent,
                        .stale_epoch  = (uint16_t)stale_drops,
                        .avg_frame_bytes = avg_frame_bytes,
                        .rung = (uint8_t)prev_rung, .fec_m = fec_st.fec_m,
                    };
                    atomic_fetch_add_explicit(&s_inflight, 1, memory_order_acq_rel);
                    if (espnow_mega_send(C6_RX_MAC, (const uint8_t *)&diag, sizeof(diag)) != ESP_OK) {
                        atomic_fetch_sub_explicit(&s_inflight, 1, memory_order_acq_rel);
                    }
                }
                cap_us_sum = 0; cap_us_max = 0; cap_cnt = 0;
                tx_us_sum = 0;  tx_us_max = 0;  tx_cnt = 0;
#else
                async_log_info(TAG, "CAM TX [%s Ch%u %s Q%d RS(%u,%u)D%u]: %.1f FPS (stale=%lu, f=%.1f/%.1fKB) | %.2f Mbps | PER=%.1f%% | pwr=%.1fdBm | rx_fps=%.1f fec=%lu reasm_p95=%ums | moq=%d",
                               g_rate_ladder_meta[prev_rung].name, cur_ch,
                         vid_adapt_tier_name(vid_st.tier), log_q,
                         (unsigned)fec_st.fec_k, (unsigned)fec_st.fec_m, (unsigned)fec_st.interleave,
                         tx_fps, (unsigned long)stale_drops,
                         avg_frame_bytes / 1024.0f, max_frame_bytes / 1024.0f,
                         mbps, per_pct, tx_pwr / 4.0f,
                         s_tx_fb.rx_fps_x10 / 10.0f, (unsigned long)epoch_rx_fec_rec,
                         (unsigned)rx_p95_ms,
                         vid_moq_active() ? 1 : 0);
#endif
                static uint32_t s_vid_tx_ab_cnt = 0;
                if ((++s_vid_tx_ab_cnt & 1U) == 0U) {
                    simd_ab_metrics_log_async(TAG, "VID_TX", mbps);
                }
                frames_sent = 0;
                stale_drops = 0;
                bytes_sent = 0;
                max_frame_bytes = 0;
                epoch_rx_drops = 0;
                epoch_early_fec_drops = 0;
                epoch_rx_fec_rec = 0;
                epoch_rx_c_ok = 0;
                epoch_rx_c_lost = 0;
                last_log = now;
            }
        }
    }
}

/* ============================================================================
 * ROLE 2: USB VIDEO RX BRIDGE (Seeed XIAO ESP32C6) with Intra-Frame RS(K,2) FEC
 * ============================================================================ */
#else

#if CONFIG_IDF_TARGET_ESP32C3
/* ESP32-C3 has ~400 KB internal SRAM and no PSRAM: cap RX buffer to 40 KB x2 (~82 KB); 64 KB x2 OOMed on hardware (free 161 KB, largest 114 KB, 2026-12-22) */
#define RX_MAX_FRAME_BYTES (40 * 1024)
#elif CONFIG_IDF_TARGET_ESP32C6
/* ESP32-C6: 60 KB nominal -> 43 chunks = 62,178 B RX buffer. The largest block
 * left after OTA TX release is 63,488 B (62 KB), so the ceil-rounded 64 KB
 * setting (44 chunks = 63,624 B) failed the post-OTA restore calloc by 136 B
 * and left RX permanently paused. 43 chunks still covers 720p/1080p MJPEG. */
#define RX_MAX_FRAME_BYTES (60 * 1024)
#else
#define RX_MAX_FRAME_BYTES VID_MAX_FRAME_BYTES
#endif
#define RX_MAX_CHUNKS      ((RX_MAX_FRAME_BYTES + VID_CHUNK_PAYLOAD_MAX - 1) / VID_CHUNK_PAYLOAD_MAX)
#define RX_FRAME_BUF_SIZE  (RX_MAX_CHUNKS * VID_CHUNK_PAYLOAD_MAX)
#if CONFIG_VIDEO_RX_NULL_SINK
/* Null-Sink discards decoded payloads immediately (no concurrent USB reader),
 * so a single frame buffer suffices for in-place RS(K,4) recovery. Saves
 * 107,004 B (~104.5 KB) on C6/S3 (41,934 B on C3) while keeping full
 * RX_MAX_FRAME_BYTES (104 KB on C6/S3 for 1080p) intact. */
#define RX_BUF_COUNT       1
#else
#define RX_BUF_COUNT       2
#endif
#define RX_FEC_WINDOW_BLKS 2 /* 2-slot sliding active-block RS(K,4) cache (~11.6 KB, supports D=1/2) */
#define RX_LAT_RING_CAP    64
#define RX_LAT_WINDOW_US   2000000LL /* 2.0 s rolling window aligned with bench Control RTT */
#define RX_LAT_MIN_FRAMES  8

typedef struct {
    uint16_t ms;
    int64_t  ts_us;
} rx_reasm_sample_t;

typedef struct __attribute__((aligned(16))) {
    uint8_t parity[FEC_RS_MAX_M][VID_CHUNK_PARITY_STRIDE];
    int32_t block_id;                                   /* -1 = unused */
    uint8_t p_mask;                                     /* bit0..3: P0..P3 valid */
    bool    is_rs4;                                     /* true=Cauchy RS(K,M), false=legacy RS(K,2) */
} rx_fec_slot_t;

static uint8_t       *s_rx_buf[RX_BUF_COUNT];
static atomic_bool    s_rx_ota_mem_paused = false;
static rx_fec_slot_t *s_fec_slots = NULL; /* RX_FEC_WINDOW_BLKS slots (~11.6 KB vs old 55 KB) */
static bool           s_rx_fec_enabled = false;

#if CONFIG_VIDEO_RX_DEFERRED_FEC
#if CONFIG_IDF_TARGET_ESP32C3
#define RX_DEFER_RING_DEPTH 8U  /* ~11.9 KB on C3 (400 KB SRAM, no PSRAM) */
#else
#define RX_DEFER_RING_DEPTH 16U /* ~23.9 KB on C6/S3 (fits ~105 KB Null-Sink heap) */
#endif
typedef struct {
    int64_t  ts_us;
    uint16_t len;
    int8_t   rssi;
    int8_t   nf;
    uint8_t  src_mac[6];
    uint8_t  data[sizeof(vid_chunk_hdr_t) + VID_CHUNK_PAYLOAD_MAX];
} rx_defer_item_t;
static rx_defer_item_t *s_rx_defer_ring   = NULL;
static volatile uint32_t s_rx_defer_head  = 0U;
static volatile uint32_t s_rx_defer_tail  = 0U;
static atomic_uint_least32_t s_rx_defer_drops = 0U;
static TaskHandle_t     s_rx_reasm_task   = NULL;
static volatile bool    s_rx_defer_active = false;
#endif

static volatile int      s_wr_idx        = 0;
static uint32_t          s_cur_frame_id  = 0xFFFFFFFFU;
static uint32_t          s_cur_frame_len = 0;
static uint32_t          s_cur_tx_ts_ms  = 0;
static int64_t           s_cur_first_us  = 0;
static uint16_t          s_cur_total     = 0;
static uint16_t          s_cur_got       = 0;
static uint16_t          s_cur_raw_got   = 0;
static uint16_t          s_cur_fec_rec   = 0;
static uint8_t           s_cur_fec_k     = 0;
static uint8_t           s_cur_fec_m     = 0;
static bool              s_cur_delivered = false;
static uint8_t           s_chunk_bitmap[(VID_MAX_CHUNKS + 7) / 8];

static volatile int      s_usb_ready_idx  = -1;
static volatile uint32_t s_usb_frame_id   = 0;
static volatile uint32_t s_usb_frame_len  = 0;
static volatile uint32_t s_usb_tx_ts_ms   = 0;
static volatile uint16_t s_usb_fec_rec    = 0;
static volatile uint16_t s_usb_reasm_ms   = 0;
static TaskHandle_t      s_usb_task       = NULL;
static TaskHandle_t      s_rx_ctrl_task   = NULL;
static volatile bool     s_rx_ctrl_create_failed = false;
static rx_fb_trig_t      s_rx_fb_trig     = {0};
static portMUX_TYPE      s_rx_fb_trig_mux = portMUX_INITIALIZER_UNLOCKED;

static volatile bool     s_rx_linked        = false;
static volatile bool     s_rx_pending_hop   = false;
static volatile bool     s_rx_pending_sw    = false;
#define RX_VIEWER_HEARTBEAT_TIMEOUT_US 3000000LL
static volatile bool     s_viewer_active    = true;
static volatile bool     s_viewer_cmd_seen  = false;
static volatile int64_t  s_viewer_cmd_us    = 0;
static bool              s_has_selected_peer = false;
static uint8_t           s_selected_peer[6] = {0};
static uint8_t           s_rx_sw_ch         = VID_RENDEZVOUS_CH;
static wifi_second_chan_t s_rx_sw_sec       = WIFI_SECOND_CHAN_NONE;
static uint8_t           s_rx_sw_bw         = WIFI_BW20;
static uint8_t           s_peer_mac[6];
static volatile bool     s_rx_peer_learned = false;
static uint8_t           s_rx_bonded_peer[6] = {0};
static uint8_t           s_agreed_ch        = VID_RENDEZVOUS_CH;
static uint8_t           s_rx_fixed_ch      = 0U;
static wifi_second_chan_t s_agreed_sec      = WIFI_SECOND_CHAN_BELOW;
static uint8_t           s_agreed_bw        = VID_TARGET_HT40_SUPPORTED ? WIFI_BW40 : WIFI_BW20;
#if CONFIG_VIDEO_BCAST_MULTI_RX
static bcast_group_filter_t s_rx_bcast_filter;
static mega_auth_state_t    s_rx_bcast_auth;
static volatile bool        s_rx_bcast_locked       = false;
static volatile bool        s_rx_bcast_pending_tune = false;
static volatile uint8_t     s_rx_bcast_ch           = VID_RENDEZVOUS_CH;
static volatile uint8_t     s_rx_bcast_bw           = WIFI_BW20;
static volatile wifi_second_chan_t s_rx_bcast_sec   = WIFI_SECOND_CHAN_NONE;
static volatile uint32_t    s_rx_bcast_bcn_cnt      = 0U;
static volatile bool        s_rx_bcast_ht40_warn    = false;
#endif
static uint8_t           s_agreed_rung      = 8;
static int8_t            s_target_pwr       = 56;
static volatile int      s_last_rssi        = -40;
static volatile int      s_last_nf          = -95;
static volatile int64_t  s_last_rx_us       = 0;
static volatile uint32_t s_rx_frames_ok     = 0;

static bool vid_rx_viewer_online(int64_t now_us) {
    if (!s_viewer_active) return false;
    if (s_viewer_cmd_seen && s_viewer_cmd_us > 0LL &&
        (now_us - s_viewer_cmd_us) > RX_VIEWER_HEARTBEAT_TIMEOUT_US) {
        return false;
    }
    return true;
}

static void vid_rx_viewer_drop_link(void) {
    bool was_linked = s_rx_linked;
    s_rx_linked = false;
    s_rx_pending_hop = false;
    s_rx_pending_sw = false;
    s_has_selected_peer = false;
    s_usb_ready_idx = -1;
    s_cur_frame_id = 0xFFFFFFFFU;
    s_cur_frame_len = 0U;
    s_cur_total = 0U;
    s_cur_got = 0U;
    s_cur_raw_got = 0U;
    s_cur_delivered = true;
    vid_set_wifi_bw_ch(VID_RENDEZVOUS_CH, WIFI_BW40, WIFI_SECOND_CHAN_BELOW);
    tx_tpc_apply_reset(&s_rx_tpc, TAG, "RX");
    s_target_pwr = tx_tpc_current(&s_rx_tpc);
    if (was_linked) {
        ESP_LOGW(TAG, "viewer gate: inactive -> link released (ACK/FEEDBACK stopped)");
    }
}

static bool vid_rx_viewer_cmd(const char *line) {
    if (!line) return false;
    if (strncmp(line, "viewer", 6) != 0) return false;
    if (line[6] != '\0' && line[6] != ' ' && line[6] != '\t') return false;
    const char *arg = line + 6;
    while (*arg == ' ' || *arg == '\t') arg++;
    int64_t now = esp_timer_get_time();
    if ((strncmp(arg, "on", 2) == 0 || strncmp(arg, "ping", 4) == 0) &&
        (arg[2] == '\0' || arg[2] == ' ' || arg[2] == '\r' || arg[2] == '\n' ||
         (strncmp(arg, "ping", 4) == 0 && (arg[4] == '\0' || arg[4] == ' ' || arg[4] == '\r' || arg[4] == '\n')))) {
        s_viewer_active = true;
        s_viewer_cmd_seen = true;
        s_viewer_cmd_us = now;
        return true;
    }
    if (strncmp(arg, "off", 3) == 0 &&
        (arg[3] == '\0' || arg[3] == ' ' || arg[3] == '\r' || arg[3] == '\n')) {
        s_viewer_active = false;
        s_viewer_cmd_seen = false;
        s_viewer_cmd_us = 0LL;
        vid_rx_viewer_drop_link();
        return true;
    }
    if (strncmp(arg, "show", 4) == 0) {
        char sel_s[18] = "none";
        if (s_has_selected_peer) {
            rt_cfg_format_mac(s_selected_peer, sel_s);
        }
        rt_cfg_console_reply_ext('I', "viewer active=%s cmd_seen=%d link=%s selected=%s",
                                 vid_rx_viewer_online(now) ? "yes" : "no",
                                 s_viewer_cmd_seen ? 1 : 0,
                                 s_rx_linked ? "linked" : "unlinked", sel_s);
        return true;
    }
    return false;
}

#if CONFIG_VIDEO_RX_NULL_SINK
/* Test-only Null-Sink byte counter (removal: grep VIDEO_RX_NULL_SINK) */
static volatile uint64_t s_rx_bytes_ok      = 0;
static volatile uint16_t s_rx_jpeg_w        = 0;
static volatile uint16_t s_rx_jpeg_h        = 0;
static volatile uint32_t s_rx_jpeg_len_max  = 0;
static void vid_rx_note_jpeg_dims(const uint8_t *p, uint32_t len) {
    if (len > s_rx_jpeg_len_max) s_rx_jpeg_len_max = len;
    if (!p || len < 4U || p[0] != 0xFFU || p[1] != 0xD8U) return;
    uint32_t i = 2U;
    while (i + 9U < len) {
        if (p[i] != 0xFFU) { i++; continue; }
        while (i < len && p[i] == 0xFFU) i++;
        if (i >= len) break;
        uint8_t m = p[i++];
        if (m == 0xD8U || m == 0xD9U) continue;
        if (i + 1U >= len) break;
        uint16_t seg = (uint16_t)(((uint16_t)p[i] << 8) | p[i + 1U]);
        if (m == 0xC0U || m == 0xC1U || m == 0xC2U) {
            s_rx_jpeg_h = (uint16_t)(((uint16_t)p[i + 3U] << 8) | p[i + 4U]);
            s_rx_jpeg_w = (uint16_t)(((uint16_t)p[i + 5U] << 8) | p[i + 6U]);
            return;
        }
        if (seg < 2U) break;
        i += seg;
    }
}
static volatile uint16_t s_diag_cap_avg_x10 = 0, s_diag_cap_max_x10 = 0;
static volatile uint16_t s_diag_tx_avg_x10  = 0, s_diag_tx_max_x10  = 0;
static volatile uint16_t s_diag_frames      = 0, s_diag_stale      = 0;
static volatile uint32_t s_diag_avg_bytes   = 0, s_diag_seq        = 0;
static volatile uint8_t  s_diag_rung        = 0, s_diag_fec_m      = 0;
#endif
static volatile uint32_t s_rx_frames_drop   = 0;
static volatile uint32_t s_rx_fec_total     = 0;
static volatile uint32_t s_rx_chunks_ok     = 0;
static volatile uint32_t s_rx_chunks_lost   = 0;
static volatile uint8_t  s_rx_max_loss_run  = 0U;
static volatile uint16_t s_rx_fps_x10       = 0;
static volatile int64_t  s_rx_listen_start_us = 0;
static volatile uint32_t s_rx_join_ms       = BCAST_STATS_JOIN_NONE;
static volatile uint64_t s_rx_reasm_sum_ms  = 0;
static volatile uint32_t s_rx_reasm_cnt     = 0;
static volatile uint16_t s_rx_reasm_max_ms  = 0;
#if CONFIG_VIDEO_MOQ_ENABLE
static int               s_moq_buf_idx       = 0;
static int64_t           s_moq_first_us      = 0LL;
static uint32_t          s_moq_v_frames_ok   = 0U;
static uint32_t          s_moq_v_frames_drop = 0U;
static uint32_t          s_moq_v_fec_rec     = 0U;
static uint32_t          s_moq_v_chunks_ok   = 0U;
static uint32_t          s_moq_v_chunks_lost = 0U;
static uint64_t          s_moq_bytes_ok      = 0ULL;
#endif

#define RX_BSTATS_HIST_CAP 60U /* 60s of 1 Hz interval history (~1.2 KB RAM, C3-safe) */
#define RX_BSTATS_NVS_KEY  "bcast_st"
typedef struct {
    uint32_t uptime_s;
    uint16_t fps_x10;
    uint16_t reasm_p95_ms;
    uint16_t d_frames_ok;
    uint16_t d_frames_drop;
    uint16_t d_chunks_lost;
    uint16_t d_fec;
    int8_t   rssi_dbm;
    uint8_t  channel;
} rx_bstats_sample_t;

static portMUX_TYPE       s_rx_bstats_mux = portMUX_INITIALIZER_UNLOCKED;
static rx_bstats_sample_t s_rx_bstats_hist[RX_BSTATS_HIST_CAP];
static uint8_t            s_rx_bstats_hist_widx = 0U;
static uint8_t            s_rx_bstats_hist_cnt  = 0U;
static bcast_rx_stats_t   s_rx_last_bstats;
static bool               s_rx_has_peer_bstats  = false;
static bool               s_rx_peer_bstats_new  = false;
static uint8_t            s_rx_peer_bstats_mac[6];
static bcast_rx_stats_t   s_rx_peer_bstats;
static mega_auth_state_t  s_rx_bstats_rx_auth;
#if CONFIG_VIDEO_BCAST_MULTI_RX && CONFIG_VIDEO_BCAST_STATS_TX_SEC > 0
static const uint8_t      VID_RX_BCAST_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
static bool               s_rx_bstats_peer_added = false;
static uint8_t            s_rx_bstats_peer_ch    = 0U;
#endif
static uint16_t          s_local_scores[CHAN_SELECT_NUM_CANDS];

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

static void rx_fec_reset_slots(void) {
    if (!s_fec_slots) return;
    for (int i = 0; i < RX_FEC_WINDOW_BLKS; i++) {
        s_fec_slots[i].block_id = -1;
        s_fec_slots[i].p_mask = 0;
        s_fec_slots[i].is_rs4 = false;
    }
}

static bool rx_block_is_complete(int32_t block_id) {
    if (block_id < 0 || s_cur_fec_k == 0) return true;
    uint16_t blk_start = (uint16_t)((uint32_t)block_id * s_cur_fec_k);
    if (blk_start >= s_cur_total) return true;
    uint16_t blk_len = s_cur_total - blk_start;
    if (blk_len > s_cur_fec_k) blk_len = s_cur_fec_k;
    for (uint16_t bi = 0; bi < blk_len; bi++) {
        if (!chunk_is_present((uint16_t)(blk_start + bi))) return false;
    }
    return true;
}

static rx_fec_slot_t *rx_find_slot(int32_t block_id) {
    if (!s_fec_slots) return NULL;
    for (int i = 0; i < RX_FEC_WINDOW_BLKS; i++) {
        if (s_fec_slots[i].block_id == block_id) {
            return &s_fec_slots[i];
        }
    }
    return NULL;
}

static void try_fec_recover_slot(rx_fec_slot_t *slot) {
    if (!s_rx_fec_enabled || !slot || slot->block_id < 0 ||
        s_cur_fec_k == 0 || s_cur_fec_k > FEC_RS_MAX_K || slot->p_mask == 0) {
        return;
    }
    uint16_t blk_start = (uint16_t)((uint32_t)slot->block_id * s_cur_fec_k);
    if (blk_start >= s_cur_total) return;
    uint16_t blk_len = s_cur_total - blk_start;
    if (blk_len > s_cur_fec_k) blk_len = s_cur_fec_k;

    uint8_t *ptrs[FEC_RS_MAX_K];
    bool present[FEC_RS_MAX_K];
    int missing = 0;
    for (uint16_t bi = 0; bi < blk_len; bi++) {
        uint16_t ci = (uint16_t)(blk_start + bi);
        ptrs[bi] = s_rx_buf[s_wr_idx] + ((size_t)ci * VID_CHUNK_PAYLOAD_MAX);
        present[bi] = chunk_is_present(ci);
        if (!present[bi]) missing++;
    }
    if (missing == 0) return;

    const uint8_t *p_ptrs[FEC_RS_MAX_M] = { NULL, NULL, NULL, NULL };
    uint8_t max_m = slot->is_rs4 ? FEC_RS_MAX_M : FEC_RS2_MAX_M;
    int avail_p = 0;
    for (uint8_t pi = 0; pi < max_m; pi++) {
        if (slot->p_mask & (1U << pi)) {
            p_ptrs[pi] = slot->parity[pi];
            avail_p++;
        }
    }
    if (missing > avail_p) return;

    int rec = slot->is_rs4
        ? fec_rs_decode(ptrs, present, blk_len, max_m, VID_CHUNK_PAYLOAD_MAX, p_ptrs)
        : fec_rs2_decode(ptrs, present, blk_len, VID_CHUNK_PAYLOAD_MAX, p_ptrs[0], p_ptrs[1]);
    if (rec > 0) {
        for (uint16_t bi = 0; bi < blk_len; bi++) {
            uint16_t ci = (uint16_t)(blk_start + bi);
            if (present[bi] && !chunk_is_present(ci)) {
                chunk_mark_present(ci);
                s_cur_got++;
            }
        }
        s_cur_fec_rec += (uint16_t)rec;
        s_rx_fec_total += (uint32_t)rec;
    }
}

static rx_fec_slot_t *rx_find_or_alloc_slot(int32_t block_id) {
    if (!s_fec_slots) return NULL;
    rx_fec_slot_t *existing = rx_find_slot(block_id);
    if (existing) return existing;
    for (int i = 0; i < RX_FEC_WINDOW_BLKS; i++) {
        if (s_fec_slots[i].block_id < 0 || rx_block_is_complete(s_fec_slots[i].block_id)) {
            s_fec_slots[i].block_id = block_id;
            s_fec_slots[i].p_mask = 0;
            s_fec_slots[i].is_rs4 = false;
            return &s_fec_slots[i];
        }
    }
    int oldest = 0;
    for (int i = 1; i < RX_FEC_WINDOW_BLKS; i++) {
        if (s_fec_slots[i].block_id < s_fec_slots[oldest].block_id) {
            oldest = i;
        }
    }
    if (block_id < s_fec_slots[oldest].block_id) {
        return NULL;
    }
    try_fec_recover_slot(&s_fec_slots[oldest]);
    s_fec_slots[oldest].block_id = block_id;
    s_fec_slots[oldest].p_mask = 0;
    s_fec_slots[oldest].is_rs4 = false;
    return &s_fec_slots[oldest];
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

static void vid_rx_build_bstats(int64_t now_us, bcast_rx_stats_t *out) {
    memset(out, 0, sizeof(*out));
    uint8_t flags = 0U;
#if CONFIG_VIDEO_RX_NULL_SINK
    flags |= BCAST_STATS_FLAG_NULL_SINK;
#endif
#if CONFIG_VIDEO_BCAST_MULTI_RX
    if (vid_bcast_multi_active()) {
#if !CONFIG_VIDEO_BCAST_LEADER_FB
        flags |= BCAST_STATS_FLAG_PASSIVE;
#endif
    }
#endif
    out->flags         = flags;
#if CONFIG_VIDEO_BCAST_MULTI_RX
    if (vid_bcast_multi_active()) {
        out->group_id      = (uint16_t)CONFIG_VIDEO_BCAST_GROUP_ID;
        out->stream_id     = (uint16_t)CONFIG_VIDEO_BCAST_STREAM_ID;
    } else
#endif
    {
        out->group_id      = 0U;
        out->stream_id     = BCAST_STREAM_VIDEO;
    }
    out->channel       = chan_select_is_valid_jp(s_agreed_ch) ? s_agreed_ch : VID_RENDEZVOUS_CH;
    out->rssi_dbm      = (int8_t)s_last_rssi;
    out->fps_x10       = s_rx_fps_x10;
    uint32_t rcnt      = s_rx_reasm_cnt;
    uint64_t rsum      = s_rx_reasm_sum_ms;
    out->reasm_avg_ms  = rcnt ? (uint16_t)(rsum / rcnt) : 0U;
    out->reasm_p95_ms  = compute_reasm_p95(now_us);
    out->reasm_max_ms  = s_rx_reasm_max_ms;
    out->join_ms       = s_rx_join_ms;
    out->frames_ok     = s_rx_frames_ok;
    out->frames_drop   = s_rx_frames_drop;
    out->chunks_ok     = s_rx_chunks_ok;
    out->chunks_lost   = s_rx_chunks_lost;
    out->fec_recovered = s_rx_fec_total;
    out->uptime_s      = (uint32_t)(now_us / 1000000LL);
}

#if CONFIG_VIDEO_BCAST_STATS_NVS
static void vid_rx_save_bstats_nvs(const bcast_rx_stats_t *st) {
    if (!st) return;
    nvs_handle_t h;
    if (nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        uint8_t raw[sizeof(bcast_rx_stats_t)];
        size_t n = bcast_rx_stats_encode(raw, sizeof(raw), st);
        if (n == sizeof(raw) && nvs_set_blob(h, RX_BSTATS_NVS_KEY, raw, n) == ESP_OK) {
            (void)nvs_commit(h);
        }
        nvs_close(h);
    }
}
#endif

static bool vid_rx_load_bstats_nvs(bcast_rx_stats_t *out) {
    if (!out) return false;
    nvs_handle_t h;
    if (nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) return false;
    uint8_t raw[sizeof(bcast_rx_stats_t)];
    size_t len = sizeof(raw);
    bool ok = (nvs_get_blob(h, RX_BSTATS_NVS_KEY, raw, &len) == ESP_OK) &&
              (len == sizeof(raw)) &&
              bcast_rx_stats_decode(raw, len, out);
    nvs_close(h);
    return ok;
}

static void vid_rx_clear_bstats_nvs(void) {
    nvs_handle_t h;
    if (nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        (void)nvs_erase_key(h, RX_BSTATS_NVS_KEY);
        (void)nvs_commit(h);
        nvs_close(h);
    }
}

static void vid_rx_print_bstats_line(const char *prefix, const bcast_rx_stats_t *st) {
    rt_cfg_console_reply_ext('I', "%s [grp=%u ch=%u rssi=%ddBm %s]: fps=%.1f | ok=%lu drop=%lu | c_ok=%lu c_lost=%lu | fec=%lu | join=%lums | reasm=%u/%u/%ums | up=%lus",
                             prefix, (unsigned)st->group_id, (unsigned)st->channel, (int)st->rssi_dbm,
                             (st->flags & BCAST_STATS_FLAG_NULL_SINK) ? "nullsink" : "usb",
                             st->fps_x10 / 10.0f,
                             (unsigned long)st->frames_ok, (unsigned long)st->frames_drop,
                             (unsigned long)st->chunks_ok, (unsigned long)st->chunks_lost,
                             (unsigned long)st->fec_recovered,
                             (unsigned long)((st->join_ms == BCAST_STATS_JOIN_NONE) ? 0U : st->join_ms),
                             (unsigned)st->reasm_avg_ms, (unsigned)st->reasm_p95_ms, (unsigned)st->reasm_max_ms,
                             (unsigned long)st->uptime_s);
}

#if !defined(CONFIG_VIDEO_FLASH_REC)
static bool vid_rx_bstats_handle_cmd(const char *line) {
    if (!line) return false;
    while (*line == ' ' || *line == '\t') line++;
    if (strncmp(line, "bstats", 6) != 0) return false;
    const char *arg = line + 6;
    if (*arg != '\0' && *arg != ' ' && *arg != '\t') return false;
    while (*arg == ' ' || *arg == '\t') arg++;

    if (strncmp(arg, "clear", 5) == 0) {
        s_rx_frames_ok = 0; s_rx_frames_drop = 0; s_rx_fec_total = 0;
        s_rx_chunks_ok = 0; s_rx_chunks_lost = 0; s_rx_max_loss_run = 0U;
        s_rx_reasm_sum_ms = 0; s_rx_reasm_cnt = 0; s_rx_reasm_max_ms = 0;
        s_rx_join_ms = BCAST_STATS_JOIN_NONE;
        s_rx_listen_start_us = esp_timer_get_time();
        portENTER_CRITICAL(&s_rx_bstats_mux);
        s_rx_bstats_hist_widx = 0U;
        s_rx_bstats_hist_cnt  = 0U;
        s_rx_has_peer_bstats  = false;
        s_rx_peer_bstats_new  = false;
        portEXIT_CRITICAL(&s_rx_bstats_mux);
        vid_rx_clear_bstats_nvs();
        rt_cfg_console_reply_ext('I', "bstats: cleared RAM counters, history ring, and NVS snapshot");
        return true;
    }

    if (strncmp(arg, "hist", 4) == 0) {
        rx_bstats_sample_t snap[RX_BSTATS_HIST_CAP];
        uint8_t cnt = 0U, widx = 0U;
        portENTER_CRITICAL(&s_rx_bstats_mux);
        cnt = s_rx_bstats_hist_cnt;
        widx = s_rx_bstats_hist_widx;
        memcpy(snap, s_rx_bstats_hist, sizeof(snap));
        portEXIT_CRITICAL(&s_rx_bstats_mux);
        rt_cfg_console_reply_ext('I', "bstats hist (%u samples, 1s): t_s,ch,rssi,fps,ok,drop,c_lost,fec,p95_ms", (unsigned)cnt);
        uint8_t start = (cnt < RX_BSTATS_HIST_CAP) ? 0U : widx;
        for (uint8_t i = 0U; i < cnt; i++) {
            const rx_bstats_sample_t *s = &snap[(start + i) % RX_BSTATS_HIST_CAP];
            rt_cfg_console_reply_ext('I', "BSTATS_ROW %lu,%u,%d,%.1f,%u,%u,%u,%u,%u",
                                     (unsigned long)s->uptime_s, (unsigned)s->channel, (int)s->rssi_dbm,
                                     s->fps_x10 / 10.0f, (unsigned)s->d_frames_ok, (unsigned)s->d_frames_drop,
                                     (unsigned)s->d_chunks_lost, (unsigned)s->d_fec, (unsigned)s->reasm_p95_ms);
        }
        return true;
    }

    if (strncmp(arg, "nvs", 3) == 0) {
        bcast_rx_stats_t nvs_st;
        if (vid_rx_load_bstats_nvs(&nvs_st)) {
            vid_rx_print_bstats_line("BSTATS_NVS", &nvs_st);
        } else {
            rt_cfg_console_reply_ext('I', "BSTATS_NVS: (empty)");
        }
        return true;
    }

    bcast_rx_stats_t live;
    vid_rx_build_bstats(esp_timer_get_time(), &live);
    vid_rx_print_bstats_line("BSTATS_LIVE", &live);

    bcast_rx_stats_t nvs_st;
    if (vid_rx_load_bstats_nvs(&nvs_st)) {
        vid_rx_print_bstats_line("BSTATS_NVS", &nvs_st);
    }

    bool has_peer = false;
    bcast_rx_stats_t pst;
    uint8_t pmac[6];
    portENTER_CRITICAL(&s_rx_bstats_mux);
    if (s_rx_has_peer_bstats) {
        pst = s_rx_peer_bstats;
        memcpy(pmac, s_rx_peer_bstats_mac, 6);
        has_peer = true;
    }
    portEXIT_CRITICAL(&s_rx_bstats_mux);
    if (has_peer) {
        char hdr[36], pmac_s[18];
        rt_cfg_format_mac(pmac, pmac_s);
        snprintf(hdr, sizeof(hdr), "BSTATS_PEER(%s)", pmac_s);
        vid_rx_print_bstats_line(hdr, &pst);
    }
    return true;
}

static bool vid_rx_custom_cmd(const char *line) {
    return vid_rx_viewer_cmd(line) || vid_bcast_moq_cmd(line) || vid_rx_bstats_handle_cmd(line);
}
#endif

static bool vid_rx_ota_get_peer(uint8_t out_mac[6]) {
    uint8_t cfg_mac[6] = {0};
    uint8_t bonded_mac[6] = {0};
    bool from_nvs = false;
    bool has_cfg = rt_cfg_load_peer_mac(CONFIG_PEER_MAC, cfg_mac, NULL, &from_nvs);
    bool has_bonded = rt_cfg_load_last_peer_mac(bonded_mac, NULL);
    return remote_cfg_resolve_rx_peer_ex(cfg_mac, has_cfg, from_nvs,
                                         s_peer_mac, (s_rx_linked || s_rx_peer_learned),
                                         bonded_mac, has_bonded, out_mac);
}

static uint8_t vid_rx_ota_get_channel(void) {
#if CONFIG_VIDEO_BCAST_MULTI_RX
    if (vid_bcast_multi_active()) {
        return chan_select_is_valid_jp(s_agreed_ch) ? s_agreed_ch : VID_RENDEZVOUS_CH;
    }
#endif
    return s_rx_linked ? s_agreed_ch : VID_RENDEZVOUS_CH;
}

static void vid_rx_ota_on_activity(void) {
    s_last_rx_us = esp_timer_get_time();
}

static portMUX_TYPE      s_rx_rcfg_mux      = portMUX_INITIALIZER_UNLOCKED;
static volatile bool     s_rx_rcfg_got_ack  = false;
static remote_cfg_ack_t  s_rx_rcfg_last_ack = {0};
static uint32_t          s_rx_rcfg_seq      = 1U;
static atomic_bool       s_rx_rcfg_busy     = false;
static mega_auth_state_t s_rx_rcfg_auth;
static uint64_t          s_rx_rcfg_exp_nonce = 0U;
static volatile bool     s_rx_rcfg_req_pending = false;
static volatile bool     s_remote_tx_stopped   = false;
static uint8_t           s_rx_rcfg_req_src[6];
static uint8_t           s_rx_rcfg_req_buf[sizeof(remote_cfg_auth_req_t)];
static int               s_rx_rcfg_req_len = 0;

static esp_err_t vid_rx_remote_cfg_cmd(uint8_t op, uint16_t arg0) {
    uint8_t dst_mac[6];
    if (!vid_rx_ota_get_peer(dst_mac)) {
        rt_cfg_console_reply_ext('W', "Remote cfg: no peer MAC yet (link with S3 TX or set CONFIG_PEER_MAC)");
        return ESP_ERR_INVALID_STATE;
    }

    uint32_t seq = s_rx_rcfg_seq++;
    if (s_rx_rcfg_seq == 0U) s_rx_rcfg_seq = 1U;
    uint8_t wire[sizeof(remote_cfg_auth_req_t)];
    size_t wire_len;
    if (s_rx_rcfg_auth.enabled) {
        uint64_t nonce = mega_auth_next_nonce(&s_rx_rcfg_auth);
        s_rx_rcfg_exp_nonce = nonce;
        wire_len = remote_cfg_encode_auth_req(wire, sizeof(wire), (remote_cfg_op_t)op, arg0, seq,
                                              nonce, s_rx_rcfg_auth.psk);
    } else {
        s_rx_rcfg_exp_nonce = 0U;
        wire_len = remote_cfg_encode_req(wire, sizeof(wire), (remote_cfg_op_t)op, arg0, seq);
    }
    if (wire_len == 0U) {
        rt_cfg_console_reply_ext('E', "Remote cfg: invalid op=%u arg=%u", (unsigned)op, (unsigned)arg0);
        return ESP_ERR_INVALID_ARG;
    }

    atomic_store_explicit(&s_rx_rcfg_busy, true, memory_order_release);
    vTaskDelay(pdMS_TO_TICKS(25));

    uint8_t cur_ch = vid_rx_ota_get_channel();
    add_or_update_peer(dst_mac, cur_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);

    remote_cfg_ack_t ack;
    memset(&ack, 0, sizeof(ack));
    bool got = false;
    for (int attempt = 0; attempt < 5 && !got; attempt++) {
        portENTER_CRITICAL(&s_rx_rcfg_mux);
        s_rx_rcfg_got_ack = false;
        portEXIT_CRITICAL(&s_rx_rcfg_mux);

        (void)espnow_mega_send(dst_mac, wire, wire_len);
        for (int w = 0; w < 20; w++) {
            vTaskDelay(pdMS_TO_TICKS(10));
            portENTER_CRITICAL(&s_rx_rcfg_mux);
            if (s_rx_rcfg_got_ack && s_rx_rcfg_last_ack.seq == seq) {
                ack = s_rx_rcfg_last_ack;
                got = true;
            }
            portEXIT_CRITICAL(&s_rx_rcfg_mux);
            if (got) break;
        }
    }

    if (!got) {
        /* Unlinked RX sits on the rendezvous channel; retry on the configured fixed channel
         * (e.g. TX paused on Ch1 after `remote stop` and the RX watchdog already reset). */
        if (!s_rx_linked && s_rx_fixed_ch >= 1U && s_rx_fixed_ch <= 13U && s_rx_fixed_ch != cur_ch) {
            uint8_t fb_ch = s_rx_fixed_ch;
            vid_set_wifi_bw_ch(fb_ch, WIFI_BW40,
                               (wifi_second_chan_t)chan_select_ht40_secondary(fb_ch, true));
            add_or_update_peer(dst_mac, fb_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
            for (int attempt = 0; attempt < 5 && !got; attempt++) {
                portENTER_CRITICAL(&s_rx_rcfg_mux);
                s_rx_rcfg_got_ack = false;
                portEXIT_CRITICAL(&s_rx_rcfg_mux);
                (void)espnow_mega_send(dst_mac, wire, wire_len);
                for (int w = 0; w < 20; w++) {
                    vTaskDelay(pdMS_TO_TICKS(10));
                    portENTER_CRITICAL(&s_rx_rcfg_mux);
                    if (s_rx_rcfg_got_ack && s_rx_rcfg_last_ack.seq == seq) {
                        ack = s_rx_rcfg_last_ack;
                        got = true;
                    }
                    portEXIT_CRITICAL(&s_rx_rcfg_mux);
                    if (got) break;
                }
            }
            if (got) {
                uint8_t ok_ch = chan_select_is_valid_jp(ack.active_ch) ? ack.active_ch : fb_ch;
                wifi_second_chan_t sec = (wifi_second_chan_t)chan_select_ht40_secondary(ok_ch, true);
                vid_set_wifi_bw_ch(ok_ch, WIFI_BW40, sec);
                s_agreed_ch = ok_ch;
                s_rx_linked = true;
                s_last_rx_us = esp_timer_get_time();
                cur_ch = ok_ch;
                add_or_update_peer(dst_mac, cur_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
            } else {
                vid_set_wifi_bw_ch(cur_ch, WIFI_BW40,
                                   (wifi_second_chan_t)chan_select_ht40_secondary(cur_ch, true));
                add_or_update_peer(dst_mac, cur_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
            }
        }
        if (got) {
            s_remote_tx_stopped = (ack.vid_cfg_packed & 0x1000U) != 0U;
        } else {
            rt_cfg_console_reply_ext('W', "Remote cfg '%s' TIMEOUT (no ACK on Ch %u)",
                                     remote_cfg_op_name((remote_cfg_op_t)op), (unsigned)cur_ch);
            atomic_store_explicit(&s_rx_rcfg_busy, false, memory_order_release);
            return ESP_ERR_TIMEOUT;
        }
    }
    s_remote_tx_stopped = (ack.vid_cfg_packed & 0x1000U) != 0U;

    char next_ch_s[8];
    uint8_t vres = 0U, vq = 0U, vfb = 0U;
    if (remote_cfg_unpack_vid(ack.vid_cfg_packed, &vres, &vq, &vfb)) {
        if (ack.op == (uint8_t)REMOTE_CFG_OP_SET_SLEEP) {
            char slp_s[12];
            if (ack.sleep_timeout_s == 0U) {
                snprintf(slp_s, sizeof(slp_s), "off");
            } else {
                snprintf(slp_s, sizeof(slp_s), "%us", (unsigned)ack.sleep_timeout_s);
            }
            rt_cfg_console_reply_ext('I', "Remote TX ACK [sleep]: status=%s | sleep=%s | res=%s q=%u fb=%u | ch=%u next_ch=%s | reboot=%s | up=%lums",
                                     remote_cfg_status_name((remote_cfg_status_t)ack.status),
                                     slp_s, rt_cfg_vid_res_name(vres), (unsigned)vq, (unsigned)vfb,
                                     (unsigned)ack.active_ch,
                                     rt_cfg_format_ch(ack.next_fixed_ch, next_ch_s, sizeof(next_ch_s)),
                                     ack.will_reboot ? "yes" : "no",
                                     (unsigned long)ack.uptime_ms);
        } else {
            uint8_t vfps = 0U;
            char vfps_s[8] = "auto";
            if (remote_cfg_ack_get_vid_fps(&ack, &vfps)) {
                rt_cfg_format_vid_fps(vfps, vfps_s, sizeof(vfps_s));
            }
            const char *slp_en = (ack.vid_cfg_packed & 0x2000U) ? "on" : "off";
            const char *tx_st  = (ack.vid_cfg_packed & 0x1000U) ? "stopped" : "on";
            rt_cfg_console_reply_ext('I', "Remote TX ACK [%s]: status=%s | tx=%s res=%s q=%u fb=%u fps=%s sleep=%s | ch=%u next_ch=%s | reboot=%s | up=%lums",
                                     remote_cfg_op_name((remote_cfg_op_t)ack.op),
                                     remote_cfg_status_name((remote_cfg_status_t)ack.status),
                                     tx_st, rt_cfg_vid_res_name(vres), (unsigned)vq, (unsigned)vfb, vfps_s, slp_en,
                                     (unsigned)ack.active_ch,
                                     rt_cfg_format_ch(ack.next_fixed_ch, next_ch_s, sizeof(next_ch_s)),
                                     ack.will_reboot ? "yes" : "no",
                                     (unsigned long)ack.uptime_ms);
        }
    } else {
        rt_cfg_console_reply_ext('I', "Remote TX ACK [%s]: status=%s | ch=%u next_ch=%s | reboot=%s | up=%lums",
                                 remote_cfg_op_name((remote_cfg_op_t)ack.op),
                                 remote_cfg_status_name((remote_cfg_status_t)ack.status),
                                 (unsigned)ack.active_ch,
                                 rt_cfg_format_ch(ack.next_fixed_ch, next_ch_s, sizeof(next_ch_s)),
                                 ack.will_reboot ? "yes" : "no",
                                 (unsigned long)ack.uptime_ms);
    }

    atomic_store_explicit(&s_rx_rcfg_busy, false, memory_order_release);
    return (ack.status == REMOTE_CFG_STATUS_OK) ? ESP_OK : ESP_FAIL;
}

static void rx_record_frame_loss_run(void) {
    uint8_t cur_run = 0U;
    uint8_t max_run = 0U;
    for (uint16_t ci = 0U; ci < s_cur_total; ci++) {
        if (!chunk_is_present(ci)) {
            if (cur_run < 255U) cur_run++;
            if (cur_run > max_run) max_run = cur_run;
        } else {
            cur_run = 0U;
        }
    }
    if (max_run > s_rx_max_loss_run) {
        s_rx_max_loss_run = max_run;
    }
}

static void vid_rx_process_chunk(int64_t now, const uint8_t src_mac[6], int8_t rssi, int8_t nf,
                                 const uint8_t *data, int len) {
    const vid_chunk_hdr_t *h = (const vid_chunk_hdr_t *)data;
    if (atomic_load_explicit(&s_rx_ota_mem_paused, memory_order_acquire) ||
        !s_rx_buf[0]
#if RX_BUF_COUNT > 1
        || !s_rx_buf[1]
#endif
        ) {
        return;
    }
    s_last_rx_us = now;
    s_last_rssi = rssi;
    s_last_nf   = nf;
    (void)src_mac;

    if (h->frame_id != s_cur_frame_id) {
        if (s_cur_frame_id != 0xFFFFFFFFU && !s_cur_delivered) {
            s_rx_frames_drop++;
            s_rx_chunks_ok += s_cur_raw_got;
            if (s_cur_total > s_cur_raw_got) {
                s_rx_chunks_lost += (uint32_t)(s_cur_total - s_cur_raw_got);
                rx_record_frame_loss_run();
            }
            portENTER_CRITICAL(&s_rx_fb_trig_mux);
            bool wake_fb = rx_fb_trig_on_loss(&s_rx_fb_trig, 1U, 1U);
            portEXIT_CRITICAL(&s_rx_fb_trig_mux);
            if (wake_fb && s_rx_ctrl_task) {
                xTaskNotifyGive(s_rx_ctrl_task);
            }
        }
        s_cur_frame_id  = h->frame_id;
        s_cur_frame_len = h->frame_len;
        s_cur_tx_ts_ms  = h->tx_ts_ms;
        s_cur_first_us  = now;
        s_cur_total     = h->total_chunks;
        s_cur_got       = 0;
        s_cur_raw_got   = 0;
        s_cur_fec_rec   = 0;
        s_cur_fec_k     = h->fec_k;
        s_cur_fec_m     = h->fec_m;
        s_cur_delivered = false;
        memset(s_chunk_bitmap, 0, sizeof(s_chunk_bitmap));
        rx_fec_reset_slots();
    }

    if (s_cur_delivered) {
        return;
    }

    size_t clen = (size_t)len - sizeof(vid_chunk_hdr_t);
    if (h->flags & VID_FLAG_PARITY) {
        if (s_rx_fec_enabled && s_fec_slots && clen == VID_CHUNK_PAYLOAD_MAX) {
            int32_t block_id = (int32_t)(h->chunk_idx >> 2);
            bool is_rs4 = (h->flags & VID_FLAG_RS4) != 0;
            uint8_t pidx = is_rs4
                ? (uint8_t)(h->chunk_idx & 0x3U)
                : ((h->flags & VID_FLAG_PARITY_P1) ? 1U : 0U);
            uint8_t max_p = is_rs4 ? FEC_RS_MAX_M : FEC_RS2_MAX_M;
            if (pidx < max_p) {
                rx_fec_slot_t *slot = rx_find_or_alloc_slot(block_id);
                if (slot) {
                    memcpy(slot->parity[pidx], data + sizeof(vid_chunk_hdr_t), VID_CHUNK_PAYLOAD_MAX);
                    slot->p_mask |= (uint8_t)(1U << pidx);
                    slot->is_rs4 = is_rs4;
                    try_fec_recover_slot(slot);
                }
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
                s_cur_raw_got++;
                if (s_rx_fec_enabled && s_cur_fec_k > 0 && s_cur_fec_m > 0) {
                    rx_fec_slot_t *slot = rx_find_slot((int32_t)(h->chunk_idx / s_cur_fec_k));
                    if (slot) {
                        try_fec_recover_slot(slot);
                    }
                }
            }
        }
    }

#if CONFIG_VIDEO_RX_NULL_SINK
    if (s_cur_got == s_cur_total) {
        vid_rx_note_jpeg_dims(s_rx_buf[s_wr_idx], s_cur_frame_len);
        uint16_t reasm_ms = (uint16_t)((now - s_cur_first_us) / 1000LL);
        portENTER_CRITICAL(&s_reasm_mux);
        s_reasm_ring[s_reasm_widx].ms = reasm_ms;
        s_reasm_ring[s_reasm_widx].ts_us = now;
        s_reasm_widx = (uint8_t)((s_reasm_widx + 1) % RX_LAT_RING_CAP);
        if (s_reasm_cnt < RX_LAT_RING_CAP) s_reasm_cnt++;
        portEXIT_CRITICAL(&s_reasm_mux);
        s_rx_reasm_sum_ms += reasm_ms;
        s_rx_reasm_cnt++;
        if (reasm_ms > s_rx_reasm_max_ms) s_rx_reasm_max_ms = reasm_ms;
        if (s_rx_join_ms == BCAST_STATS_JOIN_NONE && s_rx_listen_start_us > 0LL && now >= s_rx_listen_start_us) {
            s_rx_join_ms = (uint32_t)((now - s_rx_listen_start_us) / 1000LL);
        }
#if RX_BUF_COUNT > 1
        s_wr_idx ^= 1;
#else
        s_wr_idx = 0;
#endif
        s_cur_delivered = true;
        s_rx_frames_ok++;
        s_rx_bytes_ok += s_cur_frame_len;
        s_rx_chunks_ok += s_cur_raw_got;
        if (s_cur_total > s_cur_raw_got) {
            s_rx_chunks_lost += (uint32_t)(s_cur_total - s_cur_raw_got);
        }
    }
#else
    if (s_cur_got == s_cur_total && s_usb_ready_idx < 0) {
        uint16_t reasm_ms = (uint16_t)((now - s_cur_first_us) / 1000LL);
        portENTER_CRITICAL(&s_reasm_mux);
        s_reasm_ring[s_reasm_widx].ms = reasm_ms;
        s_reasm_ring[s_reasm_widx].ts_us = now;
        s_reasm_widx = (uint8_t)((s_reasm_widx + 1) % RX_LAT_RING_CAP);
        if (s_reasm_cnt < RX_LAT_RING_CAP) s_reasm_cnt++;
        portEXIT_CRITICAL(&s_reasm_mux);
        s_rx_reasm_sum_ms += reasm_ms;
        s_rx_reasm_cnt++;
        if (reasm_ms > s_rx_reasm_max_ms) s_rx_reasm_max_ms = reasm_ms;
        if (s_rx_join_ms == BCAST_STATS_JOIN_NONE && s_rx_listen_start_us > 0LL && now >= s_rx_listen_start_us) {
            s_rx_join_ms = (uint32_t)((now - s_rx_listen_start_us) / 1000LL);
        }
        s_usb_frame_id  = s_cur_frame_id;
        s_usb_frame_len = s_cur_frame_len;
        s_usb_tx_ts_ms  = s_cur_tx_ts_ms;
        s_usb_fec_rec   = s_cur_fec_rec;
        s_usb_reasm_ms  = reasm_ms;
        s_usb_ready_idx = s_wr_idx;
        s_wr_idx ^= 1;
        s_cur_delivered = true;
        s_rx_frames_ok++;
        s_rx_chunks_ok += s_cur_raw_got;
        if (s_cur_total > s_cur_raw_got) {
            s_rx_chunks_lost += (uint32_t)(s_cur_total - s_cur_raw_got);
        }
        if (s_usb_task) {
            xTaskNotifyGive(s_usb_task);
        }
    }
#endif
}

#if CONFIG_VIDEO_MOQ_ENABLE
static void vid_rx_moq_rebind(int idx) {
    if (!s_moq_rx || idx < 0 || idx >= RX_BUF_COUNT || !s_rx_buf[idx]) return;
    s_moq_buf_idx = idx;
    (void)moq_now_rx_bind_track(s_moq_rx, MOQ_TRACK_VIDEO,
                                s_rx_buf[idx], RX_FRAME_BUF_SIZE,
                                s_moq_rx_parity, s_moq_rx_parity_cap, false);
}

static void vid_rx_moq_note_reasm(int64_t now, uint16_t reasm_ms) {
    portENTER_CRITICAL(&s_reasm_mux);
    s_reasm_ring[s_reasm_widx].ms = reasm_ms;
    s_reasm_ring[s_reasm_widx].ts_us = now;
    s_reasm_widx = (uint8_t)((s_reasm_widx + 1) % RX_LAT_RING_CAP);
    if (s_reasm_cnt < RX_LAT_RING_CAP) s_reasm_cnt++;
    portEXIT_CRITICAL(&s_reasm_mux);
    s_rx_reasm_sum_ms += reasm_ms;
    s_rx_reasm_cnt++;
    if (reasm_ms > s_rx_reasm_max_ms) s_rx_reasm_max_ms = reasm_ms;
    if (s_rx_join_ms == BCAST_STATS_JOIN_NONE && s_rx_listen_start_us > 0LL && now >= s_rx_listen_start_us) {
        s_rx_join_ms = (uint32_t)((now - s_rx_listen_start_us) / 1000LL);
    }
}

static void vid_rx_moq_obj_cb(void *user_ctx, const moq_now_rx_obj_t *obj) {
    (void)user_ctx;
    if (!obj || obj->track_id != MOQ_TRACK_VIDEO) return;
    int64_t now = esp_timer_get_time();
    uint16_t reasm_ms = 0U;
    if (s_moq_first_us > 0LL && now >= s_moq_first_us) {
        int64_t ms = (now - s_moq_first_us) / 1000LL;
        reasm_ms = (ms > 65535LL) ? 65535U : (uint16_t)ms;
    }
#if CONFIG_VIDEO_RX_NULL_SINK
    vid_rx_moq_note_reasm(now, reasm_ms);
    vid_rx_note_jpeg_dims(obj->data, (uint32_t)obj->len);
    s_moq_bytes_ok += (uint64_t)obj->len;
    s_moq_v_frames_ok++;
    s_moq_v_fec_rec += obj->fec_recovered;
    s_moq_v_chunks_lost += obj->fec_recovered;
#else
    if (s_usb_ready_idx < 0 && !atomic_load_explicit(&s_rx_ota_mem_paused, memory_order_acquire)) {
        vid_rx_moq_note_reasm(now, reasm_ms);
        s_moq_bytes_ok += (uint64_t)obj->len;
        s_moq_v_frames_ok++;
        s_moq_v_fec_rec += obj->fec_recovered;
        s_moq_v_chunks_lost += obj->fec_recovered;
        s_usb_frame_id  = obj->group_id;
        s_usb_frame_len = (uint32_t)obj->len;
        s_usb_tx_ts_ms  = obj->tx_ts_ms;
        s_usb_fec_rec   = obj->fec_recovered;
        s_usb_reasm_ms  = reasm_ms;
        int cur_idx = s_moq_buf_idx;
        int next_idx = cur_idx;
#if RX_BUF_COUNT > 1
        next_idx = cur_idx ^ 1;
#endif
        if (next_idx < 0 || next_idx >= RX_BUF_COUNT || !s_rx_buf[next_idx]) next_idx = cur_idx;
        s_usb_ready_idx = cur_idx;
        s_wr_idx = next_idx;
        if (s_usb_task) xTaskNotifyGive(s_usb_task);
    } else {
        s_moq_v_frames_drop++;
    }
#endif
}

static void vid_rx_moq_sync_stats(void) {
    if (!s_moq_rx) return;
    s_rx_frames_ok = s_moq_v_frames_ok;
    s_rx_frames_drop = s_moq_v_frames_drop;
    s_rx_fec_total = s_moq_v_fec_rec;
    s_rx_chunks_ok = s_moq_v_chunks_ok;
    s_rx_chunks_lost = s_moq_v_chunks_lost;
#if CONFIG_VIDEO_RX_NULL_SINK
    s_rx_bytes_ok = s_moq_bytes_ok;
#endif
}

static void vid_rx_process_moq_pkt(int64_t now, const uint8_t src_mac[6], int8_t rssi, int8_t nf,
                                   const uint8_t *data, int len) {
    if (atomic_load_explicit(&s_rx_ota_mem_paused, memory_order_acquire) ||
        !s_moq_rx || len < (int)MOQ_NOW_HDR_LEN || len > (int)MOQ_NOW_MAX_PKT_LEN ||
        s_moq_buf_idx < 0 || s_moq_buf_idx >= RX_BUF_COUNT || !s_rx_buf[s_moq_buf_idx]) {
        return;
    }
    moq_now_hdr_t h;
    memcpy(&h, data, sizeof(h));
    if (h.magic != MOQ_NOW_MAGIC || moq_now_hdr_version(&h) != MOQ_NOW_VERSION) return;
    s_last_rx_us = now;
    s_last_rssi = rssi;
    s_last_nf = nf;
    (void)src_mac;
    if (h.track_id == MOQ_TRACK_VIDEO) {
        moq_now_rx_track_t *t = &s_moq_rx->tracks[MOQ_TRACK_VIDEO];
        bool is_new = false;
        bool is_parity = (h.ver_flags & MOQ_FLAG_PARITY) != 0U;
        if (!is_parity && h.frag_idx < h.total_frags) {
            s_moq_v_chunks_ok++;
        }
        if (!t->has_cur) {
            is_new = true;
        } else if (h.group_id != t->cur_group_id || h.object_id != t->cur_object_id) {
            bool newer = (h.group_id != t->cur_group_id)
                ? ((int32_t)(h.group_id - t->cur_group_id) > 0)
                : (h.object_id > t->cur_object_id);
            if (newer) {
                if (!t->delivered) {
                    s_moq_v_frames_drop++;
                    s_moq_v_chunks_lost += (uint32_t)(t->cur_total_frags - t->data_rcvd);
                    uint8_t run = 0U, max_run = 0U;
                    uint16_t tot = t->cur_total_frags;
                    if (tot > MOQ_NOW_MAX_FRAGS) tot = MOQ_NOW_MAX_FRAGS;
                    for (uint16_t i = 0U; i < tot; i++) {
                        if (!t->present[i]) {
                            if (run < 255U) run++;
                            if (run > max_run) max_run = run;
                        } else {
                            run = 0U;
                        }
                    }
                    if (max_run > s_rx_max_loss_run) s_rx_max_loss_run = max_run;
                }
                vid_rx_moq_rebind(s_wr_idx);
                is_new = true;
            }
        }
        if (is_new) s_moq_first_us = now;
    }
    (void)moq_now_rx_on_pkt(s_moq_rx, data, (size_t)len);
    vid_rx_moq_sync_stats();
}
#endif

#if CONFIG_VIDEO_RX_DEFERRED_FEC
static void rx_reasm_worker_task(void *arg) {
    (void)arg;
    static rx_defer_item_t item;
    while (1) {
        bool got_any = false;
        while (1) {
            uint32_t head = __atomic_load_n(&s_rx_defer_head, __ATOMIC_ACQUIRE);
            uint32_t tail = s_rx_defer_tail;
            if (tail == head) break;
            uint32_t idx = tail % RX_DEFER_RING_DEPTH;
            item = s_rx_defer_ring[idx];
            __atomic_store_n(&s_rx_defer_tail, tail + 1U, __ATOMIC_RELEASE);
            got_any = true;
#if CONFIG_VIDEO_MOQ_ENABLE
            if (vid_moq_active() && item.len >= MOQ_NOW_HDR_LEN) {
                uint16_t mm = 0U;
                memcpy(&mm, item.data, sizeof(mm));
                if (mm == MOQ_NOW_MAGIC) {
                    vid_rx_process_moq_pkt(item.ts_us, item.src_mac, item.rssi, item.nf,
                                           item.data, (int)item.len);
                    continue;
                }
            }
#endif
            vid_rx_process_chunk(item.ts_us, item.src_mac, item.rssi, item.nf, item.data, (int)item.len);
        }
        if (!got_any) ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
    }
}
#endif

static void rx_espnow_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    int64_t now = esp_timer_get_time();
    if (ota_service_on_rx_frame((info && info->src_addr) ? info->src_addr : s_peer_mac, data, len)) {
        s_last_rx_us = now;
        return;
    }
    const bool viewer_online = vid_rx_viewer_online(now);
    if (!viewer_online) {
        return;
    }
    if (!vid_bcast_multi_active() && info && info->src_addr && s_has_selected_peer &&
        memcmp(info->src_addr, s_selected_peer, 6) != 0) {
        return;
    }
    if (len >= (int)sizeof(remote_cfg_req_t)) {
        uint32_t rmagic = 0U;
        memcpy(&rmagic, data, sizeof(rmagic));
        if (rmagic == REMOTE_CFG_MAGIC) {
            if (data[5] == (uint8_t)REMOTE_CFG_MSG_ACK && len >= (int)sizeof(remote_cfg_ack_t)) {
                remote_cfg_ack_t ack;
                if (remote_cfg_decode_ack_ex(data, (size_t)len, &s_rx_rcfg_auth, s_rx_rcfg_exp_nonce, &ack)) {
                    portENTER_CRITICAL(&s_rx_rcfg_mux);
                    s_rx_rcfg_last_ack = ack;
                    s_rx_rcfg_got_ack = true;
                    portEXIT_CRITICAL(&s_rx_rcfg_mux);
                    s_last_rx_us = now;
                }
                return;
            }
            if (data[5] == (uint8_t)REMOTE_CFG_MSG_REQ) {
                portENTER_CRITICAL(&s_rx_rcfg_mux);
                if (!s_rx_rcfg_req_pending) {
                    if (info && info->src_addr) {
                        memcpy(s_rx_rcfg_req_src, info->src_addr, 6);
                    } else {
                        memset(s_rx_rcfg_req_src, 0, 6);
                    }
                    size_t copy_len = ((size_t)len > sizeof(s_rx_rcfg_req_buf)) ? sizeof(s_rx_rcfg_req_buf) : (size_t)len;
                    memcpy(s_rx_rcfg_req_buf, data, copy_len);
                    s_rx_rcfg_req_len = (int)copy_len;
                    s_rx_rcfg_req_pending = true;
                }
                portEXIT_CRITICAL(&s_rx_rcfg_mux);
                s_last_rx_us = now;
                if (s_rx_ctrl_task) {
                    xTaskNotifyGive(s_rx_ctrl_task);
                }
                return;
            }
        }
    }

    if (len >= (int)sizeof(bcast_rx_stats_t)) {
        uint32_t smagic = 0U;
        memcpy(&smagic, data, sizeof(smagic));
        if (smagic == BCAST_STATS_MAGIC) {
            bcast_rx_stats_t st;
            if (bcast_rx_stats_decode_ex(data, (size_t)len, &s_rx_bstats_rx_auth, &st, NULL)) {
                portENTER_CRITICAL(&s_rx_bstats_mux);
                s_rx_peer_bstats = st;
                if (info && info->src_addr) {
                    memcpy(s_rx_peer_bstats_mac, info->src_addr, 6);
                } else {
                    memset(s_rx_peer_bstats_mac, 0, 6);
                }
                s_rx_has_peer_bstats = true;
                s_rx_peer_bstats_new = true;
                portEXIT_CRITICAL(&s_rx_bstats_mux);
            }
            return;
        }
    }
#if CONFIG_VIDEO_BCAST_MULTI_RX
    if (vid_bcast_multi_active() && len >= (int)sizeof(bcast_beacon_t)) {
        uint32_t bmagic = 0U;
        memcpy(&bmagic, data, sizeof(bmagic));
        if (bmagic == BCAST_BEACON_MAGIC) {
            bcast_beacon_t bcn;
            if (bcast_beacon_decode_ex(data, (size_t)len, &s_rx_bcast_auth, &bcn, NULL) &&
                bcast_beacon_matches_filter(&bcn, &s_rx_bcast_filter)) {
                if (info && info->src_addr) {
                    if (!s_rx_peer_learned || memcmp(s_peer_mac, info->src_addr, 6) != 0) {
                        memcpy(s_peer_mac, info->src_addr, 6);
                        s_rx_peer_learned = true;
                        rt_cfg_console_reply_ext('I', "BCAST RX learned TX MAC %02X:%02X:**:**:%02X:%02X (beacon, RAM-only)",
                                                 s_peer_mac[0], s_peer_mac[1], s_peer_mac[4], s_peer_mac[5]);
                    }
                }
                if (info && info->rx_ctrl) {
                    s_last_rssi = info->rx_ctrl->rssi;
                    s_last_nf   = info->rx_ctrl->noise_floor;
                }
                s_last_rx_us = now;
                s_rx_bcast_bcn_cnt++;
#if !VID_TARGET_HT40_SUPPORTED
                if (bcn.bw == BCAST_BW_HT40) {
                    s_rx_bcast_ht40_warn = true;
                }
#endif
                wifi_bandwidth_t tgt_bw = vid_clamp_bw((wifi_bandwidth_t)bcn.bw);
                wifi_second_chan_t tgt_sec = vid_clamp_sec(tgt_bw, (wifi_second_chan_t)bcn.second_ch);
                if (!s_rx_bcast_locked || s_agreed_ch != bcn.channel ||
                    s_agreed_bw != (uint8_t)tgt_bw || s_agreed_sec != tgt_sec) {
                    s_rx_bcast_ch  = bcn.channel;
                    s_rx_bcast_bw  = (uint8_t)tgt_bw;
                    s_rx_bcast_sec = tgt_sec;
                    s_rx_bcast_pending_tune = true;
                }
            }
            return;
        }
    }
#endif
#if CONFIG_VIDEO_MOQ_ENABLE
    if (vid_moq_active() && len >= (int)MOQ_NOW_HDR_LEN && len <= (int)MOQ_NOW_MAX_PKT_LEN) {
        uint16_t mq_magic = 0U;
        memcpy(&mq_magic, data, sizeof(mq_magic));
        if (mq_magic == MOQ_NOW_MAGIC) {
#if CONFIG_VIDEO_BCAST_MULTI_RX
            if (vid_bcast_multi_active() && !s_rx_linked) {
                if (info && info->src_addr) {
                    if (!s_rx_peer_learned || memcmp(s_peer_mac, info->src_addr, 6) != 0) {
                        memcpy(s_peer_mac, info->src_addr, 6);
                        s_rx_peer_learned = true;
                        rt_cfg_console_reply_ext('I', "BCAST RX learned TX MAC %02X:%02X:**:**:%02X:%02X (moq, RAM-only)",
                                                 s_peer_mac[0], s_peer_mac[1], s_peer_mac[4], s_peer_mac[5]);
                    }
                }
                s_rx_linked = true;
                s_rx_bcast_locked = true;
            }
#endif
            int8_t rssi = (info && info->rx_ctrl) ? (int8_t)info->rx_ctrl->rssi : (int8_t)s_last_rssi;
            int8_t nf   = (info && info->rx_ctrl) ? (int8_t)info->rx_ctrl->noise_floor : (int8_t)s_last_nf;
#if CONFIG_VIDEO_RX_DEFERRED_FEC
            if (s_rx_defer_active && s_rx_defer_ring && s_rx_reasm_task) {
                uint32_t head = s_rx_defer_head;
                uint32_t tail = __atomic_load_n(&s_rx_defer_tail, __ATOMIC_ACQUIRE);
                if ((head - tail) < RX_DEFER_RING_DEPTH) {
                    rx_defer_item_t *it = &s_rx_defer_ring[head % RX_DEFER_RING_DEPTH];
                    it->ts_us = now;
                    it->len   = (uint16_t)len;
                    it->rssi  = rssi;
                    it->nf    = nf;
                    if (info && info->src_addr) {
                        memcpy(it->src_mac, info->src_addr, 6);
                    } else {
                        memset(it->src_mac, 0, 6);
                    }
                    memcpy(it->data, data, (size_t)len);
                    __atomic_store_n(&s_rx_defer_head, head + 1U, __ATOMIC_RELEASE);
                    xTaskNotifyGive(s_rx_reasm_task);
                } else {
                    atomic_fetch_add_explicit(&s_rx_defer_drops, 1U, memory_order_relaxed);
                }
                return;
            }
#endif
            vid_rx_process_moq_pkt(now, (info && info->src_addr) ? info->src_addr : s_peer_mac,
                                   rssi, nf, data, len);
            return;
        }
    }
#endif
    if (!vid_moq_active() && len >= (int)sizeof(vid_chunk_hdr_t)) {
        const vid_chunk_hdr_t *h = (const vid_chunk_hdr_t *)data;
        size_t clen_chk = (size_t)len - sizeof(vid_chunk_hdr_t);
        if (h->magic == VID_CHUNK_MAGIC && h->frame_len <= RX_MAX_FRAME_BYTES &&
            h->total_chunks > 0 && h->total_chunks <= RX_MAX_CHUNKS &&
            h->fec_k <= FEC_RS_MAX_K && h->fec_m <= FEC_RS_MAX_M &&
            clen_chk <= VID_CHUNK_PAYLOAD_MAX) {
#if CONFIG_VIDEO_BCAST_MULTI_RX
            if (vid_bcast_multi_active()) {
                if (!bcast_chunk_group_matches(h->reserved, &s_rx_bcast_filter)) {
                    return;
                }
                if (!s_rx_linked) {
                    if (info && info->src_addr) {
                        if (!s_rx_peer_learned || memcmp(s_peer_mac, info->src_addr, 6) != 0) {
                            memcpy(s_peer_mac, info->src_addr, 6);
                            s_rx_peer_learned = true;
                            rt_cfg_console_reply_ext('I', "BCAST RX learned TX MAC %02X:%02X:**:**:%02X:%02X (chunk, RAM-only)",
                                                     s_peer_mac[0], s_peer_mac[1], s_peer_mac[4], s_peer_mac[5]);
                        }
                    }
                    s_rx_linked = true;
                    s_rx_bcast_locked = true;
                }
            }
#endif

            int8_t rssi = (info && info->rx_ctrl) ? (int8_t)info->rx_ctrl->rssi : (int8_t)s_last_rssi;
            int8_t nf   = (info && info->rx_ctrl) ? (int8_t)info->rx_ctrl->noise_floor : (int8_t)s_last_nf;
#if CONFIG_VIDEO_RX_DEFERRED_FEC
            if (s_rx_defer_active && s_rx_defer_ring && s_rx_reasm_task &&
                (size_t)len <= (sizeof(vid_chunk_hdr_t) + VID_CHUNK_PAYLOAD_MAX)) {
                uint32_t head = s_rx_defer_head;
                uint32_t tail = __atomic_load_n(&s_rx_defer_tail, __ATOMIC_ACQUIRE);
                if ((head - tail) < RX_DEFER_RING_DEPTH) {
                    rx_defer_item_t *it = &s_rx_defer_ring[head % RX_DEFER_RING_DEPTH];
                    it->ts_us = now;
                    it->len   = (uint16_t)len;
                    it->rssi  = rssi;
                    it->nf    = nf;
                    if (info && info->src_addr) {
                        memcpy(it->src_mac, info->src_addr, 6);
                    } else {
                        memset(it->src_mac, 0, 6);
                    }
                    memcpy(it->data, data, (size_t)len);
                    __atomic_store_n(&s_rx_defer_head, head + 1U, __ATOMIC_RELEASE);
                    xTaskNotifyGive(s_rx_reasm_task);
                } else {
                    atomic_fetch_add_explicit(&s_rx_defer_drops, 1U, memory_order_relaxed);
                }
                return;
            }
#endif
            vid_rx_process_chunk(now, (info && info->src_addr) ? info->src_addr : s_peer_mac,
                                 rssi, nf, data, len);
            return;
        }
    }

#if CONFIG_VIDEO_RX_NULL_SINK
    if (len >= (int)sizeof(vid_diag_pkt_t)) {
        const vid_diag_pkt_t *dp = (const vid_diag_pkt_t *)data;
        if (dp->magic == VID_CTRL_MAGIC && dp->msg_type == VID_MSG_DIAG) {
            s_diag_cap_avg_x10 = dp->cap_avg_x10; s_diag_cap_max_x10 = dp->cap_max_x10;
            s_diag_tx_avg_x10  = dp->tx_avg_x10;  s_diag_tx_max_x10  = dp->tx_max_x10;
            s_diag_frames = dp->frames_epoch; s_diag_stale = dp->stale_epoch;
            s_diag_avg_bytes = dp->avg_frame_bytes; s_diag_rung = dp->rung;
            s_diag_fec_m = dp->fec_m; s_diag_seq++;
            s_last_rx_us = now;
            return;
        }
    }
#endif
    if (!vid_bcast_multi_active() && len >= (int)offsetof(vid_ctrl_pkt_t, rx_fec_recovered)) {
        const vid_ctrl_pkt_t *cp = (const vid_ctrl_pkt_t *)data;
        if (cp->magic == VID_CTRL_MAGIC && cp->msg_type == VID_MSG_HELLO) {
            if (!vid_rx_viewer_online(now)) return;
            if (info && info->src_addr) {
                if (!s_has_selected_peer) {
                    memcpy(s_selected_peer, info->src_addr, 6);
                    s_has_selected_peer = true;
                    ESP_LOGI(TAG, "viewer gate: selected TX %02X:%02X:**:**:%02X:%02X",
                             s_selected_peer[0], s_selected_peer[1],
                             s_selected_peer[4], s_selected_peer[5]);
                } else if (memcmp(s_selected_peer, info->src_addr, 6) != 0) {
                    return;
                }
            }
            int8_t rssi = info && info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : -45;
            int8_t nf   = info && info->rx_ctrl ? (int8_t)info->rx_ctrl->noise_floor : -95;
            if (nf == 0) nf = -95;
            int snr = (int)rssi - (int)nf;

            uint16_t tx_sc[CHAN_SELECT_NUM_CANDS];
            memcpy(tx_sc, cp->ch_scores, sizeof(tx_sc));
            uint8_t init_rung = (uint8_t)rate_ctrl_choose_initial_rung(snr, VID_TARGET_HT40_SUPPORTED != 0);
            bool use_ht40 = rate_ctrl_rung_is_ht40(init_rung);
            chan_select_result_t ch_res = chan_select_resolve(
                s_rx_fixed_ch, cp->primary_ch,
                tx_sc, s_local_scores, use_ht40);

            memcpy(s_peer_mac, info->src_addr, 6);
            s_agreed_ch      = ch_res.primary_ch;
            s_agreed_rung    = init_rung;
            s_agreed_sec     = (wifi_second_chan_t)ch_res.second_ch;
            s_agreed_bw      = use_ht40 ? WIFI_BW40 : WIFI_BW20;
            tx_tpc_init(&s_rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, TX_TPC_DEFAULT_ENABLED);
            s_target_pwr = tx_tpc_seed_from_handshake(
                &s_rx_tpc, rssi, (s_agreed_ch == VID_RENDEZVOUS_CH), NULL);
            s_last_rssi      = rssi;
            s_last_nf        = nf;
            s_last_rx_us     = now;
#if CONFIG_VIDEO_MOQ_ENABLE
            if (vid_moq_active() && s_moq_rx) {
                s_moq_first_us = 0LL;
                vid_rx_moq_rebind(s_wr_idx);
            }
#endif
            s_rx_pending_hop = true;
        } else if (cp->magic == VID_CTRL_MAGIC && cp->msg_type == VID_MSG_CH_SWITCH && s_rx_linked) {
            if (chan_select_is_valid_jp(cp->primary_ch)) {
                s_rx_sw_ch      = cp->primary_ch;
                s_rx_sw_sec     = (wifi_second_chan_t)cp->second_ch;
                s_rx_sw_bw      = cp->agreed_bw;
                s_rx_pending_sw = true;
                s_last_rx_us    = now;
            }
        }
    }
}

static void vid_rx_ota_release_buf(void) {
    atomic_store_explicit(&s_rx_ota_mem_paused, true, memory_order_release);
    vTaskDelay(pdMS_TO_TICKS(50));
    s_usb_ready_idx = -1;
    s_cur_frame_id = 0xFFFFFFFFU;
    s_cur_delivered = true;
#if CONFIG_VIDEO_MOQ_ENABLE
    if (vid_moq_active() && s_moq_rx && s_rx_buf[0]) {
        s_wr_idx = 0;
        vid_rx_moq_rebind(0);
    }
#endif
#if RX_BUF_COUNT > 1
    if (s_rx_buf[1]) {
        free(s_rx_buf[1]);
        s_rx_buf[1] = NULL;
    }
#endif
}

static bool s_rx_ota_restart_pending = false;

static void vid_rx_ota_restart_task(void *arg) {
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
}

static void vid_rx_ota_restore_buf(void) {
#if RX_BUF_COUNT > 1
    if (!s_rx_buf[1]) {
        s_rx_buf[1] = calloc(1, RX_FRAME_BUF_SIZE);
        if (!s_rx_buf[1]) {
            ESP_LOGE("vid_rx", "OTA RX buffer restore failed (%u B, free=%lu, largest=%lu); restarting",
                     (unsigned)RX_FRAME_BUF_SIZE,
                     (unsigned long)esp_get_free_heap_size(),
                     (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
            if (!s_rx_ota_restart_pending) {
                s_rx_ota_restart_pending = true;
                if (xTaskCreate(vid_rx_ota_restart_task, "ota_rs_rst", 2048, NULL, 5, NULL) != pdPASS) {
                    esp_restart();
                }
            }
            return;
        }
    }
    if (s_rx_buf[0] && s_rx_buf[1]) {
#if CONFIG_VIDEO_MOQ_ENABLE
        if (vid_moq_active() && s_moq_rx) {
            s_wr_idx = 0;
            vid_rx_moq_rebind(0);
        }
#endif
        atomic_store_explicit(&s_rx_ota_mem_paused, false, memory_order_release);
    }
#else
    if (s_rx_buf[0]) {
#if CONFIG_VIDEO_MOQ_ENABLE
        if (vid_moq_active() && s_moq_rx) {
            s_wr_idx = 0;
            vid_rx_moq_rebind(0);
        }
#endif
        atomic_store_explicit(&s_rx_ota_mem_paused, false, memory_order_release);
    }
#endif
}

static void usb_video_tx_task(void *arg) {
    (void)arg;
    s_usb_task = xTaskGetCurrentTaskHandle();

    /* Silence ESP_LOG on stdout so USB-Serial/JTAG carries clean binary JPEG frames */
    esp_log_level_set("*", ESP_LOG_NONE);

    usb_serial_jtag_driver_config_t ucfg = {
        .rx_buffer_size = 4096,
        .tx_buffer_size = 8192,
    };
    esp_err_t usj_err = usb_serial_jtag_driver_install(&ucfg);
    if (usj_err != ESP_OK) {
        ESP_LOGE(TAG, "usb_serial_jtag_driver_install failed: %s", esp_err_to_name(usj_err));
    }
    /* Start CLI/OTA console after USB-Serial-JTAG driver install (driver-mode RX, silent until host sends) */
    rt_cfg_console_configure_video(false, 0U, 0U, 0U, 0U, 0U, 0U);
    (void)rt_cfg_init_auth_from_kconfig(&s_rx_rcfg_auth);
    mega_auth_init(&s_rx_bstats_rx_auth);
    if (s_rx_rcfg_auth.enabled) {
        (void)mega_auth_set_psk(&s_rx_bstats_rx_auth, s_rx_rcfg_auth.psk, s_rx_rcfg_auth.required);
    }
#if CONFIG_VIDEO_BCAST_MULTI_RX
    mega_auth_init(&s_rx_bcast_auth);
    if (s_rx_rcfg_auth.enabled) {
        (void)mega_auth_set_psk(&s_rx_bcast_auth, s_rx_rcfg_auth.psk, s_rx_rcfg_auth.required);
    }
#endif
    rt_cfg_console_set_remote_hook(vid_rx_remote_cfg_cmd);
    rt_cfg_console_start((uint8_t)CONFIG_FIXED_CHANNEL, s_rx_fixed_ch);
    ota_service_cfg_t ota_cfg = {
        .get_peer_mac    = vid_rx_ota_get_peer,
        .get_channel     = vid_rx_ota_get_channel,
        .on_activity     = vid_rx_ota_on_activity,
        .before_tx_alloc = vid_rx_ota_release_buf,
        .after_tx_done   = vid_rx_ota_restore_buf,
        .enable_rx       = true,
        .enable_tx       = true,
    };
    ota_service_start(&ota_cfg);
    vid_flash_rec_init(s_usb_task, s_rx_ctrl_task);
    simd_ab_metrics_init();
#if !defined(CONFIG_VIDEO_FLASH_REC)
    rt_cfg_console_set_custom_cmd_hook(vid_rx_custom_cmd);
#else
    rt_cfg_console_set_custom_cmd_hook(vid_bcast_moq_cmd);
#endif

    int64_t last_wait_hb_us = 0;
    int64_t usb_tx_backoff_until_us = 0;
#if CONFIG_VIDEO_RX_NULL_SINK
    int64_t  ns_last_us    = esp_timer_get_time();
    uint32_t ns_last_ok    = 0;
    uint32_t ns_last_drop  = 0;
    uint32_t ns_last_fec   = 0;
    uint64_t ns_last_bytes = 0;
#endif
    while (1) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(vid_flash_rec_is_recording() ? 10 : 100));
        if (!vid_rx_viewer_online(esp_timer_get_time())) {
            s_usb_ready_idx = -1;
            continue;
        }
        if (ota_service_tx_active() || atomic_load_explicit(&s_rx_rcfg_busy, memory_order_acquire)) {
            /* Pause binary JPEG USB output so OTA/remote replies never collide with JPEG framing */
            s_usb_ready_idx = -1;
            continue;
        }
        vid_flash_rec_service();
        int idx = s_usb_ready_idx;
        if (idx >= 0 && idx < RX_BUF_COUNT) {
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

            if (vid_flash_rec_is_recording()) {
                vid_flash_rec_append_frame(&hdr, sizeof(hdr), buf, flen);
            } else if (!vid_flash_rec_owns_usb()) {
                bool attempted = false;
                bool usb_ok = false;
                if (!usb_serial_jtag_is_connected()) {
                    usb_tx_backoff_until_us = 0;
                } else if (esp_timer_get_time() >= usb_tx_backoff_until_us) {
                    attempted = true;
                    int hw = usb_serial_jtag_write_bytes((const char *)&hdr, sizeof(hdr), pdMS_TO_TICKS(5));
                    if (hw == (int)sizeof(hdr)) {
                        size_t sent = 0;
                        usb_ok = true;
                        while (sent < flen && !ota_service_tx_active() && !vid_flash_rec_owns_usb()) {
                            size_t chunk = flen - sent;
                            if (chunk > 512) chunk = 512;
                            int w = usb_serial_jtag_write_bytes((const char *)(buf + sent), chunk, pdMS_TO_TICKS(10));
                            if (w <= 0) {
                                usb_ok = false;
                                break;
                            }
                            sent += (size_t)w;
                        }
                        if (sent < flen) usb_ok = false;
                    }
                }
                if (attempted && !usb_ok) {
                    usb_tx_backoff_until_us = esp_timer_get_time() + 250000LL;
                }
            }
            s_usb_ready_idx = -1;
#if CONFIG_VIDEO_RX_NULL_SINK
        } else if (s_rx_linked && !vid_flash_rec_owns_usb() && usb_serial_jtag_is_connected()) {
            int64_t now_us = esp_timer_get_time();
            if ((now_us - ns_last_us) >= 1000000LL) {
                uint32_t ok_now   = s_rx_frames_ok;
                uint32_t dr_now   = s_rx_frames_drop;
                uint32_t fec_now  = s_rx_fec_total;
                uint64_t byt_now  = s_rx_bytes_ok;
                int64_t  dt_us    = (now_us > ns_last_us) ? (now_us - ns_last_us) : 1LL;
                uint32_t d_ok     = ok_now - ns_last_ok;
                uint32_t d_dr     = dr_now - ns_last_drop;
                uint32_t d_fec    = fec_now - ns_last_fec;
                uint64_t d_byt    = byt_now - ns_last_bytes;
                double   fps      = ((double)d_ok * 1e6) / (double)dt_us;
                double   mbps     = ((double)d_byt * 8.0) / (double)dt_us;
                double   avg_kb   = d_ok ? (((double)d_byt / (double)d_ok) / 1024.0) : 0.0;
                double   max_kb   = (double)s_rx_jpeg_len_max / 1024.0;
                s_rx_jpeg_len_max = 0U;
                uint16_t p95_ms   = compute_reasm_p95(now_us);
                uint32_t rcnt_ns = s_rx_reasm_cnt;
                uint16_t avg_ms  = rcnt_ns ? (uint16_t)(s_rx_reasm_sum_ms / rcnt_ns) : 0U;
                uint32_t j_ms    = (s_rx_join_ms == BCAST_STATS_JOIN_NONE) ? 0U : s_rx_join_ms;
                char line[512];
                int n = snprintf(line, sizeof(line),
                                 "VID_RX [NULLSINK Ch%u %s]: %.1f fps | %.2f Mbps | avg=%.1fKB max=%.1fKB | ok=%lu drop=%lu | c_ok=%lu c_lost=%lu | fec=%lu | join=%lums | reasm=%u/%u/%ums | res=%ux%u | rssi=%d | cap=%.1f/%.1fms tx=%.1f/%.1fms txframes=%u stale=%u rung=%u fec_m=%u diag_seq=%lu | cli=%s heap=%lu max=%lu | moq=%d\n",
                                 (unsigned)s_agreed_ch,
                                 s_agreed_bw == WIFI_BW40 ? "HT40" : "HT20",
                                 fps, mbps, avg_kb, max_kb,
                                 (unsigned long)d_ok, (unsigned long)d_dr,
                                 (unsigned long)s_rx_chunks_ok, (unsigned long)s_rx_chunks_lost,
                                 (unsigned long)d_fec, (unsigned long)j_ms,
                                 (unsigned)avg_ms, (unsigned)p95_ms, (unsigned)s_rx_reasm_max_ms,
                                 (unsigned)s_rx_jpeg_w, (unsigned)s_rx_jpeg_h,
                                 (int)s_last_rssi,
                                 s_diag_cap_avg_x10 / 10.0, s_diag_cap_max_x10 / 10.0,
                                 s_diag_tx_avg_x10 / 10.0, s_diag_tx_max_x10 / 10.0,
                                 (unsigned)s_diag_frames, (unsigned)s_diag_stale,
                                 (unsigned)s_diag_rung, (unsigned)s_diag_fec_m,
                                 (unsigned long)s_diag_seq,
                                 rt_cfg_console_is_running() ? "OK" : "FAIL",
                                 (unsigned long)esp_get_free_heap_size(),
                                 (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
                                 vid_moq_active() ? 1 : 0);
                if (n > 0) {
                    size_t wlen = ((size_t)n < sizeof(line)) ? (size_t)n : (sizeof(line) - 1U);
                    usb_serial_jtag_write_bytes(line, wlen, pdMS_TO_TICKS(50));
                }
                static uint32_t s_vid_rx_ab_cnt = 0;
                if ((++s_vid_rx_ab_cnt & 1U) == 0U) {
                    simd_ab_metrics_write_usb("VID_RX", mbps);
                }
                bool peer_new = false;
                bcast_rx_stats_t pst;
                uint8_t pmac[6];
                portENTER_CRITICAL(&s_rx_bstats_mux);
                if (s_rx_peer_bstats_new) {
                    pst = s_rx_peer_bstats;
                    memcpy(pmac, s_rx_peer_bstats_mac, 6);
                    s_rx_peer_bstats_new = false;
                    peer_new = true;
                }
                portEXIT_CRITICAL(&s_rx_bstats_mux);
                if (peer_new) {
                    char pmac_s[18], pline[256];
                    rt_cfg_format_mac(pmac, pmac_s);
                    int pn = snprintf(pline, sizeof(pline),
                                      "VID_RX [PEER_STATS %s grp=%u ch=%u rssi=%ddBm]: fps=%.1f | ok=%lu drop=%lu | c_ok=%lu c_lost=%lu | fec=%lu | join=%lums | reasm=%u/%u/%ums\n",
                                      pmac_s, (unsigned)pst.group_id, (unsigned)pst.channel, (int)pst.rssi_dbm,
                                      pst.fps_x10 / 10.0f, (unsigned long)pst.frames_ok, (unsigned long)pst.frames_drop,
                                      (unsigned long)pst.chunks_ok, (unsigned long)pst.chunks_lost,
                                      (unsigned long)pst.fec_recovered,
                                      (unsigned long)((pst.join_ms == BCAST_STATS_JOIN_NONE) ? 0U : pst.join_ms),
                                      (unsigned)pst.reasm_avg_ms, (unsigned)pst.reasm_p95_ms, (unsigned)pst.reasm_max_ms);
                    if (pn > 0) {
                        size_t pwlen = ((size_t)pn < sizeof(pline)) ? (size_t)pn : (sizeof(pline) - 1U);
                        usb_serial_jtag_write_bytes(pline, pwlen, pdMS_TO_TICKS(50));
                    }
                }
                ns_last_us    = now_us;
                ns_last_ok    = ok_now;
                ns_last_drop  = dr_now;
                ns_last_fec   = fec_now;
                ns_last_bytes = byt_now;
            }
#endif
        } else if (!s_rx_linked && !vid_flash_rec_owns_usb() && usb_serial_jtag_is_connected()) {
            /* While unlinked, emit a 2s ASCII heartbeat (viewer.py ignores non-sync bytes)
             * so USB host can distinguish alive-waiting RX from a hung or ROM-mode board.
             * Stops completely once linked so binary JPEG framing stays 100% clean. */
            int64_t now_us = esp_timer_get_time();
            if (last_wait_hb_us == 0 || (now_us - last_wait_hb_us) >= 2000000LL) {
                char hb[208];
                int n;
                if (s_rx_ctrl_create_failed) {
                    n = snprintf(hb, sizeof(hb),
                                 "VID_RX [ERROR]: rx_ctrl task create failed (free=%lu B, largest_8bit=%lu B)\n",
                                 (unsigned long)esp_get_free_heap_size(),
                                 (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
                } else {
#if CONFIG_VIDEO_BCAST_MULTI_RX
                    if (vid_bcast_multi_active()) {
                        n = snprintf(hb, sizeof(hb),
                                     "VID_RX [BCAST WAIT]: ch=%u (fixed=%u, grp=%u, bcn=%lu, %s, fec=%s, ok=%lu, drop=%lu"
#if CONFIG_VIDEO_RX_DEFERRED_FEC
                                     ", def_dr=%lu"
#endif
                                     ", cli=%s, heap=%lu, max=%lu, moq=%d)\n",
                                     (unsigned)s_agreed_ch, (unsigned)s_rx_fixed_ch,
                                     (unsigned)CONFIG_VIDEO_BCAST_GROUP_ID,
                                     (unsigned long)s_rx_bcast_bcn_cnt,
#if CONFIG_VIDEO_BCAST_LEADER_FB
                                     "leader",
#else
                                     "passive",
#endif
                                     s_rx_fec_enabled ? "ON" : "OFF",
                                     (unsigned long)s_rx_frames_ok, (unsigned long)s_rx_frames_drop,
#if CONFIG_VIDEO_RX_DEFERRED_FEC
                                     (unsigned long)atomic_load_explicit(&s_rx_defer_drops, memory_order_relaxed),
#endif
                                     rt_cfg_console_is_running() ? "OK" : "FAIL",
                                     (unsigned long)esp_get_free_heap_size(),
                                     (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
                                     vid_moq_active() ? 1 : 0);
                    } else
#endif
                    {
                        n = snprintf(hb, sizeof(hb),
                                     "VID_RX [WAIT]: listening Ch %u (fixed=%u, fec=%s, ok=%lu, drop=%lu"
#if CONFIG_VIDEO_RX_DEFERRED_FEC
                                     ", def_dr=%lu"
#endif
                                     ", cli=%s, heap=%lu, max=%lu, moq=%d)\n",
                                     (unsigned)VID_RENDEZVOUS_CH, (unsigned)s_rx_fixed_ch,
                                     s_rx_fec_enabled ? "ON" : "OFF",
                                     (unsigned long)s_rx_frames_ok, (unsigned long)s_rx_frames_drop,
#if CONFIG_VIDEO_RX_DEFERRED_FEC
                                     (unsigned long)atomic_load_explicit(&s_rx_defer_drops, memory_order_relaxed),
#endif
                                     rt_cfg_console_is_running() ? "OK" : "FAIL",
                                     (unsigned long)esp_get_free_heap_size(),
                                     (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
                                     vid_moq_active() ? 1 : 0);
                    }
                }
                if (n > 0) {
                    size_t wlen = ((size_t)n < sizeof(hb)) ? (size_t)n : (sizeof(hb) - 1U);
                    usb_serial_jtag_write_bytes(hb, wlen, pdMS_TO_TICKS(50));
                }
                last_wait_hb_us = now_us;
            }
        }
    }
}

#if CONFIG_VIDEO_BCAST_MULTI_RX
static void vid_rx_apply_initial_bcast_channel(void) {
    bcast_group_filter_init(&s_rx_bcast_filter, (uint16_t)CONFIG_VIDEO_BCAST_GROUP_ID,
                            (uint16_t)CONFIG_VIDEO_BCAST_STREAM_ID);
    tx_tpc_init(&s_rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, TX_TPC_DEFAULT_ENABLED);
    wifi_bandwidth_t bw0 = vid_clamp_bw(WIFI_BW40);
    if (s_rx_fixed_ch > 0U) {
        wifi_second_chan_t sec0 = vid_clamp_sec(bw0, (wifi_second_chan_t)chan_select_ht40_secondary(s_rx_fixed_ch, true));
        s_agreed_ch  = s_rx_fixed_ch;
        s_agreed_bw  = (uint8_t)bw0;
        s_agreed_sec = sec0;
        vid_set_wifi_bw_ch(s_agreed_ch, bw0, sec0);
    } else {
        wifi_second_chan_t sec0 = vid_clamp_sec(bw0, (wifi_second_chan_t)g_chan_cands[0].sec);
        s_agreed_ch  = g_chan_cands[0].ch;
        s_agreed_bw  = (uint8_t)bw0;
        s_agreed_sec = sec0;
        vid_set_wifi_bw_ch(s_agreed_ch, bw0, sec0);
    }
}
#endif

static void rx_ctrl_task(void *arg) {
    (void)arg;
    s_rx_ctrl_task = xTaskGetCurrentTaskHandle();
    vid_flash_rec_set_rx_ctrl_task(s_rx_ctrl_task);
#if CONFIG_VIDEO_BCAST_MULTI_RX
    if (vid_bcast_multi_active()) {
        vid_rx_apply_initial_bcast_channel();
    } else {
        if (s_rx_fixed_ch > 0U) {
            memset(s_local_scores, 0, sizeof(s_local_scores));
        } else {
            scan_channel_scores(s_local_scores);
        }
        vid_set_wifi_bw_ch(VID_RENDEZVOUS_CH, WIFI_BW40, WIFI_SECOND_CHAN_BELOW);
    }
    size_t scan_idx = 0U;
    int64_t last_hop_us = esp_timer_get_time();
#else
    if (s_rx_fixed_ch > 0U) {
        memset(s_local_scores, 0, sizeof(s_local_scores));
    } else {
        scan_channel_scores(s_local_scores);
    }
    vid_set_wifi_bw_ch(VID_RENDEZVOUS_CH, WIFI_BW40, WIFI_SECOND_CHAN_BELOW);
#endif

    int64_t last_fb_us = esp_timer_get_time();
    s_rx_listen_start_us = last_fb_us;
    int64_t  last_bstats_1s_us  = last_fb_us;
    uint32_t bs_last_ok         = 0U;
    uint32_t bs_last_drop       = 0U;
    uint32_t bs_last_clost      = 0U;
    uint32_t bs_last_fec        = 0U;
#if CONFIG_VIDEO_BCAST_STATS_NVS
    int64_t  last_bstats_nvs_us = last_fb_us;
    uint32_t bs_nvs_last_ok     = 0U;
#endif
#if CONFIG_VIDEO_BCAST_MULTI_RX && CONFIG_VIDEO_BCAST_STATS_TX_SEC > 0
    int64_t  last_bstats_tx_us  = last_fb_us;
#endif
    portENTER_CRITICAL(&s_rx_fb_trig_mux);
    rx_fb_trig_init(&s_rx_fb_trig, 1U, last_fb_us);
    portEXIT_CRITICAL(&s_rx_fb_trig_mux);
    uint32_t last_drops = 0;
    uint32_t last_fec = 0;
    uint32_t last_c_ok = 0;
    uint32_t last_c_lost = 0;

    while (1) {
        int64_t gate_now = esp_timer_get_time();
        if (s_viewer_cmd_seen && s_viewer_active && s_viewer_cmd_us > 0LL &&
            (gate_now - s_viewer_cmd_us) > RX_VIEWER_HEARTBEAT_TIMEOUT_US) {
            ESP_LOGW(TAG, "viewer gate: heartbeat timeout -> inactive");
            s_viewer_active = false;
        }
        if (!vid_rx_viewer_online(gate_now)) {
            if (s_rx_linked || s_has_selected_peer || s_rx_pending_hop) {
                vid_rx_viewer_drop_link();
            }
            s_rx_pending_hop = false;
            s_rx_pending_sw = false;
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
            continue;
        }
        if (vid_bcast_multi_active() && s_rx_peer_learned &&
            memcmp(s_rx_bonded_peer, s_peer_mac, 6) != 0) {
            if (rt_cfg_save_last_peer_mac(s_peer_mac) == ESP_OK) {
                memcpy(s_rx_bonded_peer, s_peer_mac, 6);
            }
        }
        if (s_rx_pending_hop) {
            s_rx_pending_hop = false;
            simd_ab_metrics_reset_session();
            uint8_t ack_ch = VID_RENDEZVOUS_CH;
            wifi_second_chan_t ack_sec = WIFI_SECOND_CHAN_NONE;
            if (esp_wifi_get_channel(&ack_ch, &ack_sec) != ESP_OK ||
                !chan_select_is_valid_jp(ack_ch)) {
                ack_ch = VID_RENDEZVOUS_CH;
            }
            add_or_update_peer(s_peer_mac, ack_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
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
            memcpy(ack.ch_scores, s_local_scores, sizeof(s_local_scores));
            espnow_mega_send(s_peer_mac, (const uint8_t *)&ack, sizeof(ack));
            vTaskDelay(pdMS_TO_TICKS(35));

            /* Keep RX in HT40 mode on HT40-capable targets with valid JP secondary channel so it decodes both HT20 and runtime-upgraded HT40 frames */
            wifi_second_chan_t rx_sec = (wifi_second_chan_t)chan_select_rx_listen_sec(
                s_agreed_ch, (s_agreed_bw == WIFI_BW40), (chan_sec_t)s_agreed_sec);
            vid_set_wifi_bw_ch(s_agreed_ch, WIFI_BW40, rx_sec);
            add_or_update_peer(s_peer_mac, s_agreed_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);

            tx_tpc_apply_handshake(&s_rx_tpc, (int8_t)s_last_rssi,
                                   (s_agreed_ch == VID_RENDEZVOUS_CH), TAG, "RX");
            s_target_pwr = tx_tpc_current(&s_rx_tpc);
            s_rx_linked = true;
            (void)rt_cfg_save_last_peer_mac(s_peer_mac);
            s_last_rx_us = esp_timer_get_time();
            last_fb_us = s_last_rx_us;
            s_rx_fps_x10 = 0;
            last_bstats_1s_us = s_last_rx_us;
            bs_last_ok = s_rx_frames_ok;
            portENTER_CRITICAL(&s_rx_fb_trig_mux);
            rx_fb_trig_init(&s_rx_fb_trig, 1U, last_fb_us);
            portEXIT_CRITICAL(&s_rx_fb_trig_mux);
        }

        if (s_rx_rcfg_req_pending) {
            uint8_t rsrc[6];
            uint8_t rbuf[sizeof(remote_cfg_auth_req_t)];
            int rlen = 0;
            bool has_r = false;
            portENTER_CRITICAL(&s_rx_rcfg_mux);
            if (s_rx_rcfg_req_pending) {
                memcpy(rsrc, s_rx_rcfg_req_src, 6);
                memcpy(rbuf, s_rx_rcfg_req_buf, sizeof(rbuf));
                rlen = s_rx_rcfg_req_len;
                s_rx_rcfg_req_pending = false;
                has_r = true;
            }
            portEXIT_CRITICAL(&s_rx_rcfg_mux);
            if (has_r) {
                remote_cfg_req_t req;
                uint64_t req_nonce = 0U;
                uint8_t allowed_mac[6];
                bool has_allowed = vid_rx_ota_get_peer(allowed_mac);
                if (remote_cfg_decode_req_ex(rbuf, (size_t)rlen, &s_rx_rcfg_auth, &req, &req_nonce) &&
                    remote_cfg_peer_mac_allowed(rsrc, allowed_mac, has_allowed)) {
                    remote_cfg_status_t rst = REMOTE_CFG_STATUS_OK;
                    bool will_reboot = false;
                    bool will_sleep_now = false;
                    uint16_t sleep_now_arg = 0U;
                    if (req.op == (uint8_t)REMOTE_CFG_OP_SET_CHAN) {
                        if (rt_cfg_save_fixed_ch((uint8_t)req.arg0) == ESP_OK) {
                            will_reboot = true;
                        } else {
                            rst = REMOTE_CFG_STATUS_ERR_NVS;
                        }
                    } else if (req.op == (uint8_t)REMOTE_CFG_OP_SET_APP_MODE) {
#ifdef ESPNOW_UNIFIED_BUILD
                        esp_err_t merr = (req.arg0 == REMOTE_CFG_VID_RESET_ARG)
                            ? rt_cfg_clear_app_mode()
                            : rt_cfg_save_app_mode((uint8_t)req.arg0);
                        if (merr == ESP_OK) {
                            will_reboot = true;
                        } else {
                            rst = REMOTE_CFG_STATUS_ERR_NVS;
                        }
#else
                        rst = REMOTE_CFG_STATUS_ERR_UNSUP;
#endif
                    } else if (req.op == (uint8_t)REMOTE_CFG_OP_SET_VID_MOQ) {
#if CONFIG_VIDEO_MOQ_ENABLE
                        esp_err_t merr = (req.arg0 == REMOTE_CFG_VID_RESET_ARG)
                            ? vid_moq_clear_cfg()
                            : vid_moq_save_cfg(req.arg0 != 0U);
                        if (merr == ESP_OK) {
                            will_reboot = true;
                        } else {
                            rst = REMOTE_CFG_STATUS_ERR_NVS;
                        }
#else
                        rst = REMOTE_CFG_STATUS_ERR_UNSUP;
#endif
                    } else if (req.op == (uint8_t)REMOTE_CFG_OP_REBOOT) {
                        will_reboot = true;
                    } else if (req.op == (uint8_t)REMOTE_CFG_OP_SLEEP_NOW) {
                        will_sleep_now = true;
                        sleep_now_arg = req.arg0;
                    } else if (req.op != (uint8_t)REMOTE_CFG_OP_SHOW) {
                        rst = REMOTE_CFG_STATUS_ERR_UNSUP;
                    }
                    bool ch_nvs = false;
                    uint8_t next_ch = rt_cfg_load_fixed_ch((uint8_t)CONFIG_FIXED_CHANNEL, &ch_nvs);
                    remote_cfg_ack_t rack;
                    memset(&rack, 0, sizeof(rack));
                    rack.op            = req.op;
                    rack.status        = (uint8_t)rst;
                    rack.seq           = req.seq;
                    rack.active_ch     = vid_rx_ota_get_channel();
                    rack.next_fixed_ch = next_ch;
                    rack.active_role   = (uint8_t)RT_CFG_ROLE_RX;
                    rack.next_role     = (uint8_t)RT_CFG_ROLE_RX;
                    rack.will_reboot   = will_reboot ? 1U : 0U;
                    rack.flags         = (uint8_t)((ch_nvs ? REMOTE_CFG_FLAG_CH_NVS : 0U) |
                                                   (has_allowed ? REMOTE_CFG_FLAG_PEER_SET : 0U));
                    if (has_allowed) memcpy(rack.peer_mac, allowed_mac, 6);
                    rack.uptime_ms     = (uint32_t)(esp_timer_get_time() / 1000LL);
                    uint8_t awire[sizeof(remote_cfg_auth_ack_t)];
                    size_t alen = (s_rx_rcfg_auth.enabled && req_nonce != 0U)
                        ? remote_cfg_encode_auth_ack(awire, sizeof(awire), &rack, req_nonce, s_rx_rcfg_auth.psk)
                        : remote_cfg_encode_ack(awire, sizeof(awire), &rack);
                    if (alen > 0U) {
                        add_or_update_peer(rsrc, vid_rx_ota_get_channel(), WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
                        (void)espnow_mega_send(rsrc, awire, alen);
                        vTaskDelay(pdMS_TO_TICKS(25));
                    }
                    if (will_reboot && rst == REMOTE_CFG_STATUS_OK) {
                        vTaskDelay(pdMS_TO_TICKS(250));
                        esp_restart();
                    }
                    if (will_sleep_now && rst == REMOTE_CFG_STATUS_OK) {
                        uint16_t saved_s = rt_cfg_load_idle_sleep(IDLE_SLEEP_TIMEOUT_DEFAULT_S, NULL);
                        uint32_t sec = idle_sleep_resolve_now_sec(sleep_now_arg, saved_s);
                        vTaskDelay(pdMS_TO_TICKS(150));
                        idle_sleep_enter_deep_sleep(sec, -1);
                    }
                }
            }
        }

        if (s_rx_pending_sw && s_rx_linked) {
            s_rx_pending_sw = false;
            s_agreed_ch  = s_rx_sw_ch;
            s_agreed_sec = s_rx_sw_sec;
            s_agreed_bw  = (uint8_t)vid_clamp_bw((wifi_bandwidth_t)s_rx_sw_bw);
            s_agreed_sec = vid_clamp_sec((wifi_bandwidth_t)s_agreed_bw, s_rx_sw_sec);
            /* Mirror handshake rule: keep RX listening in HT40 on HT40-capable targets even when TX retreats in HT20,
             * so a later TX HT20->HT40 upgrade (RATE_ACT_BW_UP) is still received. */
            wifi_second_chan_t rx_sec = (wifi_second_chan_t)chan_select_rx_listen_sec(
                s_agreed_ch, (s_agreed_bw == WIFI_BW40), (chan_sec_t)s_agreed_sec);
            vid_set_wifi_bw_ch(s_agreed_ch, WIFI_BW40, rx_sec);
            add_or_update_peer(s_peer_mac, s_agreed_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
            tx_tpc_apply_reset(&s_rx_tpc, TAG, "RX");
            s_target_pwr = tx_tpc_current(&s_rx_tpc);
            s_last_rx_us = esp_timer_get_time();
        }

        int64_t now = esp_timer_get_time();
#if CONFIG_VIDEO_BCAST_MULTI_RX
        if (vid_bcast_multi_active()) {
            if (s_rx_bcast_ht40_warn) {
                s_rx_bcast_ht40_warn = false;
                rt_cfg_console_reply_ext('W', "Broadcast beacon advertises HT40 but this target is HT20-only; enable CONFIG_VIDEO_BCAST_FORCE_HT20 on TX");
            }
            if (s_rx_bcast_pending_tune) {
                s_rx_bcast_pending_tune = false;
                s_agreed_ch  = s_rx_bcast_ch;
                s_agreed_bw  = s_rx_bcast_bw;
                s_agreed_sec = s_rx_bcast_sec;
                vid_set_wifi_bw_ch(s_agreed_ch, (wifi_bandwidth_t)s_agreed_bw, s_agreed_sec);
#if CONFIG_VIDEO_BCAST_LEADER_FB
                add_or_update_peer(s_peer_mac, s_agreed_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
#endif
                s_rx_bcast_locked = true;
                s_rx_linked = true;
                last_fb_us = now;
            }
            if (!s_rx_bcast_locked && s_rx_fixed_ch == 0U && (now - last_hop_us) >= 1200000LL) {
                scan_idx = (scan_idx + 1U) % CHAN_SELECT_NUM_CANDS;
                wifi_bandwidth_t bw_s = vid_clamp_bw(WIFI_BW40);
                wifi_second_chan_t sec_s = vid_clamp_sec(bw_s, (wifi_second_chan_t)g_chan_cands[scan_idx].sec);
                s_agreed_ch  = g_chan_cands[scan_idx].ch;
                s_agreed_bw  = (uint8_t)bw_s;
                s_agreed_sec = sec_s;
                vid_set_wifi_bw_ch(s_agreed_ch, bw_s, sec_s);
                last_hop_us = now;
            }
            int64_t rx_wd_us = (ota_service_is_busy() || vid_flash_rec_is_busy()) ? 15000000LL
                : (s_remote_tx_stopped ? 600000000LL : 4000000LL);
            if (s_rx_linked && (now - s_last_rx_us > rx_wd_us)) {
#if CONFIG_VIDEO_BCAST_STATS_NVS
                if (s_rx_frames_ok > bs_nvs_last_ok) {
                    bcast_rx_stats_t drop_st;
                    vid_rx_build_bstats(now, &drop_st);
                    vid_rx_save_bstats_nvs(&drop_st);
                    bs_nvs_last_ok = drop_st.frames_ok;
                    last_bstats_nvs_us = now;
                }
#endif
                ota_service_rx_abort();
                s_rx_linked = false;
                s_rx_bcast_locked = false;
                if (s_rx_fixed_ch > 0U && s_agreed_ch != s_rx_fixed_ch) {
                    vid_rx_apply_initial_bcast_channel();
                }
                last_hop_us = now;
            }
        } else
#endif
        {
            int64_t rx_wd_us = (ota_service_is_busy() || vid_flash_rec_is_busy()) ? 15000000LL
                : (s_remote_tx_stopped ? 600000000LL : 4000000LL);
            if (s_rx_linked && (now - s_last_rx_us > rx_wd_us)) {
                ota_service_rx_abort();
                s_rx_linked = false;
                vid_set_wifi_bw_ch(VID_RENDEZVOUS_CH, WIFI_BW40, WIFI_SECOND_CHAN_BELOW);
                tx_tpc_apply_reset(&s_rx_tpc, TAG, "RX");
            }
        }

        bool fb_urgent = false;
        bool fb_due = false;
        if (s_rx_linked) {
            if (vid_flash_rec_consume_fb_notify()) {
                fb_due = true;
                fb_urgent = true;
                portENTER_CRITICAL(&s_rx_fb_trig_mux);
                rx_fb_trig_mark_sent(&s_rx_fb_trig, now);
                portEXIT_CRITICAL(&s_rx_fb_trig_mux);
            } else {
                portENTER_CRITICAL(&s_rx_fb_trig_mux);
                fb_due = rx_fb_trig_should_send(&s_rx_fb_trig, now, &fb_urgent);
                if (fb_due) {
                    rx_fb_trig_mark_sent(&s_rx_fb_trig, now);
                }
                portEXIT_CRITICAL(&s_rx_fb_trig_mux);
            }
        }
        if (fb_due) {
            uint32_t d = s_rx_frames_drop;
            uint32_t r = s_rx_fec_total;
            uint32_t c_ok = s_rx_chunks_ok;
            uint32_t c_lost = s_rx_chunks_lost;
            int64_t dt_fb = (now > last_fb_us) ? (now - last_fb_us) : 1LL;
            if (!fb_urgent || dt_fb >= 250000LL) {
                /* FPS is computed only in the fixed 1 Hz stats window below; this block
                 * only updates TPC from the current feedback interval (avoids FPS spikes). */
                uint32_t dc_ok = c_ok - last_c_ok;
                float rx_mbps = (dc_ok >= 50U)
                    ? (float)(((double)dc_ok * (double)VID_CHUNK_PAYLOAD_MAX * 8.0) / (double)dt_fb)
                    : 0.0f;
                tx_tpc_apply_ex(&s_rx_tpc, (int8_t)s_last_rssi, rx_mbps, TAG, "RX");
                s_target_pwr = tx_tpc_current(&s_rx_tpc);
            }
            uint8_t win_max_run = s_rx_max_loss_run;
            s_rx_max_loss_run = 0U;
            uint8_t fb_flags = vid_flash_rec_want_high_budget() ? VID_FB_FLAG_RECORDING : 0U;
#if CONFIG_VIDEO_RX_NULL_SINK
            fb_flags |= VID_FB_FLAG_HIGH_RATE;
#endif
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
                .rx_chunks_ok      = (uint16_t)(c_ok - last_c_ok),
                .rx_chunks_lost    = (uint16_t)(c_lost - last_c_lost),
                .fb_flags          = fb_flags,
                .rx_max_loss_run   = win_max_run,
            };
            last_drops = d;
            last_fec = r;
            last_c_ok = c_ok;
            last_c_lost = c_lost;
#if CONFIG_VIDEO_BCAST_MULTI_RX && !CONFIG_VIDEO_BCAST_LEADER_FB
            if (vid_bcast_multi_active()) {
                /* Passive broadcast RX: zero RF transmission (FPS updated above) */
                (void)fb;
            } else {
                espnow_mega_send(s_peer_mac, (const uint8_t *)&fb, sizeof(fb));
            }
#else
            espnow_mega_send(s_peer_mac, (const uint8_t *)&fb, sizeof(fb));
#endif
            static uint32_t s_rx_hw_cnt = 0;
            if ((++s_rx_hw_cnt & 3U) == 0) hw_debug_stats_dump(TAG, "VID_RX");
            last_fb_us = now;
        }

        /* 1 Hz in-RAM performance ring + optional NVS persistence + optional <=1 Hz BSTS RF stats TX */
        if (s_rx_linked && (now - last_bstats_1s_us) >= 1000000LL) {
            uint32_t ok_now    = s_rx_frames_ok;
            uint32_t dr_now    = s_rx_frames_drop;
            uint32_t cl_now    = s_rx_chunks_lost;
            uint32_t fec_now   = s_rx_fec_total;
            int64_t  dt_s_us   = now - last_bstats_1s_us;
            uint32_t d_ok      = ok_now - bs_last_ok;
            uint32_t d_dr      = dr_now - bs_last_drop;
            uint32_t d_cl      = cl_now - bs_last_clost;
            uint32_t d_fec     = fec_now - bs_last_fec;
            uint16_t fps_1s_x10 = (dt_s_us > 0LL) ? (uint16_t)((d_ok * 10000000ULL) / (uint64_t)dt_s_us) : 0U;
            s_rx_fps_x10 = fps_1s_x10;
            rx_bstats_sample_t smp = {
                .uptime_s      = (uint32_t)(now / 1000000LL),
                .fps_x10       = fps_1s_x10,
                .reasm_p95_ms  = compute_reasm_p95(now),
                .d_frames_ok   = (d_ok > 65535U) ? 65535U : (uint16_t)d_ok,
                .d_frames_drop = (d_dr > 65535U) ? 65535U : (uint16_t)d_dr,
                .d_chunks_lost = (d_cl > 65535U) ? 65535U : (uint16_t)d_cl,
                .d_fec         = (d_fec > 65535U) ? 65535U : (uint16_t)d_fec,
                .rssi_dbm      = (int8_t)s_last_rssi,
                .channel       = s_agreed_ch,
            };
            bcast_rx_stats_t cur_st;
            vid_rx_build_bstats(now, &cur_st);
            portENTER_CRITICAL(&s_rx_bstats_mux);
            s_rx_bstats_hist[s_rx_bstats_hist_widx] = smp;
            s_rx_bstats_hist_widx = (uint8_t)((s_rx_bstats_hist_widx + 1U) % RX_BSTATS_HIST_CAP);
            if (s_rx_bstats_hist_cnt < RX_BSTATS_HIST_CAP) s_rx_bstats_hist_cnt++;
            s_rx_last_bstats = cur_st;
            portEXIT_CRITICAL(&s_rx_bstats_mux);
            bs_last_ok    = ok_now;
            bs_last_drop  = dr_now;
            bs_last_clost = cl_now;
            bs_last_fec   = fec_now;
            last_bstats_1s_us = now;
#if CONFIG_VIDEO_BCAST_STATS_NVS
            if ((now - last_bstats_nvs_us) >= 10000000LL && ok_now > bs_nvs_last_ok) {
                vid_rx_save_bstats_nvs(&cur_st);
                bs_nvs_last_ok = ok_now;
                last_bstats_nvs_us = now;
            }
#endif
#if CONFIG_VIDEO_BCAST_MULTI_RX && CONFIG_VIDEO_BCAST_STATS_TX_SEC > 0
            if (vid_bcast_multi_active() &&
                (now - last_bstats_tx_us) >= ((int64_t)CONFIG_VIDEO_BCAST_STATS_TX_SEC * 1000000LL)) {
                if (!s_rx_bstats_peer_added || s_rx_bstats_peer_ch != s_agreed_ch) {
                    add_or_update_peer(VID_RX_BCAST_MAC, s_agreed_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
                    s_rx_bstats_peer_added = true;
                    s_rx_bstats_peer_ch = s_agreed_ch;
                }
                uint8_t swire[sizeof(bcast_rx_stats_auth_t)];
                size_t slen = 0U;
                if (s_rx_rcfg_auth.enabled) {
                    uint64_t nonce = mega_auth_next_nonce(&s_rx_rcfg_auth);
                    slen = bcast_rx_stats_encode_auth(swire, sizeof(swire), &cur_st, nonce, s_rx_rcfg_auth.psk);
                } else {
                    slen = bcast_rx_stats_encode(swire, sizeof(swire), &cur_st);
                }
                if (slen > 0U) {
                    (void)espnow_mega_send(VID_RX_BCAST_MAC, swire, slen);
                }
                last_bstats_tx_us = now;
            }
#endif
        }

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
    }
}
#endif

void video_app_main(void) {
#if defined(CONFIG_VIDEO_FLASH_REC)
    ota_mgr_set_preerase_enabled(false);
#endif
    ota_mgr_init_boot_health();
    wifi_init_common();
    s_vid_bcast_mode = vid_bcast_load_cfg(NULL);
    s_vid_moq_mode = vid_moq_load_cfg(NULL);
    ESP_LOGI(TAG, "Video data mode: %s (%s; console: 'bcast <on|off|show|reset>')",
             vid_bcast_mode_name(vid_bcast_multi_active()),
             vid_bcast_multi_active() ? "open-loop multi-RX broadcast" : "unicast 1:1 handshake");
    ESP_LOGI(TAG, "Video data plane: %s (%s; console: 'moq <on|off|show|reset>')",
             vid_moq_mode_name(vid_moq_active()),
             vid_moq_active() ? "MoQ-Now Lite MQ/MCAT" : "legacy FVI2 chunks");
    ESP_ERROR_CHECK(esp_now_init());
    ESP_LOGI(TAG, "ESP-NOW #19405/#19783 WA: g_wifi_global_lock active=%d lock=%p",
             (int)espnow_mega_send_global_lock_active(), espnow_mega_send_lock_ptr());

#if CONFIG_VIDEO_ROLE_TX
    /* Boot health confirmation is deferred until init_xiao_s3_camera() succeeds in camera_tx_task() */
    ESP_ERROR_CHECK(esp_now_register_recv_cb(tx_recv_cb));
    ESP_ERROR_CHECK(esp_now_register_send_cb(tx_send_cb));
    BaseType_t rc_cam = xTaskCreatePinnedToCore(camera_tx_task, "cam_tx", 8192, NULL, 10, NULL, 1);
    if (rc_cam != pdPASS) {
        ESP_LOGE(TAG, "FATAL: cam_tx task create failed (rc=%d, free=%lu B, largest_8bit=%lu B)",
                 (int)rc_cam, (unsigned long)esp_get_free_heap_size(),
                 (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    }
#else
    ESP_LOGI(TAG, "RX boot heap before alloc: free=%lu B, largest_8bit=%lu B (FEC_M=%d)",
             (unsigned long)esp_get_free_heap_size(),
             (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
             CONFIG_VIDEO_FEC_M);

    s_rx_buf[0] = calloc(1, RX_FRAME_BUF_SIZE);
#if RX_BUF_COUNT > 1
    s_rx_buf[1] = calloc(1, RX_FRAME_BUF_SIZE);
    if (!s_rx_buf[0] || !s_rx_buf[1]) {
        ESP_LOGE(TAG, "FATAL: RX double-frame buffer OOM (%u B x2, free=%lu B)",
                 (unsigned)RX_FRAME_BUF_SIZE, (unsigned long)esp_get_free_heap_size());
        free(s_rx_buf[0]);
        free(s_rx_buf[1]);
        s_rx_buf[0] = s_rx_buf[1] = NULL;
        abort();
    }
#else
    if (!s_rx_buf[0]) {
        ESP_LOGE(TAG, "FATAL: RX null-sink single frame buffer OOM (%u B, free=%lu B)",
                 (unsigned)RX_FRAME_BUF_SIZE, (unsigned long)esp_get_free_heap_size());
        abort();
    }
#endif

#if CONFIG_VIDEO_MOQ_ENABLE
    if (vid_moq_active() && !s_moq_rx) {
        size_t state_sz = sizeof(moq_now_rx_t);
        s_moq_rx = calloc(1, sizeof(*s_moq_rx));
        size_t parity_cap = 0U;
#if CONFIG_VIDEO_FEC_M >= 1
        uint16_t km = (uint16_t)CONFIG_VIDEO_FEC_K;
        if (km > 8U) km = 8U;
        if (km < 4U) km = 4U;
        uint32_t nblks = ((uint32_t)RX_MAX_CHUNKS + (uint32_t)km - 1U) / (uint32_t)km;
        parity_cap = (size_t)nblks * (size_t)CONFIG_VIDEO_FEC_M * (size_t)MOQ_NOW_MAX_PAYLOAD;
#endif
        if (s_moq_rx && parity_cap > 0U) {
            s_moq_rx_parity = calloc(1, parity_cap);
        }
        if (!s_moq_rx || (parity_cap > 0U && !s_moq_rx_parity)) {
            ESP_LOGE(TAG, "MoQ RX alloc failed (state=%u B, parity=%u B, free=%lu B, largest_8bit=%lu B) -> FVI2 fallback",
                     (unsigned)state_sz, (unsigned)parity_cap,
                     (unsigned long)esp_get_free_heap_size(),
                     (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
            free(s_moq_rx);
            s_moq_rx = NULL;
            free(s_moq_rx_parity);
            s_moq_rx_parity = NULL;
            s_moq_rx_parity_cap = 0U;
            s_moq_alloc_failed = true;
        } else {
            s_moq_rx_parity_cap = parity_cap;
            s_wr_idx = 0;
            moq_now_rx_init(s_moq_rx, vid_rx_moq_obj_cb, NULL);
            vid_rx_moq_rebind(0);
            ESP_LOGI(TAG, "MoQ RX ready: state=%u B, parity=%u B (K_min=%u, M=%u), free=%lu B",
                     (unsigned)state_sz, (unsigned)parity_cap,
                     (unsigned)((CONFIG_VIDEO_FEC_K < 8) ? CONFIG_VIDEO_FEC_K : 8),
                     (unsigned)CONFIG_VIDEO_FEC_M,
                     (unsigned long)esp_get_free_heap_size());
        }
    }
#endif

#if CONFIG_VIDEO_FEC_M >= 1
    if (!vid_moq_active()) {
        s_fec_slots = calloc(RX_FEC_WINDOW_BLKS, sizeof(rx_fec_slot_t));
        if (!s_fec_slots) {
            ESP_LOGW(TAG, "RX FEC 2-slot RS(K,4) cache OOM -> degrading to FEC-off (free=%lu B)",
                     (unsigned long)esp_get_free_heap_size());
            s_rx_fec_enabled = false;
        } else {
            rx_fec_reset_slots();
            s_rx_fec_enabled = true;
        }
    } else {
        s_rx_fec_enabled = false;
    }
#else
    s_rx_fec_enabled = false;
#endif

    ESP_LOGI(TAG, "RX heap after alloc: free=%lu B, largest_8bit=%lu B, bufs=%dx%u B, fec=%s (RS4_slots=%d, %u B), moq=%s (state=%u B, parity=%u B)",
             (unsigned long)esp_get_free_heap_size(),
             (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
             RX_BUF_COUNT, (unsigned)RX_FRAME_BUF_SIZE,
             s_rx_fec_enabled ? "ON" : "OFF",
             s_fec_slots ? RX_FEC_WINDOW_BLKS : 0,
             s_fec_slots ? (unsigned)(RX_FEC_WINDOW_BLKS * sizeof(rx_fec_slot_t)) : 0U,
             vid_moq_active() ? "ON" : "OFF",
             s_moq_rx ? (unsigned)sizeof(*s_moq_rx) : 0U,
             (unsigned)s_moq_rx_parity_cap);

    s_rx_fixed_ch = rt_cfg_load_fixed_ch((uint8_t)CONFIG_FIXED_CHANNEL, NULL);
#if CONFIG_VIDEO_BCAST_MULTI_RX
    /* Tune radio and s_agreed_ch synchronously BEFORE recv_cb/usb_vid so passive RX never parks on Ch 11 */
    if (vid_bcast_multi_active()) {
        vid_rx_apply_initial_bcast_channel();
    }
#endif
    /* rt_cfg_console_start() and ota_service_start() start inside usb_video_tx_task() after usb_serial_jtag_driver_install() */
#if CONFIG_VIDEO_RX_DEFERRED_FEC
    s_rx_defer_ring = calloc(RX_DEFER_RING_DEPTH, sizeof(rx_defer_item_t));
    if (!s_rx_defer_ring) {
        ESP_LOGE(TAG, "RX deferred FEC ring OOM (%u B, free=%lu B); falling back to inline rx_espnow_cb",
                 (unsigned)(RX_DEFER_RING_DEPTH * sizeof(rx_defer_item_t)),
                 (unsigned long)esp_get_free_heap_size());
    } else {
        BaseType_t rc_reasm = xTaskCreate(rx_reasm_worker_task, "rx_reasm", 4096, NULL, 7, &s_rx_reasm_task);
        if (rc_reasm != pdPASS) {
            s_rx_reasm_task = NULL;
            free(s_rx_defer_ring);
            s_rx_defer_ring = NULL;
            ESP_LOGE(TAG, "FATAL: rx_reasm task create failed (rc=%d, free=%lu B, largest_8bit=%lu B); falling back to inline",
                     (int)rc_reasm, (unsigned long)esp_get_free_heap_size(),
                     (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        } else {
            s_rx_defer_active = true;
            ESP_LOGI(TAG, "RX deferred FEC ENABLED (depth=%u, ring=%u B, prio=7, free=%lu B)",
                     (unsigned)RX_DEFER_RING_DEPTH,
                     (unsigned)(RX_DEFER_RING_DEPTH * sizeof(rx_defer_item_t)),
                     (unsigned long)esp_get_free_heap_size());
        }
    }
#endif
    ESP_ERROR_CHECK(esp_now_register_recv_cb(rx_espnow_cb));
    ota_mgr_confirm_boot_health();
    BaseType_t rc_ctrl = xTaskCreate(rx_ctrl_task, "rx_ctrl", 4096, NULL, 6, &s_rx_ctrl_task);
    if (rc_ctrl != pdPASS) {
        s_rx_ctrl_task = NULL;
        s_rx_ctrl_create_failed = true;
        ESP_LOGE(TAG, "FATAL: rx_ctrl task create failed (rc=%d, free=%lu B, largest_8bit=%lu B)",
                 (int)rc_ctrl, (unsigned long)esp_get_free_heap_size(),
                 (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    }
    BaseType_t rc_usb = xTaskCreate(usb_video_tx_task, "usb_vid", 4096, NULL, 10, &s_usb_task);
    if (rc_usb != pdPASS) {
        s_usb_task = NULL;
        ESP_LOGE(TAG, "FATAL: usb_vid task create failed (rc=%d, free=%lu B, largest_8bit=%lu B)",
                 (int)rc_usb, (unsigned long)esp_get_free_heap_size(),
                 (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    }
#endif
}

#ifndef ESPNOW_UNIFIED_BUILD
void app_main(void) {
    video_app_main();
}
#endif
