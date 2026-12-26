// SPDX-License-Identifier: Apache-2.0
/*
 * ESP-NOW v2.0 Still Photo Transfer Test (2048x1536 QXGA JPEG)
 *
 * Flow:
 *   1. Both nodes boot with Japan TELEC JP country (Ch 1..13, max 20 dBm,
 *      19.5 dBm ceiling) and run dual-end airtime scan (unless CONFIG_FIXED_CHANNEL > 0).
 *   2. S3 TX (OV3660) announces STILL_MSG_READY on Rendezvous Ch 11.
 *   3. C6 RX (Controller) negotiates channel/BW/rate/TPC and sends STILL_MSG_START
 *      (start signal) carrying interval_sec (30s) and duration_sec (300s = 5 min).
 *   4. S3 TX captures 2048x1536 JPEG every 30s and transmits using RS(K,2) FEC,
 *      vid_pacing, watermark batch-refill, and 9-rung rate_ctrl adaptation.
 *   5. C6 RX reassembles (with streaming single-block RS(K,2) FEC), logs transfer
 *      time / size / status, sends STILL_MSG_PHOTO_ACK, and forwards the JPEG
 *      over USB-Serial/JTAG to examples/still-photo-test/receiver.py.
 *   6. After 5 minutes (duration_sec), C6 RX sends STILL_MSG_STOP to S3 TX,
 *      sends STILL_USB_TYPE_DONE to host, and both nodes end cleanly.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdatomic.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#include "driver/gpio.h"

#include "still_proto.h"
#include "still_session.h"
#include "fec_rs2.h"
#include "ota_mgr.h"
#include "ota_service.h"
#include "espnow_mega_send.h"
#include "vid_pacing.h"
#include "chan_select.h"
#include "rate_ctrl.h"
#include "link_obs.h"
#include "hw_debug_stats.h"
#include "tx_tpc.h"
#include "rt_cfg.h"
#include "remote_cfg.h"
#include "idle_sleep.h"

#ifdef CONFIG_STILL_ROLE_TX
#include "esp_camera.h"
#else
#include "driver/usb_serial_jtag.h"
#endif

static const char *TAG = "still_photo";

_Static_assert((int)CHAN_SEC_NONE == (int)WIFI_SECOND_CHAN_NONE &&
               (int)CHAN_SEC_ABOVE == (int)WIFI_SECOND_CHAN_ABOVE &&
               (int)CHAN_SEC_BELOW == (int)WIFI_SECOND_CHAN_BELOW,
               "chan_sec_t must match wifi_second_chan_t");

#ifdef CONFIG_STILL_ROLE_TX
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

#endif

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
    esp_now_peer_info_t p = {0};
    memcpy(p.peer_addr, mac, 6);
    p.channel = ch;
    p.ifidx = WIFI_IF_STA;
    p.encrypt = false;
    if (esp_now_is_peer_exist(mac)) {
        esp_now_mod_peer(&p);
    } else {
        esp_now_add_peer(&p);
    }
    set_peer_rate_only(mac, mode, rate);
}

/* ============================================================================
 * DUAL-END AIRTIME + BSS LOAD CHANNEL SCAN (skipped when runtime fixed_ch > 0)
 * ============================================================================ */

static portMUX_TYPE       s_airtime_mux    = portMUX_INITIALIZER_UNLOCKED;
static chan_airtime_acc_t s_airtime_acc;
static volatile bool      s_airtime_active = false;

static void airtime_promisc_cb(void *buf, wifi_promiscuous_pkt_type_t type) {
    if (!s_airtime_active || !buf || type == WIFI_PKT_MISC) return;
    const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
    if (pkt->rx_ctrl.rx_state != 0) return;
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
    wifi_promiscuous_filter_t filt = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT |
                       WIFI_PROMIS_FILTER_MASK_CTRL |
                       WIFI_PROMIS_FILTER_MASK_DATA,
    };
    esp_wifi_set_promiscuous_filter(&filt);
    esp_wifi_set_promiscuous_rx_cb(airtime_promisc_cb);
    if (esp_wifi_set_promiscuous(true) != ESP_OK) {
        esp_wifi_set_promiscuous_rx_cb(NULL);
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
        chan_airtime_summary_t sum = chan_airtime_combine_passes(pass_sums[c], CHAN_AIRTIME_SCAN_PASSES);
        out_scores[c] = sum.score;
    }
    esp_wifi_set_promiscuous(false);
    esp_wifi_set_promiscuous_rx_cb(NULL);
}

/* ============================================================================
 * ROLE 1: CAMERA TX (Seeed XIAO ESP32-S3 Sense, OV3660 2048x1536 JPEG)
 * ============================================================================ */
#ifdef CONFIG_STILL_ROLE_TX

static uint8_t        s_rx_mac[6] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x01 };
#ifdef CONFIG_STILL_TX_BROADCAST
static const uint8_t  STILL_BCAST_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
#endif
static TaskHandle_t   s_tx_task   = NULL;
static atomic_int     s_inflight  = 0;
static atomic_bool    s_waiting   = false;
static volatile int   s_low_wm    = 6;
static atomic_uint    s_cb_ok     = 0;
static atomic_uint    s_cb_fail   = 0;
static atomic_int     s_olla_cdb  = 0;

static volatile bool     s_got_start     = false;
static volatile bool     s_got_stop      = false;
static volatile bool     s_got_photo_ack = false;
static uint32_t          s_cur_photo_id  = 0U;
static portMUX_TYPE      s_tx_ack_mux    = portMUX_INITIALIZER_UNLOCKED;
static still_ctrl_pkt_t  s_start_pkt;
static still_ctrl_pkt_t  s_stop_pkt;
static still_ctrl_pkt_t  s_ack_pkt;
static atomic_int        s_still_tx_rung = -1;
static portMUX_TYPE      s_still_tx_rcfg_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool     s_still_tx_rcfg_req_pending = false;
static uint8_t           s_still_tx_rcfg_req_src[6];
static uint8_t           s_still_tx_rcfg_req_buf[sizeof(remote_cfg_auth_req_t)];
static int               s_still_tx_rcfg_req_len = 0;
static volatile bool     s_still_tx_rcfg_got_ack = false;
static remote_cfg_ack_t  s_still_tx_rcfg_last_ack = {0};
static uint32_t          s_still_tx_rcfg_seq = 1U;
static uint64_t          s_still_tx_rcfg_exp_nonce = 0U;
static atomic_bool       s_still_tx_rcfg_busy = false;
static atomic_bool       s_still_tx_rehandshake = false;
static mega_auth_state_t s_still_tx_rcfg_auth;

static esp_err_t init_xiao_s3_camera(uint8_t jpeg_quality) {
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
        .xclk_freq_hz = 20000000,
        .ledc_timer   = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size   = FRAMESIZE_QXGA, /* 2048 x 1536 */
        .jpeg_quality = jpeg_quality,
        .fb_count     = 2,
        .fb_location  = CAMERA_FB_IN_PSRAM,
        .grab_mode    = CAMERA_GRAB_LATEST,
    };
    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "OV3660 camera init failed: 0x%x", err);
        return err;
    }
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        s->set_vflip(s, 0);
        s->set_hmirror(s, 1); /* Fix horizontal mirror on XIAO S3 Sense OV3660 */
        s->set_special_effect(s, 0);
        /* Tune OV3660 ISP (ov3660.c supports sat -4..4, contrast -3..3, ae_level -5..5) */
        s->set_whitebal(s, 1);
        s->set_awb_gain(s, 1);
        s->set_wb_mode(s, CONFIG_STILL_WB_MODE);
        s->set_exposure_ctrl(s, 1);
        s->set_aec2(s, 1);
        s->set_ae_level(s, CONFIG_STILL_AE_LEVEL);
        s->set_gain_ctrl(s, 1);
        s->set_gainceiling(s, GAINCEILING_4X);
        s->set_brightness(s, 0);
        s->set_contrast(s, CONFIG_STILL_CONTRAST);
        s->set_saturation(s, CONFIG_STILL_SATURATION);
        s->set_sharpness(s, 1);
        s->set_denoise(s, 3); /* Suppress indoor shadow chroma noise */
        s->set_bpc(s, 1);
        s->set_wpc(s, 1);
        s->set_raw_gma(s, 1);
        s->set_lenc(s, 1);

        /* Direct OV3660 SDE saturation boost (must run AFTER set_contrast/set_saturation):
         * esp32-camera's ov3660_settings.h initializes SATU=0x40 (1.0x) and SATV=0x2c (0.69x),
         * leaving V-channel (red/green) chroma attenuated by 31% even at max CMX saturation. */
        if (s->id.PID == OV3660_PID && s->get_reg && s->set_reg) {
            int r5001 = s->get_reg(s, 0x5001, 0xFF);
            int r5580 = s->get_reg(s, 0x5580, 0xFF);
            int r5588 = s->get_reg(s, 0x5588, 0xFF);
            if (r5001 >= 0) s->set_reg(s, 0x5001, 0xFF, r5001 | 0x80);   /* Enable SDE */
            if (r5580 >= 0) s->set_reg(s, 0x5580, 0xFF, r5580 | 0x06);   /* Enable SDE sat + contrast */
            if (r5588 >= 0) s->set_reg(s, 0x5588, 0xFF, r5588 & ~0x40);  /* Manual UV saturation */
            s->set_reg(s, 0x5583, 0xFF, 0x58);                           /* SATU: 0x40 (1.0x) -> 0x58 (1.38x) */
            s->set_reg(s, 0x5584, 0xFF, 0x48);                           /* SATV: 0x2c (0.69x) -> 0x48 (1.13x; avoids magenta boost) */
            ESP_LOGI(TAG, "OV3660 SDE regs: 0x5001=0x%02x 0x5580=0x%02x 0x5588=0x%02x SATU=0x%02x SATV=0x%02x",
                     s->get_reg(s, 0x5001, 0xFF), s->get_reg(s, 0x5580, 0xFF),
                     s->get_reg(s, 0x5588, 0xFF), s->get_reg(s, 0x5583, 0xFF),
                     s->get_reg(s, 0x5584, 0xFF));
        }
    }
    /* Discard 3 warmup frames so AWB/AEC settle before the first shot */
    for (int i = 0; i < 3; i++) {
        camera_fb_t *w = esp_camera_fb_get();
        if (w) esp_camera_fb_return(w);
        vTaskDelay(pdMS_TO_TICKS(150));
    }
    ESP_LOGI(TAG, "OV3660 initialized: QXGA 2048x1536 JPEG Q=%u | WB=%d sat=%d con=%d ae=%d | FEC RS(%d,%d)",
             (unsigned)jpeg_quality, CONFIG_STILL_WB_MODE, CONFIG_STILL_SATURATION,
             CONFIG_STILL_CONTRAST, CONFIG_STILL_AE_LEVEL, CONFIG_STILL_FEC_K, CONFIG_STILL_FEC_M);
    return ESP_OK;
}

static bool still_tx_ota_get_peer(uint8_t out_mac[6]) {
    memcpy(out_mac, s_rx_mac, 6);
    return true;
}

static void still_tx_ota_restore_peer_rate(void) {
    int r = atomic_load_explicit(&s_still_tx_rung, memory_order_acquire);
    if (r >= 0 && r < RATE_CTRL_LADDER_LEN) {
        set_peer_rate_only(s_rx_mac, s_phy_ladder[r].mode, s_phy_ladder[r].rate);
    }
}

static uint8_t still_current_channel(void) {
    uint8_t ch = STILL_RENDEZVOUS_CH;
    wifi_second_chan_t sec = WIFI_SECOND_CHAN_NONE;
    if (esp_wifi_get_channel(&ch, &sec) == ESP_OK && ch >= 1U && ch <= 13U) {
        return ch;
    }
    return STILL_RENDEZVOUS_CH;
}

static void still_tx_service_rcfg(void) {
    if (!s_still_tx_rcfg_req_pending || ota_service_is_busy()) return;
    uint8_t rsrc[6];
    uint8_t rbuf[sizeof(remote_cfg_auth_req_t)];
    int rlen = 0;
    bool has_r = false;
    portENTER_CRITICAL(&s_still_tx_rcfg_mux);
    if (s_still_tx_rcfg_req_pending) {
        memcpy(rsrc, s_still_tx_rcfg_req_src, 6);
        memcpy(rbuf, s_still_tx_rcfg_req_buf, sizeof(rbuf));
        rlen = s_still_tx_rcfg_req_len;
        s_still_tx_rcfg_req_pending = false;
        has_r = true;
    }
    portEXIT_CRITICAL(&s_still_tx_rcfg_mux);
    if (!has_r) return;

    remote_cfg_req_t req;
    uint64_t req_nonce = 0U;
    if (!remote_cfg_decode_req_ex(rbuf, (size_t)rlen, &s_still_tx_rcfg_auth, &req, &req_nonce) ||
        !remote_cfg_peer_mac_allowed(rsrc, s_rx_mac, true)) {
        return;
    }
    remote_cfg_status_t st = REMOTE_CFG_STATUS_OK;
    bool will_reboot = false;
    bool will_sleep_now = false;
    uint16_t sleep_now_arg = 0U;
    if (req.op == (uint8_t)REMOTE_CFG_OP_SET_CHAN) {
        if (rt_cfg_save_fixed_ch((uint8_t)req.arg0) == ESP_OK) {
            will_reboot = true;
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
        } else {
            st = REMOTE_CFG_STATUS_ERR_NVS;
        }
#else
        st = REMOTE_CFG_STATUS_ERR_UNSUP;
#endif
    } else if (req.op == (uint8_t)REMOTE_CFG_OP_REBOOT) {
        will_reboot = true;
    } else if (req.op == (uint8_t)REMOTE_CFG_OP_SLEEP_NOW) {
        will_sleep_now = true;
        sleep_now_arg = req.arg0;
    } else if (req.op != (uint8_t)REMOTE_CFG_OP_SHOW) {
        st = REMOTE_CFG_STATUS_ERR_UNSUP;
    }

    bool ch_nvs = false;
    uint8_t next_ch = rt_cfg_load_fixed_ch((uint8_t)CONFIG_FIXED_CHANNEL, &ch_nvs);
    remote_cfg_ack_t ack;
    memset(&ack, 0, sizeof(ack));
    ack.op            = req.op;
    ack.status        = (uint8_t)st;
    ack.seq           = req.seq;
    ack.active_ch     = still_current_channel();
    ack.next_fixed_ch = next_ch;
    ack.active_role   = (uint8_t)RT_CFG_ROLE_TX;
    ack.next_role     = (uint8_t)RT_CFG_ROLE_TX;
    ack.will_reboot   = will_reboot ? 1U : 0U;
    ack.flags         = (uint8_t)((ch_nvs ? REMOTE_CFG_FLAG_CH_NVS : 0U) | REMOTE_CFG_FLAG_PEER_SET);
    memcpy(ack.peer_mac, s_rx_mac, 6);
    ack.uptime_ms     = (uint32_t)(esp_timer_get_time() / 1000LL);

    uint8_t awire[sizeof(remote_cfg_auth_ack_t)];
    size_t alen = (s_still_tx_rcfg_auth.enabled && req_nonce != 0U)
        ? remote_cfg_encode_auth_ack(awire, sizeof(awire), &ack, req_nonce, s_still_tx_rcfg_auth.psk)
        : remote_cfg_encode_ack(awire, sizeof(awire), &ack);
    if (alen > 0U) {
        add_or_update_peer(rsrc, still_current_channel(), WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
        (void)espnow_mega_send(rsrc, awire, alen);
        vTaskDelay(pdMS_TO_TICKS(25));
        still_tx_ota_restore_peer_rate();
    }
    if (will_reboot && st == REMOTE_CFG_STATUS_OK) {
        ESP_LOGI(TAG, "Still TX remote cfg: rebooting to apply...");
        vTaskDelay(pdMS_TO_TICKS(250));
        esp_restart();
    }
    if (will_sleep_now && st == REMOTE_CFG_STATUS_OK) {
        uint16_t saved_s = rt_cfg_load_idle_sleep(IDLE_SLEEP_TIMEOUT_DEFAULT_S, NULL);
        uint32_t sec = idle_sleep_resolve_now_sec(sleep_now_arg, saved_s);
        ESP_LOGI(TAG, "Still TX remote cfg: entering immediate deep sleep for %lus after ACK...", (unsigned long)sec);
        vTaskDelay(pdMS_TO_TICKS(150));
        idle_sleep_enter_deep_sleep(sec, -1);
    }
}

static esp_err_t still_tx_remote_cfg_cmd(uint8_t op, uint16_t arg0) {
    uint32_t seq = s_still_tx_rcfg_seq++;
    if (s_still_tx_rcfg_seq == 0U) s_still_tx_rcfg_seq = 1U;
    uint8_t wire[sizeof(remote_cfg_auth_req_t)];
    size_t wire_len;
    if (s_still_tx_rcfg_auth.enabled) {
        uint64_t nonce = mega_auth_next_nonce(&s_still_tx_rcfg_auth);
        s_still_tx_rcfg_exp_nonce = nonce;
        wire_len = remote_cfg_encode_auth_req(wire, sizeof(wire), (remote_cfg_op_t)op, arg0, seq,
                                              nonce, s_still_tx_rcfg_auth.psk);
    } else {
        s_still_tx_rcfg_exp_nonce = 0U;
        wire_len = remote_cfg_encode_req(wire, sizeof(wire), (remote_cfg_op_t)op, arg0, seq);
    }
    if (wire_len == 0U) {
        rt_cfg_console_reply_ext('E', "Remote cfg: invalid op=%u arg=%u", (unsigned)op, (unsigned)arg0);
        return ESP_ERR_INVALID_ARG;
    }

    atomic_store_explicit(&s_still_tx_rcfg_busy, true, memory_order_release);
    vTaskDelay(pdMS_TO_TICKS(30));

    uint8_t cur_ch = STILL_RENDEZVOUS_CH;
    wifi_second_chan_t cur_sec = WIFI_SECOND_CHAN_NONE;
    wifi_bandwidth_t cur_bw = WIFI_BW40;
    if (esp_wifi_get_channel(&cur_ch, &cur_sec) != ESP_OK || cur_ch < 1U || cur_ch > 13U) {
        cur_ch = STILL_RENDEZVOUS_CH;
        cur_sec = WIFI_SECOND_CHAN_BELOW;
    }
    (void)esp_wifi_get_bandwidth(WIFI_IF_STA, &cur_bw);
    add_or_update_peer(s_rx_mac, cur_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
    remote_cfg_ack_t ack;
    memset(&ack, 0, sizeof(ack));
    bool got = false;
    int primary_attempts = (cur_ch != STILL_RENDEZVOUS_CH) ? 3 : 5;
    for (int attempt = 0; attempt < primary_attempts && !got; attempt++) {
        portENTER_CRITICAL(&s_still_tx_rcfg_mux);
        s_still_tx_rcfg_got_ack = false;
        portEXIT_CRITICAL(&s_still_tx_rcfg_mux);
        (void)espnow_mega_send(s_rx_mac, wire, wire_len);
        for (int w = 0; w < 25; w++) {
            vTaskDelay(pdMS_TO_TICKS(10));
            portENTER_CRITICAL(&s_still_tx_rcfg_mux);
            if (s_still_tx_rcfg_got_ack && s_still_tx_rcfg_last_ack.seq == seq) {
                ack = s_still_tx_rcfg_last_ack;
                s_still_tx_rcfg_got_ack = false;
                got = true;
            }
            portEXIT_CRITICAL(&s_still_tx_rcfg_mux);
            if (got) break;
        }
    }
    if (remote_cfg_should_try_rendezvous(cur_ch, STILL_RENDEZVOUS_CH, got)) {
        esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW40);
        esp_wifi_set_channel(STILL_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);
        add_or_update_peer(s_rx_mac, STILL_RENDEZVOUS_CH, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
        for (int attempt = 0; attempt < 3 && !got; attempt++) {
            portENTER_CRITICAL(&s_still_tx_rcfg_mux);
            s_still_tx_rcfg_got_ack = false;
            portEXIT_CRITICAL(&s_still_tx_rcfg_mux);
            (void)espnow_mega_send(s_rx_mac, wire, wire_len);
            for (int w = 0; w < 25; w++) {
                vTaskDelay(pdMS_TO_TICKS(10));
                portENTER_CRITICAL(&s_still_tx_rcfg_mux);
                if (s_still_tx_rcfg_got_ack && s_still_tx_rcfg_last_ack.seq == seq) {
                    ack = s_still_tx_rcfg_last_ack;
                    s_still_tx_rcfg_got_ack = false;
                    got = true;
                }
                portEXIT_CRITICAL(&s_still_tx_rcfg_mux);
                if (got) break;
            }
        }
        esp_wifi_set_bandwidth(WIFI_IF_STA, cur_bw);
        esp_wifi_set_channel(cur_ch, cur_sec);
        add_or_update_peer(s_rx_mac, cur_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
    }
    still_tx_ota_restore_peer_rate();
    if (got && ack.will_reboot) {
        atomic_store_explicit(&s_still_tx_rehandshake, true, memory_order_release);
    }
    atomic_store_explicit(&s_still_tx_rcfg_busy, false, memory_order_release);
    if (!got) {
        rt_cfg_console_reply_ext('W', "Remote cfg '%s' TIMEOUT (no ACK on Ch %u%s)",
                                 remote_cfg_op_name((remote_cfg_op_t)op), (unsigned)cur_ch,
                                 (cur_ch != STILL_RENDEZVOUS_CH) ? "+ch11" : "");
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
    if (ota_service_on_rx_frame((info && info->src_addr) ? info->src_addr : s_rx_mac, data, len)) {
        return;
    }
    if (len >= (int)sizeof(remote_cfg_req_t)) {
        uint32_t rmagic = 0U;
        memcpy(&rmagic, data, sizeof(rmagic));
        if (rmagic == REMOTE_CFG_MAGIC) {
            if (data[5] == (uint8_t)REMOTE_CFG_MSG_ACK && len >= (int)sizeof(remote_cfg_ack_t)) {
                remote_cfg_ack_t ack;
                if (remote_cfg_decode_ack_ex(data, (size_t)len, &s_still_tx_rcfg_auth, s_still_tx_rcfg_exp_nonce, &ack)) {
                    portENTER_CRITICAL(&s_still_tx_rcfg_mux);
                    s_still_tx_rcfg_last_ack = ack;
                    s_still_tx_rcfg_got_ack = true;
                    portEXIT_CRITICAL(&s_still_tx_rcfg_mux);
                }
                return;
            }
            if (data[5] == (uint8_t)REMOTE_CFG_MSG_REQ) {
                portENTER_CRITICAL(&s_still_tx_rcfg_mux);
                if (!s_still_tx_rcfg_req_pending) {
                    if (info && info->src_addr) {
                        memcpy(s_still_tx_rcfg_req_src, info->src_addr, 6);
                    } else {
                        memset(s_still_tx_rcfg_req_src, 0, 6);
                    }
                    size_t copy_len = ((size_t)len > sizeof(s_still_tx_rcfg_req_buf)) ? sizeof(s_still_tx_rcfg_req_buf) : (size_t)len;
                    memcpy(s_still_tx_rcfg_req_buf, data, copy_len);
                    s_still_tx_rcfg_req_len = (int)copy_len;
                    s_still_tx_rcfg_req_pending = true;
                }
                portEXIT_CRITICAL(&s_still_tx_rcfg_mux);
                return;
            }
        }
    }
    if (len < (int)sizeof(still_ctrl_pkt_t)) return;
    const still_ctrl_pkt_t *cp = (const still_ctrl_pkt_t *)data;
    if (cp->magic != STILL_CTRL_MAGIC) return;
    if (cp->msg_type == STILL_MSG_START) {
        memcpy(&s_start_pkt, cp, sizeof(s_start_pkt));
        s_got_start = true;
    } else if (cp->msg_type == STILL_MSG_PHOTO_ACK) {
        portENTER_CRITICAL(&s_tx_ack_mux);
        if (cp->photo_id == (uint16_t)s_cur_photo_id) {
            memcpy(&s_ack_pkt, cp, sizeof(s_ack_pkt));
            s_got_photo_ack = true;
        }
        portEXIT_CRITICAL(&s_tx_ack_mux);
    } else if (cp->msg_type == STILL_MSG_STOP) {
        memcpy(&s_stop_pkt, cp, sizeof(s_stop_pkt));
        s_got_stop = true;
    }
}

static void tx_send_cb(const esp_now_send_info_t *tx_info, esp_now_send_status_t status) {
    (void)tx_info;
    if (ota_service_is_busy() || atomic_load_explicit(&s_still_tx_rcfg_busy, memory_order_acquire)) {
        return;
    }
    if (status == ESP_NOW_SEND_SUCCESS) {
        atomic_fetch_add_explicit(&s_cb_ok, 1, memory_order_relaxed);
        int off = atomic_load_explicit(&s_olla_cdb, memory_order_relaxed);
        if (off < 400) atomic_fetch_add_explicit(&s_olla_cdb, 1, memory_order_relaxed);
    } else {
        atomic_fetch_add_explicit(&s_cb_fail, 1, memory_order_relaxed);
        int off = atomic_load_explicit(&s_olla_cdb, memory_order_relaxed);
        int next = off - 19;
        if (next < -600) next = -600;
        atomic_store_explicit(&s_olla_cdb, next, memory_order_relaxed);
    }
    int cur = atomic_fetch_sub_explicit(&s_inflight, 1, memory_order_acq_rel) - 1;
    if (cur <= s_low_wm && atomic_exchange_explicit(&s_waiting, false, memory_order_acq_rel)) {
        xTaskNotifyGive(s_tx_task);
    }
}

static bool still_tx_preempted(void) {
    return ota_service_is_busy() ||
           atomic_load_explicit(&s_still_tx_rcfg_busy, memory_order_acquire) ||
           s_still_tx_rcfg_req_pending;
}

static bool send_paced_packet(const uint8_t *pkt, size_t pkt_len, int high_wm,
                              int64_t *next_pace_us, uint32_t pace_us, int64_t deadline_us) {
    int64_t now = esp_timer_get_time();
    if (now > deadline_us || s_got_stop || still_tx_preempted()) return false;

    if (pace_us > 0 && now < *next_pace_us) {
        int64_t wait_us = *next_pace_us - now;
        if (wait_us > 1500) {
            vTaskDelay(pdMS_TO_TICKS((uint32_t)(wait_us / 1000)));
        } else if (wait_us > 20) {
            esp_rom_delay_us((uint32_t)wait_us);
        }
        if (esp_timer_get_time() > deadline_us || s_got_stop || still_tx_preempted()) return false;
    }

    while (atomic_load_explicit(&s_inflight, memory_order_acquire) >= high_wm) {
        if (esp_timer_get_time() > deadline_us || s_got_stop || still_tx_preempted()) return false;
        atomic_store_explicit(&s_waiting, true, memory_order_release);
        if (atomic_load_explicit(&s_inflight, memory_order_acquire) > s_low_wm) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
        }
        atomic_store_explicit(&s_waiting, false, memory_order_release);
    }

    while (1) {
        if (esp_timer_get_time() > deadline_us || s_got_stop || still_tx_preempted()) return false;

        atomic_fetch_add_explicit(&s_inflight, 1, memory_order_acq_rel);
#ifdef CONFIG_STILL_TX_BROADCAST
        esp_err_t err = espnow_mega_send(STILL_BCAST_MAC, pkt, pkt_len);
#else
        esp_err_t err = espnow_mega_send(s_rx_mac, pkt, pkt_len);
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

static void still_tx_task(void *arg) {
    (void)arg;
    s_tx_task = xTaskGetCurrentTaskHandle();
    if (!rt_cfg_load_peer_mac(CONFIG_PEER_MAC, s_rx_mac, NULL, NULL)) {
        ESP_LOGE(TAG, "Invalid peer MAC (nvs/kconfig '%s', expected AA:BB:CC:DD:EE:FF)", CONFIG_PEER_MAC);
        vTaskDelete(NULL);
        return;
    }

    ESP_ERROR_CHECK(init_xiao_s3_camera((uint8_t)CONFIG_STILL_JPEG_QUALITY));

    uint8_t max_fec_m = (uint8_t)CONFIG_STILL_FEC_M;
    uint8_t max_fec_d = (uint8_t)CONFIG_STILL_FEC_INTERLEAVE;
#ifdef CONFIG_STILL_FEC_ADAPTIVE
    const bool adaptive_fec = true;
#else
    const bool adaptive_fec = false;
#endif
    if (max_fec_m > FEC_RS_MAX_M) max_fec_m = FEC_RS_MAX_M;
    if (max_fec_d < 1) max_fec_d = 1;
    if (max_fec_d > 2) max_fec_d = 2;

    uint8_t *pkt = malloc(STILL_ESPNOW_MAX_DATA_LEN_V2);
    uint8_t *pad_tail = malloc(STILL_CHUNK_PAYLOAD_MAX);
    uint8_t *fec_p_pool = NULL;
    if (!pkt || !pad_tail) {
        ESP_LOGE(TAG, "TX buffer OOM");
        free(pkt);
        free(pad_tail);
        vTaskDelete(NULL);
        return;
    }
    if (max_fec_m > 0) {
        fec_p_pool = malloc((size_t)max_fec_d * max_fec_m * STILL_CHUNK_PAYLOAD_MAX);
        if (!fec_p_pool && max_fec_d > 1) {
            ESP_LOGW(TAG, "TX FEC interleave D=%u OOM -> degrading to D=1", (unsigned)max_fec_d);
            max_fec_d = 1;
            fec_p_pool = malloc((size_t)max_fec_m * STILL_CHUNK_PAYLOAD_MAX);
        }
        if (!fec_p_pool) {
            ESP_LOGW(TAG, "TX FEC pool OOM -> degrading to FEC-off (M=0)");
            max_fec_m = 0;
            max_fec_d = 1;
        }
    }

    bool ch_from_nvs = false;
    uint8_t fixed_ch = rt_cfg_load_fixed_ch((uint8_t)CONFIG_FIXED_CHANNEL, &ch_from_nvs);
    char ch_s[8];
    ESP_LOGI(TAG, "Still TX runtime channel config: %s (src=%s, kconfig=%d; console: 'chan <1..13|auto|reset>', 'reboot')",
             rt_cfg_format_ch(fixed_ch, ch_s, sizeof(ch_s)),
             ch_from_nvs ? "nvs" : "kconfig", CONFIG_FIXED_CHANNEL);
    (void)rt_cfg_init_auth_from_kconfig(&s_still_tx_rcfg_auth);
    rt_cfg_console_set_remote_hook(still_tx_remote_cfg_cmd);
    rt_cfg_console_start((uint8_t)CONFIG_FIXED_CHANNEL, fixed_ch);
    ota_service_cfg_t ota_cfg = {
        .get_peer_mac      = still_tx_ota_get_peer,
        .get_channel       = NULL,
        .on_activity       = NULL,
        .restore_peer_rate = still_tx_ota_restore_peer_rate,
        .enable_rx         = true,
        .enable_tx         = true,
    };
    ota_service_start(&ota_cfg);

    while (1) {
    uint16_t tx_scores[CHAN_SELECT_NUM_CANDS] = {0};
    if (fixed_ch == 0U) {
        scan_channel_scores(tx_scores);
    }

    /* 1. Rendezvous on Ch 11: send STILL_MSG_READY until C6 RX sends STILL_MSG_START */
    atomic_store_explicit(&s_still_tx_rung, -1, memory_order_release);
    atomic_store_explicit(&s_still_tx_rehandshake, false, memory_order_release);
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW40);
    esp_wifi_set_channel(STILL_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);
    int8_t hello_pwr = 72; /* 18.0 dBm */
    esp_wifi_set_max_tx_power(hello_pwr);
    add_or_update_peer(s_rx_mac, STILL_RENDEZVOUS_CH, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);

    still_ctrl_pkt_t ready = {
        .magic       = STILL_CTRL_MAGIC,
        .msg_type    = STILL_MSG_READY,
        .primary_ch  = fixed_ch,
        .tx_pwr_qdbm = hello_pwr,
    };
    memcpy(ready.ch_scores, tx_scores, sizeof(tx_scores));

    char rx_mac_s[18];
    rt_cfg_format_mac(s_rx_mac, rx_mac_s);
    ESP_LOGI(TAG, "Waiting for START signal from C6 RX (%s) on Ch %d...",
             rx_mac_s, STILL_RENDEZVOUS_CH);
    s_got_start = false;
    s_got_stop = false;
    while (!s_got_start) {
        still_tx_service_rcfg();
        if (!ota_service_is_busy() && !atomic_load_explicit(&s_still_tx_rcfg_busy, memory_order_acquire)) {
            espnow_mega_send(s_rx_mac, (const uint8_t *)&ready, sizeof(ready));
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    while (ota_service_is_busy()) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    /* 2. Apply START parameters & hop to agreed operating channel */
    still_ctrl_pkt_t start = s_start_pkt;
    uint16_t interval_sec = start.interval_sec ? start.interval_sec : (uint16_t)CONFIG_STILL_INTERVAL_SEC;
    uint16_t duration_sec = start.duration_sec ? start.duration_sec : (uint16_t)CONFIG_STILL_DURATION_SEC;
    if (start.jpeg_quality >= 8 && start.jpeg_quality <= 30) {
        sensor_t *s = esp_camera_sensor_get();
        if (s) s->set_quality(s, start.jpeg_quality);
    }

    bool allow_ht40 = (start.agreed_bw == WIFI_BW40);
    rate_ctrl_state_t rc;
    rate_ctrl_init(&rc, start.agreed_rung, allow_ht40);
    tx_tpc_state_t tx_tpc;
    tx_tpc_init(&tx_tpc, TX_TPC_DEFAULT_MAX_QDBM, TX_TPC_DEFAULT_ENABLED);
    int8_t tx_pwr = (start.primary_ch == STILL_RENDEZVOUS_CH)
        ? tx_tpc_sync_target(&tx_tpc, start.tx_pwr_qdbm, start.measured_rssi, NULL)
        : tx_tpc_current(&tx_tpc);
    int base_snr = (int)start.measured_rssi - (int)(start.noise_floor ? start.noise_floor : -95);
    atomic_store(&s_olla_cdb, 0);

    ESP_LOGI(TAG, "START received! session=%lu | Ch %u (%s) | Rate=%s | TX=%.1fdBm | interval=%us duration=%us",
             (unsigned long)start.session_id, start.primary_ch,
             g_rate_ladder_meta[rc.rung].is_ht40 ? "HT40" : "HT20",
             g_rate_ladder_meta[rc.rung].name, tx_pwr / 4.0f,
             (unsigned)interval_sec, (unsigned)duration_sec);

    vTaskDelay(pdMS_TO_TICKS(45));
    uint8_t cur_ch = start.primary_ch;
    wifi_bandwidth_t cur_bw = g_rate_ladder_meta[rc.rung].is_ht40 ? WIFI_BW40 : WIFI_BW20;
    wifi_second_chan_t cur_sec = (cur_bw == WIFI_BW40) ? (wifi_second_chan_t)start.second_ch : WIFI_SECOND_CHAN_NONE;
    esp_wifi_set_bandwidth(WIFI_IF_STA, cur_bw);
    esp_wifi_set_channel(cur_ch, cur_sec);
    if (cur_ch == STILL_RENDEZVOUS_CH) {
        tx_tpc_apply_target(&tx_tpc, start.tx_pwr_qdbm, start.measured_rssi, TAG, "TX");
    } else {
        tx_tpc_apply_reset(&tx_tpc, TAG, "TX");
    }
    tx_pwr = tx_tpc_current(&tx_tpc);
    atomic_store_explicit(&s_still_tx_rung, rc.rung, memory_order_release);
    add_or_update_peer(s_rx_mac, cur_ch, s_phy_ladder[rc.rung].mode, s_phy_ladder[rc.rung].rate);
#ifdef CONFIG_STILL_TX_BROADCAST
    add_or_update_peer(STILL_BCAST_MAC, cur_ch, s_phy_ladder[rc.rung].mode, s_phy_ladder[rc.rung].rate);
    ESP_LOGI(TAG, "TX photo mode: BROADCAST + FEC (no 802.11 ACK/retry overhead)");
#endif

    chan_retreat_state_t ch_retreat;
#if defined(CONFIG_STILL_CHAN_RETREAT)
    const bool retreat_en = (fixed_ch == 0U);
#else
    const bool retreat_en = false;
#endif
    uint16_t start_scores[CHAN_SELECT_NUM_CANDS];
    memcpy(start_scores, start.ch_scores, sizeof(start_scores));
    chan_retreat_init(&ch_retreat, tx_scores, start_scores, cur_ch, (chan_sec_t)cur_sec,
                      allow_ht40, retreat_en, 2U, 2U);

    /* 3. Capture & send 2048x1536 JPEG every interval_sec until STILL_MSG_STOP */
    int64_t session_start_us = esp_timer_get_time();
    uint32_t photo_id = 0;
    uint32_t ok_photos = 0;
    uint32_t fail_photos = 0;
    uint32_t consec_no_ack = 0;
    bool rehandshake = false;
    fec_adapt_state_t fec_st;
    fec_adapt_init(&fec_st, (uint8_t)CONFIG_STILL_FEC_K, max_fec_m, max_fec_d, adaptive_fec);
    if (adaptive_fec && max_fec_m >= 3) {
        /* 30s photo interval has ample airtime: start at Level 2 RS(8,3) D=2 (6-pkt burst tolerance) */
        fec_adapt_set_level(&fec_st, 2);
    }
    int pre_probe_olla = 0;

    while (!s_got_stop) {
        int64_t due_us = still_session_next_capture_us(session_start_us, photo_id, interval_sec);
        bool ota_was_active = false;
        while (!s_got_stop && (esp_timer_get_time() < due_us || still_tx_preempted())) {
            still_tx_service_rcfg();
            if (ota_service_is_busy()) {
                ota_was_active = true;
            } else if (ota_was_active || atomic_load_explicit(&s_still_tx_rehandshake, memory_order_acquire)) {
                /* Peer rebooted after wireless OTA or remote_cfg -> re-handshake on Ch 11 immediately */
                rehandshake = true;
                break;
            }
            /* Safety fallback: stop if RX STOP packet was lost past duration + 30s (inhibited during OTA) */
            if (!ota_service_is_busy() &&
                still_session_should_stop(session_start_us, esp_timer_get_time(), (uint16_t)(duration_sec + 30U))) {
                ESP_LOGW(TAG, "Safety timeout reached without STOP packet -> ending session");
                s_got_stop = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        if (s_got_stop || rehandshake) break;
        if (ota_was_active || atomic_load_explicit(&s_still_tx_rehandshake, memory_order_acquire)) {
            rehandshake = true;
            break;
        }

        /* Flush both buffered PSRAM frames (fb_count=2) then capture fresh QXGA JPEG */
        for (int f = 0; f < 2; f++) {
            camera_fb_t *stale = esp_camera_fb_get();
            if (stale) esp_camera_fb_return(stale);
        }
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            ESP_LOGE(TAG, "PHOTO #%lu FAIL: camera capture returned NULL", (unsigned long)photo_id);
            fail_photos++;
            photo_id++;
            continue;
        }

        int64_t tx_start_us = esp_timer_get_time();
        if (fb->len == 0 || fb->len > STILL_MAX_PHOTO_BYTES) {
            ESP_LOGE(TAG, "PHOTO #%lu FAIL: size=%u B exceeds STILL_MAX_PHOTO_BYTES=%u B (raise CONFIG_STILL_JPEG_QUALITY)",
                     (unsigned long)photo_id, (unsigned)fb->len, (unsigned)STILL_MAX_PHOTO_BYTES);
            esp_camera_fb_return(fb);
            fail_photos++;
            photo_id++;
            continue;
        }

        int high_wm = 16, low_wm = 6;
#ifdef CONFIG_STILL_TX_BROADCAST
        vid_pacing_bcast_watermarks(rc.rung, VID_PACING_BCAST_DEFAULT_HIGH_WM, &high_wm, &low_wm);
#else
        rate_ctrl_watermarks(rc.rung, &high_wm, &low_wm);
#endif
        s_low_wm = low_wm;
        atomic_store(&s_inflight, 0);
        atomic_store(&s_waiting, false);
        atomic_store(&s_cb_ok, 0);
        atomic_store(&s_cb_fail, 0);
        /* Arm PHOTO_ACK state BEFORE chunk 0 so an early ACK sent by RX as soon as
         * data chunks complete (while TX is still finishing RS parity) is preserved. */
        portENTER_CRITICAL(&s_tx_ack_mux);
        s_cur_photo_id = photo_id;
        s_got_photo_ack = false;
        memset(&s_ack_pkt, 0, sizeof(s_ack_pkt));
        portEXIT_CRITICAL(&s_tx_ack_mux);
        ulTaskNotifyTake(pdTRUE, 0);

        uint16_t total_chunks = (uint16_t)((fb->len + STILL_CHUNK_PAYLOAD_MAX - 1U) / STILL_CHUNK_PAYLOAD_MAX);
        uint32_t tx_ts_ms = (uint32_t)(tx_start_us / 1000LL);
        int64_t deadline_us = tx_start_us + ((int64_t)CONFIG_STILL_PHOTO_DEADLINE_MS * 1000LL);
#ifdef CONFIG_STILL_TX_BROADCAST
        uint32_t pace_us = vid_pacing_compute_bcast_us(
            rc.rung, 0.0f, VID_PACING_BCAST_DEFAULT_US, g_rate_ladder_meta[rc.rung].pkt_us);
#else
#ifdef CONFIG_STILL_TX_PACING_ADAPTIVE
        const bool adaptive_pace = true;
#else
        const bool adaptive_pace = false;
#endif
        uint32_t pace_us = vid_pacing_compute_us(rc.rung, 0.0f, adaptive_pace, g_rate_ladder_meta[rc.rung].pkt_us);
#endif
        int64_t next_pace_us = tx_start_us;
        bool aborted = false;

        uint8_t fec_k = fec_st.fec_k;
        uint8_t fec_m = fec_st.fec_m;
        uint8_t grp_d = (fec_m > 0 && fec_st.interleave >= 2 && max_fec_d >= 2) ? 2 : 1;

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
                    size_t off = (size_t)ci * STILL_CHUNK_PAYLOAD_MAX;
                    size_t clen = fb->len - off;
                    if (clen > STILL_CHUNK_PAYLOAD_MAX) clen = STILL_CHUNK_PAYLOAD_MAX;
                    if (clen < STILL_CHUNK_PAYLOAD_MAX) {
                        memcpy(pad_tail, fb->buf + off, clen);
                        memset(pad_tail + clen, 0, STILL_CHUNK_PAYLOAD_MAX - clen);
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
                    size_t off = (size_t)ci * STILL_CHUNK_PAYLOAD_MAX;
                    size_t clen = fb->len - off;
                    if (clen > STILL_CHUNK_PAYLOAD_MAX) clen = STILL_CHUNK_PAYLOAD_MAX;

                    still_chunk_hdr_t *h = (still_chunk_hdr_t *)pkt;
                    h->magic        = STILL_CHUNK_MAGIC;
                    h->photo_id     = photo_id;
                    h->frame_len    = fb->len;
                    h->tx_ts_ms     = tx_ts_ms;
                    h->chunk_idx    = ci;
                    h->total_chunks = total_chunks;
                    h->fec_k        = (fec_m > 0) ? fec_k : 0;
                    h->fec_m        = fec_m;
                    h->flags        = 0;
                    h->reserved     = 0;
                    memcpy(pkt + sizeof(still_chunk_hdr_t), fb->buf + off, clen);

                    if (!send_paced_packet(pkt, sizeof(still_chunk_hdr_t) + clen,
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
                        p_out[pi] = fec_p_pool + (((size_t)g * max_fec_m + pi) * STILL_CHUNK_PAYLOAD_MAX);
                    }
                    fec_rs_encode(blk_ptrs[g], blk_len[g], fec_m, STILL_CHUNK_PAYLOAD_MAX, p_out);
                }
                for (uint8_t pi = 0; pi < fec_m && !aborted; pi++) {
                    for (uint8_t g = 0; g < n_blks && !aborted; g++) {
                        uint16_t bid = (uint16_t)(block_id + g);
                        const uint8_t *p_src = fec_p_pool + (((size_t)g * max_fec_m + pi) * STILL_CHUNK_PAYLOAD_MAX);
                        still_chunk_hdr_t *h = (still_chunk_hdr_t *)pkt;
                        h->magic        = STILL_CHUNK_MAGIC;
                        h->photo_id     = photo_id;
                        h->frame_len    = fb->len;
                        h->tx_ts_ms     = tx_ts_ms;
                        h->chunk_idx    = (uint16_t)((bid << 2) | (pi & 0x3U));
                        h->total_chunks = total_chunks;
                        h->fec_k        = fec_k;
                        h->fec_m        = fec_m;
                        h->flags        = (uint8_t)(STILL_FLAG_PARITY | STILL_FLAG_RS4 | ((pi == 1) ? STILL_FLAG_PARITY_P1 : 0));
                        h->reserved     = 0;
                        memcpy(pkt + sizeof(still_chunk_hdr_t), p_src, STILL_CHUNK_PAYLOAD_MAX);

                        if (!send_paced_packet(pkt, sizeof(still_chunk_hdr_t) + STILL_CHUNK_PAYLOAD_MAX,
                                               high_wm, &next_pace_us, pace_us, deadline_us)) {
                            aborted = true;
                            break;
                        }
                    }
                }
            }

            block_id = (uint16_t)(block_id + n_blks);
        }

        if (aborted && still_tx_preempted()) {
            /* Preempted mid-photo by OTA or remote_cfg: immediately yield radio without polluting rate_ctrl */
            esp_camera_fb_return(fb);
            atomic_store(&s_inflight, 0);
            bool mid_ota = false;
            while (still_tx_preempted()) {
                if (ota_service_is_busy()) mid_ota = true;
                still_tx_service_rcfg();
                vTaskDelay(pdMS_TO_TICKS(50));
            }
            if (mid_ota || atomic_load_explicit(&s_still_tx_rehandshake, memory_order_acquire)) {
                rehandshake = true;
                break;
            }
            still_tx_ota_restore_peer_rate();
            continue;
        }

        /* Drain remaining inflight TX callbacks */
        int64_t drain_end = esp_timer_get_time() + 500000LL;
        while (atomic_load_explicit(&s_inflight, memory_order_acquire) > 0 &&
               !still_tx_preempted() &&
               esp_timer_get_time() < drain_end) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }

        size_t photo_len = fb->len;
        esp_camera_fb_return(fb);
        if (still_tx_preempted()) {
            atomic_store(&s_inflight, 0);
            bool mid_ota = false;
            while (still_tx_preempted()) {
                if (ota_service_is_busy()) mid_ota = true;
                still_tx_service_rcfg();
                vTaskDelay(pdMS_TO_TICKS(50));
            }
            if (mid_ota || atomic_load_explicit(&s_still_tx_rehandshake, memory_order_acquire)) {
                rehandshake = true;
                break;
            }
            still_tx_ota_restore_peer_rate();
            continue;
        }

        uint32_t tx_ok = atomic_load(&s_cb_ok);
        uint32_t tx_fail = atomic_load(&s_cb_fail);
        uint32_t tx_elapsed_ms = (uint32_t)((esp_timer_get_time() - tx_start_us) / 1000LL);
        if (tx_elapsed_ms == 0) tx_elapsed_ms = 1;

        /* Notify RX end-of-photo if early PHOTO_ACK has not already arrived, then wait up to 800 ms */
        still_ctrl_pkt_t done = {
            .magic       = STILL_CTRL_MAGIC,
            .msg_type    = STILL_MSG_PHOTO_DONE,
            .session_id  = start.session_id,
            .photo_id    = (uint16_t)photo_id,
            .frame_len   = (uint32_t)photo_len,
            .elapsed_ms  = tx_elapsed_ms,
            .metric_ok   = (uint16_t)tx_ok,
            .metric_fail = (uint16_t)tx_fail,
        };
        for (int rep = 0; rep < 3 && !s_got_photo_ack; rep++) {
            espnow_mega_send(s_rx_mac, (const uint8_t *)&done, sizeof(done));
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        int64_t ack_wait_end = esp_timer_get_time() + 800000LL;
        int64_t next_done_retry_us = esp_timer_get_time() + 200000LL;
        while (!s_got_photo_ack && !s_got_stop && esp_timer_get_time() < ack_wait_end) {
            int64_t now_w = esp_timer_get_time();
            if (now_w >= next_done_retry_us) {
                espnow_mega_send(s_rx_mac, (const uint8_t *)&done, sizeof(done));
                next_done_retry_us = now_w + 200000LL;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }

        still_ctrl_pkt_t ack_copy = {0};
        bool got_ack = false;
        portENTER_CRITICAL(&s_tx_ack_mux);
        got_ack = s_got_photo_ack;
        if (got_ack) {
            ack_copy = s_ack_pkt;
        }
        portEXIT_CRITICAL(&s_tx_ack_mux);
        got_ack = still_tx_photo_ack_matches(got_ack, &ack_copy, photo_id);

#ifdef CONFIG_STILL_TX_BROADCAST
        float per_pct = 100.0f;
        if (got_ack) {
            uint32_t rx_tot = (uint32_t)ack_copy.metric_ok + (uint32_t)ack_copy.metric_fail;
            per_pct = (rx_tot > 0) ? (100.0f * (float)ack_copy.metric_fail / (float)rx_tot) : 0.0f;
        }
#else
        uint32_t tot_pkts = tx_ok + tx_fail;
        float per_pct = (tot_pkts > 0) ? (100.0f * (float)tx_fail / (float)tot_pkts) : 100.0f;
#endif
        float mbps = ((float)photo_len * 8.0f) / ((float)tx_elapsed_ms * 1000.0f);
#ifdef CONFIG_STILL_TX_BROADCAST
        if (per_pct > 0.0f) {
            float keep = 1.0f - (per_pct / 100.0f);
            mbps *= (keep > 0.0f) ? keep : 0.0f;
        }
#endif

        bool rx_ok = got_ack && (ack_copy.status == STILL_STATUS_OK);
        if (rx_ok) {
            ok_photos++;
        } else {
            fail_photos++;
        }

        if (got_ack) {
            tx_tpc_apply_target(&tx_tpc, ack_copy.tx_pwr_qdbm, ack_copy.measured_rssi, TAG, "TX");
            tx_pwr = tx_tpc_current(&tx_tpc);
            int8_t sm_rssi = tx_tpc.rssi_valid ? tx_tpc_smoothed_rssi(&tx_tpc) : ack_copy.measured_rssi;
            base_snr = (int)sm_rssi - (int)(ack_copy.noise_floor ? ack_copy.noise_floor : -95);
        }

        /* Adapt rate_ctrl rung between photos with link_obs CCA/RETRY hints & cap_snr_equiv */
        int prev_rung = rc.rung;
        int eff_snr = base_snr + (atomic_load(&s_olla_cdb) / 100);
        float rc_gp_mbps = (photo_len >= 16384U && tx_elapsed_ms >= 5U) ? mbps : 0.0f;
        uint32_t hw_rty = 0U, hw_cnt = 0U;
        hw_debug_stats_peek_tx_retry(&hw_rty, &hw_cnt);
        uint64_t photo_air_us = (rc_gp_mbps > 0.0f) ? ((uint64_t)tx_elapsed_ms * 1000ULL) : 0ULL;
        link_obs_t obs = link_obs_compute(prev_rung, tx_ok, tx_fail, photo_air_us, per_pct,
                                          0U, 0U, 0U, hw_rty, hw_cnt);
        int cap_snr_equiv = rate_ctrl_equiv_max_pwr_snr(eff_snr, tx_pwr, tx_tpc.max_pwr_qdbm);
        rate_ctrl_note_retry_regime(&rc, obs.regime == LINK_OBS_RETRY);
        rate_ctrl_note_cca_regime(&rc, obs.regime == LINK_OBS_CCA);
        rate_ctrl_note_tpc_probing(&rc, tx_tpc_is_probing(&tx_tpc));
        rate_ctrl_action_t act = rate_ctrl_step_ex(&rc, eff_snr, per_pct, rc_gp_mbps,
                                                   0, 0, 0, cap_snr_equiv);
        if (act != RATE_ACT_HOLD) {
            if (act == RATE_ACT_SLOW_UP || act == RATE_ACT_BW_UP) {
                pre_probe_olla = atomic_load(&s_olla_cdb);
            } else if (rc.last_was_probe_revert) {
                atomic_store(&s_olla_cdb, pre_probe_olla);
            } else if (act == RATE_ACT_FAST_DOWN || act == RATE_ACT_BW_DOWN) {
                if (atomic_load(&s_olla_cdb) < -200) {
                    atomic_store(&s_olla_cdb, -200);
                }
            }
            if (act == RATE_ACT_BW_DOWN || act == RATE_ACT_BW_UP) {
                cur_bw = g_rate_ladder_meta[rc.rung].is_ht40 ? WIFI_BW40 : WIFI_BW20;
                cur_sec = (cur_bw == WIFI_BW40)
                    ? (wifi_second_chan_t)chan_select_ht40_secondary(cur_ch, true)
                    : WIFI_SECOND_CHAN_NONE;
                esp_wifi_set_bandwidth(WIFI_IF_STA, cur_bw);
                esp_wifi_set_channel(cur_ch, cur_sec);
            }
            atomic_store_explicit(&s_still_tx_rung, rc.rung, memory_order_release);
            set_peer_rate_only(s_rx_mac, s_phy_ladder[rc.rung].mode, s_phy_ladder[rc.rung].rate);
#ifdef CONFIG_STILL_TX_BROADCAST
            set_peer_rate_only(STILL_BCAST_MAC, s_phy_ladder[rc.rung].mode, s_phy_ladder[rc.rung].rate);
#endif
        }
        tx_tpc_note_cca_regime(&tx_tpc, obs.regime == LINK_OBS_CCA);
        tx_tpc_apply_rate_step(&tx_tpc, prev_rung, rc.rung, eff_snr, per_pct, TAG, "TX");
        tx_pwr = tx_tpc_current(&tx_tpc);

        uint16_t ack_fec_rec = got_ack ? ack_copy.fec_recovered : 0U;
        fec_adapt_update(&fec_st, per_pct, rx_ok ? 0U : 1U, ack_fec_rec, adaptive_fec);

        /* Runtime channel retreat after consecutive bad or CCA-starved photos */
        uint8_t next_ch = 0;
        chan_sec_t next_sec = CHAN_SEC_NONE;
        chan_retreat_metrics_t srm = {
            .per_pct           = per_pct,
            .unrecovered_drops = rx_ok ? 0U : 1U,
            .goodput_mbps      = (float)mbps,
            .tx_ok_pkts        = tx_ok,
            .ctrl_rtt_p50_us   = 0U,
            .ctrl_rtt_ref_us   = 0U,
            .ctrl_rtt_samples  = 0U,
            .saturated         = (photo_len >= 16384U && tx_elapsed_ms >= 5U),
        };
        if (!ota_service_is_busy() &&
            chan_retreat_update_metrics(&ch_retreat, &srm, &next_ch, &next_sec)) {
            wifi_second_chan_t next_wsec = (cur_bw == WIFI_BW40)
                ? (wifi_second_chan_t)next_sec : WIFI_SECOND_CHAN_NONE;
            still_ctrl_pkt_t sw = {
                .magic      = STILL_CTRL_MAGIC,
                .msg_type   = STILL_MSG_CH_SWITCH,
                .primary_ch = next_ch,
                .second_ch  = (uint8_t)next_wsec,
                .agreed_bw  = (uint8_t)cur_bw,
                .session_id = start.session_id,
            };
            for (int rep = 0; rep < 3; rep++) {
                espnow_mega_send(s_rx_mac, (const uint8_t *)&sw, sizeof(sw));
                vTaskDelay(pdMS_TO_TICKS(15));
            }
            vTaskDelay(pdMS_TO_TICKS(35));
            cur_ch = next_ch;
            cur_sec = next_wsec;
            esp_wifi_set_bandwidth(WIFI_IF_STA, cur_bw);
            esp_wifi_set_channel(cur_ch, cur_sec);
            atomic_store_explicit(&s_still_tx_rung, rc.rung, memory_order_release);
    add_or_update_peer(s_rx_mac, cur_ch, s_phy_ladder[rc.rung].mode, s_phy_ladder[rc.rung].rate);
#ifdef CONFIG_STILL_TX_BROADCAST
            add_or_update_peer(STILL_BCAST_MAC, cur_ch, s_phy_ladder[rc.rung].mode, s_phy_ladder[rc.rung].rate);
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

        ESP_LOGI(TAG, "PHOTO #%lu %s | size=%u B (%.1f KB) | tx=%lu ms (%.2f Mbps) | rate=%s->%s | RS(%u,%u)D%u->(%u,%u)D%u | PER=%.1f%% | fec=%u | rssi=%d dBm",
                 (unsigned long)photo_id, rx_ok ? "OK" : "FAIL",
                 (unsigned)photo_len, photo_len / 1024.0f,
                 (unsigned long)tx_elapsed_ms, mbps,
                 g_rate_ladder_meta[prev_rung].name, g_rate_ladder_meta[rc.rung].name,
                 (unsigned)fec_k, (unsigned)fec_m, (unsigned)grp_d,
                 (unsigned)fec_st.fec_k, (unsigned)fec_st.fec_m, (unsigned)fec_st.interleave,
                 per_pct, (unsigned)ack_fec_rec,
                 got_ack ? (int)ack_copy.measured_rssi : 0);

        if (got_ack) {
            consec_no_ack = 0;
        } else {
            consec_no_ack++;
        }
        bool peer_rebt = atomic_load_explicit(&s_still_tx_rehandshake, memory_order_acquire);
        if (still_tx_rehandshake_needed(false, peer_rebt, got_ack, per_pct, consec_no_ack)) {
            ESP_LOGW(TAG, "Still TX link lost (PER=%.1f%%, consec_no_ack=%lu, peer_rebt=%d) -> returning to Ch %d to re-handshake!",
                     per_pct, (unsigned long)consec_no_ack, (int)peer_rebt, STILL_RENDEZVOUS_CH);
            rehandshake = true;
            break;
        }

        photo_id++;
    }

    if (rehandshake) {
        ESP_LOGW(TAG, "Still TX re-handshaking on Rendezvous Ch %d (tx_ok=%lu tx_fail=%lu)...",
                 STILL_RENDEZVOUS_CH, (unsigned long)ok_photos, (unsigned long)fail_photos);
    } else {
        ESP_LOGI(TAG, "STOP received! Still photo session complete: tx_total=%lu tx_ok=%lu tx_fail=%lu (rx_ok=%u rx_fail=%u) -> returning to Ch %d",
                 (unsigned long)(ok_photos + fail_photos), (unsigned long)ok_photos, (unsigned long)fail_photos,
                 (unsigned)s_stop_pkt.metric_ok, (unsigned)s_stop_pkt.metric_fail, STILL_RENDEZVOUS_CH);
    }
    while (ota_service_is_busy()) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    s_got_start = false;
    s_got_stop = false;
    atomic_store_explicit(&s_still_tx_rehandshake, false, memory_order_release);
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW40);
    esp_wifi_set_channel(STILL_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);
    add_or_update_peer(s_rx_mac, STILL_RENDEZVOUS_CH, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
    atomic_store_explicit(&s_still_tx_rung, -1, memory_order_release);
    vTaskDelay(pdMS_TO_TICKS(200));
    }
}

/* ============================================================================
 * ROLE 2: USB RX CONTROLLER (ESP32-C6, sends START / 5-min STOP, USB bridge)
 * ============================================================================ */
#else

static uint8_t           *s_photo_buf   = NULL;
static still_reasm_t     *s_reasm       = NULL;
static portMUX_TYPE       s_rx_mux      = portMUX_INITIALIZER_UNLOCKED;

static uint8_t            s_tx_mac[6]   = {0};
static volatile bool      s_got_ready   = false;
static still_ctrl_pkt_t   s_ready_pkt;
static volatile bool      s_got_done          = false;
static volatile int64_t   s_done_rx_us        = 0;
static volatile int32_t   s_last_delivered_id = -1;
static still_ctrl_pkt_t   s_done_pkt;
static still_ack_cache_t  s_ack_cache;
static volatile bool      s_resend_ack        = false;
static volatile bool      s_session_up  = false;
static volatile bool      s_usb_busy    = false;
static atomic_bool        s_rx_ota_mem_paused = false;
static volatile int       s_last_rssi   = -50;
static volatile int       s_last_nf     = -95;
static volatile int64_t   s_last_pkt_us = 0;
static uint8_t            s_agreed_ch   = STILL_RENDEZVOUS_CH;
static int8_t             s_target_pwr  = 78;
static volatile bool      s_pending_sw  = false;
static uint8_t            s_sw_ch       = STILL_RENDEZVOUS_CH;
static wifi_second_chan_t s_sw_sec      = WIFI_SECOND_CHAN_NONE;
static uint8_t            s_sw_bw       = WIFI_BW20;

static tx_tpc_state_t    s_rx_tpc;
static portMUX_TYPE      s_still_rx_rcfg_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool     s_still_rx_rcfg_req_pending = false;
static uint8_t           s_still_rx_rcfg_req_src[6];
static uint8_t           s_still_rx_rcfg_req_buf[sizeof(remote_cfg_auth_req_t)];
static int               s_still_rx_rcfg_req_len = 0;
static volatile bool     s_still_rx_rcfg_got_ack = false;
static remote_cfg_ack_t  s_still_rx_rcfg_last_ack = {0};
static uint32_t          s_still_rx_rcfg_seq = 1U;
static uint64_t          s_still_rx_rcfg_exp_nonce = 0U;
static atomic_bool       s_still_rx_rcfg_busy = false;
static mega_auth_state_t s_still_rx_rcfg_auth;

static bool still_rx_ota_get_peer(uint8_t out_mac[6]) {
    uint8_t cfg_mac[6] = {0};
    uint8_t bonded_mac[6] = {0};
    bool from_nvs = false;
    bool has_cfg = rt_cfg_load_peer_mac(CONFIG_PEER_MAC, cfg_mac, NULL, &from_nvs);
    bool has_bonded = rt_cfg_load_last_peer_mac(bonded_mac, NULL);
    bool linked = (s_got_ready || s_session_up);
    return remote_cfg_resolve_rx_peer_ex(cfg_mac, has_cfg, from_nvs,
                                         s_tx_mac, linked,
                                         bonded_mac, has_bonded, out_mac);
}

static void still_rx_ota_release_buf(void) {
    atomic_store_explicit(&s_rx_ota_mem_paused, true, memory_order_release);
    vTaskDelay(pdMS_TO_TICKS(30));
    portENTER_CRITICAL(&s_rx_mux);
    if (s_reasm) {
        still_reasm_reset(s_reasm);
        s_reasm->photo_buf = NULL;
        s_reasm->photo_buf_cap = 0;
    }
    uint8_t *old = s_photo_buf;
    s_photo_buf = NULL;
    portEXIT_CRITICAL(&s_rx_mux);
    free(old);
}

static void still_rx_ota_restore_buf(void) {
    uint8_t *buf = malloc(STILL_MAX_PHOTO_BYTES);
    portENTER_CRITICAL(&s_rx_mux);
    s_photo_buf = buf;
    if (s_reasm && s_photo_buf) {
        still_reasm_init(s_reasm, s_photo_buf, STILL_MAX_PHOTO_BYTES);
    }
    portEXIT_CRITICAL(&s_rx_mux);
    if (s_photo_buf && s_reasm) {
        atomic_store_explicit(&s_rx_ota_mem_paused, false, memory_order_release);
    }
}

static uint8_t still_rx_ota_get_channel(void) {
    return s_session_up ? s_agreed_ch : STILL_RENDEZVOUS_CH;
}

static void still_rx_ota_on_activity(void) {
    s_last_pkt_us = esp_timer_get_time();
}

static void still_rx_service_rcfg(void) {
    if (!s_still_rx_rcfg_req_pending || ota_service_is_busy()) return;
    uint8_t rsrc[6];
    uint8_t rbuf[sizeof(remote_cfg_auth_req_t)];
    int rlen = 0;
    bool has_r = false;
    portENTER_CRITICAL(&s_still_rx_rcfg_mux);
    if (s_still_rx_rcfg_req_pending) {
        memcpy(rsrc, s_still_rx_rcfg_req_src, 6);
        memcpy(rbuf, s_still_rx_rcfg_req_buf, sizeof(rbuf));
        rlen = s_still_rx_rcfg_req_len;
        s_still_rx_rcfg_req_pending = false;
        has_r = true;
    }
    portEXIT_CRITICAL(&s_still_rx_rcfg_mux);
    if (!has_r) return;

    remote_cfg_req_t req;
    uint64_t req_nonce = 0U;
    uint8_t allowed_mac[6];
    bool has_allowed = still_rx_ota_get_peer(allowed_mac);
    if (!remote_cfg_decode_req_ex(rbuf, (size_t)rlen, &s_still_rx_rcfg_auth, &req, &req_nonce) ||
        !remote_cfg_peer_mac_allowed(rsrc, allowed_mac, has_allowed)) {
        return;
    }
    remote_cfg_status_t st = REMOTE_CFG_STATUS_OK;
    bool will_reboot = false;
    bool will_sleep_now = false;
    uint16_t sleep_now_arg = 0U;
    if (req.op == (uint8_t)REMOTE_CFG_OP_SET_CHAN) {
        if (rt_cfg_save_fixed_ch((uint8_t)req.arg0) == ESP_OK) {
            will_reboot = true;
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
        } else {
            st = REMOTE_CFG_STATUS_ERR_NVS;
        }
#else
        st = REMOTE_CFG_STATUS_ERR_UNSUP;
#endif
    } else if (req.op == (uint8_t)REMOTE_CFG_OP_REBOOT) {
        will_reboot = true;
    } else if (req.op == (uint8_t)REMOTE_CFG_OP_SLEEP_NOW) {
        will_sleep_now = true;
        sleep_now_arg = req.arg0;
    } else if (req.op != (uint8_t)REMOTE_CFG_OP_SHOW) {
        st = REMOTE_CFG_STATUS_ERR_UNSUP;
    }

    bool ch_nvs = false;
    uint8_t next_ch = rt_cfg_load_fixed_ch((uint8_t)CONFIG_FIXED_CHANNEL, &ch_nvs);
    remote_cfg_ack_t ack;
    memset(&ack, 0, sizeof(ack));
    ack.op            = req.op;
    ack.status        = (uint8_t)st;
    ack.seq           = req.seq;
    ack.active_ch     = still_rx_ota_get_channel();
    ack.next_fixed_ch = next_ch;
    ack.active_role   = (uint8_t)RT_CFG_ROLE_RX;
    ack.next_role     = (uint8_t)RT_CFG_ROLE_RX;
    ack.will_reboot   = will_reboot ? 1U : 0U;
    ack.flags         = (uint8_t)((ch_nvs ? REMOTE_CFG_FLAG_CH_NVS : 0U) |
                                  (has_allowed ? REMOTE_CFG_FLAG_PEER_SET : 0U));
    if (has_allowed) memcpy(ack.peer_mac, allowed_mac, 6);
    ack.uptime_ms     = (uint32_t)(esp_timer_get_time() / 1000LL);

    uint8_t awire[sizeof(remote_cfg_auth_ack_t)];
    size_t alen = (s_still_rx_rcfg_auth.enabled && req_nonce != 0U)
        ? remote_cfg_encode_auth_ack(awire, sizeof(awire), &ack, req_nonce, s_still_rx_rcfg_auth.psk)
        : remote_cfg_encode_ack(awire, sizeof(awire), &ack);
    if (alen > 0U) {
        add_or_update_peer(rsrc, still_rx_ota_get_channel(), WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
        (void)espnow_mega_send(rsrc, awire, alen);
        vTaskDelay(pdMS_TO_TICKS(25));
    }
    if (will_reboot && st == REMOTE_CFG_STATUS_OK) {
        vTaskDelay(pdMS_TO_TICKS(250));
        esp_restart();
    }
    if (will_sleep_now && st == REMOTE_CFG_STATUS_OK) {
        uint16_t saved_s = rt_cfg_load_idle_sleep(IDLE_SLEEP_TIMEOUT_DEFAULT_S, NULL);
        uint32_t sec = idle_sleep_resolve_now_sec(sleep_now_arg, saved_s);
        vTaskDelay(pdMS_TO_TICKS(150));
        idle_sleep_enter_deep_sleep(sec, -1);
    }
}

static esp_err_t still_rx_remote_cfg_cmd(uint8_t op, uint16_t arg0) {
    uint8_t dst_mac[6];
    if (!still_rx_ota_get_peer(dst_mac)) {
        rt_cfg_console_reply_ext('W', "Remote cfg: no peer MAC yet");
        return ESP_ERR_INVALID_STATE;
    }
    uint32_t seq = s_still_rx_rcfg_seq++;
    if (s_still_rx_rcfg_seq == 0U) s_still_rx_rcfg_seq = 1U;
    uint8_t wire[sizeof(remote_cfg_auth_req_t)];
    size_t wire_len;
    if (s_still_rx_rcfg_auth.enabled) {
        uint64_t nonce = mega_auth_next_nonce(&s_still_rx_rcfg_auth);
        s_still_rx_rcfg_exp_nonce = nonce;
        wire_len = remote_cfg_encode_auth_req(wire, sizeof(wire), (remote_cfg_op_t)op, arg0, seq,
                                              nonce, s_still_rx_rcfg_auth.psk);
    } else {
        s_still_rx_rcfg_exp_nonce = 0U;
        wire_len = remote_cfg_encode_req(wire, sizeof(wire), (remote_cfg_op_t)op, arg0, seq);
    }
    if (wire_len == 0U) {
        rt_cfg_console_reply_ext('E', "Remote cfg: invalid op=%u arg=%u", (unsigned)op, (unsigned)arg0);
        return ESP_ERR_INVALID_ARG;
    }

    atomic_store_explicit(&s_still_rx_rcfg_busy, true, memory_order_release);
    vTaskDelay(pdMS_TO_TICKS(25));

    uint8_t cur_ch = still_rx_ota_get_channel();
    add_or_update_peer(dst_mac, cur_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
    remote_cfg_ack_t ack;
    memset(&ack, 0, sizeof(ack));
    bool got = false;
    for (int attempt = 0; attempt < 5 && !got; attempt++) {
        portENTER_CRITICAL(&s_still_rx_rcfg_mux);
        s_still_rx_rcfg_got_ack = false;
        portEXIT_CRITICAL(&s_still_rx_rcfg_mux);
        (void)espnow_mega_send(dst_mac, wire, wire_len);
        for (int w = 0; w < 25; w++) {
            vTaskDelay(pdMS_TO_TICKS(10));
            portENTER_CRITICAL(&s_still_rx_rcfg_mux);
            if (s_still_rx_rcfg_got_ack && s_still_rx_rcfg_last_ack.seq == seq) {
                ack = s_still_rx_rcfg_last_ack;
                s_still_rx_rcfg_got_ack = false;
                got = true;
            }
            portEXIT_CRITICAL(&s_still_rx_rcfg_mux);
            if (got) break;
        }
    }
    atomic_store_explicit(&s_still_rx_rcfg_busy, false, memory_order_release);
    if (!got) {
        rt_cfg_console_reply_ext('W', "Remote cfg '%s' TIMEOUT (no ACK on Ch %u)",
                                 remote_cfg_op_name((remote_cfg_op_t)op), (unsigned)cur_ch);
        return ESP_ERR_TIMEOUT;
    }
    char next_ch_s[8];
    rt_cfg_console_reply_ext('I', "Remote TX ACK [%s]: status=%s | ch=%u next_ch=%s | reboot=%s | up=%lums",
                             remote_cfg_op_name((remote_cfg_op_t)ack.op),
                             remote_cfg_status_name((remote_cfg_status_t)ack.status),
                             (unsigned)ack.active_ch,
                             rt_cfg_format_ch(ack.next_fixed_ch, next_ch_s, sizeof(next_ch_s)),
                             ack.will_reboot ? "yes" : "no",
                             (unsigned long)ack.uptime_ms);
    return (ack.status == REMOTE_CFG_STATUS_OK) ? ESP_OK : ESP_FAIL;
}

static void rx_espnow_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    int64_t now = esp_timer_get_time();
    if (ota_service_on_rx_frame((info && info->src_addr) ? info->src_addr : s_tx_mac, data, len)) {
        s_last_pkt_us = now;
        return;
    }
    if (len >= (int)sizeof(remote_cfg_req_t)) {
        uint32_t rmagic = 0U;
        memcpy(&rmagic, data, sizeof(rmagic));
        if (rmagic == REMOTE_CFG_MAGIC) {
            if (data[5] == (uint8_t)REMOTE_CFG_MSG_ACK && len >= (int)sizeof(remote_cfg_ack_t)) {
                remote_cfg_ack_t ack;
                if (remote_cfg_decode_ack_ex(data, (size_t)len, &s_still_rx_rcfg_auth, s_still_rx_rcfg_exp_nonce, &ack)) {
                    portENTER_CRITICAL(&s_still_rx_rcfg_mux);
                    s_still_rx_rcfg_last_ack = ack;
                    s_still_rx_rcfg_got_ack = true;
                    portEXIT_CRITICAL(&s_still_rx_rcfg_mux);
                    s_last_pkt_us = now;
                }
                return;
            }
            if (data[5] == (uint8_t)REMOTE_CFG_MSG_REQ) {
                portENTER_CRITICAL(&s_still_rx_rcfg_mux);
                if (!s_still_rx_rcfg_req_pending) {
                    if (info && info->src_addr) {
                        memcpy(s_still_rx_rcfg_req_src, info->src_addr, 6);
                    } else {
                        memset(s_still_rx_rcfg_req_src, 0, 6);
                    }
                    size_t copy_len = ((size_t)len > sizeof(s_still_rx_rcfg_req_buf)) ? sizeof(s_still_rx_rcfg_req_buf) : (size_t)len;
                    memcpy(s_still_rx_rcfg_req_buf, data, copy_len);
                    s_still_rx_rcfg_req_len = (int)copy_len;
                    s_still_rx_rcfg_req_pending = true;
                }
                portEXIT_CRITICAL(&s_still_rx_rcfg_mux);
                s_last_pkt_us = now;
                return;
            }
        }
    }
    if (info && info->rx_ctrl) {
        s_last_rssi = info->rx_ctrl->rssi;
        s_last_nf   = info->rx_ctrl->noise_floor;
    }

    if (len >= (int)sizeof(still_chunk_hdr_t)) {
        const still_chunk_hdr_t *h = (const still_chunk_hdr_t *)data;
        if (h->magic == STILL_CHUNK_MAGIC && s_session_up && !s_usb_busy &&
            !atomic_load_explicit(&s_rx_ota_mem_paused, memory_order_acquire)) {
            size_t plen = (size_t)len - sizeof(still_chunk_hdr_t);
            portENTER_CRITICAL(&s_rx_mux);
            if (s_reasm && s_photo_buf && (int32_t)h->photo_id > s_last_delivered_id) {
                s_last_pkt_us = now;
                still_reasm_on_chunk(s_reasm, h, data + sizeof(still_chunk_hdr_t), plen, now);
            }
            portEXIT_CRITICAL(&s_rx_mux);
            return;
        }
    }

    if (len >= (int)sizeof(still_ctrl_pkt_t)) {
        const still_ctrl_pkt_t *cp = (const still_ctrl_pkt_t *)data;
        if (cp->magic != STILL_CTRL_MAGIC) return;
        if (cp->msg_type == STILL_MSG_READY && info && !s_usb_busy) {
            memcpy(s_tx_mac, info->src_addr, 6);
            memcpy(&s_ready_pkt, cp, sizeof(s_ready_pkt));
            s_got_ready = true;
        } else if (cp->msg_type == STILL_MSG_PHOTO_DONE && s_session_up) {
            portENTER_CRITICAL(&s_rx_mux);
            if ((int32_t)cp->photo_id > s_last_delivered_id) {
                memcpy(&s_done_pkt, cp, sizeof(s_done_pkt));
                s_done_rx_us = now;
                s_got_done = true;
            } else if (still_ack_cache_lookup(&s_ack_cache, cp->photo_id, NULL)) {
                /* TX missed our early PHOTO_ACK (e.g. during trailing RS parity): re-send cached ACK */
                s_resend_ack = true;
            }
            portEXIT_CRITICAL(&s_rx_mux);
        } else if (cp->msg_type == STILL_MSG_CH_SWITCH && s_session_up) {
            if (chan_select_is_valid_jp(cp->primary_ch)) {
                s_sw_ch = cp->primary_ch;
                s_sw_sec = (wifi_second_chan_t)cp->second_ch;
                s_sw_bw = cp->agreed_bw;
                s_pending_sw = true;
            }
        }
    }
}

static void usb_write_all(const void *buf, size_t len) {
    if (ota_service_tx_active() || atomic_load_explicit(&s_still_rx_rcfg_busy, memory_order_acquire)) {
        return;
    }
    const uint8_t *p = (const uint8_t *)buf;
    size_t sent = 0;
    while (sent < len && !ota_service_tx_active() &&
           !atomic_load_explicit(&s_still_rx_rcfg_busy, memory_order_acquire)) {
        size_t chunk = len - sent;
        if (chunk > 4096) chunk = 4096;
        int w = usb_serial_jtag_write_bytes((const char *)(p + sent), chunk, pdMS_TO_TICKS(100));
        if (w <= 0) break;
        sent += (size_t)w;
    }
}

static void still_rx_task(void *arg) {
    (void)arg;
    uint8_t rx_fixed_ch = rt_cfg_load_fixed_ch((uint8_t)CONFIG_FIXED_CHANNEL, NULL);
    /* Allocate large contiguous photo buffer before starting CLI/OTA tasks to avoid heap fragmentation */
    s_photo_buf = malloc(STILL_MAX_PHOTO_BYTES);
    s_reasm = calloc(1, sizeof(still_reasm_t));
    if (s_photo_buf && s_reasm) {
        still_reasm_init(s_reasm, s_photo_buf, STILL_MAX_PHOTO_BYTES);
    } else {
        ESP_LOGE(TAG, "RX OOM allocating %u B photo + %u B reasm (free=%lu, largest=%lu) -> CLI/OTA/RCFG recovery only",
                 (unsigned)STILL_MAX_PHOTO_BYTES, (unsigned)sizeof(still_reasm_t),
                 (unsigned long)esp_get_free_heap_size(),
                 (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        free(s_photo_buf);
        free(s_reasm);
        s_photo_buf = NULL;
        s_reasm = NULL;
    }

    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW40);
    esp_wifi_set_channel(STILL_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);

    /* Always start CLI/OTA/RCFG even on OOM so remote mode switch and wireless OTA stay reachable */
    (void)rt_cfg_init_auth_from_kconfig(&s_still_rx_rcfg_auth);
    rt_cfg_console_set_remote_hook(still_rx_remote_cfg_cmd);
    rt_cfg_console_start((uint8_t)CONFIG_FIXED_CHANNEL, rx_fixed_ch);
    ota_service_cfg_t ota_cfg = {
        .get_peer_mac    = still_rx_ota_get_peer,
        .get_channel     = still_rx_ota_get_channel,
        .on_activity     = still_rx_ota_on_activity,
        .before_tx_alloc = still_rx_ota_release_buf,
        .after_tx_done   = still_rx_ota_restore_buf,
        .enable_rx       = true,
        .enable_tx       = true,
    };
    ota_service_start(&ota_cfg);

    if (!s_photo_buf || !s_reasm) {
        while (1) {
            still_rx_service_rcfg();
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }

    while (1) {
    uint16_t rx_scores[CHAN_SELECT_NUM_CANDS] = {0};
    if (rx_fixed_ch == 0U) {
        scan_channel_scores(rx_scores);
    }
    s_agreed_ch = STILL_RENDEZVOUS_CH;
    s_session_up = false;
    s_got_ready = false;
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW40);
    esp_wifi_set_channel(STILL_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);

    ESP_LOGI(TAG, "RX Controller ready on Ch %d. Waiting for S3 TX READY...", STILL_RENDEZVOUS_CH);
    int64_t last_wait_hb_us = 0;
    while (!s_got_ready || ota_service_is_busy()) {
        still_rx_service_rcfg();
        if (!s_got_ready && !ota_service_tx_active() &&
            !atomic_load_explicit(&s_still_rx_rcfg_busy, memory_order_acquire)) {
            int64_t now_us = esp_timer_get_time();
            if (last_wait_hb_us == 0 || (now_us - last_wait_hb_us) >= 2000000LL) {
                if (!usb_serial_jtag_is_driver_installed()) {
                    printf("STILL_RX [WAIT]: listening Ch %u (fixed=%u, peer=%s)\n",
                           (unsigned)STILL_RENDEZVOUS_CH, (unsigned)rx_fixed_ch, CONFIG_PEER_MAC);
                    fflush(stdout);
                }
                last_wait_hb_us = now_us;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    (void)rt_cfg_save_last_peer_mac(s_tx_mac);

    int rssi = s_last_rssi;
    int nf = (s_last_nf != 0) ? s_last_nf : -95;
    int snr = rssi - nf;
    uint16_t tx_scores[CHAN_SELECT_NUM_CANDS];
    memcpy(tx_scores, s_ready_pkt.ch_scores, sizeof(tx_scores));
    int init_rung = rate_ctrl_choose_initial_rung(snr, true);
    bool use_ht40 = rate_ctrl_rung_is_ht40(init_rung);
    chan_select_result_t ch_res = chan_select_resolve(
        rx_fixed_ch, s_ready_pkt.primary_ch,
        tx_scores, rx_scores, use_ht40);

    s_agreed_ch = ch_res.primary_ch;
    tx_tpc_init(&s_rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, TX_TPC_DEFAULT_ENABLED);
    if (s_agreed_ch == STILL_RENDEZVOUS_CH) {
        s_target_pwr = tx_tpc_update(&s_rx_tpc, (int8_t)rssi, NULL);
    } else {
        s_target_pwr = tx_tpc_current(&s_rx_tpc);
    }
    uint32_t session_id = (uint32_t)(esp_timer_get_time() & 0xFFFFFFFFULL);
    if (session_id == 0) session_id = 1;

    add_or_update_peer(s_tx_mac, STILL_RENDEZVOUS_CH, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);

    still_ctrl_pkt_t start = {
        .magic         = STILL_CTRL_MAGIC,
        .msg_type      = STILL_MSG_START,
        .primary_ch    = ch_res.primary_ch,
        .second_ch     = ch_res.second_ch,
        .agreed_bw     = use_ht40 ? WIFI_BW40 : WIFI_BW20,
        .agreed_rung   = (uint8_t)init_rung,
        .tx_pwr_qdbm   = s_target_pwr,
        .measured_rssi = (int8_t)rssi,
        .noise_floor   = (int8_t)nf,
        .session_id    = session_id,
        .interval_sec  = (uint16_t)CONFIG_STILL_INTERVAL_SEC,
        .duration_sec  = (uint16_t)CONFIG_STILL_DURATION_SEC,
        .jpeg_quality  = (uint8_t)CONFIG_STILL_JPEG_QUALITY,
    };
    memcpy(start.ch_scores, rx_scores, sizeof(rx_scores));

    ESP_LOGI(TAG, "Sending START to S3 TX -> Ch %u (%s) | Rate=%s | interval=%ds duration=%ds (switching USB to binary framing)",
             start.primary_ch, use_ht40 ? "HT40" : "HT20",
             g_rate_ladder_meta[init_rung].name,
             CONFIG_STILL_INTERVAL_SEC, CONFIG_STILL_DURATION_SEC);

    for (int rep = 0; rep < 3; rep++) {
        espnow_mega_send(s_tx_mac, (const uint8_t *)&start, sizeof(start));
        vTaskDelay(pdMS_TO_TICKS(15));
    }

    /* Hop radio to agreed operating channel right after START (matches TX 45 ms delay) */
    esp_wifi_set_bandwidth(WIFI_IF_STA, (wifi_bandwidth_t)start.agreed_bw);
    esp_wifi_set_channel(start.primary_ch, (wifi_second_chan_t)start.second_ch);
    if (s_agreed_ch == STILL_RENDEZVOUS_CH) {
        tx_tpc_apply(&s_rx_tpc, (int8_t)rssi, TAG, "RX");
    } else {
        tx_tpc_apply_reset(&s_rx_tpc, TAG, "RX");
    }
    s_target_pwr = tx_tpc_current(&s_rx_tpc);
    add_or_update_peer(s_tx_mac, start.primary_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);

    /* Switch USB-Serial/JTAG to clean binary framing for receiver.py (lean buffers save C6 SRAM) */
    esp_log_level_set("*", ESP_LOG_NONE);
    usb_serial_jtag_driver_config_t ucfg = {
        .rx_buffer_size = 2048,
        .tx_buffer_size = 4096,
    };
    if (!usb_serial_jtag_is_driver_installed()) {
        (void)usb_serial_jtag_driver_install(&ucfg);
    }

    int64_t session_start_us = esp_timer_get_time();
    s_last_pkt_us = session_start_us;
    s_got_ready = false;
    s_session_up = true;

    uint32_t total_ok = 0;
    uint32_t total_fail = 0;
    bool rx_session_aborted = false;
    portENTER_CRITICAL(&s_rx_mux);
    s_last_delivered_id = -1;
    s_got_done = false;
    s_resend_ack = false;
    still_ack_cache_init(&s_ack_cache);
    portEXIT_CRITICAL(&s_rx_mux);

    while (ota_service_is_busy() ||
           !still_session_should_stop(session_start_us, esp_timer_get_time(), (uint16_t)CONFIG_STILL_DURATION_SEC)) {
        still_rx_service_rcfg();
        if (ota_service_is_busy()) {
            vTaskDelay(pdMS_TO_TICKS(25));
            continue;
        }
        if (s_resend_ack) {
            still_ctrl_pkt_t cached_ack;
            bool have_cached = false;
            portENTER_CRITICAL(&s_rx_mux);
            if (s_resend_ack && s_ack_cache.valid) {
                cached_ack = s_ack_cache.pkt;
                have_cached = true;
            }
            s_resend_ack = false;
            portEXIT_CRITICAL(&s_rx_mux);
            if (have_cached) {
                for (int rep = 0; rep < 2; rep++) {
                    esp_err_t aerr = espnow_mega_send(s_tx_mac, (const uint8_t *)&cached_ack, sizeof(cached_ack));
                    if (aerr == ESP_ERR_ESPNOW_NO_MEM) {
                        vTaskDelay(pdMS_TO_TICKS(5));
                        (void)espnow_mega_send(s_tx_mac, (const uint8_t *)&cached_ack, sizeof(cached_ack));
                    }
                    if (rep == 0) vTaskDelay(pdMS_TO_TICKS(10));
                }
            }
        }
        if (s_pending_sw && !s_usb_busy) {
            s_pending_sw = false;
            s_agreed_ch = s_sw_ch;
            esp_wifi_set_bandwidth(WIFI_IF_STA, (wifi_bandwidth_t)s_sw_bw);
            esp_wifi_set_channel(s_sw_ch, s_sw_sec);
            add_or_update_peer(s_tx_mac, s_sw_ch, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
            tx_tpc_apply_reset(&s_rx_tpc, TAG, "RX");
            s_target_pwr = tx_tpc_current(&s_rx_tpc);
        }
        if (s_got_ready && !s_usb_busy && !ota_service_is_busy()) {
            /* TX restarted/re-handshaked (sent fresh READY) -> exit current session to re-negotiate */
            rx_session_aborted = true;
            break;
        }
        int64_t now = esp_timer_get_time();
        /* Idle session watchdog: if TX disappears for > max(2*interval + 15s, 45s), return to Ch 11 */
        int64_t rx_idle_limit_us = (int64_t)(((CONFIG_STILL_INTERVAL_SEC * 2 + 15) > 45) ? (CONFIG_STILL_INTERVAL_SEC * 2 + 15) : 45) * 1000000LL;
        if (!ota_service_is_busy() && (now - s_last_pkt_us) > rx_idle_limit_us) {
            rx_session_aborted = true;
            break;
        }
        bool photo_ready = false;
        bool photo_timed_out = false;

        portENTER_CRITICAL(&s_rx_mux);
        if (s_got_done && (int32_t)s_done_pkt.photo_id <= s_last_delivered_id) {
            s_got_done = false;
        }
        if (s_reasm->active && (int32_t)s_reasm->photo_id > s_last_delivered_id) {
            if (s_reasm->completed) {
                photo_ready = true;
            } else if (s_got_done && (uint32_t)s_done_pkt.photo_id == s_reasm->photo_id &&
                       (now - s_done_rx_us) >= 50000LL) {
                /* Matching PHOTO_DONE received + 50 ms grace for any straggler chunk */
                photo_ready = true;
            } else if ((now - s_last_pkt_us) > 2500000LL) {
                photo_timed_out = true;
            }
        } else if (s_got_done && (int32_t)s_done_pkt.photo_id > s_last_delivered_id &&
                   (now - s_done_rx_us) >= 50000LL) {
            photo_ready = true;
        }
        portEXIT_CRITICAL(&s_rx_mux);

        if (photo_ready || photo_timed_out) {
            s_usb_busy = true;

            portENTER_CRITICAL(&s_rx_mux);
            bool ok = still_reasm_finalize(s_reasm);
            uint32_t pid = s_reasm->active ? s_reasm->photo_id : (uint32_t)s_done_pkt.photo_id;
            uint32_t flen = s_reasm->active ? s_reasm->frame_len : s_done_pkt.frame_len;
            uint16_t rx_c = s_reasm->active ? s_reasm->received_chunks : 0;
            uint16_t tot_c = s_reasm->active ? s_reasm->total_chunks : 0;
            uint16_t fec_r = s_reasm->active ? s_reasm->fec_recovered : 0;
            uint32_t xfer_ms = s_reasm->active ? (uint32_t)((now - s_reasm->start_us) / 1000LL) : s_done_pkt.elapsed_ms;
            s_last_delivered_id = (int32_t)pid;
            if (s_got_done && (uint32_t)s_done_pkt.photo_id <= pid) {
                s_got_done = false;
            }
            portEXIT_CRITICAL(&s_rx_mux);

            if (xfer_ms == 0) xfer_ms = 1;
            float rx_mbps = (ok && flen >= 16384U && xfer_ms >= 5U)
                ? (float)(((double)flen * 8.0) / ((double)xfer_ms * 1000.0))
                : 0.0f;
            tx_tpc_apply_ex(&s_rx_tpc, (int8_t)s_last_rssi, rx_mbps, TAG, "RX");
            s_target_pwr = tx_tpc_current(&s_rx_tpc);

            uint16_t raw_ok = (rx_c >= fec_r) ? (uint16_t)(rx_c - fec_r) : 0U;
            uint16_t raw_lost = (tot_c >= raw_ok) ? (uint16_t)(tot_c - raw_ok) : 0U;
            still_ctrl_pkt_t ack = {
                .magic         = STILL_CTRL_MAGIC,
                .msg_type      = STILL_MSG_PHOTO_ACK,
                .tx_pwr_qdbm   = s_target_pwr,
                .measured_rssi = (int8_t)s_last_rssi,
                .noise_floor   = (int8_t)s_last_nf,
                .session_id    = session_id,
                .status        = ok ? STILL_STATUS_OK : (photo_timed_out ? STILL_STATUS_TIMEOUT : STILL_STATUS_INCOMPLETE),
                .photo_id      = (uint16_t)pid,
                .frame_len     = flen,
                .elapsed_ms    = xfer_ms,
                .fec_recovered = fec_r,
                .metric_ok     = raw_ok,
                .metric_fail   = raw_lost,
            };
            portENTER_CRITICAL(&s_rx_mux);
            still_ack_cache_store(&s_ack_cache, pid, &ack);
            s_resend_ack = false;
            portEXIT_CRITICAL(&s_rx_mux);
            for (int rep = 0; rep < 2; rep++) {
                esp_err_t aerr = espnow_mega_send(s_tx_mac, (const uint8_t *)&ack, sizeof(ack));
                if (aerr == ESP_ERR_ESPNOW_NO_MEM) {
                    vTaskDelay(pdMS_TO_TICKS(5));
                    (void)espnow_mega_send(s_tx_mac, (const uint8_t *)&ack, sizeof(ack));
                }
                if (rep == 0) vTaskDelay(pdMS_TO_TICKS(10));
            }

            still_usb_hdr_t uhdr = {
                .sync          = STILL_USB_SYNC_MAGIC,
                .type          = ok ? STILL_USB_TYPE_PHOTO : STILL_USB_TYPE_FAIL,
                .status        = ack.status,
                .channel       = s_agreed_ch,
                .rssi          = (int8_t)s_last_rssi,
                .photo_id      = pid,
                .frame_len     = ok ? flen : 0U,
                .expected_len  = flen,
                .transfer_ms   = xfer_ms,
                .fec_recovered = fec_r,
                .chunks_rx     = rx_c,
                .total_chunks  = tot_c,
                .reserved      = 0,
            };
            usb_write_all(&uhdr, sizeof(uhdr));
            if (ok && s_photo_buf) {
                usb_write_all(s_photo_buf, flen);
                total_ok++;
            } else {
                total_fail++;
            }

            portENTER_CRITICAL(&s_rx_mux);
            still_reasm_reset(s_reasm);
            portEXIT_CRITICAL(&s_rx_mux);
            s_usb_busy = false;
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }

    s_session_up = false;
    if (!rx_session_aborted) {
        /* Session duration elapsed -> send STILL_MSG_STOP to S3 TX and DONE packet to host */
        uint32_t elapsed_ms = (uint32_t)((esp_timer_get_time() - session_start_us) / 1000LL);
        still_ctrl_pkt_t stop = {
            .magic       = STILL_CTRL_MAGIC,
            .msg_type    = STILL_MSG_STOP,
            .session_id  = session_id,
            .elapsed_ms  = elapsed_ms,
            .metric_ok   = (uint16_t)total_ok,
            .metric_fail = (uint16_t)total_fail,
        };
        for (int rep = 0; rep < 5; rep++) {
            espnow_mega_send(s_tx_mac, (const uint8_t *)&stop, sizeof(stop));
            vTaskDelay(pdMS_TO_TICKS(50));
        }

        still_usb_hdr_t done_hdr = {
            .sync          = STILL_USB_SYNC_MAGIC,
            .type          = STILL_USB_TYPE_DONE,
            .status        = STILL_STATUS_OK,
            .channel       = s_agreed_ch,
            .rssi          = (int8_t)s_last_rssi,
            .photo_id      = session_id,
            .frame_len     = 0,
            .expected_len  = total_ok,
            .transfer_ms   = elapsed_ms,
            .fec_recovered = (uint16_t)total_fail,
            .chunks_rx     = 0,
            .total_chunks  = 0,
            .reserved      = 0,
        };
        usb_write_all(&done_hdr, sizeof(done_hdr));
    }

    while (ota_service_is_busy()) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    portENTER_CRITICAL(&s_rx_mux);
    if (s_reasm && s_photo_buf) {
        still_reasm_reset(s_reasm);
    }
    s_got_done = false;
    s_resend_ack = false;
    portEXIT_CRITICAL(&s_rx_mux);
    s_got_ready = false;
    s_agreed_ch = STILL_RENDEZVOUS_CH;
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW40);
    esp_wifi_set_channel(STILL_RENDEZVOUS_CH, WIFI_SECOND_CHAN_BELOW);
    uint8_t idle_peer[6];
    if (still_rx_ota_get_peer(idle_peer)) {
        add_or_update_peer(idle_peer, STILL_RENDEZVOUS_CH, WIFI_PHY_MODE_11G, WIFI_PHY_RATE_6M);
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    }
}
#endif

void still_app_main(void) {
    ota_mgr_init_boot_health();
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

#if defined(CONFIG_IDF_TARGET_ESP32C6) && defined(CONFIG_XIAO_C6_RF_SWITCH)
    gpio_reset_pin(3);
    gpio_set_direction(3, GPIO_MODE_OUTPUT);
    gpio_set_level(3, 0);
    gpio_reset_pin(14);
    gpio_set_direction(14, GPIO_MODE_OUTPUT);
    gpio_set_level(14, 1);
#endif

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N));
    ESP_ERROR_CHECK(esp_wifi_start());

    wifi_country_t jp_country = {
        .cc = "JP",
        .schan = 1,
        .nchan = 13,
        .max_tx_power = 20,
        .policy = WIFI_COUNTRY_POLICY_MANUAL,
    };
    ESP_ERROR_CHECK(esp_wifi_set_country(&jp_country));
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(78)); /* 19.5 dBm TELEC ceiling */
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    uint8_t my_mac[6];
    esp_wifi_get_mac(WIFI_IF_STA, my_mac);
#ifdef CONFIG_STILL_ROLE_TX
    const char *role_str = "CAMERA_TX (S3)";
#else
    const char *role_str = "USB_RX_CTRL (C6)";
#endif
    ESP_LOGI(TAG, "Board MAC: %02x:%02x:%02x:%02x:%02x:%02x | Role: %s",
             my_mac[0], my_mac[1], my_mac[2], my_mac[3], my_mac[4], my_mac[5],
             role_str);

    hw_debug_stats_init();
    ESP_ERROR_CHECK(esp_now_init());
    ota_mgr_confirm_boot_health();
#ifdef CONFIG_STILL_ROLE_TX
    ESP_ERROR_CHECK(esp_now_register_recv_cb(tx_recv_cb));
    ESP_ERROR_CHECK(esp_now_register_send_cb(tx_send_cb));
    xTaskCreate(still_tx_task, "still_tx", 8192, NULL, 6, NULL);
#else
    ESP_ERROR_CHECK(esp_now_register_recv_cb(rx_espnow_cb));
    xTaskCreate(still_rx_task, "still_rx", 8192, NULL, 6, NULL);
#endif
}

#ifndef ESPNOW_UNIFIED_BUILD
void app_main(void) {
    still_app_main();
}
#endif
